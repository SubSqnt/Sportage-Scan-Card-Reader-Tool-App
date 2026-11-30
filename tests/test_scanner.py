import contextlib
import io
import json
import tempfile
import unittest
from pathlib import Path
from unittest import mock

from kiascan import actuators as act
from kiascan import cli, kwp, obd
from kiascan.elm327 import Elm327, ElmError, NegativeResponse, NoData, NoVehicle, parse_can_frames, parse_kwp_frame
from kiascan.simulator import SIM_VIN, SimulatedElm

PROFILES = Path(cli.__file__).resolve().parent.parent / "profiles"


def connected(**kwargs):
    sim = SimulatedElm(**kwargs)
    elm = Elm327(sim)
    elm.connect()
    return sim, elm


class FakeTime:
    def __init__(self):
        self.now = 0.0

    def clock(self):
        return self.now

    def sleep(self, seconds):
        self.now += seconds


class ParsingTests(unittest.TestCase):
    def test_kwp_frame(self):
        frame = parse_kwp_frame("84F110410C1AF8E4")
        self.assertEqual(frame.source, 0x10)
        self.assertEqual(frame.payload, bytes.fromhex("410C1AF8"))

    def test_kwp_bad_checksum_is_rejected(self):
        with self.assertRaises(ElmError):
            parse_kwp_frame("84F110410C1AF800")

    def test_can_multiframe_is_reassembled(self):
        frames = parse_can_frames(["7E8100B490201414243", "7E82144454647484900"])
        self.assertEqual(frames[0].payload, bytes.fromhex("4902014142434445464748"))

    def test_adapter_errors_raise(self):
        for reply, error in (("NO DATA\r\r", NoData), ("UNABLE TO CONNECT\r\r", NoVehicle), ("BUS ERROR\r\r", ElmError)):
            elm = Elm327(mock.Mock(command=mock.Mock(return_value=reply)))
            elm.protocol = 5
            with self.assertRaises(error):
                elm.request(bytes.fromhex("010C"))

    def test_empty_line_is_refused(self):
        with self.assertRaises(ValueError):
            SimulatedElm().command("")


def silent_adapter(volts="12.6V", dpn="A0", bus_reply="NO DATA\r\r"):
    """An adapter that answers AT commands but finds no ECU."""
    def command(line, timeout=5.0):
        cmd = line.upper()
        if cmd == "ATRV":
            return f"{volts}\r\r"
        if cmd == "ATDPN":
            return f"{dpn}\r\r"
        if cmd == "ATZ":
            return "ELM327 v1.5\r\r"
        if cmd.startswith("AT"):
            return "OK\r\r"
        return bus_reply
    return Elm327(mock.Mock(command=command))


class ConnectErrorTests(unittest.TestCase):
    def test_no_protocol_found_suggests_forcing(self):
        elm = silent_adapter(dpn="A0", bus_reply="41 00 BE 3E B8 11\r\r")
        with self.assertRaisesRegex(NoVehicle, "--protocol 5"):
            elm.connect()

    def test_silent_bus_with_good_power_blames_ignition(self):
        for reply in ("NO DATA\r\r", "UNABLE TO CONNECT\r\r"):
            with self.assertRaisesRegex(NoVehicle, r"12\.6 V.*ignition"):
                silent_adapter(bus_reply=reply).connect()

    def test_silent_bus_with_low_power_points_at_fuse(self):
        with self.assertRaisesRegex(NoVehicle, r"only 3\.2 V.*fuse"):
            silent_adapter(volts="3.2V").connect()

    def test_silent_bus_without_voltage_reading_mentions_pin_16(self):
        with self.assertRaisesRegex(NoVehicle, "pin 16"):
            silent_adapter(volts="?").connect()


class ObdTests(unittest.TestCase):
    def test_connect_detects_kwp(self):
        _, elm = connected()
        self.assertEqual(elm.protocol, 5)

    def test_iso9141_is_parsed(self):
        _, elm = connected(protocol=3, rpm=1000)
        self.assertEqual(obd.read_value(elm, 0x0C), 1000)
        with self.assertRaises(ElmError):
            elm.set_target(0x10)

    def test_rpm_vin_and_pids(self):
        _, elm = connected(rpm=850)
        self.assertEqual(obd.read_value(elm, 0x0C), 850)
        self.assertEqual(obd.read_vin(elm), SIM_VIN)
        self.assertIn(0x0D, obd.supported_pids(elm))

    def test_dtcs_read_and_clear(self):
        _, elm = connected()
        self.assertEqual(obd.read_dtcs(elm), ["P0420", "P0171"])
        obd.clear_dtcs(elm)
        self.assertEqual(obd.read_dtcs(elm), [])

    def test_dtc_decoding(self):
        self.assertEqual(obd.decode_dtc(0x51, 0x23), "C1123")
        self.assertEqual(obd.decode_dtc(0xC1, 0x00), "U0100")

    def test_mode08_reports_support(self):
        _, elm = connected()
        self.assertEqual(obd.supported_onboard_tests(elm), {1})

    def test_clone_missing_optional_commands_still_works(self):
        sim = SimulatedElm(missing_at={"AT1", "PC", "WM"})
        elm = Elm327(sim)
        elm.connect()
        elm.set_target(0x28)
        self.assertEqual(kwp.read_module_dtcs(elm, 0x28), ["C1123 (status 48)"])

    def test_capabilities_flags_missing_commands(self):
        results = Elm327(SimulatedElm(missing_at={"SH"})).capabilities()
        self.assertFalse(results["SH8110F1"])
        self.assertTrue(results["SP5"])


class ActuatorTests(unittest.TestCase):
    def setUp(self):
        self.profile = act.load_profile(PROFILES / "simulator.json")
        self.pump = self.profile.actuators["sim_fuel_pump"]

    def runner(self, elm, fake):
        return act.ActuatorRunner(elm, self.profile, sleep=fake.sleep, clock=fake.clock)

    def test_runs_and_returns_control(self):
        sim, elm = connected()
        fake = FakeTime()
        seen_active = []
        real_sleep = fake.sleep
        fake.sleep = lambda s: (seen_active.append(set(sim.active_outputs)), real_sleep(s))
        result = self.runner(elm, fake).run(self.pump, 3, lambda _a: True)
        self.assertTrue(result.started and result.stopped)
        self.assertIn({1}, seen_active)
        self.assertEqual(sim.active_outputs, set())
        self.assertIn("300100", sim.history)
        self.assertIsNone(elm.target)

    def test_duration_is_capped(self):
        _, elm = connected()
        result = self.runner(elm, FakeTime()).run(self.pump, 999, lambda _a: True)
        self.assertLessEqual(result.elapsed, self.pump.max_seconds)

    def test_engine_running_blocks_before_any_command(self):
        sim, elm = connected(rpm=800)
        with self.assertRaises(act.InterlockError):
            self.runner(elm, FakeTime()).run(self.pump, 3, lambda _a: True)
        self.assertNotIn("300107FF", sim.history)

    def test_moving_vehicle_blocks(self):
        sim, elm = connected(speed=5)
        with self.assertRaises(act.InterlockError):
            self.runner(elm, FakeTime()).run(self.pump, 3, lambda _a: True)
        self.assertNotIn("300107FF", sim.history)

    def test_unreadable_state_blocks(self):
        sim, elm = connected()
        sim.fail_requests.add("010C")
        with self.assertRaises(act.InterlockError):
            self.runner(elm, FakeTime()).run(self.pump, 3, lambda _a: True)
        self.assertNotIn("300107FF", sim.history)

    def test_declining_sends_nothing(self):
        sim, elm = connected()
        result = self.runner(elm, FakeTime()).run(self.pump, 3, lambda _a: False)
        self.assertFalse(result.started)
        self.assertNotIn("300107FF", sim.history)

    def test_engine_start_during_test_aborts_and_stops(self):
        sim, elm = connected()
        fake = FakeTime()
        real_sleep = fake.sleep

        def start_engine(seconds):
            sim.rpm = 1500
            real_sleep(seconds)

        fake.sleep = start_engine
        result = self.runner(elm, fake).run(self.pump, 5, lambda _a: True)
        self.assertIn("1500 rpm", result.abort_reason)
        self.assertTrue(result.stopped)
        self.assertEqual(sim.active_outputs, set())

    def test_ctrl_c_still_stops(self):
        sim, elm = connected()
        fake = FakeTime()

        def interrupt(_seconds):
            raise KeyboardInterrupt

        fake.sleep = interrupt
        result = self.runner(elm, fake).run(self.pump, 5, lambda _a: True)
        self.assertEqual(result.abort_reason, "Stopped by user")
        self.assertEqual(sim.active_outputs, set())

    def test_lost_keepalive_still_sends_stop(self):
        sim, elm = connected()
        sim.fail_requests.add("3E01")
        result = self.runner(elm, FakeTime()).run(self.pump, 5, lambda _a: True)
        self.assertTrue(result.abort_reason)
        self.assertTrue(result.stopped)
        self.assertEqual(sim.active_outputs, set())

    def test_stop_is_retried(self):
        sim, elm = connected()
        sim.fail_stop_count = 2
        result = self.runner(elm, FakeTime()).run(self.pump, 1, lambda _a: True)
        self.assertTrue(result.stopped)

    def test_unacknowledged_stop_is_reported(self):
        sim, elm = connected()
        sim.fail_stop_count = 99
        result = self.runner(elm, FakeTime()).run(self.pump, 1, lambda _a: True)
        self.assertFalse(result.stopped)

    def test_refused_start_is_reported(self):
        sim, elm = connected()
        bad = act.Actuator("x", "x", "engine", 0x10, bytes.fromhex("309907FF"), bytes.fromhex("309900"))
        result = self.runner(elm, FakeTime()).run(bad, 1, lambda _a: True)
        self.assertFalse(result.started)
        self.assertIn("requestOutOfRange", result.abort_reason)

    def test_onboard_test_needs_support_and_engine_off(self):
        _, elm = connected()
        self.assertTrue(act.run_onboard_test(elm, 1, lambda _a: True))
        with self.assertRaises(act.InterlockError):
            act.run_onboard_test(elm, 2, lambda _a: True)
        _, running = connected(rpm=900)
        with self.assertRaises(act.InterlockError):
            act.run_onboard_test(running, 1, lambda _a: True)


class ProfileTests(unittest.TestCase):
    def write(self, **actuator):
        item = {"id": "a", "name": "a", "module": "engine", "start": "30 01 07", "stop": "30 01 00"}
        item.update(actuator)
        data = {"vehicle": "v", "engine_address": "10", "modules": {"engine": {"address": "10"}, "srs": {"address": "58"}}, "actuators": [item]}
        handle = tempfile.NamedTemporaryFile("w", suffix=".json", delete=False)
        json.dump(data, handle)
        handle.close()
        self.addCleanup(Path(handle.name).unlink)
        return handle.name

    def test_reflash_and_reset_services_are_rejected(self):
        for start in ("34 00", "36 00", "3B 01", "11 01", "27 01", "2E F1 90"):
            with self.assertRaises(act.ProfileError, msg=start):
                act.load_profile(self.write(start=start))

    def test_airbag_module_is_rejected(self):
        with self.assertRaises(act.ProfileError):
            act.load_profile(self.write(module="srs"))

    def test_long_duration_is_rejected(self):
        with self.assertRaises(act.ProfileError):
            act.load_profile(self.write(max_seconds=120))

    def test_real_vehicle_profile_has_no_invented_actuators(self):
        self.assertEqual(act.load_profile(PROFILES / "sportage_2007_2.0.json").actuators, {})


class DiscoveryTests(unittest.TestCase):
    def test_read_only_guard(self):
        for allowed in ("010C", "03", "2101", "1A80", "1081"):
            self.assertTrue(kwp.is_read_only(bytes.fromhex(allowed)), allowed)
        for blocked in ("04", "14FF00", "1085", "300107FF", "3101", "3400", "1101", "2701"):
            self.assertFalse(kwp.is_read_only(bytes.fromhex(blocked)), blocked)

    def test_probe_and_scan(self):
        sim, elm = connected()
        self.assertIsNone(kwp.probe_module(elm, 0x55))
        self.assertEqual(kwp.probe_module(elm, 0x28)["address"], "28")
        self.assertEqual(sorted(kwp.scan_local_ids(elm, 0x28)), ["01", "02"])
        self.assertFalse([c for c in sim.history if c[:2] in ("30", "31", "34", "3B")])

    def test_negative_response_carries_code(self):
        _, elm = connected()
        with self.assertRaises(NegativeResponse) as caught:
            elm.request(bytes.fromhex("2199"))
        self.assertEqual(caught.exception.code, 0x31)


class CliTests(unittest.TestCase):
    def run_cli(self, *argv, typed=""):
        out, err = io.StringIO(), io.StringIO()
        with mock.patch("builtins.input", side_effect=typed.splitlines() or [""]):
            with contextlib.redirect_stdout(out), contextlib.redirect_stderr(err):
                code = cli.main(["--sim", *argv])
        return code, out.getvalue(), err.getvalue()

    def test_read_commands(self):
        self.assertIn(SIM_VIN, self.run_cli("info")[1])
        self.assertIn("P0420", self.run_cli("dtc")[1])
        self.assertIn("Engine speed", self.run_cli("live", "--once")[1])
        self.assertIn("Adapter reports", self.run_cli("probe")[1])

    def test_raw_blocks_control_commands(self):
        code, _, err = self.run_cli("raw", "300107FF")
        self.assertEqual(code, 1)
        self.assertIn("read-only", err)

    def test_actuate_requires_typed_confirmation(self):
        code, out, _ = self.run_cli("actuate", "sim_fuel_pump", "--seconds", "1", typed="no")
        self.assertEqual(code, 0)
        self.assertNotIn("Output commanded ON", out)

    def test_actuate_runs(self):
        code, out, _ = self.run_cli("actuate", "sim_fuel_pump", "--seconds", "1", typed="RUN")
        self.assertEqual(code, 0)
        self.assertIn("Output returned to ECU control", out)

    def test_unverified_actuator_is_refused_by_default(self):
        code, _, err = self.run_cli("actuate", "sim_abs_valve")
        self.assertEqual(code, 1)
        self.assertIn("unverified", err)

    def test_engine_running_is_blocked(self):
        code, _, err = self.run_cli("--sim-rpm", "800", "actuate", "sim_fuel_pump", typed="RUN")
        self.assertEqual(code, 1)
        self.assertIn("800 rpm", err)


if __name__ == "__main__":
    unittest.main()
