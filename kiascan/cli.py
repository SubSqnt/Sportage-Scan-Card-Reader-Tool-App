"""Command-line interface: python -m kiascan --help"""

from __future__ import annotations

import argparse
import json
import sys
import time
from pathlib import Path

from . import actuators as act
from . import kwp, obd
from .elm327 import CAPABILITY_CHECKS, PROTOCOL_NAMES, Elm327, ElmError
from .simulator import SimulatedElm
from .transport import LoggingTransport, SerialTransport, TransportError, list_ports

PROFILES = Path(__file__).resolve().parent.parent / "profiles"


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(prog="kiascan", description="ELM327 bidirectional scanner")
    parser.add_argument("--port", help="adapter COM port, such as COM7")
    parser.add_argument("--baud", type=int, default=38400)
    parser.add_argument("--protocol", default="0", help="ELM327 protocol: 0 auto, 3 ISO 9141, 4/5 KWP2000")
    parser.add_argument("--profile", help="vehicle profile JSON")
    parser.add_argument("--log", help="write all adapter traffic to this file")
    parser.add_argument("--sim", action="store_true", help="use the built-in simulator, no car needed")
    parser.add_argument("--sim-rpm", type=float, default=0)
    parser.add_argument("--sim-speed", type=int, default=0)
    sub = parser.add_subparsers(dest="command", required=True)

    sub.add_parser("ports", help="list serial ports")
    sub.add_parser("probe", help="test what the adapter supports (no car needed)")
    sub.add_parser("info", help="protocol, VIN and supported data")
    live = sub.add_parser("live", help="live engine data")
    live.add_argument("--once", action="store_true")
    dtc = sub.add_parser("dtc", help="read trouble codes")
    dtc.add_argument("--module", help="module name from the profile")
    clear = sub.add_parser("clear", help="clear trouble codes")
    clear.add_argument("--module", help="module name from the profile")
    sub.add_parser("tests", help="list standard Mode 08 on-board tests")
    run_test = sub.add_parser("run-test", help="run a standard Mode 08 test")
    run_test.add_argument("test_id", help="hex test ID, such as 01")
    sub.add_parser("actuators", help="list actuator tests in the profile")
    actuate = sub.add_parser("actuate", help="run an actuator test from the profile")
    actuate.add_argument("actuator_id")
    actuate.add_argument("--seconds", type=int, default=3)
    actuate.add_argument("--allow-unverified", action="store_true")
    discover = sub.add_parser("discover", help="read-only search for modules and data")
    discover.add_argument("--addr", required=True, help="hex addresses or a range: 10,28 or 01-FF")
    discover.add_argument("--local-ids", action="store_true", help="also read every local identifier")
    discover.add_argument("--out", default="discovery.json")
    raw = sub.add_parser("raw", help="send one read-only request")
    raw.add_argument("hex", help="request bytes, such as 010C")
    raw.add_argument("--addr", help="hex module address")
    serve = sub.add_parser("serve", help="open the live dashboard in a browser (read-only)")
    serve.add_argument("--http-port", type=int, default=8765)
    serve.add_argument("--no-browser", action="store_true", help="do not open a browser window")
    return parser


def open_elm(args) -> Elm327:
    if args.sim:
        transport = SimulatedElm(rpm=args.sim_rpm, speed=args.sim_speed)
    elif args.port:
        transport = SerialTransport(args.port, args.baud)
    else:
        raise TransportError("Choose an adapter with --port COMx, or use --sim. `ports` lists them.")
    if args.log:
        transport = LoggingTransport(transport, open(args.log, "a", encoding="utf-8"))
    return Elm327(transport)


def load_profile(args) -> act.Profile:
    if args.profile:
        return act.load_profile(args.profile)
    name = "simulator.json" if args.sim else "sportage_2007_2.0.json"
    return act.load_profile(PROFILES / name)


def module_address(profile: act.Profile, name: str) -> int:
    if name not in profile.modules:
        raise ElmError(f"Module {name!r} is not in the profile. Known: {', '.join(profile.modules)}")
    return profile.modules[name]


def parse_addresses(text: str) -> list[int]:
    if "-" in text:
        low, high = (int(part, 16) for part in text.split("-", 1))
        return list(range(low, high + 1))
    return [int(part, 16) for part in text.split(",")]


def typed_confirm(action: str) -> bool:
    print(f"\n{action}")
    print("Park or neutral, parking brake on, and keep clear of moving parts.")
    return input("Type RUN to continue: ").strip() == "RUN"


def cmd_probe(args) -> int:
    elm = open_elm(args)
    try:
        results = elm.capabilities()
        print(f"Adapter reports: {elm.adapter_version}")
        print("Note: clones report a version that may not match what they can do.")
        voltage = elm.voltage()
        print(f"Voltage at OBD port: {voltage or 'not available'}")
        for command, supported in results.items():
            print(f"  [{'ok' if supported else 'NO'}] {CAPABILITY_CHECKS[command]}")
        if not results["SH8110F1"]:
            print("\nThis adapter cannot address modules, so actuator tests will not work.")
        return 0
    finally:
        elm.transport.close()


def cmd_info(elm: Elm327) -> None:
    print(f"Adapter:  {elm.adapter_version}")
    print(f"Protocol: {PROTOCOL_NAMES[elm.protocol]}")
    print(f"VIN:      {obd.read_vin(elm) or 'not reported'}")
    pids = sorted(obd.supported_pids(elm))
    print(f"PIDs:     {' '.join(f'{p:02X}' for p in pids)}")
    tests = sorted(obd.supported_onboard_tests(elm))
    print(f"Mode 08:  {' '.join(f'{t:02X}' for t in tests) or 'no tests supported'}")


def cmd_live(elm: Elm327, once: bool) -> None:
    pids = [p for p in sorted(obd.supported_pids(elm)) if p in obd.PIDS]
    try:
        while True:
            for pid in pids:
                name, unit, _decode = obd.PIDS[pid]
                try:
                    print(f"{name:<20} {obd.read_value(elm, pid):>8.1f} {unit}")
                except ElmError:
                    print(f"{name:<20} {'--':>8}")
            if once:
                return
            print()
            time.sleep(0.5)
    except KeyboardInterrupt:
        pass


def cmd_dtc(elm: Elm327, profile: act.Profile, module: str | None) -> None:
    if module:
        codes = kwp.read_module_dtcs(elm, module_address(profile, module))
        print("\n".join(codes) or "No stored codes")
        return
    print("Stored:  " + (", ".join(obd.read_dtcs(elm)) or "none"))
    print("Pending: " + (", ".join(obd.read_dtcs(elm, pending=True)) or "none"))


def cmd_clear(elm: Elm327, profile: act.Profile, module: str | None) -> None:
    print("Clearing also erases freeze-frame data and readiness monitors.")
    if input("Type CLEAR to continue: ").strip() != "CLEAR":
        print("Cancelled")
        return
    if module:
        kwp.clear_module_dtcs(elm, module_address(profile, module))
    else:
        obd.clear_dtcs(elm)
    print("Codes cleared")


def cmd_tests(elm: Elm327) -> None:
    tests = sorted(obd.supported_onboard_tests(elm))
    if not tests:
        print("This ECU reports no standard Mode 08 tests.")
    for test in tests:
        print(f"{test:02X}  {obd.ONBOARD_TESTS.get(test, 'Manufacturer-defined test')}")


def cmd_actuators(profile: act.Profile) -> None:
    print(f"Profile: {profile.vehicle}")
    if not profile.actuators:
        print("No actuator tests defined yet. See 'Adding actuator tests' in the README.")
    for item in profile.actuators.values():
        state = "verified" if item.verified else "UNVERIFIED"
        print(f"{item.id:<16} {item.name} [{item.module}, {state}, up to {item.max_seconds}s]")


def cmd_actuate(elm: Elm327, profile: act.Profile, args) -> int:
    actuator = profile.actuators.get(args.actuator_id)
    if actuator is None:
        raise ElmError(f"No actuator {args.actuator_id!r} in the profile. Run `actuators` to list them.")
    if not actuator.verified and not args.allow_unverified:
        raise ElmError(f"{actuator.id} is unverified. Pass --allow-unverified to accept that risk.")
    if actuator.warning:
        print(f"WARNING: {actuator.warning}")
    result = act.ActuatorRunner(elm, profile, report=print).run(actuator, args.seconds, typed_confirm)
    if result.abort_reason:
        print(f"Ended early: {result.abort_reason}")
    if result.started or result.abort_reason != "Not confirmed":
        if not result.stopped:
            print("DANGER: the stop command was not acknowledged. Turn the ignition OFF now.")
            return 2
        print(f"Finished after {result.elapsed:.1f}s")
    return 0


def cmd_discover(elm: Elm327, args) -> None:
    print("Read-only search. Keep the ignition on and the engine off.")
    found = []
    for address in parse_addresses(args.addr):
        print(f"Trying {address:02X}...", flush=True)
        module = kwp.probe_module(elm, address)
        if module is None:
            continue
        print(f"  Module found at {address:02X}: {module['identification'] or 'no ID'}")
        if args.local_ids:
            module["local_ids"] = kwp.scan_local_ids(elm, address)
            print(f"  {len(module['local_ids'])} readable local IDs")
        found.append(module)
    Path(args.out).write_text(json.dumps(found, indent=2), encoding="utf-8")
    print(f"{len(found)} module(s) saved to {args.out}")


def cmd_raw(elm: Elm327, args) -> None:
    payload = bytes.fromhex(args.hex)
    if not kwp.is_read_only(payload):
        raise ElmError("raw only sends read-only requests. Control commands belong in a profile.")
    if args.addr:
        elm.set_target(int(args.addr, 16))
    for frame in elm.request(payload):
        print(f"{frame.source:02X}: {frame.payload.hex(' ').upper()}")


def dispatch(args) -> int:
    if args.command == "ports":
        for device, description in list_ports():
            print(f"{device:<8} {description}")
        return 0
    if args.command == "probe":
        return cmd_probe(args)
    if args.command == "serve":
        from .server import serve
        return serve(args)
    profile = load_profile(args)
    if args.command == "actuators":
        cmd_actuators(profile)
        return 0

    elm = open_elm(args)
    try:
        elm.connect(args.protocol)
        if args.command == "info":
            cmd_info(elm)
        elif args.command == "live":
            cmd_live(elm, args.once)
        elif args.command == "dtc":
            cmd_dtc(elm, profile, args.module)
        elif args.command == "clear":
            cmd_clear(elm, profile, args.module)
        elif args.command == "tests":
            cmd_tests(elm)
        elif args.command == "run-test":
            ran = act.run_onboard_test(elm, int(args.test_id, 16), typed_confirm)
            print("Test requested. The ECU ends it, or turn the ignition off." if ran else "Cancelled")
        elif args.command == "actuate":
            return cmd_actuate(elm, profile, args)
        elif args.command == "discover":
            cmd_discover(elm, args)
        elif args.command == "raw":
            cmd_raw(elm, args)
        return 0
    finally:
        elm.transport.close()


def main(argv: list[str] | None = None) -> int:
    args = build_parser().parse_args(argv)
    try:
        return dispatch(args)
    except (ElmError, TransportError, act.InterlockError, act.ProfileError, ValueError) as exc:
        print(f"Error: {exc}", file=sys.stderr)
        return 1
