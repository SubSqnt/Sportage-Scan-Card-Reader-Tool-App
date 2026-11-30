"""Bidirectional control, guarded by interlocks that fail closed.

Commands are data in a profile file, never guessed: this module validates them,
checks the vehicle state, and always sends the stop command when a test ends.
"""

from __future__ import annotations

import json
import time
from dataclasses import dataclass
from pathlib import Path
from typing import Callable

from . import obd
from .elm327 import Elm327, ElmError
from .transport import TransportError

ALLOWED_CONTROL_SERVICES = {0x30, 0x31, 0x32}
FORBIDDEN_MODULES = {"srs", "airbag"}
MAX_TEST_SECONDS = 30
STOP_ATTEMPTS = 3
KEEPALIVE_SECONDS = 1.0

_LINK_ERRORS = (ElmError, TransportError, OSError)


class InterlockError(Exception):
    pass


class ProfileError(Exception):
    pass


@dataclass(frozen=True)
class Actuator:
    id: str
    name: str
    module: str
    address: int
    start: bytes
    stop: bytes
    max_seconds: int = 5
    max_rpm: int = 0
    max_speed_kph: int = 0
    verified: bool = False
    warning: str = ""


@dataclass(frozen=True)
class Profile:
    vehicle: str
    engine_address: int
    modules: dict[str, int]
    actuators: dict[str, Actuator]


def _control_bytes(text: str, label: str) -> bytes:
    try:
        data = bytes.fromhex(text)
    except ValueError as exc:
        raise ProfileError(f"{label}: {text!r} is not hex") from exc
    if not data or data[0] not in ALLOWED_CONTROL_SERVICES:
        raise ProfileError(f"{label}: only services 30, 31 and 32 are allowed, got {text!r}")
    return data


def load_profile(path: str | Path) -> Profile:
    raw = json.loads(Path(path).read_text(encoding="utf-8"))
    modules = {name: int(m["address"], 16) for name, m in raw["modules"].items()}
    actuators = {}
    for item in raw.get("actuators", []):
        label = f"actuator {item.get('id', '?')}"
        module = item["module"]
        if module.lower() in FORBIDDEN_MODULES:
            raise ProfileError(f"{label}: the {module} system may not be actuated from this tool")
        if module not in modules:
            raise ProfileError(f"{label}: unknown module {module!r}")
        seconds = int(item.get("max_seconds", 5))
        if not 0 < seconds <= MAX_TEST_SECONDS:
            raise ProfileError(f"{label}: max_seconds must be 1-{MAX_TEST_SECONDS}")
        actuators[item["id"]] = Actuator(
            id=item["id"],
            name=item["name"],
            module=module,
            address=modules[module],
            start=_control_bytes(item["start"], f"{label} start"),
            stop=_control_bytes(item["stop"], f"{label} stop"),
            max_seconds=seconds,
            max_rpm=int(item.get("max_rpm", 0)),
            max_speed_kph=int(item.get("max_speed_kph", 0)),
            verified=bool(item.get("verified", False)),
            warning=item.get("warning", ""),
        )
    return Profile(raw["vehicle"], int(raw["engine_address"], 16), modules, actuators)


def check_interlocks(elm: Elm327, max_rpm: int, max_speed_kph: int) -> tuple[float, float]:
    """Read engine speed and road speed. Any unreadable value blocks the test."""
    try:
        rpm = obd.read_value(elm, 0x0C)
        speed = obd.read_value(elm, 0x0D)
    except _LINK_ERRORS as exc:
        raise InterlockError(f"Could not confirm vehicle state, so the test is blocked: {exc}") from exc
    if rpm > max_rpm:
        raise InterlockError(f"Engine speed is {rpm:.0f} rpm; this test allows at most {max_rpm}")
    if speed > max_speed_kph:
        raise InterlockError(f"Vehicle speed is {speed:.0f} km/h; this test allows at most {max_speed_kph}")
    return rpm, speed


@dataclass
class RunResult:
    started: bool = False
    stopped: bool = False
    elapsed: float = 0.0
    abort_reason: str = ""


class ActuatorRunner:
    def __init__(
        self,
        elm: Elm327,
        profile: Profile,
        sleep: Callable[[float], None] = time.sleep,
        clock: Callable[[], float] = time.monotonic,
        report: Callable[[str], None] = lambda _msg: None,
    ):
        self.elm = elm
        self.profile = profile
        self.sleep = sleep
        self.clock = clock
        self.report = report

    def run(self, actuator: Actuator, seconds: int, confirm: Callable[[str], bool]) -> RunResult:
        duration = min(seconds, actuator.max_seconds)
        self.elm.set_functional()
        rpm, speed = check_interlocks(self.elm, actuator.max_rpm, actuator.max_speed_kph)
        self.report(f"Interlocks OK: {rpm:.0f} rpm, {speed:.0f} km/h")
        if not confirm(f"Run '{actuator.name}' for {duration}s"):
            return RunResult(abort_reason="Not confirmed")

        result = RunResult()
        began = self.clock()
        try:
            self.elm.set_target(actuator.address)
            self.elm.request(actuator.start)
            result.started = True
            self.report("Output commanded ON")
            self._hold(actuator, began + duration, result)
        except _LINK_ERRORS as exc:
            result.abort_reason = str(exc)
        except KeyboardInterrupt:
            result.abort_reason = "Stopped by user"
        finally:
            # A failed start may still have partly applied, so stop regardless.
            result.stopped = self._send_stop(actuator)
            result.elapsed = self.clock() - began
            self._restore_addressing()
        return result

    def _hold(self, actuator: Actuator, deadline: float, result: RunResult) -> None:
        polls_engine = actuator.address == self.profile.engine_address
        while self.clock() < deadline:
            self.sleep(min(KEEPALIVE_SECONDS, max(0.0, deadline - self.clock())))
            self.elm.request(bytes([0x3E, 0x01]))
            if polls_engine:
                try:
                    check_interlocks(self.elm, actuator.max_rpm, actuator.max_speed_kph)
                except InterlockError as exc:
                    result.abort_reason = str(exc)
                    return

    def _send_stop(self, actuator: Actuator) -> bool:
        for _attempt in range(STOP_ATTEMPTS):
            try:
                self.elm.request(actuator.stop)
                self.report("Output returned to ECU control")
                return True
            except _LINK_ERRORS as exc:
                self.report(f"Stop attempt failed: {exc}")
        return False

    def _restore_addressing(self) -> None:
        try:
            self.elm.set_functional()
        except _LINK_ERRORS:
            pass


def run_onboard_test(elm: Elm327, test_id: int, confirm: Callable[[str], bool]) -> bool:
    """Run a standard Mode 08 test. The ECU ends it itself, or at ignition off."""
    elm.set_functional()
    if test_id not in obd.supported_onboard_tests(elm):
        raise InterlockError(f"This ECU does not report Mode 08 test {test_id:02X} as supported")
    check_interlocks(elm, 0, 0)
    label = obd.ONBOARD_TESTS.get(test_id, f"Test {test_id:02X}")
    if not confirm(f"Run {label}"):
        return False
    elm.request(bytes([0x08, test_id, 0, 0, 0, 0, 0]))
    return True
