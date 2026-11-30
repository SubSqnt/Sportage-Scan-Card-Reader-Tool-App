"""Standard SAE J1979 (OBD-II) services."""

from __future__ import annotations

from .elm327 import CAN_PROTOCOLS, Elm327, Frame, NegativeResponse, NoData

PIDS = {
    0x04: ("Engine load", "%", lambda d: d[0] * 100 / 255),
    0x05: ("Coolant temp", "C", lambda d: d[0] - 40),
    0x06: ("Short fuel trim B1", "%", lambda d: (d[0] - 128) * 100 / 128),
    0x07: ("Long fuel trim B1", "%", lambda d: (d[0] - 128) * 100 / 128),
    0x0B: ("Intake pressure", "kPa", lambda d: d[0]),
    0x0C: ("Engine speed", "rpm", lambda d: (d[0] * 256 + d[1]) / 4),
    0x0D: ("Vehicle speed", "km/h", lambda d: d[0]),
    0x0E: ("Timing advance", "deg", lambda d: d[0] / 2 - 64),
    0x0F: ("Intake air temp", "C", lambda d: d[0] - 40),
    0x10: ("Air flow", "g/s", lambda d: (d[0] * 256 + d[1]) / 100),
    0x11: ("Throttle", "%", lambda d: d[0] * 100 / 255),
}

ONBOARD_TESTS = {0x01: "EVAP system leak test (seals the EVAP system)"}


def read_pid(elm: Elm327, pid: int) -> bytes:
    for frame in elm.request(bytes([0x01, pid])):
        if len(frame.payload) > 2 and frame.payload[1] == pid:
            return frame.payload[2:]
    raise NoData(f"No data for PID {pid:02X}")


def read_value(elm: Elm327, pid: int) -> float:
    return PIDS[pid][2](read_pid(elm, pid))


def supported_pids(elm: Elm327) -> set[int]:
    supported: set[int] = set()
    base = 0x00
    while base <= 0xE0:
        try:
            mask = read_pid(elm, base)
        except (NoData, NegativeResponse):
            break
        value = int.from_bytes(mask[:4], "big")
        supported |= {base + i + 1 for i in range(32) if value & (1 << (31 - i))}
        if base + 0x20 not in supported:
            break
        base += 0x20
    return supported


def decode_dtc(high: int, low: int) -> str:
    letter = "PCBU"[high >> 6]
    return f"{letter}{(high >> 4) & 0x3}{high & 0xF:X}{low:02X}"


def _decode_dtc_frames(frames: list[Frame], can: bool) -> list[str]:
    codes: list[str] = []
    for frame in frames:
        body = frame.payload[2:] if can else frame.payload[1:]
        for i in range(0, len(body) - 1, 2):
            if body[i] or body[i + 1]:
                code = decode_dtc(body[i], body[i + 1])
                if code not in codes:
                    codes.append(code)
    return codes


def read_dtcs(elm: Elm327, pending: bool = False) -> list[str]:
    try:
        frames = elm.request(bytes([0x07 if pending else 0x03]))
    except NoData:
        return []
    return _decode_dtc_frames(frames, elm.protocol in CAN_PROTOCOLS)


def clear_dtcs(elm: Elm327) -> None:
    elm.request(bytes([0x04]))


def read_vin(elm: Elm327) -> str | None:
    try:
        frames = elm.request(bytes([0x09, 0x02]), timeout=8)
    except (NoData, NegativeResponse):
        return None
    ordered = sorted(frames, key=lambda f: f.payload[2])
    text = b"".join(f.payload[3:] for f in ordered)
    return text.replace(b"\x00", b"").decode("ascii", "replace") or None


def supported_onboard_tests(elm: Elm327) -> set[int]:
    """Mode 08: which standard on-board tests the ECU accepts."""
    try:
        frames = elm.request(bytes([0x08, 0x00, 0, 0, 0, 0, 0]))
    except (NoData, NegativeResponse):
        return set()
    value = int.from_bytes(frames[0].payload[2:6], "big")
    return {i + 1 for i in range(32) if value & (1 << (31 - i))}
