"""KWP2000 (ISO 14230-3) module access: read-only discovery and module DTCs."""

from __future__ import annotations

from typing import Callable

from .elm327 import Elm327, ElmError, NegativeResponse, NoData
from .obd import decode_dtc

READ_ONLY_SERVICES = {0x01, 0x02, 0x03, 0x05, 0x06, 0x07, 0x09, 0x17, 0x18, 0x1A, 0x21, 0x3E}


def is_read_only(payload: bytes) -> bool:
    """True if a raw request cannot change ECU state."""
    if not payload:
        return False
    if payload[0] == 0x10:  # only the default session; programming sessions are blocked
        return payload[1:] == b"\x81"
    return payload[0] in READ_ONLY_SERVICES


def probe_module(elm: Elm327, address: int) -> dict | None:
    """Return identification for a module, or None if nothing answers there."""
    elm.set_target(address)
    try:
        elm.request(bytes([0x3E, 0x01]), timeout=3)
    except NegativeResponse:
        pass  # a refusal still proves a module is listening
    except ElmError:
        return None
    result = {"address": f"{address:02X}", "identification": None}
    try:
        frames = elm.request(bytes([0x1A, 0x80]), timeout=3)
        result["identification"] = frames[0].payload[2:].hex().upper()
    except ElmError:
        pass
    return result


def scan_local_ids(
    elm: Elm327, address: int, progress: Callable[[int], None] | None = None
) -> dict[str, str]:
    """Read every local identifier with service 21. Only reads, never writes."""
    elm.set_target(address)
    found: dict[str, str] = {}
    for local_id in range(0x01, 0x100):
        if progress:
            progress(local_id)
        try:
            frames = elm.request(bytes([0x21, local_id]), timeout=2)
        except (NoData, NegativeResponse):
            continue
        found[f"{local_id:02X}"] = frames[0].payload[2:].hex().upper()
    return found


def read_module_dtcs(elm: Elm327, address: int) -> list[str]:
    elm.set_target(address)
    try:
        frames = elm.request(bytes([0x18, 0x02, 0xFF, 0x00]))
    except NoData:
        return []
    codes: list[str] = []
    for frame in frames:
        body = frame.payload[2:]  # skip 58 and the count
        for i in range(0, len(body) - 2, 3):
            codes.append(f"{decode_dtc(body[i], body[i + 1])} (status {body[i + 2]:02X})")
    return codes


def clear_module_dtcs(elm: Elm327, address: int) -> None:
    elm.set_target(address)
    elm.request(bytes([0x14, 0xFF, 0x00]))
