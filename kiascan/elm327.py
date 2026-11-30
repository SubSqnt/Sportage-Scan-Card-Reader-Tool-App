"""ELM327 driver: setup, addressing, and frame parsing for K-line and CAN."""

from __future__ import annotations

import re
from dataclasses import dataclass

from .transport import Transport

ISO_PROTOCOLS = {1, 2, 3}  # J1850 and ISO 9141-2 share a 3-byte header
KWP_PROTOCOLS = {4, 5}
CAN_PROTOCOLS = {6, 7, 8, 9}

PROTOCOL_NAMES = {
    1: "SAE J1850 PWM",
    2: "SAE J1850 VPW",
    3: "ISO 9141-2",
    4: "ISO 14230-4 KWP (5-baud init)",
    5: "ISO 14230-4 KWP (fast init)",
    6: "ISO 15765-4 CAN 11-bit 500k",
    7: "ISO 15765-4 CAN 29-bit 500k",
    8: "ISO 15765-4 CAN 11-bit 250k",
    9: "ISO 15765-4 CAN 29-bit 250k",
}

NRC_NAMES = {
    0x10: "generalReject",
    0x11: "serviceNotSupported",
    0x12: "subFunctionNotSupported",
    0x21: "busyRepeatRequest",
    0x22: "conditionsNotCorrect",
    0x31: "requestOutOfRange",
    0x33: "securityAccessDenied",
    0x78: "responsePending",
    0x80: "serviceNotSupportedInActiveSession",
}

# AT commands this scanner relies on, and what is lost if an adapter lacks one.
CAPABILITY_CHECKS = {
    "SP5": "KWP2000 fast init on K-line",
    "SP3": "ISO 9141-2 on K-line",
    "SH8110F1": "addressing individual modules (needed for actuator tests)",
    "WM8110F13E": "keeping a module session alive",
    "PC": "closing the bus when changing modules",
    "AT1": "adaptive timing",
    "RV": "reading battery voltage",
}

_NOISE = re.compile(r"SEARCHING\.*|BUS INIT:[ .]*OK")
_HEX_LINE = re.compile(r"[0-9A-F]+")
_VOLTS = re.compile(r"(\d+(?:\.\d+)?)\s*V", re.IGNORECASE)

# Below this, a 12 V system is too weak for reliable diagnostics.
LOW_VOLTS = 11.0


def _parse_volts(reply: str | None) -> float | None:
    match = _VOLTS.search(reply or "")
    return float(match.group(1)) if match else None


class ElmError(Exception):
    pass


class NoData(ElmError):
    pass


class NoVehicle(ElmError):
    pass


class NegativeResponse(ElmError):
    def __init__(self, sid: int, code: int):
        self.sid = sid
        self.code = code
        super().__init__(f"ECU refused service {sid:02X}: {NRC_NAMES.get(code, 'unknown')} ({code:02X})")


@dataclass(frozen=True)
class Frame:
    source: int
    payload: bytes


def parse_kwp_frame(line: str) -> Frame:
    data = bytes.fromhex(line)
    if sum(data[:-1]) & 0xFF != data[-1]:
        raise ElmError(f"Bad checksum in frame {line}")
    fmt = data[0]
    has_address = bool(fmt & 0x80)
    pos = 3 if has_address else 1
    length = fmt & 0x3F
    if length == 0:
        length = data[pos]
        pos += 1
    payload = data[pos:-1]
    if len(payload) != length:
        raise ElmError(f"Length mismatch in frame {line}")
    return Frame(data[2] if has_address else 0, payload)


def parse_iso_frame(line: str) -> Frame:
    data = bytes.fromhex(line)
    if len(data) < 5:
        raise ElmError(f"Short frame {line}")
    return Frame(data[2], data[3:-1])


def parse_can_frames(lines: list[str]) -> list[Frame]:
    """Reassemble ISO-TP from header-on output, per CAN source."""
    singles: list[Frame] = []
    partial: dict[int, tuple[int, bytearray]] = {}
    for line in lines:
        id_len = 3 if len(line) % 2 else 8
        source = int(line[:id_len], 16)
        data = bytes.fromhex(line[id_len:])
        kind = data[0] >> 4
        if kind == 0:
            singles.append(Frame(source, data[1:1 + (data[0] & 0x0F)]))
        elif kind == 1:
            partial[source] = (((data[0] & 0x0F) << 8) | data[1], bytearray(data[2:]))
        elif kind == 2 and source in partial:
            partial[source][1].extend(data[1:])
    singles.extend(Frame(src, bytes(buf[:size])) for src, (size, buf) in partial.items())
    return singles


def _frame_lines(raw: str) -> list[str]:
    """Strip adapter chatter from a reply, raising on its error messages."""
    lines = []
    for chunk in raw.replace("\n", "\r").split("\r"):
        line = _NOISE.sub("", chunk).strip().upper()
        if not line:
            continue
        if line in ("NO DATA", "NODATA"):
            raise NoData("NO DATA")
        if "UNABLE TO CONNECT" in line:
            raise NoVehicle("Adapter could not connect to any ECU. Check that the ignition is ON.")
        compact = line.replace(" ", "")
        if not _HEX_LINE.fullmatch(compact):
            raise ElmError(f"Adapter error: {line}")
        lines.append(compact)
    return lines


class Elm327:
    def __init__(self, transport: Transport):
        self.transport = transport
        self.protocol: int | None = None
        self.target: int | None = None
        self.adapter_version = ""

    def at(self, command: str, timeout: float = 3.0) -> str:
        reply = self.transport.command(f"AT{command}", timeout).strip()
        if reply.endswith("?"):
            raise ElmError(f"Adapter rejected AT{command}")
        return reply

    def _at_optional(self, command: str) -> None:
        # Clones often lack some commands; these only tune behaviour.
        try:
            self.at(command)
        except ElmError:
            pass

    def reset(self) -> None:
        self.adapter_version = self.at("Z", timeout=6).split("\r")[-1].strip()
        for setting in ("E0", "L0", "S0", "H1"):
            self.at(setting)
        self._at_optional("AT1")

    def capabilities(self) -> dict[str, bool]:
        """Try each AT command the scanner uses. Needs no vehicle connection."""
        self.reset()
        results = {}
        for command in CAPABILITY_CHECKS:
            try:
                self.at(command)
                results[command] = True
            except ElmError:
                results[command] = False
        self.reset()
        return results

    def voltage(self) -> str | None:
        try:
            return self.at("RV")
        except ElmError:
            return None

    def _no_ecu_message(self) -> str:
        """Explain a silent bus, using the voltage the adapter reads on OBD pin 16."""
        base = "The adapter is alive but no ECU replied."
        volts = _parse_volts(self.voltage())
        if volts is None:
            return f"{base} Check that the ignition is ON and that pin 16 of the OBD port has 12 V."
        if volts < LOW_VOLTS:
            return (f"{base} The adapter reads only {volts:.1f} V at the OBD port. "
                    "Check the battery and the fuse that feeds the diagnostic port.")
        return f"{base} Port power is fine ({volts:.1f} V), so check that the ignition is ON."

    def connect(self, protocol: str = "0") -> int:
        self.reset()
        self.at(f"SP{protocol}")
        # The bus is unknown until the adapter finds it, so this first reply is
        # only checked for errors. Frames can be parsed once ATDPN names the bus.
        try:
            _frame_lines(self.transport.command("0100", 20))
        except (NoData, NoVehicle) as exc:
            raise NoVehicle(self._no_ecu_message()) from exc
        reply = self.at("DPN").strip()
        try:
            detected = int(reply[-1], 16)
        except (IndexError, ValueError):
            detected = 0
        if detected == 0:
            # ATDPN answers "A0" (or nothing useful) when the search found no bus.
            raise NoVehicle(
                "The adapter could not find a protocol. "
                "Try forcing one with --protocol 5, --protocol 4 or --protocol 3."
            )
        if detected not in PROTOCOL_NAMES:
            raise ElmError(f"Unsupported bus protocol {detected:X}")
        self.protocol = detected
        return detected

    def request(self, payload: bytes, timeout: float = 5.0) -> list[Frame]:
        raw = self.transport.command(payload.hex().upper(), timeout)
        frames = self._parse(_frame_lines(raw))
        sid = payload[0]
        positive = [f for f in frames if f.payload and f.payload[0] == (sid + 0x40) & 0xFF]
        if positive:
            return positive
        for frame in frames:
            body = frame.payload
            if len(body) >= 3 and body[0] == 0x7F and body[1] == sid:
                raise NegativeResponse(sid, body[2])
        raise NoData(f"No valid reply to {payload.hex().upper()}")

    def _parse(self, lines: list[str]) -> list[Frame]:
        if self.protocol in CAN_PROTOCOLS:
            return parse_can_frames(lines)
        if self.protocol in KWP_PROTOCOLS:
            return [parse_kwp_frame(line) for line in lines]
        return [parse_iso_frame(line) for line in lines]

    def set_target(self, address: int) -> None:
        """Address one module physically (KWP2000 only)."""
        if self.protocol not in KWP_PROTOCOLS:
            raise ElmError(
                f"Module addressing needs KWP2000, but the bus is {PROTOCOL_NAMES.get(self.protocol)}. "
                "Try forcing it with --protocol 5 or --protocol 4."
            )
        if self.target == address:
            return
        self._at_optional("PC")  # the next request re-initialises the bus for this address
        self.at(f"SH81{address:02X}F1")
        self._at_optional(f"WM81{address:02X}F13E")
        self.target = address

    def set_functional(self) -> None:
        """Return to standard OBD-II broadcast addressing."""
        if self.target is None:
            return
        self._at_optional("PC")
        self.at("SHC133F1")
        self._at_optional("WMC133F13E")
        self.target = None
