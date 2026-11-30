"""A pretend ELM327 and vehicle, for testing without a car.

Its VIN, addresses and actuator IDs are invented for testing. They say nothing
about a real Sportage.
"""

from __future__ import annotations

SIM_VIN = "SIM0SPORTAGE00000"
SIM_PIDS = {0x04, 0x05, 0x0C, 0x0D, 0x0F, 0x11}
SIM_ACTUATORS = {0x01, 0x02}
ENGINE, ABS = 0x10, 0x28


class SimulatedElm:
    def __init__(self, rpm: float = 0, speed: int = 0, protocol: int = 5, missing_at: set[str] | None = None):
        self.rpm = rpm
        self.speed = speed
        self.protocol = protocol
        self.missing_at = missing_at or set()
        self.dtcs = [(0x04, 0x20), (0x01, 0x71)]  # P0420, P0171
        self.active_outputs: set[int] = set()
        self.history: list[str] = []
        self.target = ENGINE
        self.needs_init = True
        self.fail_stop_count = 0
        self.fail_requests: set[str] = set()

    def close(self) -> None:
        pass

    def command(self, line: str, timeout: float = 5.0) -> str:
        if not line.strip():
            raise ValueError("Refusing to send an empty line to the adapter")
        self.history.append(line)
        if line.upper().startswith("AT"):
            return self._at(line[2:].upper())
        if line in self.fail_requests:
            return "NO DATA\r\r"
        frames = self._respond(bytes.fromhex(line))
        if not frames:
            return "NO DATA\r\r"
        prefix = "BUS INIT: OK\r" if self.needs_init else ""
        self.needs_init = False
        return prefix + "\r".join(self._frame(f) for f in frames) + "\r\r"

    def _at(self, cmd: str) -> str:
        if any(cmd.startswith(missing) for missing in self.missing_at):
            return "?\r\r"
        if cmd == "Z":
            return "\r\rELM327 v1.5\r\r"
        if cmd == "DPN":
            return f"A{self.protocol}\r\r"
        if cmd == "RV":
            return "12.6V\r\r"
        if cmd == "PC":
            self.needs_init = True
        if cmd.startswith("SH"):
            address = int(cmd[4:6], 16)
            self.target = ENGINE if address == 0x33 else address
        return "OK\r\r"

    def _frame(self, payload: bytes) -> str:
        if self.protocol == 3:
            data = bytes([0x48, 0x6B, self.target]) + payload
        else:
            data = bytes([0x80 | len(payload), 0xF1, self.target]) + payload
        return (data + bytes([sum(data) & 0xFF])).hex().upper()

    def _respond(self, req: bytes) -> list[bytes]:
        if self.target not in (ENGINE, ABS):
            return []
        sid = req[0]
        handler = {
            0x01: self._mode01, 0x03: self._mode03, 0x04: self._mode04, 0x07: self._mode07,
            0x08: self._mode08, 0x09: self._mode09, 0x14: self._clear_module, 0x18: self._module_dtcs,
            0x1A: self._identify, 0x21: self._local_id, 0x30: self._io_control, 0x3E: self._tester_present,
        }.get(sid)
        return handler(req) if handler else [bytes([0x7F, sid, 0x11])]

    def _mode01(self, req: bytes) -> list[bytes]:
        pid = req[1]
        if pid == 0x00:
            mask = sum(1 << (32 - p) for p in SIM_PIDS)
            return [bytes([0x41, 0x00]) + mask.to_bytes(4, "big")]
        rpm = int(self.rpm * 4)
        values = {
            0x04: bytes([64]), 0x05: bytes([130]), 0x0C: rpm.to_bytes(2, "big"),
            0x0D: bytes([self.speed]), 0x0F: bytes([65]), 0x11: bytes([38]),
        }
        return [bytes([0x41, pid]) + values[pid]] if pid in values else []

    def _mode03(self, _req: bytes) -> list[bytes]:
        body = bytearray()
        for high, low in self.dtcs:
            body += bytes([high, low])
        return [bytes([0x43]) + bytes(body).ljust(6, b"\x00")]

    def _mode04(self, _req: bytes) -> list[bytes]:
        self.dtcs = []
        return [bytes([0x44])]

    def _mode07(self, _req: bytes) -> list[bytes]:
        return [bytes([0x47]) + b"\x00" * 6]

    def _mode08(self, req: bytes) -> list[bytes]:
        if req[1] == 0x00:
            return [bytes([0x48, 0x00, 0x80, 0, 0, 0])]
        if req[1] == 0x01:
            return [bytes([0x48, 0x01, 0, 0, 0, 0, 0])]
        return [bytes([0x7F, 0x08, 0x12])]

    def _mode09(self, req: bytes) -> list[bytes]:
        if req[1] != 0x02:
            return [bytes([0x7F, 0x09, 0x12])]
        data = b"\x00\x00\x00" + SIM_VIN.encode()
        return [bytes([0x49, 0x02, i // 4 + 1]) + data[i:i + 4] for i in range(0, len(data), 4)]

    def _clear_module(self, _req: bytes) -> list[bytes]:
        return [bytes([0x54, 0xFF, 0x00])]

    def _module_dtcs(self, _req: bytes) -> list[bytes]:
        return [bytes([0x58, 0x01, 0x51, 0x23, 0x48])]  # C1123 for testing

    def _identify(self, _req: bytes) -> list[bytes]:
        return [bytes([0x5A, 0x80]) + b"SIMECU01"]

    def _local_id(self, req: bytes) -> list[bytes]:
        if req[1] in (0x01, 0x02):
            return [bytes([0x61, req[1], 0xAB, 0xCD])]
        return [bytes([0x7F, 0x21, 0x31])]

    def _io_control(self, req: bytes) -> list[bytes]:
        local_id, parameter = req[1], req[2]
        if local_id not in SIM_ACTUATORS:
            return [bytes([0x7F, 0x30, 0x31])]
        if parameter == 0x00:
            if self.fail_stop_count > 0:
                self.fail_stop_count -= 1
                return []
            self.active_outputs.discard(local_id)
        else:
            if self.rpm > 0:
                return [bytes([0x7F, 0x30, 0x22])]
            self.active_outputs.add(local_id)
        return [bytes([0x70, local_id, parameter])]

    def _tester_present(self, _req: bytes) -> list[bytes]:
        return [bytes([0x7E, 0x01])]
