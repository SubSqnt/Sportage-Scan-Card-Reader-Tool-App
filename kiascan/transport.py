"""Line-oriented links to an ELM327: real serial port, or a logging wrapper."""

from __future__ import annotations

import time
from typing import Protocol, TextIO


class TransportError(Exception):
    pass


class Transport(Protocol):
    def command(self, line: str, timeout: float = 5.0) -> str: ...

    def close(self) -> None: ...


class SerialTransport:
    """USB or Bluetooth SPP adapter exposed as a COM port."""

    def __init__(self, port: str, baud: int = 38400):
        try:
            import serial
        except ImportError as exc:
            raise TransportError("pyserial is missing: run  pip install -r requirements.txt") from exc
        try:
            self._port = serial.Serial(port, baud, timeout=0.1, write_timeout=2)
        except serial.SerialException as exc:
            raise TransportError(f"Could not open {port}: {exc}") from exc

    def command(self, line: str, timeout: float = 5.0) -> str:
        # An ELM327 repeats its previous command on a bare CR. Repeating an
        # actuator command by accident would be unsafe, so refuse to send one.
        if not line.strip():
            raise ValueError("Refusing to send an empty line to the adapter")
        self._port.reset_input_buffer()
        self._port.write(line.encode("ascii") + b"\r")
        self._port.flush()
        buffer = bytearray()
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            buffer += self._port.read(self._port.in_waiting or 1)
            if b">" in buffer:
                return buffer.split(b">", 1)[0].decode("ascii", "replace")
        raise TransportError(f"Adapter did not answer {line!r} within {timeout:.0f}s")

    def close(self) -> None:
        self._port.close()


class LoggingTransport:
    """Records every exchange, so a session can be reviewed afterwards."""

    def __init__(self, inner: Transport, log: TextIO):
        self._inner = inner
        self._log = log

    def command(self, line: str, timeout: float = 5.0) -> str:
        stamp = time.strftime("%H:%M:%S")
        self._log.write(f"{stamp} TX {line}\n")
        try:
            reply = self._inner.command(line, timeout)
        except Exception as exc:
            self._log.write(f"{stamp} !! {exc}\n")
            self._log.flush()
            raise
        self._log.write(f"{stamp} RX {reply.strip()!r}\n")
        self._log.flush()
        return reply

    def close(self) -> None:
        self._inner.close()
        self._log.close()


def list_ports() -> list[tuple[str, str]]:
    try:
        from serial.tools import list_ports as lp
    except ImportError as exc:
        raise TransportError("pyserial is missing: run  pip install -r requirements.txt") from exc
    return [(p.device, p.description) for p in lp.comports()]
