"""Local web dashboard: python -m kiascan serve --port COM3  (or --sim)

The server owns the one adapter connection. A poller thread reads live PIDs
and pushes them to browsers over Server-Sent Events. Everything the dashboard
can do is read-only: no clearing codes, no actuator or Mode 08 tests.
Those stay in the command-line tool, where they need typed confirmation.

It listens on 127.0.0.1 only, so nothing else on the network can reach it.
"""

from __future__ import annotations

import json
import math
import threading
import time
from http import HTTPStatus
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from urllib.parse import parse_qs, urlparse

from . import kwp, obd
from .elm327 import PROTOCOL_NAMES, Elm327, ElmError, _parse_volts
from .simulator import SimulatedElm
from .transport import LoggingTransport, SerialTransport, TransportError, list_ports

WEB = Path(__file__).resolve().parent / "web"
STATIC_TYPES = {".html": "text/html; charset=utf-8", ".js": "text/javascript", ".css": "text/css"}
HISTORY = 240  # samples kept per PID for the trend charts
MAX_DISCOVER = 255


def parse_addresses(text: str) -> list[int]:
    addresses: list[int] = []
    for part in text.replace(" ", "").split(","):
        if not part:
            continue
        if "-" in part:
            low, high = (int(x, 16) for x in part.split("-", 1))
            addresses.extend(range(low, high + 1))
        else:
            addresses.append(int(part, 16))
    if not addresses or any(not 0x01 <= a <= 0xFF for a in addresses):
        raise ValueError("Addresses must be hex between 01 and FF, such as 10,28 or 01-FF")
    if len(addresses) > MAX_DISCOVER:
        raise ValueError(f"At most {MAX_DISCOVER} addresses per search")
    return addresses


class Session:
    """One adapter connection shared by every browser tab."""

    def __init__(self, log_path: str | None = None):
        self.lock = threading.RLock()  # held for every adapter exchange
        self.changed = threading.Condition()
        self.log_path = log_path
        self.elm: Elm327 | None = None
        self.sim: SimulatedElm | None = None
        self.info: dict = {}
        self.values: dict[str, dict] = {}
        self.history: dict[str, list[float]] = {}
        self.seq = 0
        self.error: str | None = None
        self.job: dict | None = None
        self.modules: list[dict] = []
        self._stop = threading.Event()
        self._poller: threading.Thread | None = None
        self._started = time.monotonic()

    # ---- connection -------------------------------------------------------

    def connect(self, mode: str, port: str | None = None, baud: int = 38400, protocol: str = "0") -> dict:
        self.disconnect()
        with self.lock:
            if mode == "sim":
                self.sim = SimulatedElm(rpm=800)
                transport = self.sim
            elif port:
                self.sim = None
                transport = SerialTransport(port, baud)
            else:
                raise TransportError("Choose a COM port, or use the simulator")
            if self.log_path:
                transport = LoggingTransport(transport, open(self.log_path, "a", encoding="utf-8"))
            elm = Elm327(transport)
            try:
                detected = elm.connect(protocol)
                pids = sorted(p for p in obd.supported_pids(elm) if p in obd.PIDS)
                vin = obd.read_vin(elm)
            except Exception:
                transport.close()
                raise
            self.elm = elm
            self.info = {
                "mode": mode,
                "port": port if mode != "sim" else "simulator",
                "adapter": elm.adapter_version,
                "protocol": PROTOCOL_NAMES[detected],
                "protocol_id": detected,
                "kline": detected in (3, 4, 5),
                "vin": vin,
                "pids": [
                    {"pid": f"{p:02X}", "name": obd.PIDS[p][0], "unit": obd.PIDS[p][1]} for p in pids
                ],
                "volts": _parse_volts(elm.voltage()),
            }
            self.values, self.history, self.error = {}, {}, None
        self._stop.clear()
        self._poller = threading.Thread(target=self._poll_loop, name="kiascan-poller", daemon=True)
        self._poller.start()
        self._notify()
        return self.info

    def disconnect(self) -> None:
        self._stop.set()
        if self._poller and self._poller is not threading.current_thread():
            self._poller.join(timeout=5)
        self._poller = None
        with self.lock:
            if self.elm:
                try:
                    self.elm.transport.close()
                except Exception:
                    pass
            self.elm, self.sim, self.info, self.job = None, None, {}, None
        self._notify()

    # ---- live data --------------------------------------------------------

    def _simulate_drive(self) -> None:
        # Gives the simulator a moving engine so the gauges have something to show.
        t = time.monotonic() - self._started
        wave = (0.5 + 0.5 * math.sin(t / 3.0)) ** 2
        self.sim.rpm = 780 + 2600 * wave
        self.sim.speed = int(max(0, (self.sim.rpm - 900) / 32))

    def _poll_loop(self) -> None:
        failures = 0
        while not self._stop.is_set():
            if self.job and not self.job.get("done"):
                time.sleep(0.2)  # discovery has the bus
                continue
            with self.lock:
                elm = self.elm
                if elm is None:
                    return
                if self.sim:
                    self._simulate_drive()
                pids = [int(p["pid"], 16) for p in self.info.get("pids", [])]
                stamp = time.time()
                ok = 0
                for pid in pids:
                    if self._stop.is_set():
                        return
                    key = f"{pid:02X}"
                    name, unit, _ = obd.PIDS[pid]
                    try:
                        value = round(obd.read_value(elm, pid), 2)
                        ok += 1
                    except (ElmError, TransportError):
                        value = None
                    self.values[key] = {"name": name, "unit": unit, "value": value, "t": stamp}
                    if value is not None:
                        series = self.history.setdefault(key, [])
                        series.append(value)
                        del series[:-HISTORY]
                if pids and ok == 0:
                    failures += 1
                    self.error = "No live data. Check the connection and that the ignition is ON."
                else:
                    failures, self.error = 0, None
            self._notify()
            time.sleep(1.0 if failures else 0.05)

    # ---- read-only actions ------------------------------------------------

    def read_dtcs(self, module: str | None = None) -> dict:
        with self.lock:
            elm = self._require()
            if module:
                try:
                    codes = kwp.read_module_dtcs(elm, int(module, 16))
                finally:
                    elm.set_functional()
                return {"module": module, "stored": codes, "pending": []}
            return {
                "module": None,
                "stored": obd.read_dtcs(elm),
                "pending": obd.read_dtcs(elm, pending=True),
            }

    def start_discovery(self, text: str) -> dict:
        addresses = parse_addresses(text)
        with self.lock:
            self._require()
            if self.job and not self.job.get("done"):
                raise ElmError("A module search is already running")
            self.job = {"kind": "discover", "total": len(addresses), "checked": 0,
                        "current": None, "found": [], "done": False, "error": None}
        threading.Thread(target=self._discover, args=(addresses,), daemon=True).start()
        return self.job

    def _discover(self, addresses: list[int]) -> None:
        job = self.job
        try:
            for address in addresses:
                if self._stop.is_set():
                    break
                with self.lock:
                    if self.elm is None:
                        break
                    job["current"] = f"{address:02X}"
                    module = kwp.probe_module(self.elm, address)
                    job["checked"] += 1
                    if module:
                        job["found"].append(module)
                self._notify()
        except (ElmError, TransportError) as exc:
            job["error"] = str(exc)
        finally:
            with self.lock:
                if self.elm:
                    try:
                        self.elm.set_functional()
                    except ElmError:
                        pass
                known = {m["address"] for m in self.modules}
                self.modules += [m for m in job["found"] if m["address"] not in known]
                job["done"], job["current"] = True, None
            self._notify()

    def _require(self) -> Elm327:
        if self.elm is None:
            raise ElmError("Not connected")
        return self.elm

    # ---- state for browsers -----------------------------------------------

    def _notify(self) -> None:
        with self.changed:
            self.seq += 1
            self.changed.notify_all()

    def snapshot(self, with_history: bool = False) -> dict:
        return {
            "connected": self.elm is not None,
            "info": self.info,
            "values": self.values,
            "history": self.history if with_history else None,
            "error": self.error,
            "job": self.job,
            "modules": self.modules,
            "seq": self.seq,
        }


def make_handler(session: Session):
    class Handler(BaseHTTPRequestHandler):
        protocol_version = "HTTP/1.1"

        def log_message(self, fmt, *args):  # keep the console quiet
            pass

        def _json(self, payload, status=HTTPStatus.OK):
            body = json.dumps(payload).encode()
            self.send_response(status)
            self.send_header("Content-Type", "application/json")
            self.send_header("Content-Length", str(len(body)))
            self.send_header("Cache-Control", "no-store")
            self.end_headers()
            self.wfile.write(body)

        def _body(self) -> dict:
            length = int(self.headers.get("Content-Length") or 0)
            return json.loads(self.rfile.read(length) or b"{}")

        def _guard(self, action):
            try:
                self._json(action())
            except (ElmError, TransportError, ValueError) as exc:
                self._json({"error": str(exc)}, HTTPStatus.BAD_REQUEST)

        def do_GET(self):
            url = urlparse(self.path)
            query = parse_qs(url.query)
            if url.path == "/api/state":
                return self._json(session.snapshot(with_history=True))
            if url.path == "/api/ports":
                return self._guard(lambda: [{"device": d, "description": s} for d, s in list_ports()])
            if url.path == "/api/dtcs":
                return self._guard(lambda: session.read_dtcs((query.get("module") or [None])[0]))
            if url.path == "/api/stream":
                return self._stream()
            return self._static(url.path)

        def do_POST(self):
            # Browsers send this header on cross-site form posts. Refusing them
            # stops another web page from driving the adapter through this server.
            origin = self.headers.get("Origin")
            host = self.headers.get("Host", "")
            if origin and urlparse(origin).netloc != host:
                return self._json({"error": "Cross-origin request refused"}, HTTPStatus.FORBIDDEN)
            path = urlparse(self.path).path
            if path == "/api/connect":
                def connect():
                    body = self._body()
                    return session.connect(body.get("mode", "serial"), body.get("port"),
                                           int(body.get("baud") or 38400), str(body.get("protocol") or "0"))
                return self._guard(connect)
            if path == "/api/disconnect":
                return self._guard(lambda: (session.disconnect(), {"ok": True})[1])
            if path == "/api/discover":
                return self._guard(lambda: session.start_discovery(self._body().get("addresses", "")))
            self._json({"error": "Not found"}, HTTPStatus.NOT_FOUND)

        def _stream(self):
            self.send_response(HTTPStatus.OK)
            self.send_header("Content-Type", "text/event-stream")
            self.send_header("Cache-Control", "no-store")
            self.send_header("Connection", "close")
            self.end_headers()
            self.close_connection = True
            seen = -1
            try:
                while True:
                    with session.changed:
                        if session.seq == seen:
                            session.changed.wait(timeout=15)
                    if session.seq == seen:
                        self.wfile.write(b": keep-alive\n\n")
                    else:
                        seen = session.seq
                        self.wfile.write(b"data: " + json.dumps(session.snapshot()).encode() + b"\n\n")
                    self.wfile.flush()
            except (BrokenPipeError, ConnectionResetError, ConnectionAbortedError):
                pass

        def _static(self, path: str):
            name = "index.html" if path in ("", "/") else path.lstrip("/")
            target = (WEB / name).resolve()
            if WEB not in target.parents or not target.is_file() or target.suffix not in STATIC_TYPES:
                return self._json({"error": "Not found"}, HTTPStatus.NOT_FOUND)
            body = target.read_bytes()
            self.send_response(HTTPStatus.OK)
            self.send_header("Content-Type", STATIC_TYPES[target.suffix])
            self.send_header("Content-Length", str(len(body)))
            self.end_headers()
            self.wfile.write(body)

    return Handler


def create_server(session: Session, http_port: int = 8765) -> ThreadingHTTPServer:
    server = ThreadingHTTPServer(("127.0.0.1", http_port), make_handler(session))
    server.daemon_threads = True
    return server


def serve(args) -> int:
    session = Session(log_path=args.log)
    server = create_server(session, args.http_port)
    url = f"http://127.0.0.1:{server.server_address[1]}/"
    if args.sim:
        session.connect("sim")
    elif args.port:
        try:
            session.connect("serial", args.port, args.baud, args.protocol)
        except (ElmError, TransportError) as exc:
            print(f"Could not connect yet: {exc}\nYou can retry from the dashboard.")
    print(f"Dashboard: {url}   (Ctrl+C to stop)")
    if not args.no_browser:
        import webbrowser
        webbrowser.open(url)
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        session.disconnect()
        server.server_close()
    return 0
