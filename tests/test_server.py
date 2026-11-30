import json
import threading
import time
import unittest
import urllib.error
import urllib.request

from kiascan import server


class ServerTests(unittest.TestCase):
    def setUp(self):
        self.session = server.Session()
        self.httpd = server.create_server(self.session, 0)
        self.base = f"http://127.0.0.1:{self.httpd.server_address[1]}"
        threading.Thread(target=self.httpd.serve_forever, daemon=True).start()

    def tearDown(self):
        self.session.disconnect()
        self.httpd.shutdown()
        self.httpd.server_close()

    def call(self, path, body=None, headers=None):
        data = None if body is None else json.dumps(body).encode()
        req = urllib.request.Request(self.base + path, data=data, headers={"Content-Type": "application/json", **(headers or {})})
        with urllib.request.urlopen(req, timeout=10) as res:
            return json.loads(res.read())

    def wait_for(self, check, seconds=5):
        deadline = time.monotonic() + seconds
        while time.monotonic() < deadline:
            if check():
                return True
            time.sleep(0.05)
        return False

    def test_dashboard_page_is_served(self):
        with urllib.request.urlopen(self.base + "/", timeout=5) as res:
            self.assertIn(b"Sportage Scan", res.read())

    def test_path_traversal_is_refused(self):
        with self.assertRaises(urllib.error.HTTPError) as ctx:
            urllib.request.urlopen(self.base + "/../server.py", timeout=5)
        self.assertEqual(ctx.exception.code, 404)

    def test_connect_to_simulator_and_stream_live_values(self):
        info = self.call("/api/connect", {"mode": "sim"})
        self.assertEqual(info["vin"], "SIM0SPORTAGE00000")
        self.assertIn("0C", [p["pid"] for p in info["pids"]])
        self.assertTrue(self.wait_for(lambda: self.session.values.get("0C", {}).get("value")))
        state = self.call("/api/state")
        self.assertTrue(state["connected"])
        self.assertGreater(len(state["history"]["0C"]), 0)

    def test_read_codes(self):
        self.call("/api/connect", {"mode": "sim"})
        codes = self.call("/api/dtcs")
        self.assertEqual(codes["stored"], ["P0420", "P0171"])
        module = self.call("/api/dtcs?module=28")
        self.assertEqual(module["stored"], ["C1123 (status 48)"])
        self.assertIsNone(self.session.elm.target)  # back on broadcast for live data

    def test_discovery_finds_simulated_modules(self):
        self.call("/api/connect", {"mode": "sim"})
        self.call("/api/discover", {"addresses": "10,11,28"})
        self.assertTrue(self.wait_for(lambda: self.session.job["done"], 15))
        self.assertEqual([m["address"] for m in self.session.modules], ["10", "28"])

    def test_bad_addresses_rejected(self):
        self.call("/api/connect", {"mode": "sim"})
        with self.assertRaises(urllib.error.HTTPError) as ctx:
            self.call("/api/discover", {"addresses": "00-1FF"})
        self.assertEqual(ctx.exception.code, 400)

    def test_cross_origin_post_refused(self):
        with self.assertRaises(urllib.error.HTTPError) as ctx:
            self.call("/api/connect", {"mode": "sim"}, {"Origin": "https://evil.example"})
        self.assertEqual(ctx.exception.code, 403)
        self.assertIsNone(self.session.elm)

    def test_no_write_endpoints(self):
        self.call("/api/connect", {"mode": "sim"})
        for path in ("/api/clear", "/api/actuate", "/api/raw"):
            with self.assertRaises(urllib.error.HTTPError) as ctx:
                self.call(path, {})
            self.assertEqual(ctx.exception.code, 404)
        self.assertEqual(len(self.session.sim.dtcs), 2)


if __name__ == "__main__":
    unittest.main()
