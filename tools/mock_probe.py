#!/usr/bin/env python3
"""Serve probe/ui/app.html with a stubbed probe API, for looking at the page on a desktop.

Not part of the firmware or the build - it exists so the page can be opened and clicked through
without a board on the bench. Numbers are plausible, not measured.
"""
import json, math, time, os
from http.server import BaseHTTPRequestHandler, HTTPServer
from urllib.parse import urlparse, parse_qs

ROOT = os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "probe", "ui")
T0 = time.time()
CFG = {
    "pins": {"hallC": 1, "hallP": 2, "thC": 3, "thF": 4, "pickup": 7, "exc": 17, "sda": 5, "scl": 6},
    "pickup": {"turns": 50, "area": 314.16, "gain": 0.1, "corner": 1.0, "bias": 0.5, "exc": 1000.0, "tau": 0.02},
    "qmc": {"on": True, "mode": 3, "odr": 3, "rng": 2},
}
REV = [3]


def state():
    t = time.time() - T0
    exc = CFG["pickup"]["exc"]
    return {
        "app": "magneto-probe", "ver": "0.1.0", "up": int(t), "rev": REV[0], "heap": 212000,
        "net": "ap", "rssi": 0,
        "b0": 1850 + 40 * math.sin(t), "b1": 420 + 10 * math.sin(t * 1.3),
        "db": 88.2, "db1": 20.1, "bm0": 2400, "bm1": 600, "dbm": 141.5, "dbm1": 32.0,
        "ba0": 310, "ba1": 80, "brms": 640, "ss": t, "f": 12.5, "fa": 1800, "snr": 31.2,
        "z0": 1, "z1": 1, "clip": 0, "fs": 9800, "clk": 1,
        "tc": 104.2, "tf": 121.8, "dc": 2.1, "dfr": 5.4, "okc": 1, "okf": 1,
        "eon": 420, "eper": 80000, "ecyc": 1420, "erun": 1,
        "lk": 1, "lkhz": 12.5, "lkpw": 420, "lkstate": 1, "lkel": 61.0, "lktot": 600.0,
        "qp": 1, "qok": 1, "qx": 12.2, "qy": -4.1, "qz": 41.0, "qm": 43.0, "qmax": 180.0,
        "qrate": 1480, "qovf": 0, "qz0": 1, "qmode": CFG["qmc"]["mode"], "qrng": CFG["qmc"]["rng"],
        "pkOn": 1, "pkV": 0.0412 + 0.002 * math.sin(t * 2), "pkBias": 1.651,
        "pkRate": 0.826 + 0.05 * math.sin(t * 3), "pkB": 1312.0,
        "pkRateMax": 1.94, "pkBMax": 3090.0, "pkVrms": 0.0291,
        "pkAct": 1 if exc > 0 else 0, "pkMag": 0.0184, "pkPh": -0.62, "pkExc": exc,
    }


def wave(n=240):
    return {"fs": 9800, "n": n, "x0": -50.0, "dx": 2.0, "trig": 1,
            "mn": [1800 * math.exp(-((i - 30) / 18.0) ** 2) - 20 for i in range(n)],
            "mx": [1900 * math.exp(-((i - 30) / 18.0) ** 2) + 20 for i in range(n)]}


class H(BaseHTTPRequestHandler):
    def log_message(self, *a):
        pass

    def _json(self, obj, code=200):
        b = json.dumps(obj).encode()
        self.send_response(code)
        self.send_header("Content-Type", "application/json")
        self.send_header("Content-Length", str(len(b)))
        self.end_headers()
        self.wfile.write(b)

    def do_GET(self):
        u = urlparse(self.path)
        if u.path in ("/", "/index.html"):
            with open(os.path.join(ROOT, "app.html"), "rb") as f:
                b = f.read()
            self.send_response(200)
            self.send_header("Content-Type", "text/html; charset=utf-8")
            self.send_header("Content-Length", str(len(b)))
            self.end_headers()
            self.wfile.write(b)
            return
        if u.path == "/api/state":
            return self._json(state())
        if u.path == "/api/config":
            return self._json(CFG)
        if u.path == "/api/wave":
            return self._json(wave())
        if u.path == "/api/fold":
            n = 240
            return self._json({"per": 80000, "on": 420, "cyc": 1420, "win": 480.0, "pre": 48.0,
                               "fill": n, "n": n,
                               "c": [1800 * math.exp(-((i - 40) / 25.0) ** 2) for i in range(n)],
                               "p": [460 * math.exp(-((i - 40) / 25.0) ** 2) for i in range(n)]})
        if u.path == "/api/spec":
            n = 256
            return self._json({"df": 1.17, "n": n,
                               "a": [900 / (1 + abs(i - 11) ** 2) + 3 for i in range(n)]})
        self.send_error(404)

    def do_POST(self):
        u = urlparse(self.path)
        n = int(self.headers.get("Content-Length") or 0)
        body = self.rfile.read(n).decode() if n else ""
        if u.path == "/api/config":
            try:
                CFG.update(json.loads(body))
            except Exception:
                return self._json({"ok": False, "err": "bad json"}, 400)
            REV[0] += 1
            return self._json({"ok": True, "rev": REV[0], "pins": True, "rewired": False})
        if u.path == "/api/cmd":
            q = parse_qs(u.query)
            if q.get("c", [""])[0] == "exc":
                CFG["pickup"]["exc"] = float(q.get("hz", ["0"])[0])
                REV[0] += 1
            return self._json(state())
        self.send_error(404)


if __name__ == "__main__":
    HTTPServer(("127.0.0.1", 8799), H).serve_forever()
