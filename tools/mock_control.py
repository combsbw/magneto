#!/usr/bin/env python3
"""Serve ui/app.html with a stubbed controller API, for looking at the page on a desktop.

Not part of the firmware or the build - the companion to mock_probe.py, so the controller's page
can be clicked through without a board on the bench. Numbers are plausible, not measured.
"""
import json, math, os, time
from http.server import BaseHTTPRequestHandler, HTTPServer
from urllib.parse import urlparse

ROOT = os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "ui")
T0 = time.time()
REV = [1]
STATE = {"s": "run"}


def state():
    t = time.time() - T0
    return {
        "app": "magneto", "ver": "0.1.0", "s": STATE["s"], "t": t % 600, "total": 600.0,
        "stage": 0, "nwin": 1, "hz": 12.5, "pw": 420, "duty": 0.525, "trip": 0,
        "rev": REV[0], "ota": 0, "up": int(t), "net": "sta", "fail": 0,
        "rst": "POWERON", "bo": 0, "heap": 198000, "rssi": -54,
        "bok": 1, "bv": 3.91, "bs": 0.72, "ba": 0.42, "bl": 5400, "bpin": 1.955, "bgpio": 1,
        "lk": 1, "lkp": 1, "lkage": 240, "lkch": 6, "lklost": 2, "lkflg": 0x3F,
        "lkt": 104.2, "lkf": 121.8, "lkb": 1880.0, "lkba": 310.0, "lkdb": 141.5, "lkhz": 12.49,
        "pwmax": 2000, "hwpw": 420, "hwper": 80000,
        # measured by the probe, from the field itself
        "mpw": 416, "mper": 80064, "mcyc": 14233,
        # the once-a-second bio summary
        "bio": 1, "bioage": 640, "bioflg": 0x7F, "biobpm": 61.4, "biosrc": 1,
        "biormssd": 44.8, "biosdnn": 61.2, "biospo2": 96.0, "biopi": 1.91,
        "bioeeg": 0.27, "bioeegn": 4, "biopat": 218.4, "biopwv": 2.84, "bioecg": 318.0,
    }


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
            return self._json({})          # empty: the page seeds the board from its own defaults
        self.send_error(404)

    def do_POST(self):
        u = urlparse(self.path)
        n = int(self.headers.get("Content-Length") or 0)
        if n:
            self.rfile.read(n)
        if u.path == "/api/config":
            REV[0] += 1
            return self._json({"ok": True, "rev": REV[0], "pins": True, "pinWait": False})
        if u.path.startswith("/api/cmd"):
            return self._json(state())
        self.send_error(404)


if __name__ == "__main__":
    HTTPServer(("127.0.0.1", 8798), H).serve_forever()
