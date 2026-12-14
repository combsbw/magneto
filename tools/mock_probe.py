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
    "pins": {"hallC": 1, "hallP": 2, "thC": 3, "thF": 4, "pickup": 7, "exc": 17, "sda": 5, "scl": 6,
              "mSda": 15, "mScl": 16, "aSck": 12, "aMiso": 13, "aMosi": 11, "aCs": 10, "aDrdy": 9},
    "pickup": {"turns": 50, "area": 314.16, "gain": 0.1, "corner": 1.0, "bias": 0.5, "exc": 1000.0, "tau": 0.02},
    "ads": {"chip": 1, "kind": 1, "gain": 0, "sps": 0, "vref": 2.048, "intref": True,
            "notch": True, "nhz": 60, "pair": 0},
    "max": {"on": True, "auto": True, "sps": 100, "led": 6.4, "pw": 3, "range": 1, "avg": 2},
    "strap": {"on": True, "name": "Polar H10"},
    "muse": {"on": True, "ppg": True, "name": "", "preset": "21"},
    "ptt": {"path": 0.62, "pep": 90},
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
        "adOn": 1, "adOk": 1, "adChip": CFG["ads"]["chip"], "adKind": CFG["ads"]["kind"],
        "adSps": 600, "adGain": 32, "adLsb": 0.00763, "adUv": 120 * math.sin(t * 6),
        "adRaw": 980.0, "adPp": 2140.0, "adRms": 318.0, "adNoise": 1.14, "adSat": 0,
        "adHp": 0.5, "adLp": 3000 if CFG["ads"]["kind"] == 3 else 40, "adBpm": 68.4, "adBeatOk": 1, "adBeats": 212, "adRr": 877,
        "adSdnn": 42.1, "adRmssd": 31.8, "adPnn": 0.18,
        "adFits": 0 if (CFG["ads"]["kind"] == 3 and CFG["ads"]["chip"] == 1) else 1,
        "adSnr": 13 if CFG["ads"]["kind"] == 3 else 59, "adTyp": 5 if CFG["ads"]["kind"] == 3 else 1000, "adMax": 5000, "adFsr": 64000,
        "feRs": 10000, "feCd": 2.7e-9, "feCc": 2.7e-10, "feCin": 4.7e-7, "feRb": 10000000,
        "oxOn": 1, "oxOk": 1, "oxSps": 50.0, "oxBits": 18, "oxLed": 7.1,
        "oxRed": 92000, "oxIr": 104000, "oxRedDc": 91500, "oxIrDc": 103800, "oxIrPp": 1980,
        "oxPi": 1.91, "oxR": 0.58, "oxSpo2": 95.5, "oxWhy": 0, "oxWhyT": "ok",
        "oxBpm": 66.2, "oxBeatOk": 1, "oxBeats": 174, "oxRr": 906,
        "oxSdnn": 38.4, "oxRmssd": 29.1, "oxPnn": 0.14, "oxDie": 31.4,
        "stOn": 1, "stScan": 0, "stConn": 1, "stPeer": "Polar H10 035AD23E", "stRssi": -58,
        "stBat": 84, "stBpm": 58, "stCk": 1, "stContact": 1, "stBeats": 412, "stDrop": 3,
        "stN": 256, "stRr": 1031, "stMeanRr": 1034, "stSdnn": 61.2, "stRmssd": 44.8, "stPnn": 0.21,
        "stDfa1": 1.08, "stDfa2": 0.86, "stSpec": 1, "stVlf": 410.0, "stLf": 980.0, "stHf": 640.0,
        "stTot": 2030.0, "stLfhf": 1.53, "stLfNu": 0.605, "stHfNu": 0.395,
        "stPkLf": 0.098, "stPkHf": 0.244,
        "muOn": 1, "muConn": 1, "muPeer": "MuseS-A1B2", "muRssi": -62, "muBat": 73, "muTemp": 29,
        "muEegHz": 256, "muPpgHz": 64, "muPkts": 18422, "muGood": 4, "muHeadOk": 1,
        "muHead": [0.31, 0.19, 0.27, 0.17, 0.06], "muHeadAt": 1.42,
        "muPpgOn": 1, "muIr": 412000, "muRed": 388000, "muPi": 1.12, "muBpm": 63.5, "muBeatOk": 1,
        "muCh": [
          {"n": "TP9",  "q": 0, "qt": "good",   "rms": 28.4, "rail": 0.0,  "pk": 10.2,
           "at": 1.6, "ba": 0.6, "drop": 2,  "rel": [0.30, 0.18, 0.30, 0.16, 0.06]},
          {"n": "AF7",  "q": 0, "qt": "good",   "rms": 34.1, "rail": 0.0,  "pk": 9.8,
           "at": 1.3, "ba": 0.8, "drop": 0,  "rel": [0.34, 0.21, 0.24, 0.16, 0.05]},
          {"n": "AF8",  "q": 3, "qt": "noisy",  "rms": 410.0,"rail": 0.0,  "pk": 50.0,
           "at": 0.4, "ba": 2.1, "drop": 11, "rel": [0.52, 0.14, 0.09, 0.15, 0.10]},
          {"n": "TP10", "q": 0, "qt": "good",   "rms": 26.9, "rail": 0.0,  "pk": 10.6,
           "at": 1.5, "ba": 0.6, "drop": 1,  "rel": [0.29, 0.19, 0.29, 0.17, 0.06]},
          {"n": "AUX",  "q": 2, "qt": "flat",   "rms": 0.4,  "rail": 0.0,  "pk": 1.0,
           "at": 0.0, "ba": 0.0, "drop": 0,  "rel": [0.20, 0.20, 0.20, 0.20, 0.20]}
        ],
        "ptOk": 1, "ptEcg": 1, "ptPpg": 1, "ptPat": 218.4, "ptSd": 4.1, "ptN": 48,
        "ptPaired": 310, "ptLost": 6, "ptPath": CFG["ptt"]["path"], "ptPep": CFG["ptt"]["pep"],
        "ptPwvPat": 2.84, "ptPtt": 128.4, "ptPwv": 4.83,
        "feHp": 0.0339, "feDiff": 2947, "feCm": 58946, "vcmLo": 0.905, "vcmHi": 3.02, "vcmOk": 1,
    }


def wave(us=1000000, n=240):
    """Honour the requested span, as the firmware does: n bins across us microseconds."""
    dx = us / n
    out_mn, out_mx = [], []
    for i in range(n):
        t = i * dx / 1e6
        pulse = 1800 * math.exp(-(((t % 0.08) - 0.004) / 0.004) ** 2)
        out_mn.append(round(pulse - 20, 1))
        out_mx.append(round(pulse + 20, 1))
    return {"fs": 9800, "n": n, "x0": -float(us), "dx": dx, "trig": 1, "mn": out_mn, "mx": out_mx}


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
        if u.path == "/api/bio":
            n = 480
            fs = 600.0
            out = []
            for i in range(n):
                tt = i / fs
                ph = (tt % 0.877)
                v = 60 * math.sin(2 * math.pi * 0.25 * tt)
                v += 300 * math.exp(-(((ph - 0.03) / 0.007) ** 2))
                v -= 90 * math.exp(-(((ph - 0.044) / 0.008) ** 2))
                v += 80 * math.exp(-(((ph - 0.22) / 0.06) ** 2))
                out.append(round(v, 2))
            return self._json({"fs": fs, "n": n, "a": out})
        if u.path == "/api/ptt":
            n = 48
            out = [round(218.4 + 4.0 * math.sin(i / 5.0) + (2.0 if i % 7 == 0 else 0), 1)
                   for i in range(n)]
            return self._json({"n": n, "a": out})
        if u.path == "/api/eeg":
            ch = int(parse_qs(u.query).get("ch", ["0"])[0])
            n = 512
            fs = 256.0
            out = []
            for i in range(n):
                tt = i / fs
                v = 24 * math.sin(2 * math.pi * 10.3 * tt)       # alpha
                v += 15 * math.sin(2 * math.pi * 3.1 * tt)       # delta
                v += 6 * math.sin(2 * math.pi * 21.0 * tt)       # beta
                out.append(round(v, 1))
            return self._json({"fs": fs, "ch": ch, "n": n, "a": out})
        if u.path == "/api/rr":
            n = 256
            out = []
            for i in range(n):
                v = 1034 + 55 * math.sin(2 * math.pi * i / 10.5) + 18 * math.sin(2 * math.pi * i / 26)
                if i == 150:
                    v *= 2          # a missed beat, so the tachogram shows what one looks like
                out.append(round(v))
            return self._json({"n": n, "a": out})
        if u.path == "/api/ox":
            n = 300
            fs = 50.0
            out = []
            for i in range(n):
                ph = ((i / fs) % 0.906) / 0.906
                v = 900 * math.exp(-(((ph - 0.12) / 0.07) ** 2))
                v += 320 * math.exp(-(((ph - 0.33) / 0.10) ** 2))
                out.append(round(v - 300, 1))
            return self._json({"fs": fs, "n": n, "a": out})
        if u.path == "/api/wave":
            us = int(parse_qs(u.query).get("us", ["1000000"])[0])
            return self._json(wave(us))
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
            c = q.get("c", [""])[0]
            if c == "exc":
                CFG["pickup"]["exc"] = float(q.get("hz", ["0"])[0])
                REV[0] += 1
            elif c == "defaults":
                CFG["pins"] = {k: -1 for k in CFG["pins"]}
                CFG["qmc"]["on"] = False
                CFG["max"]["on"] = False
                CFG["strap"]["on"] = False
                CFG["muse"]["on"] = False
                CFG["ads"]["chip"] = 0
                REV[0] += 1
            elif c == "adkind":
                CFG["ads"]["kind"] = int(q.get("k", ["1"])[0])
                CFG["ads"]["gain"] = 0
                CFG["ads"]["sps"] = 0
                REV[0] += 1
            return self._json(state())
        self.send_error(404)


if __name__ == "__main__":
    HTTPServer(("127.0.0.1", 8799), H).serve_forever()
