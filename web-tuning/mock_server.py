#!/usr/bin/env python3
"""Mock ESP32 for testing index.html. Usage: python3 mock_server.py [port]"""
import json, math, os, random, socket, sys, time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from urllib.parse import urlparse, parse_qs

HERE = os.path.dirname(os.path.abspath(__file__))
T0 = time.time()
LIM = {"kp": (0, 8), "ki": (0, 1.5), "kd": (0, 3)}
S = {"req": {"kp": 3.0, "ki": 0.3, "kd": 0.5}, "use": {"kp": 3.0, "ki": 0.3, "kd": 0.5},
     "kill": 0, "good": 0, "bad": 0, "last": T0}

def motors_on():
    # Simulated flight: motors enabled for 10 s out of every 40 s (unless killed)
    return not S["kill"] and (time.time() - T0) % 40 >= 30

def status():
    t = time.time() - T0
    for k in S["use"]:  # "in use" gains creep toward the requested ones
        S["use"][k] += (S["req"][k] - S["use"][k]) * 0.25
    S["good"] += 10
    S["bad"] += random.choice([0, 0, 0, 0, 0, 1])
    en = motors_on()
    roll = 10 * math.sin(t * 1.3) + 2 * math.sin(t * 5.1)
    pitch = 8 * math.sin(t * 0.9 + 1) + 1.5 * math.sin(t * 4.3)
    thr = 45 + int(10 * math.sin(t * 0.5)) if en else 0
    base = 1000 + thr * 10 if en else 1000
    m = [int(max(1000, min(2000, base + (roll * a + pitch * b) * 2 * en)))
         for a, b in ((1, 1), (-1, 1), (-1, -1), (1, -1))]
    return {"link": 1, "good": S["good"], "bad": S["bad"], "roll": round(roll, 2),
            "pitch": round(pitch, 2), "thr": thr, "m1": m[0], "m2": m[1], "m3": m[2],
            "m4": m[3], "kp": round(S["use"]["kp"], 3), "ki": round(S["use"]["ki"], 3),
            "kd": round(S["use"]["kd"], 3), "en": int(en), "kill": S["kill"], "fault": 0}

class H(BaseHTTPRequestHandler):
    def reply(self, body, ctype="text/plain"):
        b = body if isinstance(body, bytes) else body.encode()
        self.send_response(200)
        self.send_header("Content-Type", ctype + "; charset=utf-8")
        self.send_header("Content-Length", str(len(b)))
        self.send_header("Cache-Control", "no-store")
        self.end_headers()
        self.wfile.write(b)

    def do_GET(self):
        u = urlparse(self.path)
        q = parse_qs(u.query)
        if u.path in ("/", "/index.html"):
            self.reply(open(os.path.join(HERE, "index.html"), "rb").read(), "text/html")
        elif u.path == "/status":
            self.reply(json.dumps(status()), "application/json")
        elif u.path == "/set":
            try:
                for k, (lo, hi) in LIM.items():
                    if k in q:
                        S["req"][k] = min(hi, max(lo, float(q[k][0])))
            except ValueError:
                return self.reply("ERROR: bad number")
            r = S["req"]
            self.reply("OK kp=%.2f ki=%.2f kd=%.2f" % (r["kp"], r["ki"], r["kd"]))
        elif u.path == "/save":
            self.reply("NOT saved: motors are running. Land first." if motors_on() else "Saved to flash.")
        elif u.path == "/kill":
            S["kill"] = 1
            self.reply("KILLED: motors cut until power-cycle.")
        elif u.path == "/reset":  # mock only: undo kill without restarting
            S["kill"] = 0
            self.reply("mock reset")
        else:
            self.send_error(404)

    def log_message(self, fmt, *a):
        if "/status" not in self.path:
            print(self.address_string(), fmt % a)

if __name__ == "__main__":
    port = int(sys.argv[1]) if len(sys.argv) > 1 else 8000
    try:
        ip = socket.gethostbyname(socket.gethostname())
    except OSError:
        ip = "<your-pc-ip>"
    print("PC:    http://localhost:%d\nPhone: http://%s:%d  (same WiFi)\nCtrl+C to stop." % (port, ip, port))
    ThreadingHTTPServer(("0.0.0.0", port), H).serve_forever()
