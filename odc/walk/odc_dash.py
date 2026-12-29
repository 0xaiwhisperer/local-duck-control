"""TNKR dashboard backend for the ODC walk (registered onto walk_server's Flask app).

Everything the phone does goes through here; the walk subprocess stays the only owner of the servos.

  Command mixer (20 Hz) -> /dev/shm/odc_remote_commands.json  [vx, vy, wz, neck_pitch, head_pitch, head_yaw, head_roll]
      drive   from the phone / Bluetooth gamepad (POST /api/drive), dropped to zero 0.5 s after the last
              packet (dead-man: a closed page, a locked phone or lost Wi-Fi stops the duck)
      head    manual head pose (POST /api/head), or the ball follower's
      follow  ball follower: phone-camera detections (POST /api/ball) -> face, turn, walk
  Freeze     POST /api/pause        -> walk_pause file (the walk holds still, servos stay on)
  Antennas   POST /api/antennas     -> /dev/shm/odc_antennas.json (sliders, moods, one-shot animations)
  Telemetry  GET  /api/telemetry    <- /dev/shm/odc_walk_telemetry.json (joints + IMU) or the stand stream
  LEDs       /led/...               -> the LED server on :8080 (shared hardware, its own service)
"""
import http.client
import json
import math
import os
import socket
import threading
import time

from flask import Response, jsonify, request, send_from_directory

W = None   # the walk_server module, set by init()
WWW = os.path.join(os.path.dirname(os.path.abspath(__file__)), "www")
ANT_FILE = "/dev/shm/odc_antennas.json"
PAUSE_FILE = "/dev/shm/odc_walk_pause.json"
TELEM_FILE = "/dev/shm/odc_walk_telemetry.json"
HEAD_SPEED_FILE = "/dev/shm/odc_head_speed.json"
DRIVE_TIMEOUT = 0.5
HEAD_LIM = {"neck_pitch": 0.45, "head_pitch": 0.6, "head_yaw": 0.9, "head_roll": 0.45}   # rad, offsets on the policy's head
HEAD_KEYS = ["neck_pitch", "head_pitch", "head_yaw", "head_roll"]
BTN_KEYS = ["A", "B", "X", "Y", "LB", "RB", "dpad_up", "dpad_down"]


def clamp(v, lim):
    return max(-lim, min(lim, float(v)))


def atomic_json(path, data):
    tmp = "%s.%d.tmp" % (path, threading.get_ident())
    with open(tmp, "w") as f:
        json.dump(data, f)
    os.replace(tmp, path)


# ------------------------------------------------------------------- mixer --
class Mixer:
    def __init__(self):
        self.lock = threading.Lock()
        self.drive = [0.0, 0.0, 0.0]
        self.drive_t = 0.0
        self.source = None
        self.buttons = {}
        self.head = {k: 0.0 for k in HEAD_KEYS}
        self.out = [0.0] * 7
        threading.Thread(target=self.loop, daemon=True, name="mixer").start()

    def set_drive(self, vx, vy, wz, source="page", buttons=None):
        with self.lock:
            self.drive = [clamp(vx, W.LIMITS["vx"]), clamp(vy, W.LIMITS["vy"]), clamp(wz, W.LIMITS["wz"])]
            self.drive_t = time.time()
            self.source = source
            self.buttons = {k: bool((buttons or {}).get(k)) for k in BTN_KEYS}
        return self.drive

    def set_head(self, **kw):
        with self.lock:
            for k, v in kw.items():
                if k in HEAD_LIM and v is not None:
                    self.head[k] = clamp(v, HEAD_LIM[k])
        return dict(self.head)

    def compute(self):
        now = time.time()
        with self.lock:
            fresh = now - self.drive_t < DRIVE_TIMEOUT
            vel = list(self.drive) if fresh else [0.0, 0.0, 0.0]
            buttons = dict(self.buttons) if fresh else {}
            head = dict(self.head)
        f = FOLLOW.output(now)
        if f is not None:
            fvel, fhead = f
            if not any(abs(v) > 1e-3 for v in vel):   # a hand on the sticks always wins over the follower
                vel = fvel
            head.update(fhead)
        return [vel[0], vel[1], vel[2]] + [head[k] for k in HEAD_KEYS], buttons

    def loop(self):
        while True:
            try:
                out, buttons = self.compute()
                self.out = out
                W.last_cmd = out[:3]
                atomic_json(W.CMD_FILE, {"timestamp": time.time(), "commands": out, "buttons": buttons,
                                         "left_trigger": 0.0, "right_trigger": 0.0})
            except Exception as e:  # never let the writer die: the walk would hold the last command for 2 s
                print("[mixer]", e, flush=True)
            time.sleep(0.05)


# ---------------------------------------------------------------- follower --
class Follower:
    """Ball following from bearing/elevation (deg) and apparent size (fraction of the frame width),
    measured by the phone's camera. mount "body": the phone looks where the body points (strapped to
    the back/chest); "head": it is on the head and turns with it."""
    DEFAULTS = {"mount": "body", "turn_start": 12.0, "walk_cone": 25.0, "near": 0.30, "far_speed": 0.10,
                "turn_gain": 0.025, "turn_max": 0.7, "head_gain": 1.0, "head_track": True, "lost_s": 1.0}

    def __init__(self):
        self.on = False
        self.p = dict(self.DEFAULTS)
        self.ball = None          # {"seen", "bx", "by", "size", "t"}
        self.head = {k: 0.0 for k in HEAD_KEYS}
        self.vel = [0.0, 0.0, 0.0]
        self.state = "off"
        self.last_t = time.time()
        self.lock = threading.Lock()

    def set(self, on=None, **params):
        with self.lock:
            if on is not None:
                self.on = bool(on)
                if not self.on:
                    self.state, self.vel = "off", [0.0, 0.0, 0.0]
                    self.head = {k: 0.0 for k in HEAD_KEYS}
            for k, v in params.items():
                if k in self.DEFAULTS and v is not None:
                    self.p[k] = type(self.DEFAULTS[k])(v)
        return self.view()

    def see(self, d):
        with self.lock:
            # frame "body": the bearing is already from the body (the dashboard's 3D ball), whatever the phone mount
            self.ball = {"seen": bool(d.get("seen")), "bx": float(d.get("bx", 0)), "by": float(d.get("by", 0)),
                         "size": float(d.get("size", 0)), "t": time.time(), "src": str(d.get("src", "camera"))[:12],
                         "frame": "body" if d.get("frame") == "body" else "camera"}

    def output(self, now):
        """(vel, head) while following, else None. Rate-limited so nothing jumps."""
        with self.lock:
            if not self.on:
                return None
            dt = min(0.2, now - self.last_t)
            self.last_t = now
            p, b = self.p, self.ball
            fresh = b is not None and b["seen"] and now - b["t"] < p["lost_s"]
            tgt_vel, tgt_head = [0.0, 0.0, 0.0], {k: 0.0 for k in HEAD_KEYS}
            if fresh:
                on_head = p["mount"] == "head" and b.get("frame") != "body"
                yaw_now = self.head["head_yaw"] if on_head else 0.0
                bearing = b["bx"] - math.degrees(yaw_now)      # + = ball to the body's right
                if p["head_track"]:
                    tgt_head["head_yaw"] = clamp(-math.radians(bearing) * p["head_gain"], HEAD_LIM["head_yaw"])
                    elev = b["by"] + (math.degrees(self.head["head_pitch"]) if on_head else 0.0)
                    # head_pitch + = look up (verified on the duck's model); ball above centre -> look up
                    tgt_head["head_pitch"] = clamp(math.radians(elev) * p["head_gain"], HEAD_LIM["head_pitch"])
                if abs(bearing) > p["turn_start"] or b["size"] >= p["near"]:
                    tgt_vel[2] = clamp(-p["turn_gain"] * bearing, p["turn_max"]) if abs(bearing) > 3 else 0.0
                if abs(bearing) < p["walk_cone"] and b["size"] < p["near"]:
                    closeness = max(0.0, min(1.0, b["size"] / max(0.01, p["near"])))
                    tgt_vel[0] = p["far_speed"] * (1.0 - 0.6 * closeness)
                self.state = "near" if b["size"] >= p["near"] else ("turning" if tgt_vel[2] else "walking" if tgt_vel[0] else "watching")
            else:
                self.state = "searching" if b is not None else "no camera data"
            # smooth: head ~2.5 rad/s, velocities eased
            for k in HEAD_KEYS:
                d = tgt_head[k] - self.head[k]
                self.head[k] += max(-2.5 * dt, min(2.5 * dt, d))
            for i, rate in ((0, 0.3), (1, 0.3), (2, 1.5)):
                d = tgt_vel[i] - self.vel[i]
                self.vel[i] += max(-rate * dt, min(rate * dt, d))
            return list(self.vel), dict(self.head)

    def view(self):
        b = self.ball
        return {"on": self.on, "state": self.state, "params": self.p,
                "ball": dict(b, age=round(time.time() - b["t"], 2)) if b else None,
                "vel": [round(v, 3) for v in self.vel], "head": {k: round(v, 3) for k, v in self.head.items()}}


FOLLOW = Follower()
MIX = None


# -------------------------------------------------------------------- misc --
def tilt_from_accel(a):
    ax, ay, az = a
    return {"pitch": round(math.degrees(math.atan2(-ax, az)), 2), "roll": round(math.degrees(math.atan2(ay, az)), 2)}


_LVL = {"mtime": None, "R": None}


def corrected_accel(a):
    """The accelerometer as the walk sees it (the IMU level zero applied); the config is re-read only when it changes."""
    try:
        m = os.stat(W.CONFIG).st_mtime_ns
        if m != _LVL["mtime"]:
            _LVL["mtime"], _LVL["R"] = m, None
            lv = json.load(open(W.CONFIG)).get("imu_level")
            if lv and len(lv.get("g", [])) == 3:
                from imu_sample import level_rotation
                _LVL["R"] = level_rotation(lv["g"])
        R = _LVL["R"]
        if R is not None:
            import numpy as np
            return [float(x) for x in R @ np.asarray(a, float)]
    except Exception:
        pass
    return a


def twin_snapshot():
    """What the 3D twin needs, small: joint angles (walk at 50 Hz, or the stand's commanded pose), body tilt as the
    walk sees it, antennas, freeze and the mixed command. src None = the legs are limp (nothing measured)."""
    out = {"t": round(time.time(), 3), "src": None, "j": None, "p": None, "r": None,
           "cmd": [round(x, 3) for x in MIX.out], "follow": FOLLOW.on}
    try:
        out["paused"] = bool(json.load(open(PAUSE_FILE)).get("paused"))
    except (OSError, ValueError):
        out["paused"] = False
    try:
        a = json.load(open(ANT_FILE))
        out["ant"] = [a.get("left", 0), a.get("right", 0), a.get("mode", "manual"), (a.get("play") or {}).get("name")]
    except (OSError, ValueError):
        out["ant"] = None
    if W.running():
        try:
            d = json.load(open(TELEM_FILE))
            if time.time() - d.get("timestamp", 0) < 1.0:
                out["src"], out["t"] = "walk", round(d["timestamp"], 3)
                out["j"] = {k: round(v, 4) for k, v in (d.get("joints") or {}).items()}
                acc = (d.get("imu") or {}).get("accelero")
                if acc:
                    tl = tilt_from_accel(corrected_accel(acc))
                    out["p"], out["r"] = tl["pitch"], tl["roll"]
        except (OSError, ValueError, KeyError):
            pass
    elif W.standing():
        s = W.stand_status() or {}
        if s.get("joints"):
            out["src"], out["j"] = "stand", s["joints"]
        c = s.get("corrected") or s.get("raw")
        if c:
            out["p"], out["r"] = c["pitch"], c["roll"]
    return out


def init(walk_server_module):
    global W, MIX
    W = walk_server_module
    MIX = Mixer()
    app = W.app

    # the old one-page controller keeps working at /walk
    @app.get("/walk")
    def old_walk_page():
        return send_from_directory(W.HERE, "index.html")

    @app.get("/")
    def dash_index():
        return send_from_directory(WWW, "index.html")

    @app.get("/ui/<path:name>")
    def dash_static(name):
        resp = send_from_directory(WWW, name)
        # the robot model (2.6 MB of meshes) never changes: let the phone keep it; the app files revalidate
        resp.headers["Cache-Control"] = "public, max-age=604800" if name.startswith("robot/") else "no-cache"
        return resp

    @app.route("/api/head/speed", methods=["GET", "POST"])
    def head_speed():
        """The walk's head slew limit (deg/s, deg/s^2): live via /dev/shm (patch_head_speed.py), kept in the config
        (head_max_speed / head_max_accel) for the next walk."""
        cfg = json.load(open(W.CONFIG))
        if request.method == "POST":
            b = request.get_json(silent=True) or {}
            sp = min(400.0, max(30.0, float(b.get("speed", cfg.get("head_max_speed", 40.0)))))
            ac = min(2000.0, max(100.0, float(b.get("accel", sp * 4))))
            atomic_json(HEAD_SPEED_FILE, {"speed": sp, "accel": ac, "timestamp": time.time()})
            cfg["head_max_speed"], cfg["head_max_accel"] = sp, ac
            tmp = W.CONFIG + ".tmp-hs"
            with open(tmp, "w") as f:
                json.dump(cfg, f, indent=4)
            os.replace(tmp, W.CONFIG)
        return jsonify({"speed": cfg.get("head_max_speed", 40.0), "accel": cfg.get("head_max_accel", 120.0),
                        "live": W.running()})

    @app.get("/api/twin")
    def twin_once():
        return jsonify(twin_snapshot())

    @app.get("/api/twin/stream")
    def twin_stream():
        """Server-sent events, 30 Hz while something is measured, 4 Hz while the legs are limp."""
        def gen():
            yield "retry: 1000\n\n"
            last = None
            while True:
                s = twin_snapshot()
                msg = json.dumps(s, separators=(",", ":"))
                if msg != last:
                    last = msg
                    yield "data: %s\n\n" % msg
                time.sleep(1 / 30 if s["src"] or s["follow"] else 0.25)
        return Response(gen(), mimetype="text/event-stream",
                        headers={"Cache-Control": "no-cache", "X-Accel-Buffering": "no"})

    @app.post("/api/drive")
    def drive():
        b = request.get_json(silent=True) or {}
        v = MIX.set_drive(b.get("vx", 0), b.get("vy", 0), b.get("wz", 0), b.get("source", "phone"), b.get("buttons"))
        head = b.get("head")
        if isinstance(head, dict):
            MIX.set_head(**{k: head.get(k) for k in HEAD_KEYS})
        return jsonify({"ok": True, "cmd": v})

    @app.post("/api/head")
    def head():
        b = request.get_json(silent=True) or {}
        if b.get("center"):
            return jsonify({"head": MIX.set_head(**{k: 0.0 for k in HEAD_KEYS})})
        return jsonify({"head": MIX.set_head(**{k: b.get(k) for k in HEAD_KEYS})})

    @app.post("/api/pause")
    def pause():
        b = request.get_json(silent=True) or {}
        paused = bool(b.get("paused"))
        atomic_json(PAUSE_FILE, {"paused": paused, "timestamp": time.time()})
        return jsonify({"paused": paused})

    @app.post("/api/antennas")
    def antennas():
        b = request.get_json(silent=True) or {}
        try:
            cur = json.load(open(ANT_FILE))
        except (OSError, ValueError):
            cur = {"left": 0.0, "right": 0.0, "mode": "manual", "energy": 1.0, "react": 1.0}
        for k in ("left", "right"):
            if k in b:
                cur[k] = clamp(b[k], 1.0)
        for k in ("mode",):
            if k in b:
                cur[k] = str(b[k])
        for k in ("energy", "react"):
            if k in b:
                cur[k] = clamp(b[k], 3.0)
        if b.get("play"):
            cur["play"] = {"name": str(b["play"]), "t": time.time()}
        cur["t"] = time.time()
        atomic_json(ANT_FILE, cur)
        return jsonify(cur)

    @app.get("/api/antennas")
    def antennas_get():
        try:
            from mini_bdx_runtime.antenna_moods import MOODS, ANIMATIONS
            moods = {k: v.get("label", k) for k, v in MOODS.items()}
            anims = {k: v.get("label", k) for k, v in ANIMATIONS.items()}
        except Exception:
            moods, anims = {}, {}
        try:
            cur = json.load(open(ANT_FILE))
        except (OSError, ValueError):
            cur = None
        return jsonify({"command": cur, "moods": moods, "animations": anims})

    @app.post("/api/ball")
    def ball():
        FOLLOW.see(request.get_json(silent=True) or {})
        return jsonify({"ok": True, "follow": FOLLOW.view()})

    @app.post("/api/follow")
    def follow():
        b = request.get_json(silent=True) or {}
        return jsonify(FOLLOW.set(b.pop("on", None), **b))

    @app.get("/api/telemetry")
    def telemetry():
        out = {"t": time.time(), "source": None, "joints": None, "imu": None, "cmd": [round(x, 3) for x in MIX.out],
               "follow": FOLLOW.view(), "drive_source": MIX.source,
               "drive_age": round(time.time() - MIX.drive_t, 2) if MIX.drive_t else None}
        try:
            out["paused"] = bool(json.load(open(PAUSE_FILE)).get("paused"))
        except (OSError, ValueError):
            out["paused"] = False
        if W.running():
            try:
                d = json.load(open(TELEM_FILE))
                if time.time() - d.get("timestamp", 0) < 1.0:
                    out["source"], out["joints"] = "walk", d.get("joints")
                    a = (d.get("imu") or {}).get("accelero")
                    if a:
                        out["imu"] = {"raw": tilt_from_accel(a), "walk": tilt_from_accel(corrected_accel(a)),
                                      "gyro": (d.get("imu") or {}).get("gyro")}
            except (OSError, ValueError):
                pass
        elif W.standing():
            s = W.stand_status() or {}
            if s.get("raw"):
                out["source"] = "stand"
                out["imu"] = {"raw": s["raw"], "walk": s.get("corrected") or s["raw"]}
        return jsonify(out)

    # LED server proxy: one origin for the phone (https here, plain http there)
    @app.route("/led/<path:sub>", methods=["GET", "POST"])
    def led(sub):
        body = request.get_data() if request.method == "POST" else None
        try:
            c = http.client.HTTPConnection("127.0.0.1", 8080, timeout=6)
            c.request(request.method, "/" + sub, body=body,
                      headers={"Content-Type": request.headers.get("Content-Type", "application/json")} if body else {})
            r = c.getresponse()
            data = r.read()
            c.close()
            return Response(data, status=r.status, content_type=r.getheader("Content-Type", "application/json"))
        except (OSError, socket.timeout) as e:
            return jsonify({"error": "LED server not answering (%s)" % e.__class__.__name__}), 502


def https_context(cert_dir):
    """Self-signed certificate made once: phones only give a page the camera and full gamepad
    access over https."""
    import ssl
    import subprocess
    cert, key = os.path.join(cert_dir, "cert.pem"), os.path.join(cert_dir, "key.pem")
    if not (os.path.exists(cert) and os.path.exists(key)):
        ips = subprocess.run(["hostname", "-I"], capture_output=True, text=True).stdout.split()
        host = socket.gethostname()
        san = ",".join(["DNS:%s.local" % host, "DNS:%s" % host, "DNS:localhost", "IP:127.0.0.1"] +
                       ["IP:%s" % ip for ip in ips if ":" not in ip])
        subprocess.run(["openssl", "req", "-x509", "-newkey", "rsa:2048", "-nodes", "-days", "3650",
                        "-keyout", key, "-out", cert, "-subj", "/CN=%s.local" % host,
                        "-addext", "subjectAltName=" + san], check=True, capture_output=True)
    ctx = ssl.SSLContext(ssl.PROTOCOL_TLS_SERVER)
    ctx.load_cert_chain(cert, key)
    return ctx
