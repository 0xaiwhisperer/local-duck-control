"""ODC walk controller: starts/stops the RL walk of the separate runtime (~/odc/runtime) with the
separate config ($DUCK_CONFIG, ~/odc/duck_config.json) and drives it with velocity commands.

The walk runs as a child process:  v2_rl_walk_mujoco.py --remote  (cwd ~/odc/runtime/scripts).
Its RemoteController reads /dev/shm/odc_remote_commands.json and zeroes the commands by itself
when no new write arrives for 2 s, so a closed page or lost Wi-Fi stops the duck's stepping.
Commands are clamped here: vx +-0.15 m/s, vy +-0.2 m/s, wz +-1 rad/s.
"""
import argparse
import glob
import json
import os
import signal
import subprocess
import threading
import time

from flask import Flask, jsonify, request, send_from_directory

HERE = os.path.dirname(os.path.abspath(__file__))
ODC = os.path.expanduser("~/odc")
RUNTIME = os.environ.get("ODC_RUNTIME", os.path.join(ODC, "runtime"))
SCRIPTS = os.path.join(RUNTIME, "scripts")
PY = os.path.join(ODC, ".venv", "bin", "python")
CONFIG = os.path.expanduser(os.environ.get("DUCK_CONFIG", os.path.join(ODC, "duck_config.json")))
CMD_FILE = "/dev/shm/odc_remote_commands.json"
LOG = os.path.join(HERE, "walk.log")
LIMITS = {"vx": 0.15, "vy": 0.2, "wz": 1.0}

app = Flask(__name__)
lock = threading.Lock()
cmd_lock = threading.Lock()
proc = None
started_at = None
RUN_KP = {"kp": None}   # the leg stiffness the running walk was started with
last_cmd = [0.0, 0.0, 0.0]


def write_cmd(vx, vy, wz):
    """Drive input from the /walk page. The command file itself is written by odc_dash's 20 Hz mixer,
    which also merges the head and the ball follower and zeroes a drive that stops arriving."""
    import odc_dash
    odc_dash.MIX.set_drive(vx, vy, wz, source="walk page")


def serial_port():
    c = sorted(glob.glob("/dev/ttyACM*") + glob.glob("/dev/ttyUSB*"))
    return c[0] if c else None


def port_holders():
    p = serial_port()
    if not p:
        return None, []
    out = subprocess.run(["fuser", p], capture_output=True, text=True).stdout.split()
    holders = []
    for pid in out:
        pid = pid.strip().rstrip("m")
        try:
            cmd = open("/proc/%s/cmdline" % pid, "rb").read().replace(b"\0", b" ").decode()[:140]
        except OSError:
            cmd = "?"
        holders.append({"pid": int(pid), "cmd": cmd})
    return p, holders


def models():
    return sorted(os.path.basename(m) for m in glob.glob(os.path.join(SCRIPTS, "*.onnx")))


def running():
    return proc is not None and proc.poll() is None


# ------------------------------------------------------------------ policies --
# Two kinds of trained policy can run:
#   walk:<file.onnx>   the Open Duck RL walk in ~/odc/runtime/scripts (v2_rl_walk_mujoco.py)
#   <folder name>      an Isaac Lab policy bundle in ~/puppet_policy/<name> (the other runtime's
#                      Policies), run by policy_runner.py here: the ODC copy of puppet_policy_runner.py
# Bundles are read in place (never changed); their Sim2Real tuning is taken from the other runtime's
# dashboard (~/puppet_policy/dashboard.json "tune") so each one runs as it was tuned there.
POLICY_ROOT = os.path.expanduser(os.environ.get("ODC_POLICY_ROOT", "~/puppet_policy"))
POLICY_SELECT = os.path.join(HERE, "policy_select.json")
POLICY_TUNE_FILE = "/dev/shm/odc_policy_tune.json"
POLICY_HEAD_FILE = "/dev/shm/odc_policy_head.json"
POLICY_JUMP_FILE = "/dev/shm/odc_policy_jump.json"
POLICY_STATUS_FILE = "/dev/shm/odc_policy_status.json"
POLICY_EXIT_FILE = "/dev/shm/odc_policy_last_exit.json"
POLICY_OPTS = os.path.join(HERE, "policy_opts.json")   # options for every trained policy: {"no_imu": bool}
RUN_POLICY = {"id": None, "kind": None}
KIND_INFO = {   # what each kind does with the controls, for the picker
    "walk": "Walks and turns with the sticks.",
    "step": "Steps in place to keep its balance; the sticks don't move it.",
    "jump": "Stands and balances; Jump makes it hop.",
    "dance": "Dances in place to its own beat; the sticks don't move it.",
    "puppet": "Stands and balances while you puppet the head.",
}


def _jload(path, default=None):
    try:
        with open(path) as f:
            return json.load(f)
    except (OSError, ValueError):
        return default


def bundle_kind(m):
    exp = "%s %s" % (m.get("task") or "", m.get("experiment") or "")
    if "dance" in exp or "hop" in exp:
        return "dance"
    for k in ("walk", "jump", "step"):
        if k in exp:
            return k
    return "puppet"


_PL = {"t": 0.0, "v": None}


def policy_list():
    """All runnable policies (cached 10 s: the status poll asks often)."""
    if _PL["v"] is None or time.time() - _PL["t"] > 10:
        _PL["v"], _PL["t"] = _policy_list(), time.time()
    return _PL["v"]


def _policy_list():
    out = [{"id": "walk:" + f, "name": f[:-5].replace("_", " ").title() if f != "BEST_WALK_ONNX_2.onnx" else "ODC walk",
            "kind": "walk", "source": "odc", "stock": f == "BEST_WALK_ONNX_2.onnx",
            "note": "The Open Duck walk this runtime was calibrated with. Uses the Balance window's "
                    "IMU sensitivity and leg stiffness."} for f in models()]
    tunes = (_jload(os.path.join(POLICY_ROOT, "dashboard.json"), {}) or {}).get("tune") or {}
    for d in sorted(glob.glob(os.path.join(POLICY_ROOT, "*", "policy.onnx")), reverse=True):
        d = os.path.dirname(d)
        name = os.path.basename(d)
        if not os.path.isfile(os.path.join(d, "duck_puppet_policy.py")):
            continue
        m = _jload(os.path.join(d, "manifest.json"), {}) or {}
        kind = bundle_kind(m)
        short = name.split("_", 2)[-1] if name.count("_") >= 2 else name
        out.append({"id": name, "name": short.split("@")[0], "iteration": m.get("iteration"),
                    "created": name[:10], "kind": kind, "source": "trained",
                    "experiment": m.get("experiment"), "note": KIND_INFO[kind],
                    "tune": tunes.get(name) or _jload(os.path.join(d, "odc_tune.json"))})
    return out


def selected_policy():
    ids = [p["id"] for p in policy_list()]
    sel = (_jload(POLICY_SELECT, {}) or {}).get("id")
    return sel if sel in ids else "walk:BEST_WALK_ONNX_2.onnx"


@app.get("/api/policies")
def policies_get():
    last = _jload(POLICY_EXIT_FILE)
    return jsonify({"policies": policy_list(), "selected": selected_policy(), "kinds": KIND_INFO,
                    "running": RUN_POLICY["id"] if running() else None,
                    "status": _jload(POLICY_STATUS_FILE) if running() and RUN_POLICY["kind"] != "odc" else None,
                    "last_exit": last, "no_imu": policy_no_imu()})


def policy_no_imu():
    return bool((_jload(POLICY_OPTS, {}) or {}).get("no_imu"))


@app.post("/api/policies/imu")
def policies_imu():
    """Run trained policies without the IMU (level, still body fed to the policy). Saved for later runs
    and switched live (blended over 1 s by the runner) when a trained policy is running."""
    b = request.get_json(silent=True) or {}
    off = bool(b.get("no_imu"))
    tmp = POLICY_OPTS + ".tmp"
    with open(tmp, "w") as f:
        json.dump({"no_imu": off, "timestamp": time.time()}, f)
        f.flush()
        os.fsync(f.fileno())
    os.replace(tmp, POLICY_OPTS)
    live = False
    if running() and RUN_POLICY["kind"] != "odc":
        tune = _jload(POLICY_TUNE_FILE)
        if isinstance(tune, dict):
            tune["no_imu"] = off
            with open(POLICY_TUNE_FILE + ".tmp", "w") as f:
                json.dump(tune, f)
            os.replace(POLICY_TUNE_FILE + ".tmp", POLICY_TUNE_FILE)
            live = True
    return jsonify({"ok": True, "no_imu": off, "live": live})


@app.post("/api/policies/select")
def policies_select():
    b = request.get_json(silent=True) or {}
    pid = b.get("id")
    if pid not in [p["id"] for p in policy_list()]:
        return jsonify({"error": "unknown policy %s" % pid}), 400
    tmp = POLICY_SELECT + ".tmp"
    with open(tmp, "w") as f:
        json.dump({"id": pid, "timestamp": time.time()}, f)
        f.flush()
        os.fsync(f.fileno())
    os.replace(tmp, POLICY_SELECT)
    return jsonify({"ok": True, "selected": pid, "running": RUN_POLICY["id"] if running() else None})


@app.post("/api/policies/jump")
def policies_jump():
    if not running() or RUN_POLICY["kind"] != "jump":
        return jsonify({"error": "start a jump policy first"}), 409
    with open(POLICY_JUMP_FILE, "w") as f:
        json.dump({"timestamp": time.time()}, f)
    return jsonify({"ok": True})


def bundle_cmd(name):
    """Command line (and the tune it starts with) for a ~/puppet_policy bundle."""
    import math
    d = os.path.join(POLICY_ROOT, name)
    other = _jload(os.path.join(POLICY_ROOT, "dashboard.json"), {}) or {}
    tune = dict((other.get("tune") or {}).get(name) or _jload(os.path.join(d, "odc_tune.json"), {}) or {})   # the TNKR runtime's tuning, else the bundle's own
    kp = int(tune.get("kp") or walk_kp(load_cfg()))
    tune.update(policy=name, kp=kp)
    tune.setdefault("imu_level", None)   # as the other runtime ran them (its IMU zero is off)
    tune["no_imu"] = policy_no_imu()
    head = other.get("head") or {}
    with open(POLICY_TUNE_FILE, "w") as f:
        json.dump(tune, f)
    if head.get("lo") and head.get("hi"):
        with open(POLICY_HEAD_FILE, "w") as f:   # degrees there, radians here
            json.dump({"lo": [math.radians(x) for x in head["lo"]], "hi": [math.radians(x) for x in head["hi"]],
                       "speed": head.get("speed", 180.0), "accel": head.get("accel", 720.0)}, f)
    else:
        try:
            os.remove(POLICY_HEAD_FILE)
        except OSError:
            pass
    return [PY, os.path.join(HERE, "policy_runner.py"), "--policy_dir", d, "--kp", str(kp),
            "--duck_config_path", CONFIG], kp


def tail(n=40):
    try:
        with open(LOG, "rb") as f:
            f.seek(0, 2)
            f.seek(max(0, f.tell() - 8000))
            return f.read().decode(errors="replace").splitlines()[-n:]
    except OSError:
        return []


@app.get("/api/status")
def status():
    port, holders = port_holders()
    cfg_ok = os.path.exists(CONFIG)
    calibrated, imu_level, bal = False, None, {}
    try:
        cfg = json.load(open(CONFIG))
        calibrated, imu_level = "servo_ids" in cfg, cfg.get("imu_level")
        bal = dict(trims_deg(cfg), imu_bias_deg=imu_bias_deg(cfg))
    except Exception:
        pass
    return jsonify({
        "standing": standing(), "stand": stand_status(), "stand_pid": stand_proc.pid if standing() else None,
        "walking": running(), "pid": proc.pid if running() else None,
        "policy": RUN_POLICY["id"] if running() else None, "policy_kind": RUN_POLICY["kind"] if running() else None,
        "selected_policy": selected_policy(),
        "exit_code": None if proc is None or running() else proc.returncode,
        "uptime": round(time.time() - started_at, 1) if running() else 0,
        "port": port, "holders": holders, "models": models(), "config": CONFIG,
        "config_ok": cfg_ok, "calibrated_by_wizard": calibrated, "imu_level": imu_level, "balance": bal, "cmd": last_cmd, "log": tail(),
    })


@app.post("/api/start")
def start():
    global proc, started_at
    body = request.get_json(silent=True) or {}
    pid = body.get("policy") or ("walk:" + body["model"] if body.get("model") else selected_policy())
    if pid not in [p["id"] for p in policy_list()]:
        return jsonify({"error": "unknown policy %s" % pid}), 400
    bundle = not pid.startswith("walk:")
    model = None if bundle else pid[5:]
    with lock:
        if running():
            return jsonify({"error": "already walking"}), 409
        if standing():
            stop_stand(handover=True)   # servos keep holding the crouch; the walk takes over from there
        port, holders = port_holders()
        if port is None:
            return jsonify({"error": "no servo board found"}), 409
        if holders:
            return jsonify({"error": "servo board is in use by: " + "; ".join(h["cmd"] for h in holders)
                            + "  (old runtime: sudo systemctl stop tnkr-robot; wizard: press E-STOP, then stop it)"}), 409
        write_cmd(0.0, 0.0, 0.0)
        for f in ("/dev/shm/odc_walk_offsets.json",   # an unsaved ankle trim lives for one walk only
                  "/dev/shm/odc_walk_pause.json"):     # a new walk never starts frozen
            try:
                os.remove(f)
            except OSError:
                pass
        env = dict(os.environ, DUCK_CONFIG=CONFIG, PYTHONUNBUFFERED="1")
        if bundle:
            argv, kp = bundle_cmd(pid)
            what = "policy=%s" % pid
        else:
            kp = walk_kp(load_cfg())
            argv = [PY, "v2_rl_walk_mujoco.py", "--onnx_model_path", model, "--remote", "--duck_config_path", CONFIG,
                    "-p", str(kp)]
            what = "model=%s" % model
        log = open(LOG, "ab")
        log.write(("\n===== walk start %s %s config=%s kp=%d\n" % (time.ctime(), what, CONFIG, kp)).encode())
        log.flush()
        proc = subprocess.Popen(argv, cwd=SCRIPTS, env=env, stdout=log, stderr=subprocess.STDOUT,
                                start_new_session=True)
        started_at = time.time()
        RUN_KP["kp"] = kp
        RUN_POLICY.update(id=pid, kind=run_policy_kind(pid))
    return jsonify({"ok": True, "pid": proc.pid, "kp": kp, "policy": pid})


def run_policy_kind(pid):
    if pid.startswith("walk:"):
        return "odc"
    return next((p["kind"] for p in policy_list() if p["id"] == pid), "puppet")


@app.post("/api/stop")
def stop():
    global proc
    with lock:
        try:
            write_cmd(0.0, 0.0, 0.0)
        except OSError:
            pass
        was_standing = standing()
        if was_standing:
            stop_stand(handover=False)
        if not running():
            return jsonify({"ok": True, "was_running": False, "was_standing": was_standing})
        proc.send_signal(signal.SIGTERM)   # the walk's finally-block runs its cleanup
        try:
            proc.wait(timeout=6)
        except subprocess.TimeoutExpired:
            proc.kill()
            proc.wait(timeout=3)
        return jsonify({"ok": True, "was_running": True, "exit_code": proc.returncode})


# --------------------------------------------------------------------- stand --
# stand.py eases the legs into the walk's crouch and holds them, streaming the IMU to STAND_FILE.
STAND_FILE = "/dev/shm/odc_stand.json"
STAND_LOG = os.path.join(HERE, "stand.log")
stand_proc = None


def standing():
    return stand_proc is not None and stand_proc.poll() is None


def stand_status():
    if stand_proc is None:
        return None
    try:
        d = json.load(open(STAND_FILE))
    except Exception:
        d = {"phase": "starting"}
    if not standing():
        d["exited"] = stand_proc.returncode
        if d.get("phase") in ("starting", "easing", "holding"):
            d["phase"] = "exited"
            try:
                d["error"] = d.get("error") or (open(STAND_LOG, errors="replace").read().strip().splitlines() or ["?"])[-1]
            except OSError:
                pass
    else:
        d["age"] = round(time.time() - d.get("t", 0), 1)
    return d


def stop_stand(handover=False):
    """handover: leave the servos holding (the walk takes over); else ease off and release."""
    if not standing():
        return
    stand_proc.send_signal(signal.SIGUSR1 if handover else signal.SIGTERM)
    try:
        stand_proc.wait(timeout=6)
    except subprocess.TimeoutExpired:
        stand_proc.kill()
        stand_proc.wait(timeout=3)


@app.post("/api/stand/start")
def stand_start():
    global stand_proc
    with lock:
        if running():
            return jsonify({"error": "the walk is running: STOP it first"}), 409
        if standing():
            return jsonify({"ok": True, "already": True})
        port, holders = port_holders()
        if port is None:
            return jsonify({"error": "no servo board found"}), 409
        if holders:
            return jsonify({"error": "servo board is in use by: " + "; ".join(h["cmd"] for h in holders)}), 409
        try:
            os.remove(STAND_FILE)
        except OSError:
            pass
        env = dict(os.environ, DUCK_CONFIG=CONFIG, PYTHONUNBUFFERED="1")
        stand_proc = subprocess.Popen([PY, os.path.join(HERE, "stand.py")], cwd=SCRIPTS, env=env,
                                      stdout=open(STAND_LOG, "w"), stderr=subprocess.STDOUT, start_new_session=True)
    return jsonify({"ok": True, "pid": stand_proc.pid})


@app.post("/api/stand/stop")
def stand_stop():
    with lock:
        stop_stand(handover=False)
    return jsonify({"ok": True, "stand": stand_status()})


@app.post("/api/cmd")
def cmd():
    b = request.get_json(silent=True) or {}

    def clamp(k):
        v = float(b.get(k, 0.0) or 0.0)
        return max(-LIMITS[k], min(LIMITS[k], v))

    write_cmd(clamp("vx"), clamp("vy"), clamp("wz"))
    return jsonify({"ok": True, "cmd": last_cmd})


# ------------------------------------------------------------------- balance --
# Two live knobs against falling forward, both picked up by a running walk:
#  ankle_back_deg: both ankles trimmed toes-down by this much (walk_offsets file, which the walk
#                  slews toward at 0.25 rad/s). Physically moves the body back over the feet.
#                  "Save" writes it into joints_offsets; the walk clears the file at start/stop.
#  imu_bias_deg:   imu_level's gravity direction tilted so that a level duck reads this many degrees
#                  nose-DOWN to the policy, which then leans/steps back. Stored in the config
#                  (imu_level.g, with the measured zero kept as g0); the walk reloads it live.
TRIM_FILE = "/dev/shm/odc_walk_offsets.json"
# Live leans: key -> ({joint: direction}, limit deg). A lean of d deg moves each joint's model angle by
# direction*d, through its offset: off' = off + direction * sign * d. Directions follow the stand pose in
# rustypot_position_hwi.init_pos: hip pitches are mirrored (left -0.63, right +0.635 rad in the crouch),
# knees and ankles are not (knees +1.37, ankles -0.79).
#   ankle_back_deg  + tips both ankles toes-down (model angle lowered)
#   neck_back_deg   + tilts the neck back (checked on the 3D model)
#   hip_pitch_deg   + flexes both hips further, the way the crouch already bends them (trunk tips forward)
#   knee_bend_deg   + bends both knees further, the way the crouch already bends them (duck sits lower)
TRIM_GROUPS = {
    "ankle_back_deg": ({"left_ankle": -1, "right_ankle": -1}, 10.0),
    "neck_back_deg": ({"neck_pitch": 1}, 15.0),
    "hip_pitch_deg": ({"left_hip_pitch": -1, "right_hip_pitch": 1}, 10.0),
    "knee_bend_deg": ({"left_knee": 1, "right_knee": 1}, 10.0),
}
TRIMMED = tuple(j for joints, _ in TRIM_GROUPS.values() for j in joints)   # all kept together in TRIM_FILE
LIM_BIAS = 10.0
bal_lock = threading.Lock()
cfg_backed_up = {"done": False}


def load_cfg():
    return json.load(open(CONFIG))


def save_cfg(cfg, tag):
    if not cfg_backed_up["done"]:   # one backup per server run, not one per slider nudge
        with open("%s.bak-%s-%s" % (CONFIG, tag, time.strftime("%Y%m%d-%H%M%S")), "w") as f:
            json.dump(load_cfg(), f, indent=4)
        cfg_backed_up["done"] = True
    tmp = CONFIG + ".bal.tmp"
    with open(tmp, "w") as f:
        json.dump(cfg, f, indent=4)
    os.replace(tmp, CONFIG)


def trim_deg(cfg, key, live=None):
    """Current live lean for one TRIM_GROUPS key (deg), from the trim file against the saved offsets."""
    import math
    if live is None:
        try:
            live = json.load(open(TRIM_FILE)).get("offsets", {})
        except (OSError, ValueError):
            return 0.0
    vals = []
    for j, dirn in TRIM_GROUPS[key][0].items():
        if j in live:
            s = int(cfg["joints_signs"].get(j, 1))
            vals.append(math.degrees((float(live[j]) - cfg["joints_offsets"][j]) / (s * dirn)))
    return round(sum(vals) / len(vals), 2) if vals else 0.0


def trims_deg(cfg):
    try:
        live = json.load(open(TRIM_FILE)).get("offsets", {})
    except (OSError, ValueError):
        live = {}
    return {k: trim_deg(cfg, k, live) for k in TRIM_GROUPS}



def write_trims(cfg, updates):
    """Publish live trims for the balance joints. Every trimmed joint is always written (the ones not
    being changed keep their current live value, or the saved offset), so moving one lean never
    resets another."""
    try:
        live = json.load(open(TRIM_FILE)).get("offsets", {})
    except (OSError, ValueError):
        live = {}
    offs = {j: float(live.get(j, cfg["joints_offsets"][j])) for j in TRIMMED}
    offs.update(updates)
    tmp = TRIM_FILE + ".tmp"
    with open(tmp, "w") as f:
        json.dump({"timestamp": time.time(), "offsets": offs}, f)
    os.replace(tmp, TRIM_FILE)


def imu_bias_deg(cfg):
    z = cfg.get("imu_level") or {}
    return float(z.get("pitch_bias_deg", 0.0) or 0.0)


def rot_y(v, deg):
    import math
    a = math.radians(deg)
    x, y, z = v
    return [x * math.cos(a) + z * math.sin(a), y, -x * math.sin(a) + z * math.cos(a)]


@app.post("/api/balance")
def balance():
    import math
    b = request.get_json(silent=True) or {}
    with bal_lock:
        cfg = load_cfg()
        out = {}
        for key, (joints, lim) in TRIM_GROUPS.items():
            if key not in b:
                continue
            d = max(-lim, min(lim, float(b[key])))
            offs = {}
            for j, dirn in joints.items():
                s = int(cfg["joints_signs"].get(j, 1))
                # model angle moved by dirn*d: raw = s*(q + dirn*d) + off  ->  off' = off + dirn*s*d
                offs[j] = cfg["joints_offsets"][j] + dirn * s * math.radians(d)
            write_trims(cfg, offs)
            out[key] = d
        if "imu_bias_deg" in b:
            z = cfg.get("imu_level")
            if not z or len(z.get("g", [])) != 3:
                return jsonify({"error": "set the IMU level (zero) first; the bias is applied on top of it"}), 409
            d = max(-LIM_BIAS, min(LIM_BIAS, float(b["imu_bias_deg"])))
            g0 = z.get("g0") or z["g"]
            g = rot_y(g0, d)   # level duck then reads d deg nose-down
            n = math.sqrt(sum(x * x for x in g))
            z = dict(z, g0=g0, g=[round(x / n, 5) for x in g], pitch_bias_deg=round(d, 2))
            cfg["imu_level"] = z
            save_cfg(cfg, "balance")
            out["imu_bias_deg"] = d
    return jsonify(dict(out, ok=True))


# IMU sensitivity: the gain on what the walking policy sees from the IMU (duck_config.json "imu_sensitivity",
# see mini_bdx_runtime.duck_config.ImuSensitivity). The walk re-reads the config live, so changes apply mid-walk.
SENS_RANGES = {"gyro_scale": (1.0, 0.25, 2.0), "tilt_scale": (1.0, 0.25, 2.0),
               "tilt_boost_deg": (0.0, 0.0, 40.0), "tilt_boost_knee_deg": (10.0, 2.0, 45.0)}
SENS_PRESETS = {
    "stock":  {"enabled": False},
    "gentle": {"enabled": True, "gyro_scale": 1.15, "tilt_scale": 1.0, "tilt_boost_deg": 3.0, "tilt_boost_knee_deg": 10.0},
    "medium": {"enabled": True, "gyro_scale": 1.3, "tilt_scale": 1.0, "tilt_boost_deg": 6.0, "tilt_boost_knee_deg": 8.0},
    "strong": {"enabled": True, "gyro_scale": 1.5, "tilt_scale": 1.1, "tilt_boost_deg": 10.0, "tilt_boost_knee_deg": 6.0},
}


def sens_view(cfg):
    s = dict(cfg.get("imu_sensitivity") or {})
    out = {"enabled": bool(s.get("enabled")), "mode": "manual"}
    for k, (neutral, lo, hi) in SENS_RANGES.items():
        try:
            out[k] = min(hi, max(lo, float(s.get(k, neutral))))
        except (TypeError, ValueError):
            out[k] = neutral
    return out


@app.get("/api/imu_sens")
def imu_sens_get():
    return jsonify(dict(sens_view(load_cfg()), ranges=SENS_RANGES, presets=SENS_PRESETS))


@app.post("/api/imu_sens")
def imu_sens_set():
    b = request.get_json(silent=True) or {}
    with bal_lock:
        cfg = load_cfg()
        s = sens_view(cfg)
        if b.get("preset") in SENS_PRESETS:
            s.update(SENS_PRESETS[b["preset"]])
        if "enabled" in b:
            s["enabled"] = bool(b["enabled"])
        for k, (neutral, lo, hi) in SENS_RANGES.items():
            if k in b:
                s[k] = min(hi, max(lo, float(b[k])))
        cfg["imu_sensitivity"] = s
        save_cfg(cfg, "imusens")
    return jsonify(dict(sens_view(cfg), ok=True))


# Leg servo stiffness: the STS3215 P gain the walk writes to the 10 leg servos at start (v2_rl_walk_mujoco
# -p; the head always gets 8). Stock is 30. Higher follows the policy's corrections faster (a quicker
# catching step) but moves further from how the policy was trained, which can show as jitter.
KP_STOCK, KP_MIN, KP_MAX = 30, 20, 48


def walk_kp(cfg):
    try:
        return int(min(KP_MAX, max(KP_MIN, int(cfg.get("walk_kp", KP_STOCK)))))
    except (TypeError, ValueError):
        return KP_STOCK


@app.get("/api/walk/kp")
def walk_kp_get():
    return jsonify({"kp": walk_kp(load_cfg()), "stock": KP_STOCK, "min": KP_MIN, "max": KP_MAX,
                    "running_kp": RUN_KP["kp"] if running() else None})


@app.post("/api/walk/kp")
def walk_kp_set():
    b = request.get_json(silent=True) or {}
    with bal_lock:
        cfg = load_cfg()
        cfg["walk_kp"] = int(min(KP_MAX, max(KP_MIN, int(b.get("kp", KP_STOCK)))))
        save_cfg(cfg, "kp")
    return jsonify({"ok": True, "kp": cfg["walk_kp"], "running_kp": RUN_KP["kp"] if running() else None})


@app.post("/api/balance/save_ankles")
def balance_save_ankles():
    """Make the live leans (ankle, neck, hip pitch, knee) permanent in joints_offsets (backup first)."""
    with bal_lock:
        cfg = load_cfg()
        try:
            live = json.load(open(TRIM_FILE)).get("offsets", {})
        except (OSError, ValueError):
            return jsonify({"error": "no live lean to save: start a walk and set it first"}), 409
        with open("%s.bak-ankletrim-%s" % (CONFIG, time.strftime("%Y%m%d-%H%M%S")), "w") as f:
            json.dump(cfg, f, indent=4)
        for j in TRIMMED:
            if j in live:
                cfg["joints_offsets"][j] = round(float(live[j]), 4)
        tmp = CONFIG + ".bal.tmp"
        with open(tmp, "w") as f:
            json.dump(cfg, f, indent=4)
        os.replace(tmp, CONFIG)
        # the trim file stays: it now equals the saved offsets (0 deg), so a running walk holds still
    return jsonify({"ok": True, "joints_offsets": {j: cfg["joints_offsets"][j] for j in TRIMMED}})


# ------------------------------------------------------------------ IMU level --
# The walk rotates every IMU reading by "imu_level" in DUCK_CONFIG (v2_rl_walk_mujoco._load_imu_level):
# {"g": gravity direction measured with the duck level}. Same format and checks as the head-puppet
# dashboard's Zero button, written to the ODC config instead of ~/duck_config.json. The walk reloads
# the config when its file changes, so a new zero is picked up even by a running walk.
imu_lock = threading.Lock()


def imu_sample(n=25):
    if standing():   # the stand process owns the IMU: use its live stream
        s = stand_status() or {}
        if s.get("phase") != "holding" or s.get("age", 99) > 1.0 or not s.get("raw"):
            raise ValueError("the stand is not holding yet (%s)" % s.get("phase"))
        d = dict(s["raw"], accel=s["accel"], spread=s["spread"], norm=s["norm"], n=s["n"],
                 corrected=s.get("corrected"), source="stand")
        return d
    with imu_lock:
        if running():
            raise ValueError("Stop the walk first: the IMU is read with the walk stopped")
        env = dict(os.environ, DUCK_CONFIG=CONFIG, PYTHONUNBUFFERED="1")
        r = subprocess.run([PY, os.path.join(HERE, "imu_sample.py"), str(n)], cwd=SCRIPTS, env=env,
                           capture_output=True, text=True, timeout=30)
        line = next((l for l in reversed(r.stdout.splitlines()) if l.startswith("{")), None)
        if not line:
            raise ValueError("IMU read failed: " + (r.stderr.strip().splitlines() or ["no output"])[-1])
        d = json.loads(line)
        if d.get("error"):
            raise ValueError(d["error"])
        return d


def write_config_key(key, value):
    cfg = json.load(open(CONFIG))
    backup = "%s.bak-imulevel-%s" % (CONFIG, time.strftime("%Y%m%d-%H%M%S"))
    with open(backup, "w") as f:
        json.dump(cfg, f, indent=4)
    cfg[key] = value
    tmp = CONFIG + ".tmp"
    with open(tmp, "w") as f:
        json.dump(cfg, f, indent=4)
    os.replace(tmp, CONFIG)
    return backup


@app.get("/api/imu")
def imu_read():
    try:
        return jsonify(imu_sample())
    except Exception as e:
        return jsonify({"error": str(e)}), 409


@app.post("/api/imu/zero")
def imu_zero():
    import math
    try:
        d = imu_sample(40)
        if d["spread"] > 0.35:
            raise ValueError("the duck moved while measuring (spread %.2f m/s²): hold it still" % d["spread"])
        if not 8.8 < d["norm"] < 10.8:
            raise ValueError("accelerometer reads %.1f m/s² instead of ~9.8: IMU not working right" % d["norm"])
        mean, norm = d["accel"], d["norm"]
        g = [-x / norm for x in mean]
        tilt = math.degrees(math.acos(max(-1.0, min(1.0, -g[2]))))
        if tilt > 12.0:
            raise ValueError("reads %.0f° from upright: more than a mounting tilt. Hold the duck level, "
                             "or check imu_upside_down / imu_reversed" % tilt)
        z = {"g": [round(x, 5) for x in g], "tilt_deg": round(tilt, 2),
             "pitch_deg": round(math.degrees(math.asin(max(-1.0, min(1.0, g[0])))), 2),
             "roll_deg": round(math.degrees(math.asin(max(-1.0, min(1.0, -g[1])))), 2),
             "timestamp": time.time(), "source": "odc walk page"}
        backup = write_config_key("imu_level", z)
        return jsonify({"imu_level": z, "backup": backup, "before": d})
    except Exception as e:
        return jsonify({"error": str(e)}), 409


@app.post("/api/imu/clear")
def imu_clear():
    try:
        backup = write_config_key("imu_level", None)
        return jsonify({"imu_level": None, "backup": backup})
    except Exception as e:
        return jsonify({"error": str(e)}), 409


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--port", type=int, default=5003)
    ap.add_argument("--host", default="::")   # IPv6 + IPv4: Windows resolves openduck.local to IPv6 first
    ap.add_argument("--https-port", type=int, default=5443)   # the phone's camera and gamepad need https
    a = ap.parse_args()
    import logging
    import sys
    from werkzeug.serving import make_server
    import odc_dash
    odc_dash.init(sys.modules[__name__])
    logging.getLogger("werkzeug").setLevel(logging.WARNING)
    if a.https_port:
        try:
            srv = make_server(a.host, a.https_port, app, threaded=True, ssl_context=odc_dash.https_context(HERE))
            threading.Thread(target=srv.serve_forever, daemon=True, name="https").start()
            print("TNKR duck dashboard on https://<duck>.local:%d/" % a.https_port)
        except Exception as e:   # https is a convenience; http keeps working without it
            print("https disabled:", e)
    print("ODC walk controller on :%d  runtime=%s  config=%s" % (a.port, RUNTIME, CONFIG))
    app.run(host=a.host, port=a.port, threaded=True, use_reloader=False)
