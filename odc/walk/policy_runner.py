#!/usr/bin/env python3
"""Run a head-puppet balance policy (Isaac Lab export) on the duck: the ODC copy.

Same as Open_Duck_Mini_Runtime/scripts/puppet_policy_runner.py, but on the separate ODC runtime:
/dev/shm/odc_* files, ~/odc/duck_config.json (--duck_config_path), runs saved to ~/odc/policy_runs,
and walking enabled from the start (the ODC dashboard has no separate "Enable walking" switch).
Started by walk_server.py POST /api/start {"policy": "<name under ~/puppet_policy>"}.

Each policy lives in its own folder under ~/puppet_policy/<name>/:

    policy.onnx             the network
    duck_puppet_policy.py   its own runtime (class PuppetPolicy, JOINT_ORDER, HOME, ...),
                            shipped with the policy so a changed observation layout
                            comes with the code that builds it
    manifest.json           optional; when present the ONNX sha256 is checked against it

The TNKR server starts this script for POST /api/walk/start {"mode": "policy",
"policy": "<name>"} in place of v2_rl_walk_mujoco.py, after releasing the servo
bus and the IMU. It shares the walk's plumbing, so the dashboard works unchanged:

    head commands   /dev/shm/odc_remote_commands.json  (commands[3:7], rad; zeroed
                    after 2 s without an update, eased by a speed/accel limiter)
    pause           walk_pause (Freeze on the dashboard): hold the last targets
    joint trim      walk_offsets (the dashboard's Joints tab), ramped in
    telemetry       walk_telemetry (what /api/state shows while running)
    force feet      /dev/shm/odc_policy_mode.json "force_feet" (default off: real
                    foot switches; on = fake contacts from the gait clock)

    walk / jump     commands[0:3] = velocity (walk policies, only while "Enable walking"
                    is on, ramped and clipped to the trained range); each write to
                    /dev/shm/odc_policy_jump.json = one jump (jump policies)
    sim2real        /dev/shm/odc_policy_tune.json (dashboard Sim2Real tab, live): leg
                    amplitude, smoothing, soft start, leg kp/kd, gait period, IMU level

Every run is recorded to ~/puppet_runs/<stamp>_<policy>.npz with a .json summary
and score (saved after the motors are off).

Safety: head targets are limited to the range set on the dashboard's Policies
tab (/dev/shm/odc_policy_head.json, live; default yaw +/-90 deg), never past the
policy's trained range, leg targets to HOME +/- 1.2 rad; a NaN action holds
the last targets; tilting past the policy's trained fall angle (60 deg if the
manifest gives none) for 0.3 s counts as a fall and the script exits (code 3)
so the duck goes limp.

    python puppet_policy_runner.py --policy_dir ~/puppet_policy/<name>
    python puppet_policy_runner.py --policy_dir ~/puppet_policy/<name> --check   # no hardware
"""
import argparse
import hashlib
import importlib.util
import json
import math
import os
import signal
import sys
import time

import numpy as np

HOME_DIR = os.path.expanduser("~")
DEFAULT_CONFIG = os.path.expanduser(os.environ.get("DUCK_CONFIG", "~/odc/duck_config.json"))
COMMAND_FILE = "/dev/shm/odc_remote_commands.json"
MODE_FILE = "/dev/shm/odc_policy_mode.json"
STATUS_FILE = "/dev/shm/odc_policy_status.json"
LAST_EXIT_FILE = "/dev/shm/odc_policy_last_exit.json"

HEAD_FILE = "/dev/shm/odc_policy_head.json"   # live head range + speed from the dashboard
JUMP_FILE = "/dev/shm/odc_policy_jump.json"   # each new write = one jump (jump policies)
TUNE_FILE = "/dev/shm/odc_policy_tune.json"   # sim2real settings from the dashboard, applied live
RUNS_DIR = os.path.join(os.path.expanduser("~"), "odc", "policy_runs")   # one recording + summary per run
RUNS_KEEP = 200
RECORD_MAX_S = 600         # record at most the first 10 min of a run

# Sim2real settings (dashboard Sim2Real tab). amplitude scales leg motion around the
# stand pose; smoothing low-passes leg targets; soft_start ramps leg motion in from
# SOFT_START_FROM after every (re)start; kp/kd are the leg servo gains; gait_period is
# the step clock (stepping policies, within the trained range); imu_level is the
# gravity vector measured with the duck held level (None = no correction). no_imu feeds the policy a
# level, still body (gravity straight down, zero gyro) in place of the IMU; the real IMU still drives
# fall detection and the logs' acc_grav / quat.
TUNE_DEFAULT = {"amplitude": 1.0, "smoothing": 0.0, "soft_start_s": 2.0, "kp": 30, "kd": 0,
                "max_leg_speed": 10.0, "gait_period": None, "imu_level": None, "no_imu": False}
TUNE_LIMITS = {"amplitude": (0.2, 1.5), "smoothing": (0.0, 0.8), "soft_start_s": (0.0, 10.0),
               "kp": (10, 40), "kd": (0, 32), "max_leg_speed": (1.0, 10.0)}
LEG_SPEED_OFF = 10.0       # rad/s: at the top of the slider the leg speed limit is off

# Power guard: the Pi's own 5 V rail (PMIC EXT5V) sags when the servos draw hard
# on a shared supply; below ~4.6 V the Pi resets. When it dips under SAG_V the
# leg motion is scaled down quickly, and it recovers slowly once above OK_V.
# This duck idles at ~4.65 V and has run through dips to 4.50 V without resetting
# (Dec 9 runs), so the guard only steps in below that.
GUARD_SAG_V = 4.50
GUARD_OK_V = 4.56
GUARD_FLOOR = 0.3          # never scale leg motion below this
GUARD_DROP = 0.15          # per low reading (20 Hz)
GUARD_RECOVER = 0.02       # per good reading (full recovery from 0.3 in ~1.8 s)
SOFT_START_FROM = 0.3
AMP_RATE = 1.0             # amplitude units per second (changes ramp, never step)
IMU_LEVEL_MAX_DEG = 12.0   # a "level" reading further off than this is refused
NO_IMU_RATE = 1.0          # per second: switching the IMU off or on blends over 1 s, never steps
LEVEL_GRAVITY = np.array([0.0, 0.0, -1.0], dtype=np.float32)

# Default head range, rad (neck_pitch, head_pitch, head_yaw, head_roll), used until the
# dashboard sends one; always intersected with the policy's own trained range.
HEAD_SAFE_LO = np.array([-0.34, -0.75, -1.57, -0.5], dtype=np.float32)
HEAD_SAFE_HI = np.array([1.1, 0.3, 1.57, 0.5], dtype=np.float32)
HEAD_SPEED_DPS = 180.0
HEAD_ACCEL_DPS2 = 720.0
LEG_TARGET_SPAN = 1.2      # rad either side of HOME
FALL_TILT_DEG = 60.0
FALL_HOLD_S = 0.3
COMMAND_STALE_S = 2.0
HOME_TOLERANCE = 0.05      # rad: policy HOME vs the HWI stand pose


def _write_json(path, data):
    tmp = path + ".tmp"
    with open(tmp, "w") as f:
        json.dump(data, f)
    os.replace(tmp, path)


def _sha256(path):
    h = hashlib.sha256()
    with open(path, "rb") as f:
        for chunk in iter(lambda: f.read(1 << 20), b""):
            h.update(chunk)
    return h.hexdigest()


def load_policy_dir(policy_dir):
    """Import the policy's own runtime and check the ONNX. Returns (module, manifest)."""
    policy_dir = os.path.abspath(os.path.expanduser(policy_dir))
    onnx = os.path.join(policy_dir, "policy.onnx")
    runtime = os.path.join(policy_dir, "duck_puppet_policy.py")
    for p in (onnx, runtime):
        if not os.path.isfile(p):
            raise SystemExit(f"[POLICY] missing {p}")
    manifest = {}
    mpath = os.path.join(policy_dir, "manifest.json")
    if os.path.isfile(mpath):
        with open(mpath) as f:
            manifest = json.load(f)
        want = (manifest.get("onnx") or {}).get("sha256")
        if want and _sha256(onnx) != want:
            raise SystemExit("[POLICY] policy.onnx does not match manifest sha256 (corrupt download?)")
    spec = importlib.util.spec_from_file_location("duck_puppet_policy_runtime", runtime)
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    for attr in ("PuppetPolicy", "JOINT_ORDER", "HOME", "HEAD_IDX"):
        if not hasattr(mod, attr):
            raise SystemExit(f"[POLICY] {runtime} has no {attr}")
    return mod, manifest, onnx


def check_compat(mod, joint_names, init_pos):
    """The policy must use the robot's joint order and stand pose."""
    if list(mod.JOINT_ORDER) != list(joint_names):
        raise SystemExit(f"[POLICY] joint order differs from the robot:\n  policy {list(mod.JOINT_ORDER)}\n  robot  {list(joint_names)}")
    home = np.asarray(mod.HOME, dtype=np.float32)
    robot = np.array([init_pos[n] for n in joint_names], dtype=np.float32)
    worst = float(np.max(np.abs(home - robot)))
    if worst > HOME_TOLERANCE:
        j = joint_names[int(np.argmax(np.abs(home - robot)))]
        raise SystemExit(f"[POLICY] home pose differs from the robot's stand pose by {worst:.3f} rad at {j}")


class _ClipSession:
    """Wraps the ONNX session so the policy's actions are clipped as in training (rsl_rl
    clip_actions). The clipped action is also what the policy sees as last_action next step,
    exactly as in sim, so an out-of-range output can't feed back on itself and run away."""

    def __init__(self, inner, clip):
        self._inner, self.clip = inner, float(clip)

    def run(self, *a, **k):
        out = self._inner.run(*a, **k)
        out[0] = np.clip(out[0], -self.clip, self.clip)
        return out

    def __getattr__(self, name):
        return getattr(self._inner, name)


def apply_action_clip(policy, manifest):
    """Clip if the manifest says training did (robot_interface.clip_actions). Returns the clip or None."""
    clip = (manifest.get("robot_interface") or {}).get("clip_actions")
    if clip is None or not hasattr(policy, "session"):
        return None
    policy.session = _ClipSession(policy.session, clip)
    return float(clip)


def make_policy(mod, policy_dir, onnx):
    """Newer runtimes ship from_bundle(), which reads the head range, gait period, walk
    velocity range and jump window from manifest.json; older ones only PuppetPolicy(onnx)."""
    if hasattr(mod, "from_bundle"):
        try:
            return mod.from_bundle(os.path.abspath(os.path.expanduser(policy_dir)))
        except (KeyError, TypeError, ValueError, OSError) as e:
            print(f"[POLICY] from_bundle failed ({e}); loading with the runtime defaults")
    return mod.PuppetPolicy(onnx)


def trained_head_range(mod, policy):
    """The head range the policy was trained on: per policy when the runtime holds it."""
    if hasattr(policy, "head_lo") and hasattr(policy, "head_hi"):
        return np.asarray(policy.head_lo, np.float32), np.asarray(policy.head_hi, np.float32)
    if hasattr(mod, "HEAD_LO") and hasattr(mod, "HEAD_HI"):
        return np.asarray(mod.HEAD_LO, np.float32), np.asarray(mod.HEAD_HI, np.float32)
    return None


def capabilities(policy):
    return {"walk": bool(getattr(policy, "can_walk", False)), "jump": bool(getattr(policy, "can_jump", False)),
            "gait": bool(getattr(policy, "gait", False))}


def head_limits(trained, lo=None, hi=None):
    """Requested head range (default HEAD_SAFE_*) clipped to the policy's trained range."""
    lo = HEAD_SAFE_LO.copy() if lo is None else np.asarray(lo, np.float32)
    hi = HEAD_SAFE_HI.copy() if hi is None else np.asarray(hi, np.float32)
    if trained is not None:
        tlo, thi = trained
        lo, hi = np.clip(lo, tlo, thi), np.clip(hi, tlo, thi)
    lo = np.minimum(lo, 0.0)      # the range always contains centre
    hi = np.maximum(hi, 0.0)
    return lo.astype(np.float32), hi.astype(np.float32)


def gravity_from_quat(mod, q):
    if hasattr(mod, "gravity_from_quat"):
        return np.asarray(mod.gravity_from_quat(*q), dtype=np.float32)
    w, x, y, z = q
    return -np.array([2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)], dtype=np.float32)


def level_rotation(g_level):
    """Rotation that takes the gravity measured with the duck held level to (0, 0, -1).
    Applied to gravity and gyro, it removes a tilted IMU mounting."""
    g = np.asarray(g_level, np.float64)
    g = g / np.linalg.norm(g)
    t = np.array([0.0, 0.0, -1.0])
    v = np.cross(g, t)
    s, c = float(np.linalg.norm(v)), float(np.dot(g, t))
    if s < 1e-9:
        return np.eye(3, dtype=np.float32)
    k = v / s
    K = np.array([[0, -k[2], k[1]], [k[2], 0, -k[0]], [-k[1], k[0], 0]])
    a = math.atan2(s, c)
    return (np.eye(3) + math.sin(a) * K + (1 - math.cos(a)) * K @ K).astype(np.float32)


def _trained_settings(policy_dir):
    """The training config's actuator, delay and randomization settings (from env.yaml), for comparison."""
    import re
    try:
        with open(os.path.join(policy_dir, "env.yaml")) as f:
            t = f.read()
    except (OSError, TypeError):
        return None
    out = {}
    m = re.search(r"\n\s+stiffness: ([\d.]+)\n\s+damping: ([\d.]+)\n\s+armature: ([\d.]+)\n\s+friction: ([\d.]+)", t)
    if m:
        out["actuator"] = {"stiffness_nm_rad": float(m[1]), "damping": float(m[2]),
                           "armature": float(m[3]), "friction": float(m[4])}
    m = re.search(r"class_type: [\w.]+:(\w+Actuator)", t)
    if m:
        out["actuator"] = {**out.get("actuator", {}), "type": m[1]}
    lags = [int(x) for x in re.findall(r"delay_max_lag: (\d+)", t)]
    out["obs_delay_max_steps"] = max(lags) if lags else None
    m = re.search(r"\n  dt: ([\d.]+)", t)
    if m:
        out["physics_dt"] = float(m[1])
    m = re.search(r"\n  decimation: (\d+)", t)
    if m:
        out["decimation"] = int(m[1])
    for key, name in (("add_head_mass", "head_mass_add_kg"), ("add_trunk_mass", "trunk_mass_add_kg")):
        m = re.search(key + r":[\s\S]*?mass_distribution_params: !!python/tuple\n\s+- ([-\d.]+)\n\s+- ([-\d.]+)", t)
        if m:
            out[name] = [float(m[1]), float(m[2])]
    m = re.search(r"stiffness_distribution_params: !!python/tuple\n\s+- ([-\d.]+)\n\s+- ([-\d.]+)", t)
    if m:
        out["stiffness_scale"] = [float(m[1]), float(m[2])]
    m = re.search(r"damping_distribution_params: !!python/tuple\n\s+- ([-\d.]+)\n\s+- ([-\d.]+)", t)
    if m:
        out["damping_scale"] = [float(m[1]), float(m[2])]
    return out


class LevelImu:
    """Stand-in for a missing IMU (Run without IMU only): level and still, never a fresh sample."""
    def __init__(self):
        self._d = {"gyro": [0.0, 0.0, 0.0], "accelero": [0.0, 0.0, 9.81], "quaternion": [1.0, 0.0, 0.0, 0.0]}

    def get_data(self):
        return self._d


def clean_tune(d, gait_range=None, base=None):
    """Validate a tune dict (unknown keys dropped, numbers clamped)."""
    out = dict(base or TUNE_DEFAULT)
    for k, (lo, hi) in TUNE_LIMITS.items():
        if k in d and d[k] is not None:
            v = float(d[k])
            if math.isfinite(v):
                out[k] = min(max(v, lo), hi)
    out["kp"], out["kd"] = int(round(out["kp"])), int(round(out["kd"]))
    gp = d.get("gait_period")
    if gait_range and gp is not None and math.isfinite(float(gp)):
        out["gait_period"] = min(max(float(gp), gait_range[0]), gait_range[1])
    if "no_imu" in d:
        out["no_imu"] = bool(d["no_imu"])
    lvl = d.get("imu_level")
    out["imu_level"] = None
    if lvl is not None:
        g = np.asarray(lvl, np.float64)
        if g.shape == (3,) and np.all(np.isfinite(g)) and np.linalg.norm(g) > 0.5:
            g = g / np.linalg.norm(g)
            if math.degrees(math.acos(max(-1.0, min(1.0, -g[2])))) <= IMU_LEVEL_MAX_DEG:
                out["imu_level"] = [float(x) for x in g]
    return out


class PowerGuard:
    """Reads the Pi's 5 V rail at 20 Hz in a background thread and keeps a leg-motion
    factor in [GUARD_FLOOR, 1] that drops while the rail sags."""

    def __init__(self):
        import shutil
        import threading
        self.available = shutil.which("vcgencmd") is not None
        self.v = None
        self.vmin = None
        self.factor = 1.0
        self.sags = 0
        self._low = False
        self._stop = threading.Event()
        if self.available:
            threading.Thread(target=self._loop, daemon=True, name="power-guard").start()

    @staticmethod
    def read():
        import subprocess
        out = subprocess.run(["vcgencmd", "pmic_read_adc", "EXT5V_V"], capture_output=True,
                             text=True, timeout=1).stdout
        return float(out.split("=")[1].rstrip("Vv \n"))

    def _loop(self):
        fails = 0
        while not self._stop.is_set():
            try:
                v = self.read()
                fails = 0
            except Exception:
                fails += 1
                if fails > 20:
                    self.available = False
                    return
                time.sleep(0.05)
                continue
            self.v = v
            self.vmin = v if self.vmin is None else min(self.vmin, v)
            if v < GUARD_SAG_V:
                if not self._low:
                    self.sags += 1
                    print(f"[POLICY] 5V rail sagging ({v:.3f} V): scaling leg motion down")
                self._low = True
                self.factor = max(GUARD_FLOOR, self.factor - GUARD_DROP)
            else:
                self._low = False
                if v > GUARD_OK_V:
                    self.factor = min(1.0, self.factor + GUARD_RECOVER)
            time.sleep(0.05)

    def stop(self):
        self._stop.set()


SIM2REAL_SCHEMA = {
    "version": 2,
    "rate": "one row per 50 Hz control step; t = seconds since the run started",
    "joint_order": "joint_names (14): left leg 5, neck_pitch, head_pitch, head_yaw, head_roll, right leg 5",
    "units": "rad, rad/s, m/s; gravity = unit vector in the trunk frame after the IMU zero (z down = level)",
    "columns": {
        "pos": "measured joint angle (policy frame: sign * (raw - offset))",
        "target": "angle sent to the servos after Sim2Real shaping (amplitude, soft start, smoothing, speed cap)",
        "raw": "angle the policy asked for (HOME + action_scale * action), before shaping",
        "action": "raw ONNX output, 10 leg values in the policy's LEG_IDX order",
        "obs": "the exact observation vector fed to the ONNX (layout in meta.obs_layout, oldest -> newest history)",
        "vel": "joint velocity given to the policy (finite difference of pos)",
        "gyro": "body angular velocity given to the policy (after the IMU zero; zero while Run without IMU is on)",
        "gravity": "gravity given to the policy (fused quaternion, after the IMU zero; straight down while Run without IMU is on)",
        "acc_grav": "gravity from the accelerometer alone (after the IMU zero); differs from gravity during accelerations",
        "quat": "raw BNO055 quaternion w, x, y, z (before the IMU zero)",
        "imu_fresh": "1 = a new IMU sample arrived this step, 0 = the previous one was reused (stale / frozen IMU)",
        "phase": "gait clock phase 0..1 (0 for policies without one)",
        "timing": "[servo read ms, policy inference ms, servo write ms, interval since the previous step ms]",
        "limited": "number of leg targets clipped this step by the speed cap or the target span",
        "feet": "foot contact given to the policy", "switches": "real foot switches (-1 = not read)",
        "feet_forced": "1 = contacts faked from the gait clock",
        "amp": "effective amplitude (amplitude * soft start * power guard)", "ext5v": "Pi 5 V rail",
        "vel_cmd": "velocity command vx, vy, yaw rate", "head": "head targets",
        "loop_ms": "compute time of the step",
    },
}


def _xcorr_lag(a, b, max_k):
    """Steps by which b follows a (best correlation), and b's amplitude relative to a."""
    a = a - a.mean()
    b = b - b.mean()
    if a.std() < 1e-3 or len(a) < max_k + 10:
        return None, None
    c = [float(np.dot(a[: len(a) - k], b[k:])) for k in range(max_k + 1)]
    k = int(np.argmax(c))
    return k, float(b.std() / a.std())


def sim2real_metrics(d, hz, legs):
    """Numbers to compare with simulation; every value is per run."""
    out = {}
    n = len(d["t"])
    if n < 50:
        return out
    dt_ms = 1000.0 / hz
    names = [str(i) for i in range(d["pos"].shape[1])]
    lag, gain = {}, {}
    for i in np.flatnonzero(legs):
        k, g = _xcorr_lag(d["target"][:, i], d["pos"][:, i], 15)
        if k is not None:
            lag[names[i]], gain[names[i]] = round(k * dt_ms, 0), round(g, 2)
    if lag:
        out["servo_lag_ms"] = {"median": float(np.median(list(lag.values()))), "per_joint": lag}
        out["servo_gain"] = {"median": round(float(np.median(list(gain.values()))), 2), "per_joint": gain,
                             "note": "measured / commanded amplitude; 1.0 = the servo reaches every target"}
    err = d["target"][:-1][:, legs] - d["pos"][1:][:, legs]
    out["tracking_err_deg"] = {"mean": round(float(np.degrees(np.abs(err).mean())), 2),
                               "p95": round(float(np.degrees(np.percentile(np.abs(err), 95))), 2)}
    if "imu_fresh" in d:
        f = d["imu_fresh"][:, 0]
        out["imu_stale_pct"] = round(float((f < 0.5).mean() * 100), 1)
    gz = np.all(np.abs(d["gyro"]) < 1e-6, axis=1)
    out["gyro_exact_zero_pct"] = round(float(gz.mean() * 100), 1)
    if "timing" in d:
        tm = d["timing"]
        iv = tm[1:, 3]
        out["timing_ms"] = {"servo_read_mean": round(float(tm[:, 0].mean()), 2),
                            "inference_mean": round(float(tm[:, 1].mean()), 3),
                            "servo_write_mean": round(float(tm[:, 2].mean()), 2),
                            "interval_mean": round(float(iv.mean()), 2),
                            "interval_p95": round(float(np.percentile(iv, 95)), 2),
                            "interval_max": round(float(iv.max()), 1),
                            "late_pct": round(float((iv > 1.25 * dt_ms).mean() * 100), 1)}
    g = d["gravity"]
    for ax, (num, nm) in {"pitch": (g[:, 0], "pitch"), "roll": (-g[:, 1], "roll")}.items():
        ang = np.degrees(np.arctan2(num, -g[:, 2]))
        a = ang - ang.mean()
        spec = np.abs(np.fft.rfft(a))
        fr = np.fft.rfftfreq(len(a), 1.0 / hz)
        k = 1 + int(np.argmax(spec[1:])) if len(spec) > 2 else 0
        out[f"{nm}_deg"] = {"mean": round(float(ang.mean()), 2), "sd": round(float(ang.std()), 2),
                            "dominant_hz": round(float(fr[k]), 2) if k else None}
    if "action" in d:
        act = d["action"]
        out["action"] = {"rms": round(float(np.sqrt((act ** 2).mean())), 3),
                         "abs_max": round(float(np.abs(act).max()), 3),
                         "over_1_pct": round(float((np.abs(act) > 1.0).mean() * 100), 2)}
    if "limited" in d:
        out["shaping_clipped_pct"] = round(float((d["limited"][:, 0] > 0).mean() * 100), 1)
    sw, ff = d["switches"], d["feet_forced"][:, 0]
    if (sw >= 0).all() and "phase" in d and d["phase"].any():
        s = np.sin(2 * np.pi * d["phase"][:, 0])
        expect = np.stack([s <= 0.3, s >= -0.3], 1)   # stance per the gait clock
        out["switch_vs_gait_clock_agree_pct"] = round(float(((sw > 0.5) == expect).mean() * 100), 1)
    return out


class RunRecorder:
    """Keeps every control step of a run in memory, then saves ~/puppet_runs/<stamp>_<policy>.npz
    (for comparing with sim) and a .json summary with a heuristic score."""

    COLS = (("t", 1), ("gravity", 3), ("gyro", 3), ("pos", 14), ("target", 14), ("raw", 14),
            ("vel_cmd", 3), ("head", 4), ("loop_ms", 1), ("amp", 1), ("ext5v", 1), ("guard", 1),
            ("feet", 2), ("switches", 2), ("feet_forced", 1))   # feet: what the policy got; switches: -1 = no reader

    # sim2real feeds (see SIM2REAL_SCHEMA below); obs/action are sized per policy
    EXTRA = (("vel", 14), ("acc_grav", 3), ("quat", 4), ("imu_fresh", 1), ("phase", 1),
             ("timing", 4), ("limited", 1))

    def __init__(self, hz, leg_mask, obs_dim=0, act_dim=0):
        self.hz = hz
        self.leg_mask = leg_mask
        self.max = int(RECORD_MAX_S * hz)
        self.cols = list(self.COLS) + list(self.EXTRA) + [(k, n) for k, n in (("obs", obs_dim), ("action", act_dim)) if n]
        self.data = {k: np.zeros((self.max, n), np.float32) for k, n in self.cols}
        self.n = 0
        self.t0 = time.perf_counter()
        self.meta = {}

    def add(self, **row):
        if self.n >= self.max:
            return
        row["t"] = time.perf_counter() - self.t0
        for k, _ in self.cols:
            v = row.get(k)
            if v is not None:
                try:
                    self.data[k][self.n] = np.ravel(v)
                except ValueError:   # wrong size (e.g. a policy without a gait clock): leave zeros
                    pass
        self.n += 1

    def summary(self):
        n = self.n
        d = {k: v[:n] for k, v in self.data.items()}
        legs = self.leg_mask
        g = d["gravity"]
        tilt = np.degrees(np.arccos(np.clip(-g[:, 2], -1, 1)))
        wobble = float(np.sqrt(np.mean(d["gyro"][:, 0] ** 2 + d["gyro"][:, 1] ** 2)))
        # servo tracking: where each joint got to vs where it was sent one step earlier
        track = float(np.sqrt(np.mean((d["pos"][1:, legs] - d["target"][:-1, legs]) ** 2))) if n > 2 else 0.0
        jitter = float(np.sqrt(np.mean(np.diff(d["target"][:, legs], 2, axis=0) ** 2))) if n > 3 else 0.0
        dt = np.diff(d["t"][:, 0], prepend=d["t"][0, 0])
        yaw_drift = float(abs(np.degrees(np.sum(d["gyro"][:, 2] * np.minimum(dt, 0.1)))))
        loop = d["loop_ms"][:, 0]
        v = d["ext5v"][:, 0]
        v = v[v > 0]
        power = {"v5_min": round(float(v.min()), 3) if len(v) else None,
                 "v5_mean": round(float(v.mean()), 3) if len(v) else None,
                 "guard_pct": round(float((d["guard"][:, 0] < 0.999).mean() * 100), 1)}
        sw = d["switches"]
        feet_info = {"switch_down_pct": [round(float((sw[:, i] > 0.5).mean() * 100), 1) for i in range(2)]
                     if n and (sw >= 0).all() else None,
                     "feet_forced_pct": round(float(d["feet_forced"][:, 0].mean() * 100), 1) if n else None}
        return {**feet_info, "samples": n, "duration_s": round(n / self.hz, 1), **power,
                "tilt_mean_deg": round(float(tilt.mean()), 2), "tilt_p95_deg": round(float(np.percentile(tilt, 95)), 2),
                "tilt_max_deg": round(float(tilt.max()), 1), "wobble_rad_s": round(wobble, 3),
                "tracking_rad": round(track, 4), "jitter_rad": round(jitter, 4),
                "yaw_drift_deg": round(yaw_drift, 1), "loop_ms_mean": round(float(loop.mean()), 2),
                "loop_ms_p95": round(float(np.percentile(loop, 95)), 2),
                "sim2real": sim2real_metrics(d, self.hz, legs)}

    @staticmethod
    def score(s, fell):
        """0-100, higher = steadier. Only meaningful between runs of the same policy."""
        x = (100 - 5 * max(0.0, s["tilt_p95_deg"] - 3) - 40 * s["wobble_rad_s"]
             - 200 * s["tracking_rad"] - 500 * s["jitter_rad"])
        if fell:
            x = min(x, 30.0)
        x *= min(1.0, s["duration_s"] / 15.0)    # short runs say little
        return round(max(0.0, min(100.0, x)), 1)

    def save(self, policy, tune, exit_code, reason, joint_names):
        if self.n < 25:
            return None
        os.makedirs(RUNS_DIR, exist_ok=True)
        base = time.strftime("%Y%m%d-%H%M%S") + "_" + policy
        s = self.summary()
        s.update(run=base, policy=policy, exit_code=exit_code, reason=reason, fell=exit_code == 3,
                 tune=tune, score=self.score(s, exit_code == 3), timestamp=time.time(),
                 meta=self.meta, schema=SIM2REAL_SCHEMA)
        for key in ("servo_lag_ms", "servo_gain"):
            blk = (s.get("sim2real") or {}).get(key)
            if blk:
                blk["per_joint"] = {joint_names[int(i)]: v for i, v in blk["per_joint"].items()}
        # flushed to disk before the rename: a brownout right after a run must not leave empty files
        for path, write in ((os.path.join(RUNS_DIR, base + ".npz"),
                             lambda f: np.savez_compressed(f, joint_names=np.array(joint_names),
                                                           **{k: v[:self.n] for k, v in self.data.items()})),
                            (os.path.join(RUNS_DIR, base + ".json"),
                             lambda f: f.write(json.dumps(s).encode()))):
            with open(path + ".tmp", "wb") as f:
                write(f)
                f.flush()
                os.fsync(f.fileno())
            os.replace(path + ".tmp", path)
        runs = sorted(f for f in os.listdir(RUNS_DIR) if f.endswith(".json"))
        for old in runs[:-RUNS_KEEP]:
            for ext in (".json", ".npz"):
                try:
                    os.remove(os.path.join(RUNS_DIR, old[:-5] + ext))
                except OSError:
                    pass
        return base


class CommandReader:
    """Velocity (vx, vy, yaw_rate) and head targets from the dashboard's command file;
    both go to zero when it goes quiet."""

    def __init__(self):
        self.last_ts = None
        self.last_change = 0.0
        self.vel = np.zeros(3, dtype=np.float32)
        self.head = np.zeros(4, dtype=np.float32)

    def read(self, now):
        try:
            with open(COMMAND_FILE) as f:
                d = json.load(f)
            ts = d.get("timestamp")
            if ts != self.last_ts:
                self.last_ts = ts
                self.last_change = now
                c = [float(x) for x in d.get("commands", [])][:7]
                c = np.array((c + [0.0] * 7)[:7], dtype=np.float32)
                if np.all(np.isfinite(c)):
                    self.vel, self.head = c[0:3], c[3:7]
        except (OSError, ValueError, TypeError, AttributeError):
            pass
        if now - self.last_change > COMMAND_STALE_S:
            self.vel = np.zeros(3, dtype=np.float32)
            self.head = np.zeros(4, dtype=np.float32)
        return self.vel, self.head


def check_only(policy_dir):
    """No hardware: load, check against the stock joint order / stand pose, time it."""
    mod, manifest, onnx = load_policy_dir(policy_dir)
    names = list(mod.JOINT_ORDER)
    try:
        from mini_bdx_runtime.rustypot_position_hwi import HWI  # noqa: F401  (stand pose lives there)
        import inspect, re
        src = inspect.getsource(HWI.__init__)
        block = src[src.index("self.init_pos = {"):]
        block = block[:block.index("}") + 1]
        init = {k: float(v) for k, v in re.findall(r'"(\w+)":\s*(-?[\d.]+)', block)}
        robot_names = [n for n in init if "antenna" not in n]
        check_compat(mod, robot_names, init)
        compat = "matches the robot"
    except SystemExit:
        raise
    except Exception as e:
        compat = f"robot check skipped ({e})"
    pol = make_policy(mod, policy_dir, onnx)
    pol.reset()
    home = np.asarray(mod.HOME, np.float32)
    t0 = time.perf_counter()
    for _ in range(200):
        out = pol.step(np.zeros(3), [0, 0, -1], home, np.zeros(len(names)), [1, 1], np.zeros(4))
    ms = 1000 * (time.perf_counter() - t0) / 200
    ok = bool(np.all(np.isfinite(out))) and len(out) == len(names)
    print(json.dumps({"ok": ok, "compat": compat, "infer_ms": round(ms, 3), "caps": capabilities(pol),
                      "task": manifest.get("task"), "id": manifest.get("id")}))
    return 0 if ok else 1


class PolicyRunner:
    def __init__(self, policy_dir, kp=30, head_kp=8, head_speed=HEAD_SPEED_DPS, head_accel=HEAD_ACCEL_DPS2,
                 duck_config_path=DEFAULT_CONFIG, serial_port=None):
        from mini_bdx_runtime.duck_config import DuckConfig
        from mini_bdx_runtime.rustypot_position_hwi import HWI
        from mini_bdx_runtime.head_return import HeadSlew

        self.name = os.path.basename(os.path.abspath(os.path.expanduser(policy_dir)))
        self.mod, self.manifest, onnx = load_policy_dir(policy_dir)
        self._policy_dir = os.path.abspath(os.path.expanduser(policy_dir))
        self.duck_config_path = duck_config_path
        self.duck_config = DuckConfig(config_json_path=duck_config_path)
        self.hwi = HWI(self.duck_config, serial_port)
        self.joint_names = [k for k in self.hwi.joints.keys() if "antenna" not in k]
        # SC0009 antennas ride rustypot's own fd (see mini_bdx_runtime/scs_antennas.py)
        try:
            from mini_bdx_runtime.scs_antennas import ScsAntennas
            self.antennas = ScsAntennas(duck_config_path)
        except Exception as e:
            print(f"[ANTENNA] unavailable: {e}")
            self.antennas = None
        check_compat(self.mod, self.joint_names, self.hwi.init_pos)

        self.policy = make_policy(self.mod, policy_dir, onnx)
        self.action_clip = apply_action_clip(self.policy, self.manifest)
        if self.action_clip:
            print(f"[POLICY] actions clipped to +-{self.action_clip:g}, as in training")
        self.caps = capabilities(self.policy)
        self.trained_head = trained_head_range(self.mod, self.policy)
        self.home = np.asarray(self.mod.HOME, dtype=np.float32)
        self.head_idx = np.asarray(self.mod.HEAD_IDX)
        self.leg_mask = np.ones(len(self.joint_names), dtype=bool)
        self.leg_mask[self.head_idx] = False
        self.head_lo, self.head_hi = head_limits(self.trained_head)
        ri = self.manifest.get("robot_interface") or {}
        hz = ri.get("control_hz") or (ri.get("timing") or {}).get("control_hz")
        if not hz:
            hz = 1.0 / float(getattr(self.mod, "CONTROL_DT", 0.02))
        self.control_hz = float(hz)
        # fall = tilted past the trained fall angle (default 60 deg) for FALL_HOLD_S
        tilt = ((ri.get("safety") or {}).get("trained_fall_conditions") or {}).get("tilt_rad")
        self.fall_tilt_deg = min(FALL_TILT_DEG, math.degrees(float(tilt))) if tilt else FALL_TILT_DEG
        self.allow_walk = False
        self.vel_cmd = np.zeros(3, dtype=np.float32)
        self.vel_lo = np.asarray(getattr(self.policy, "vel_lo", np.zeros(3)), np.float32)
        self.vel_hi = np.asarray(getattr(self.policy, "vel_hi", np.zeros(3)), np.float32)
        # ramp the walk command over ~0.5 s (manifest advice), never step it
        self.vel_step = (self.vel_hi - self.vel_lo) * (1.0 / self.control_hz) / 0.5
        try:   # a jump requested before this run must not fire at start
            self._jump_mtime = os.stat(JUMP_FILE).st_mtime_ns
        except OSError:
            self._jump_mtime = 0
        self._last_jump_end = 0.0
        gc = ri.get("gait_clock") or {}
        gr = gc.get("trained_period_range_s")
        self.gait_range = (float(gr[0]), float(gr[1])) if self.caps["gait"] and gr and len(gr) == 2 else None
        self.tune = dict(TUNE_DEFAULT, kp=kp)
        self._tune_mtime = None
        self.R_level = None
        self._legs_prev = None
        self._poll_tune(initial=True)
        self.amp = self.tune["amplitude"]   # start at the saved value, ramp only later changes
        self.imu_mix = 1.0 if self.tune.get("no_imu") else 0.0   # 1 = the policy sees a level, still body
        self._reset_t = 0.0
        self.head_slew = HeadSlew([0.0] * 4, head_speed, head_accel)
        self.head_speed, self.head_accel = head_speed, head_accel
        self._head_mtime = None
        self.commands = CommandReader()
        self.force_feet = False
        self.feet_contacts = None
        self.ext_paused = False
        self._trim_target = None

        # The IMU is opened before any servo torque goes on, so a missing IMU never leaves the legs
        # powered with nothing driving them. With Run without IMU on, a missing IMU is replaced by a
        # level stand-in (and fall detection is then unavailable); otherwise the run is refused.
        self.imu_missing = False
        from mini_bdx_runtime.raw_imu import Imu
        try:
            self.imu = Imu(sampling_freq=int(self.control_hz), upside_down=self.duck_config.imu_upside_down)
        except (OSError, ValueError, RuntimeError) as e:
            if not self.tune.get("no_imu"):
                reason = ("IMU not found on I2C (%s): check its wiring and power, or switch on Run without IMU" % e)
                print("[POLICY] " + reason)
                _write_json(LAST_EXIT_FILE, {"policy": self.name, "code": 4, "reason": reason, "run": None,
                                             "timestamp": time.time()})
                raise SystemExit(4)
            print("[POLICY] IMU not found (%s): Run without IMU is on, using a level stand-in; "
                  "fall detection is OFF" % e)
            self.imu, self.imu_missing = LevelImu(), True

        # stand up (low kp -> stand pose -> full kp), as the walk does
        self.head_kp = head_kp
        try:
            self._apply_gains()
            self.hwi.turn_on()
            time.sleep(1.0)
        except BaseException:
            try:   # never leave the legs powered with nothing driving them
                self.hwi.turn_off()
            except Exception:
                pass
            raise
        _write_json(MODE_FILE, {"walk": True, "force_feet": False})   # odc: the gamepad drives a walk policy straight away
        print(f"[POLICY] {self.name}: {self.control_hz:.0f} Hz, head limits "
              f"{[round(float(x), 2) for x in self.head_lo]}..{[round(float(x), 2) for x in self.head_hi]}, "
              f"caps {self.caps}, fall at {self.fall_tilt_deg:.0f} deg, tune {self.tune}")

    def _run_meta(self, obs_dim, act_dim):
        """Everything needed to reproduce this run's conditions in simulation."""
        meta = {"started": time.strftime("%Y-%m-%dT%H:%M:%S%z"), "control_hz": self.control_hz,
                "obs_dim": obs_dim, "act_dim": act_dim}
        try:
            meta["obs_layout"] = [[n, int(s)] for n, s in self.policy.terms]
            meta["obs_history"] = int(getattr(self.mod, "HISTORY", 1))
        except Exception:
            pass
        for k in ("ACTION_SCALE", "JOINT_VEL_SCALE", "CONTROL_DT"):
            if hasattr(self.mod, k):
                meta[k.lower()] = float(getattr(self.mod, k))
        try:
            meta["home"] = [round(float(x), 4) for x in self.home]
            meta["leg_idx"] = [int(i) for i in self.mod.LEG_IDX]
            meta["joint_names"] = list(self.joint_names)
        except Exception:
            pass
        meta["gait_period_s"] = float(getattr(self.policy, "gait_period", 0) or 0) or None
        meta["action_clip"] = getattr(self, "action_clip", None)
        meta["servo"] = {"kp": self.tune.get("kp"), "kd": self.tune.get("kd"), "head_kp": self.head_kp,
                         "model": "Feetech STS3215, position mode"}
        meta["imu_zero_rotation"] = self.R_level.tolist() if self.R_level is not None else None
        meta["policy"] = {"name": self.name, "id": self.manifest.get("id"), "run": self.manifest.get("run"),
                          "iteration": self.manifest.get("iteration"),
                          "experiment": self.manifest.get("experiment"),
                          "onnx_sha256": (self.manifest.get("onnx") or {}).get("sha256"),
                          "sim_metrics": self.manifest.get("metrics")}
        try:
            with open(self.duck_config_path) as f:
                cfg = json.load(f)
            meta["calibration"] = {k: cfg.get(k) for k in ("joints_offsets", "joints_signs", "imu_upside_down",
                                                           "imu_reversed", "imu_level")}
        except (OSError, ValueError):
            pass
        meta["trained"] = _trained_settings(getattr(self, "_policy_dir", None) or os.path.dirname(
            getattr(self.mod, "__file__", "") or ""))
        try:
            import subprocess
            meta["runtime_git"] = subprocess.run(["git", "-C", os.path.dirname(os.path.abspath(__file__)),
                                                  "rev-parse", "--short", "HEAD"], capture_output=True,
                                                 text=True, timeout=2).stdout.strip() or None
        except Exception:
            pass
        return meta

    def _apply_gains(self):
        """Leg servos get the tuned kp/kd; the head keeps its own (soft) kp."""
        n = len(self.joint_names)
        kps = [int(self.tune["kp"])] * n
        kds = [int(self.tune["kd"])] * n
        for i in self.head_idx:
            kps[int(i)], kds[int(i)] = self.head_kp, 0
        self.hwi.set_kps(kps)
        self.hwi.set_kds(kds)

    # ── ~10 Hz housekeeping ──
    def _poll(self):
        from mini_bdx_runtime import walk_offsets, walk_pause
        self.ext_paused = walk_pause.read()
        trims = walk_offsets.read()
        if trims:
            self._trim_target = {k: v for k, v in trims.items() if k in self.hwi.joints_offsets}
        try:
            with open(MODE_FILE) as f:
                mode = json.load(f)
            ff = bool(mode.get("force_feet", False))
            walk = bool(mode.get("walk", False))
        except (OSError, ValueError, AttributeError):
            ff, walk = False, False
        if walk != self.allow_walk:
            self.allow_walk = walk
            print(f"[POLICY] walking {'enabled' if walk else 'disabled'}")
        if ff != self.force_feet:
            self.force_feet = ff
            print(f"[POLICY] force_feet={ff}")
        if not ff and self.feet_contacts is None:
            from mini_bdx_runtime.feet_contacts import FeetContacts
            self.feet_contacts = FeetContacts()
        self._poll_head()
        self._poll_tune()

    def _poll_tune(self, initial=False):
        """Sim2real settings from the dashboard (TUNE_FILE). Leg targets sent to the servos =
        home + amplitude * soft_start * (policy target - home), then low-passed by smoothing.
        The policy still sees its own unscaled last action, as in training."""
        try:
            m = os.stat(TUNE_FILE).st_mtime_ns
        except OSError:
            return
        if m == self._tune_mtime:
            return
        self._tune_mtime = m
        try:
            with open(TUNE_FILE) as f:
                d = json.load(f)
            if d.get("policy") not in (None, self.name):
                return                    # written for another policy
            new = clean_tune(d, self.gait_range, base=self.tune)
        except (OSError, ValueError, KeyError, TypeError, AttributeError):
            print("[POLICY] ignoring bad tune file")
            return
        old, self.tune = self.tune, new
        if (new["kp"], new["kd"]) != (old["kp"], old["kd"]) and not initial:
            self._apply_gains()
        if self.gait_range and new["gait_period"] and hasattr(self.policy, "gait_period"):
            self.policy.gait_period = float(new["gait_period"])
        self.R_level = level_rotation(new["imu_level"]) if new["imu_level"] else None
        print(f"[POLICY] tune {new}")

    def _poll_head(self):
        """Head range / speed from the dashboard (HEAD_FILE), applied live."""
        try:
            m = os.stat(HEAD_FILE).st_mtime_ns
        except OSError:
            return
        if m == self._head_mtime:
            return
        self._head_mtime = m
        try:
            with open(HEAD_FILE) as f:
                d = json.load(f)
            lo = [float(x) for x in d["lo"]][:4]
            hi = [float(x) for x in d["hi"]][:4]
            speed = float(d.get("speed", self.head_speed))
            accel = float(d.get("accel", self.head_accel))
            if len(lo) != 4 or len(hi) != 4 or not all(map(math.isfinite, lo + hi + [speed, accel])):
                raise ValueError
        except (OSError, ValueError, KeyError, TypeError):
            print("[POLICY] ignoring bad head settings file")
            return
        self.head_lo, self.head_hi = head_limits(self.trained_head, lo, hi)
        self.head_speed = min(max(speed, 10.0), 720.0)
        self.head_accel = min(max(accel, 50.0), 5000.0)
        self.head_slew.max_speed = math.radians(self.head_speed)
        self.head_slew.max_accel = math.radians(self.head_accel)
        print(f"[POLICY] head range (deg) {[round(math.degrees(x)) for x in self.head_lo]}.."
              f"{[round(math.degrees(x)) for x in self.head_hi]}, {self.head_speed:.0f} deg/s, {self.head_accel:.0f} deg/s^2")

    def _poll_jump(self, now):
        """A new write to JUMP_FILE (dashboard Jump button) cues one jump, with the
        spacing training used: none in the first second, ~1 s standing between jumps."""
        try:
            m = os.stat(JUMP_FILE).st_mtime_ns
        except OSError:
            return
        if m == self._jump_mtime:
            return
        self._jump_mtime = m
        if getattr(self.policy, "jump_active", False):
            print("[POLICY] jump ignored: one is still running")
        elif now - self._reset_t < 1.0 or now - self._last_jump_end < 1.0:
            print("[POLICY] jump ignored: wait a second between jumps")
        elif self.policy.trigger_jump():
            self._last_jump_end = now + float(getattr(self.policy, "jump_window", 1.0))
            print("[POLICY] jump!")

    def _telemetry(self, pos, imu):
        from mini_bdx_runtime import walk_telemetry
        walk_telemetry.write_snapshot(
            dict(zip(self.joint_names, (float(p) for p in pos))),
            imu={"quaternion": [float(q) for q in imu.get("quaternion", [1.0, 0.0, 0.0, 0.0])],
                 "gyro": [float(g) for g in imu["gyro"]],
                 "accelero": [float(a) for a in imu["accelero"]]})

    def run(self):
        from mini_bdx_runtime import walk_offsets, walk_telemetry

        def on_term(signum, frame):
            raise SystemExit(0)
        signal.signal(signal.SIGTERM, on_term)

        period = 1.0 / self.control_hz
        exit_code, reason = 0, "stopped"
        tick = overruns = read_fail = 0
        infer_ms = loop_ms = 0.0
        tilt_since = None
        grav_disagree = 0.0
        prev_pos = prev_t = None
        last_targets = self.home.copy()
        last_pos = self.home.copy()
        need_reset = True
        obs_dim = act_dim = 0
        try:
            obs_dim = int(self.policy.session.get_inputs()[0].shape[1])
            act_dim = int(len(self.policy.last_action))
        except Exception:
            pass
        rec = RunRecorder(self.control_hz, self.leg_mask, obs_dim, act_dim)
        rec.meta = self._run_meta(obs_dim, act_dim)
        self._last_obs = None
        _orig_build = self.policy.build_obs

        def _build_obs(*a, **k):        # keep the exact vector the ONNX sees
            o = _orig_build(*a, **k)
            self._last_obs = o
            return o
        try:
            self.policy.build_obs = _build_obs
        except Exception:
            pass
        prev_imu_obj = None
        prev_t_start = None
        guard = PowerGuard()
        soft = 1.0
        next_t = time.perf_counter()
        try:
            print("[POLICY] running")
            while True:
                t_start = time.perf_counter()
                if tick % 5 == 0:
                    self._poll()
                if self._trim_target:
                    self.hwi.joints_offsets = walk_offsets.ramp_toward(
                        self.hwi.joints_offsets, self._trim_target, period)

                if self.ext_paused:
                    try:
                        self._telemetry(last_pos, self.imu.get_data())
                    except Exception:
                        pass
                    need_reset = True
                    time.sleep(0.1)
                    next_t = time.perf_counter()
                    tick += 1
                    continue

                t_rd = time.perf_counter()
                pos = self.hwi.get_present_positions(ignore=["left_antenna", "right_antenna"])
                now = time.perf_counter()
                read_ms = 1000 * (now - t_rd)
                if pos is None or len(pos) != len(self.joint_names):
                    read_fail += 1
                    if read_fail % 25 == 1:
                        print(f"[POLICY] servo read failed ({read_fail})")
                    next_t = now + period
                    time.sleep(period)
                    continue
                pos = np.asarray(pos, dtype=np.float32)
                if need_reset or prev_pos is None:
                    self.policy.reset()          # also zeroes the walk command and any jump
                    self.vel_cmd[:] = 0.0
                    self._reset_t = now
                    self._legs_prev = None
                    vel = np.zeros_like(pos)
                    need_reset = False
                else:
                    vel = (pos - prev_pos) / max(now - prev_t, 0.005)
                prev_pos, prev_t, last_pos = pos, now, pos

                imu = self.imu.get_data()
                imu_fresh = 1.0 if imu is not prev_imu_obj else 0.0   # get_data hands back the same dict when nothing new arrived
                prev_imu_obj = imu
                gyro = np.asarray(imu["gyro"], dtype=np.float32)
                quat = imu.get("quaternion") or [1.0, 0.0, 0.0, 0.0]
                acc = np.asarray(imu["accelero"], dtype=np.float32)
                acc_n = float(np.linalg.norm(acc))
                g_acc = -acc / acc_n if acc_n > 1e-3 else np.array([0, 0, -1], np.float32)
                if list(quat) == [1.0, 0.0, 0.0, 0.0]:
                    gravity = g_acc                       # no fused orientation yet
                else:
                    gravity = gravity_from_quat(self.mod, quat)
                if self.R_level is not None:          # IMU zero: undo a tilted mounting
                    gravity, gyro, g_acc = self.R_level @ gravity, self.R_level @ gyro, self.R_level @ g_acc
                if list(quat) != [1.0, 0.0, 0.0, 0.0]:
                    # the two should agree to within the duck's own accelerations
                    grav_disagree = 0.98 * grav_disagree + 0.02 * float(1.0 - np.dot(gravity, g_acc))

                tilt = math.degrees(math.acos(max(-1.0, min(1.0, -float(gravity[2])))))
                if tilt > self.fall_tilt_deg:
                    tilt_since = tilt_since or now
                    if now - tilt_since > FALL_HOLD_S:
                        exit_code, reason = 3, f"fall detected (tilt {tilt:.0f} deg)"
                        print(f"[POLICY] {reason}: going limp")
                        break
                else:
                    tilt_since = None

                # Run without IMU: the policy gets a level, still body (blended over 1 s when switched
                # live). Fall detection above has already used the real IMU.
                want_mix = 1.0 if self.tune.get("no_imu") else 0.0
                step_mix = NO_IMU_RATE / self.control_hz
                self.imu_mix += max(-step_mix, min(step_mix, want_mix - self.imu_mix))
                if self.imu_mix > 0.0:
                    m = self.imu_mix
                    g = (1.0 - m) * gravity + m * LEVEL_GRAVITY
                    gravity = (g / max(float(np.linalg.norm(g)), 1e-6)).astype(np.float32)
                    gyro = ((1.0 - m) * gyro).astype(np.float32)

                vel_target, head_target = self.commands.read(time.time())
                head_raw = head_target  # antennas react to the puppet even when the policy holds the head
                head_target = np.clip(head_target, self.head_lo, self.head_hi)
                head = np.asarray(self.head_slew.update(head_target.tolist(), time.time()), dtype=np.float32)
                head = np.clip(head, self.head_lo, self.head_hi)

                if self.caps["walk"]:
                    # only while "Enable walking" is on; ramped, then clipped to the trained range by the runtime
                    want = np.clip(vel_target, self.vel_lo, self.vel_hi) if self.allow_walk else np.zeros(3, np.float32)
                    self.vel_cmd += np.clip(want - self.vel_cmd, -self.vel_step, self.vel_step)
                    self.policy.set_velocity(*[float(v) for v in self.vel_cmd])

                if self.caps["jump"]:
                    self._poll_jump(now)

                if self.force_feet or self.feet_contacts is None:
                    if self.caps["gait"]:
                        # stepping policies expect the swing foot up: follow the gait clock
                        sl, sr = self.policy.swing_feet()
                        feet = [0.0 if sl else 1.0, 0.0 if sr else 1.0]
                    else:
                        feet = [1.0, 1.0]
                else:
                    feet = [float(bool(x)) for x in self.feet_contacts.get()]
                switches = ([float(bool(x)) for x in self.feet_contacts.get()]
                            if self.feet_contacts is not None else [-1.0, -1.0])

                phase_now = float(getattr(self.policy, "phase", 0.0))   # the clock the obs is built with
                t_inf = time.perf_counter()
                targets = np.asarray(self.policy.step(gyro, gravity, pos, vel, feet, head), dtype=np.float32)
                step_ms = 1000 * (time.perf_counter() - t_inf)
                infer_ms = 0.9 * infer_ms + 0.1 * step_ms
                if targets.shape != self.home.shape or not np.all(np.isfinite(targets)):
                    print("[POLICY] bad action, holding last targets")
                    targets = last_targets
                raw = targets.copy()
                want_amp = self.tune["amplitude"]
                if self.amp != want_amp:
                    step = AMP_RATE / self.control_hz
                    self.amp += max(-step, min(step, want_amp - self.amp))
                ss = self.tune["soft_start_s"]
                soft = 1.0 if ss <= 0 else SOFT_START_FROM + (1 - SOFT_START_FROM) * min(1.0, (now - self._reset_t) / ss)
                legs = self.home + self.amp * soft * guard.factor * (targets - self.home)
                sm = self.tune["smoothing"]
                if sm > 0 and self._legs_prev is not None:
                    legs = sm * self._legs_prev + (1 - sm) * legs
                legs_req = legs.copy()
                lim = self.tune["max_leg_speed"]
                if lim < LEG_SPEED_OFF and self._legs_prev is not None:
                    step = lim / self.control_hz        # rad per control step
                    legs = self._legs_prev + np.clip(legs - self._legs_prev, -step, step)
                self._legs_prev = legs
                legs = np.clip(legs, self.home - LEG_TARGET_SPAN, self.home + LEG_TARGET_SPAN)
                limited = float(np.sum(np.abs(legs - legs_req)[self.leg_mask] > 1e-4))
                targets = np.where(self.leg_mask, legs, targets)
                targets[self.head_idx] = head
                last_targets = targets
                t_wr = time.perf_counter()
                self.hwi.set_position_all(dict(zip(self.joint_names, (float(t) for t in targets))))
                write_ms = 1000 * (time.perf_counter() - t_wr)
                if self.antennas is not None:
                    self.antennas.update(ctx={"head": head_raw, "vel": self.vel_cmd, "gyro": gyro})

                self._telemetry(pos, imu)
                loop_ms = 0.9 * loop_ms + 0.1 * 1000 * (time.perf_counter() - t_start)
                rec.add(gravity=gravity, gyro=gyro, pos=pos, target=targets, raw=raw,
                        vel_cmd=getattr(self.policy, "velocity", np.zeros(3)), head=head,
                        loop_ms=1000 * (time.perf_counter() - t_start), amp=self.amp * soft * guard.factor,
                        ext5v=guard.v or 0.0, guard=guard.factor,
                        feet=feet, switches=switches, feet_forced=float(self.force_feet),
                        vel=vel, acc_grav=g_acc, quat=quat, imu_fresh=imu_fresh, phase=phase_now,
                        timing=[read_ms, step_ms, write_ms,
                                1000 * (t_start - prev_t_start) if prev_t_start else 1000 * period],
                        limited=limited,
                        obs=self._last_obs, action=getattr(self.policy, "last_action", None))
                prev_t_start = t_start
                if tick % 25 == 0:
                    _write_json(STATUS_FILE, {
                        "policy": self.name, "id": self.manifest.get("id"), "hz": self.control_hz,
                        "loop_ms": round(loop_ms, 2), "infer_ms": round(infer_ms, 3),
                        "overruns": overruns, "read_fail": read_fail, "tilt_deg": round(tilt, 1),
                        "gravity_mismatch": round(grav_disagree, 3), "force_feet": self.force_feet,
                        "head": [round(float(h), 3) for h in head],
                        "head_lo": [round(float(x), 3) for x in self.head_lo],
                        "head_hi": [round(float(x), 3) for x in self.head_hi],
                        "head_speed": self.head_speed, "caps": self.caps,
                        "walk_enabled": self.allow_walk,
                        "velocity": [round(float(v), 3) for v in getattr(self.policy, "velocity", np.zeros(3))],
                        "jumping": bool(getattr(self.policy, "jump_active", False)),
                        "fall_tilt_deg": round(self.fall_tilt_deg, 1), "amplitude": round(self.amp, 2),
                        "soft_start": round(soft, 2), "tune": self.tune, "imu_level": self.R_level is not None,
                        "no_imu": bool(self.tune.get("no_imu")), "imu_mix": round(self.imu_mix, 2),
                        "imu_missing": self.imu_missing,
                        "recorded_s": round(rec.n / self.control_hz, 1),
                        "power": {"available": guard.available, "v5": guard.v, "v5_min": guard.vmin,
                                  "factor": round(guard.factor, 2), "sags": guard.sags},
                        "antennas": self.antennas.status() if self.antennas is not None else None,
                        "timestamp": time.time()})
                tick += 1

                next_t += period
                slack = next_t - time.perf_counter()
                if slack > 0:
                    time.sleep(slack)
                else:
                    overruns += 1
                    if slack < -5 * period:
                        next_t = time.perf_counter()   # fell far behind: resync, don't burst
        except (KeyboardInterrupt, SystemExit):
            pass
        except Exception as e:
            exit_code, reason = 1, f"{type(e).__name__}: {e}"
            print(f"[POLICY] crashed: {reason}")
        finally:
            walk_telemetry.clear()
            for f in (STATUS_FILE, MODE_FILE):
                try:
                    os.remove(f)
                except OSError:
                    pass
            guard.stop()
            if self.feet_contacts is not None:
                try:
                    self.feet_contacts.stop()
                except Exception:
                    pass
            try:
                if self.antennas is not None:
                    self.antennas.stop(limp=True)
            except Exception:
                pass
            try:
                self.hwi.turn_off()
            except Exception:
                pass
            print("[POLICY] motors off")
            run = None
            try:   # after turn_off: saving must never delay going limp
                run = rec.save(self.name, self.tune, exit_code, reason, self.joint_names)
                if run:
                    print(f"[POLICY] run saved: {RUNS_DIR}/{run}.npz")
            except Exception as e:
                print(f"[POLICY] could not save the run: {e}")
            try:
                _write_json(LAST_EXIT_FILE, {"policy": self.name, "code": exit_code, "reason": reason, "run": run,
                                             "overruns": overruns, "ticks": tick, "timestamp": time.time()})
            except OSError:
                pass
        return exit_code


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--policy_dir", required=True)
    ap.add_argument("--check", action="store_true", help="load and time the policy without hardware")
    ap.add_argument("--kp", type=int, default=30)
    ap.add_argument("--head_kp", type=int, default=8)
    ap.add_argument("--head_speed", type=float, default=HEAD_SPEED_DPS, help="deg/s")
    ap.add_argument("--head_accel", type=float, default=HEAD_ACCEL_DPS2, help="deg/s^2")
    ap.add_argument("--serial_port", default=None)
    ap.add_argument("--duck_config_path", default=DEFAULT_CONFIG)
    a = ap.parse_args()
    if a.check:
        sys.exit(check_only(a.policy_dir))
    runner = PolicyRunner(a.policy_dir, kp=a.kp, head_kp=a.head_kp, head_speed=a.head_speed,
                          head_accel=a.head_accel, serial_port=a.serial_port,
                          duck_config_path=a.duck_config_path)
    sys.exit(runner.run())
