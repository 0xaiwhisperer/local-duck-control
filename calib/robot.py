"""Hardware layer for the calibration wizard: servo bus, slow mover, IMU, feet.

Design rules (why the code looks like this):
- The HEAD servos (30-33) are never MOVED from here. They can be switched on exactly
  where they are (hold_head: one goal write, goal = present position) and switched off
  (release_head). Nothing else writes to them.
- Every motion goes through Mover: a 25 Hz thread that slews the commanded raw
  position toward the target at a bounded rate (default 0.25 rad/s, ~14 deg/s),
  all joints of one move arriving together. Nothing ever jumps.
- Raw servo radians (what rustypot reads/writes) relate to model radians by
      raw = sign * q + offset,   q = sign * (raw - offset)
  the same maths as the runtime's HWI, so the offsets we capture drop straight
  into duck_config.json.
- Reads get one retry; a failed read never raises into the web layer.
- Voltage needs pypot, which needs the port exclusively, so it is read BEFORE
  the rustypot handle opens (and again only via close/reopen).
- --fake swaps in FakeBus/FakeImu/FakeFeet so the wizard can be exercised on a
  laptop with no robot.
"""
import gc
import glob
import json
import math
import os
import threading
import time
from collections import Counter

# --------------------------------------------------------------- constants --

# Joint name -> servo ID, in the runtime's HWI order (policy DOF order).
JOINTS = {
    "left_hip_yaw": 20, "left_hip_roll": 21, "left_hip_pitch": 22,
    "left_knee": 23, "left_ankle": 24,
    "neck_pitch": 30, "head_pitch": 31, "head_yaw": 32, "head_roll": 33,
    "right_hip_yaw": 10, "right_hip_roll": 11, "right_hip_pitch": 12,
    "right_knee": 13, "right_ankle": 14,
}
LEG = ["left_hip_yaw", "left_hip_roll", "left_hip_pitch", "left_knee", "left_ankle",
       "right_hip_yaw", "right_hip_roll", "right_hip_pitch", "right_knee", "right_ankle"]
HEAD = ["neck_pitch", "head_pitch", "head_yaw", "head_roll"]
LEG_IDS = [JOINTS[n] for n in LEG]
HEAD_IDS = [JOINTS[n] for n in HEAD]
ALL_IDS = list(JOINTS.values())
ID2NAME = {v: k for k, v in JOINTS.items()}

# Walk stance = the policy's home pose (HWI.init_pos / MJCF keyframe "home").
INIT_POS = {
    "left_hip_yaw": 0.002, "left_hip_roll": 0.053, "left_hip_pitch": -0.63,
    "left_knee": 1.368, "left_ankle": -0.784,
    "right_hip_yaw": -0.003, "right_hip_roll": -0.065, "right_hip_pitch": 0.635,
    "right_knee": 1.379, "right_ankle": -0.796,
}
ZERO_POS = {n: 0.0 for n in LEG}

# Model joint limits (rad) from open_duck_mini_v2.xml.
RANGE = {
    "left_hip_yaw": (-0.524, 0.524), "left_hip_roll": (-0.436, 0.436),
    "left_hip_pitch": (-1.222, 0.524), "left_knee": (-1.571, 1.571), "left_ankle": (-1.571, 1.571),
    "right_hip_yaw": (-0.524, 0.524), "right_hip_roll": (-0.436, 0.436),
    "right_hip_pitch": (-0.524, 1.222), "right_knee": (-1.571, 1.571), "right_ankle": (-1.571, 1.571),
}

# The signs hard-coded in this robot's hand-patched HWI (2026-08-23). Used only
# to tell the user whether the wizard's result agrees with the runtime.
HWI_SIGNS = {n: 1 for n in JOINTS}
HWI_SIGNS.update({"left_hip_pitch": -1, "left_ankle": -1, "right_hip_pitch": -1,
                  "right_knee": -1, "right_ankle": -1})

RAW_LIMIT = math.pi - 0.05      # never command within 3 deg of the +-pi seam
VOLT_BLOCK = 6.9                # no torque on the GROUND below this (collapse cliff ~6.8 V under load)
VOLT_STAND = 6.7                # in the air the servos barely work: allow a little lower, with a warning
VOLT_WARN = 7.4

# ODC: the separate runtime keeps its own config; DUCK_CONFIG points at it (see ../odc/odc.sh).
CONFIG_PATH = os.path.expanduser(os.environ.get("DUCK_CONFIG", "~/duck_config.json"))

try:
    import rustypot
    RUSTYPOT_ERROR = None
except Exception as exc:  # pragma: no cover - laptop without the Rust extension
    rustypot = None
    RUSTYPOT_ERROR = str(exc)


def detect_port():
    cands = sorted(glob.glob("/dev/ttyACM*") + glob.glob("/dev/ttyUSB*"))
    return cands[0] if cands else None


def read_voltage(port, ids=ALL_IDS):
    """Median pack voltage via pypot (needs the port to itself). (volts|None, detail)."""
    try:
        from pypot.feetech import FeetechSTS3215IO
    except Exception as exc:
        return None, "pypot missing (%s)" % exc
    io = None
    try:
        io = FeetechSTS3215IO(port, baudrate=1000000)
        raw = io.get_present_voltage(ids)
        volts = sorted(r * 0.1 for r in raw if r and 30 < r < 130)
        if not volts:
            return None, "no plausible readings"
        return round(volts[len(volts) // 2], 2), "ok"
    except Exception as exc:
        return None, "voltage read failed: %s" % exc
    finally:
        try:
            if io is not None:
                io.close()
        except Exception:
            pass


# -------------------------------------------------------------------- bus --

class Bus:
    """Thin, locked wrapper over rustypot.feetech. Raises only from write paths."""

    def __init__(self, port):
        if rustypot is None:
            raise RuntimeError("rustypot not importable: %s" % RUSTYPOT_ERROR)
        self.port = port
        self.io = rustypot.feetech(port, 1000000)
        self.lock = threading.RLock()
        self.errors = Counter()
        self.last_error = ""

    # One servo per transaction. A CH343 (cdc_acm) bus adapter cannot reliably do a bulk
    # multi-servo transaction at 1 Mbaud ("Parsing error"; ~90% of 14-servo reads failed on
    # the second duck, 2026-12-19); the TNKR runtime's HWI loops one servo at a time for the
    # same reason. Each single transaction is retried a few times before it counts as failed.
    ATTEMPTS = 3

    def _one(self, fn, i):
        last = None
        for k in range(self.ATTEMPTS):
            try:
                return fn()
            except Exception as exc:
                last = exc
                self.errors[i] += 1
                self.last_error = "id %d: %s: %s" % (i, type(exc).__name__, exc)
                if k + 1 < self.ATTEMPTS:
                    time.sleep(0.005)
        raise last

    def read(self, ids):
        with self.lock:
            out = []
            for i in ids:
                try:
                    v = self._one(lambda i=i: self.io.read_present_position([i]), i)
                    if v is None or len(v) != 1:
                        raise IOError("short read")
                    out.append(float(v[0]))
                except Exception:
                    return None
            return out

    def write(self, ids, vals):
        with self.lock:
            for i, v in zip(ids, vals):
                self._one(lambda i=i, v=v: self.io.write_goal_position([i], [float(v)]), i)

    def set_kps(self, ids, kp):
        with self.lock:
            for i in ids:
                self._one(lambda i=i: self.io.set_kps([i], [float(kp)]), i)

    def enable(self, ids):
        with self.lock:
            for i in ids:
                self._one(lambda i=i: self.io.enable_torque([i]), i)

    def disable(self, ids):
        # Release every servo even if one of them fails (E-STOP goes through here).
        with self.lock:
            failed = None
            for i in ids:
                try:
                    self._one(lambda i=i: self.io.disable_torque([i]), i)
                except Exception as exc:
                    failed = exc
            if failed is not None:
                raise failed


class FakeBus:
    """Kinematic stand-in. Hidden truth: this robot's HWI signs and the offsets
    in ~/duck_config.json (or a built-in set). Torqued servos follow their goal
    at a bounded speed; limp ones stay put (no gravity)."""

    # physical truth of the fake duck: legs swapped (the right leg carries 20-24)
    # and hip yaw/roll IDs swapped on the left, as the Tnkr servo check found on
    # the real robot in September 2026
    TRUE_IDS = {"left_hip_yaw": 11, "left_hip_roll": 10, "left_hip_pitch": 12, "left_knee": 13, "left_ankle": 14,
                "right_hip_yaw": 20, "right_hip_roll": 21, "right_hip_pitch": 22, "right_knee": 23, "right_ankle": 24}
    # the fake duck's real mechanical stops: the design angles of stops.json (the sim survey), plus a
    # few print errors so the homing's span check has something to see: symmetric on the left ankle
    # (the midpoint stays exact), one-sided on the left hip yaw (0.15 deg midpoint error)
    STOP_ERR_DEG = {"left_ankle": {"plus": 0.4, "minus": -0.4}, "left_hip_yaw": {"plus": 0.3}}

    def __init__(self, true_signs=None, true_zero=None, true_ids=None):
        self.true_ids = dict(true_ids or self.TRUE_IDS)
        self.true_ids.update({n: JOINTS[n] for n in HEAD})
        self.port = "fake"
        self.lock = threading.RLock()
        self.errors = Counter()
        self.last_error = ""
        self.true_signs = dict(true_signs or HWI_SIGNS)
        self.true_zero = dict(true_zero or {
            "left_hip_yaw": 0.0, "left_hip_roll": 0.0053, "left_hip_pitch": 0.09,
            "left_knee": -0.328, "left_ankle": -0.144, "neck_pitch": -0.505,
            "head_pitch": 0.04, "head_yaw": 0.551, "head_roll": 0.038,
            "right_hip_yaw": 0.494, "right_hip_roll": -0.3893, "right_hip_pitch": 0.667,
            "right_knee": -0.431, "right_ankle": -0.275})
        # start limp, roughly in the straight pose (the user "straightened" it)
        self.raw = {self.true_ids[n]: self.true_zero[n] + 0.004 * ((JOINTS[n] % 7) - 3) for n in JOINTS}
        self.goal = dict(self.raw)
        self.torque = {i: False for i in ALL_IDS}
        self.kp = {i: 32.0 for i in ALL_IDS}
        self.speed = 2.0  # rad/s servo slew when torqued
        self._t = time.time()
        self.head_touched = []
        self.name_of = {i: n for n, i in self.true_ids.items()}
        self.stops = {}      # joint -> (lo, hi) rad in the fake's true model frame
        try:
            with open(os.path.join(os.path.dirname(os.path.abspath(__file__)), "stops.json")) as f:
                raw = json.load(f)
            for side, js in raw["stops"].items():
                for j, v in js.items():
                    n = "%s_%s" % (side, j)
                    e = self.STOP_ERR_DEG.get(n, {})
                    self.stops[n] = (math.radians(v["minus"]["stop_deg"] + e.get("minus", 0.0)),
                                     math.radians(v["plus"]["stop_deg"] + e.get("plus", 0.0)))
        except Exception as exc:
            print("fake bus: no stops.json (%s): joints without mechanical stops" % exc, flush=True)

    def stops_deg(self):
        return {n: {"minus": round(math.degrees(lo), 2), "plus": round(math.degrees(hi), 2)}
                for n, (lo, hi) in self.stops.items()}

    def _advance(self):
        now = time.time()
        dt, self._t = now - self._t, now
        for i in ALL_IDS:
            if self.torque[i]:
                d = self.goal[i] - self.raw[i]
                self.raw[i] += max(-self.speed * dt, min(self.speed * dt, d))
            n = self.name_of.get(i)
            lim = self.stops.get(n)
            if lim:     # the printed parts meet: the servo cannot go further whatever its goal
                q = self.true_signs[n] * (self.raw[i] - self.true_zero[n])
                qc = max(lim[0], min(lim[1], q))
                if qc != q:
                    self.raw[i] = self.true_signs[n] * qc + self.true_zero[n]

    def joint_of(self, servo_id):
        """Which joint physically sits on this servo ID."""
        return next(n for n, i in self.true_ids.items() if i == servo_id)

    def q_true(self, name):
        """Model-space angle the fake robot is physically at."""
        return self.true_signs[name] * (self.raw[self.true_ids[name]] - self.true_zero[name])

    def read(self, ids):
        with self.lock:
            self._advance()
            return [self.raw[i] for i in ids]

    def hand_set(self, name, q):
        """The fake user's hand: put a limp joint at model angle q (torqued ones resist)."""
        with self.lock:
            i = self.true_ids[name]
            if self.torque[i]:
                raise RuntimeError("%s is under torque: it cannot be moved by hand" % name)
            self.raw[i] = self.true_signs[name] * float(q) + self.true_zero[name]
            self.goal[i] = self.raw[i]
            return {"joint": name, "raw": round(self.raw[i], 4)}

    def write(self, ids, vals):
        with self.lock:
            self._advance()
            for i, v in zip(ids, vals):
                if i not in LEG_IDS:
                    self.head_touched.append(i)
                self.goal[i] = float(v)
                self.torque[i] = True  # Feetech: a goal write turns torque on

    def set_kps(self, ids, kp):
        for i in ids:
            self.kp[i] = float(kp)

    def enable(self, ids):
        for i in ids:
            if i not in LEG_IDS:
                self.head_touched.append(i)
            self.torque[i] = True
            self.goal[i] = self.raw[i]

    def disable(self, ids):
        for i in ids:
            if i not in LEG_IDS:
                self.head_touched.append(i)
            self.torque[i] = False


# ------------------------------------------------------------------ mover --

class Mover(threading.Thread):
    """Bounded-rate position slewing for the LEG servos only.

    enable(ids, kp): read where they are, hold there, torque on.
    set_targets({id: raw}, rate): straight-line move, all joints arrive together.
    release(ids): torque off and forget them.
    present: last bulk read of all 14 servos (raw rad), refreshed every tick.

    The head is never moved from here. hold_head(kp) switches its four servos on exactly where
    they are (goal = present position, written once); release_head() switches them off.
    """

    HZ = 25.0

    def __init__(self, bus):
        super().__init__(daemon=True)
        self.bus = bus
        self.lock = threading.RLock()
        self.controlled = []          # ordered ids under our control
        self.cmd = {}                 # id -> raw currently commanded
        self.target = {}              # id -> raw target
        self.speed = {}               # id -> rad/s for the current move
        self.kp = {}                  # id -> kp we set
        self.present = {}             # id -> raw last read
        self.present_t = 0.0
        self.read_fail = 0
        self.ticks = 0
        self.fault = ""
        self.default_rate = 0.25
        self.head_hold = {}           # head id -> raw it is held at (empty: not held by this process)
        self.head_kp = None
        self._stop = False
        self.start()

    # -- control -----------------------------------------------------------
    def enable(self, ids, kp):
        ids = [i for i in ids if i in LEG_IDS]
        pres = self.bus.read(ids)
        if pres is None:
            raise IOError("could not read %s before enabling torque" % [ID2NAME[i] for i in ids])
        with self.lock:
            for i, p in zip(ids, pres):
                self.cmd[i] = p
                self.target[i] = p
                self.speed[i] = 0.0
                self.kp[i] = kp
                if i not in self.controlled:
                    self.controlled.append(i)
            self.bus.set_kps(ids, kp)
            self.bus.write(ids, pres)     # goal = where it is: no motion
            self.bus.enable(ids)

    def set_kp(self, ids, kp):
        ids = [i for i in ids if i in self.controlled]
        with self.lock:
            for i in ids:
                self.kp[i] = kp
            if ids:
                self.bus.set_kps(ids, kp)

    def release(self, ids=None):
        """Leg torque off. With no ids: ALL leg servos, not only the ones this process
        enabled, so an E-STOP or Release still frees legs left stiff by an earlier run."""
        with self.lock:
            ids = [i for i in (ids if ids is not None else list(LEG_IDS)) if i in LEG_IDS]
            if ids:
                try:
                    self.bus.disable(ids)
                except Exception as exc:
                    self.fault = "release failed: %s" % exc
            for i in ids:
                self.controlled = [c for c in self.controlled if c != i]
                self.cmd.pop(i, None); self.target.pop(i, None)
                self.speed.pop(i, None); self.kp.pop(i, None)

    def hold_head(self, kp):
        """The four head servos: torque on exactly where they are. One goal write, no slewing:
        the head is held, never moved."""
        pres = self.bus.read(HEAD_IDS)
        if pres is None:
            raise IOError("could not read the head servos before holding them")
        with self.lock:
            self.bus.set_kps(HEAD_IDS, kp)
            self.bus.write(HEAD_IDS, pres)    # goal = where it is: no motion
            self.bus.enable(HEAD_IDS)
            self.head_hold = dict(zip(HEAD_IDS, pres))
            self.head_kp = kp
        return dict(self.head_hold)

    def release_head(self):
        """Head torque off, whether this process switched it on or an earlier run did."""
        with self.lock:
            try:
                self.bus.disable(HEAD_IDS)
            except Exception as exc:
                self.fault = "head release failed: %s" % exc
            self.head_hold = {}
            self.head_kp = None

    def set_targets(self, targets, rate=None):
        """targets: {id: raw}. Joints not under control are ignored (reported)."""
        rate = rate or self.default_rate
        with self.lock:
            tg = {i: max(-RAW_LIMIT, min(RAW_LIMIT, float(v)))
                  for i, v in targets.items() if i in self.controlled}
            dist = {i: abs(tg[i] - self.cmd[i]) for i in tg}
            T = max(dist.values(), default=0.0) / rate
            for i in tg:
                self.target[i] = tg[i]
                self.speed[i] = (dist[i] / T) if T > 1e-6 else rate
            return T

    def moving(self):
        with self.lock:
            return any(abs(self.target[i] - self.cmd[i]) > 1e-4 for i in self.controlled)

    def wait(self, timeout=20.0):
        t0 = time.time()
        while self.moving() and time.time() - t0 < timeout:
            time.sleep(0.04)
        return not self.moving()

    def stop(self):
        self._stop = True

    # -- loop --------------------------------------------------------------
    def run(self):
        dt = 1.0 / self.HZ
        while not self._stop:
            t0 = time.time()
            try:
                with self.lock:
                    ids = list(self.controlled)
                    if ids:
                        for i in ids:
                            d = self.target[i] - self.cmd[i]
                            step = self.speed[i] * dt
                            self.cmd[i] += max(-step, min(step, d))
                        self.bus.write(ids, [self.cmd[i] for i in ids])
                pres = self.bus.read(ALL_IDS)
                if pres is None:
                    self.read_fail += 1
                else:
                    self.present = dict(zip(ALL_IDS, pres))
                    self.present_t = time.time()
            except Exception as exc:
                self.fault = "%s: %s" % (type(exc).__name__, exc)
            self.ticks += 1
            time.sleep(max(0.0, dt - (time.time() - t0)))


# -------------------------------------------------------------------- imu --

def config_upside_down():
    try:
        with open(CONFIG_PATH) as f:
            return bool(json.load(f).get("imu_upside_down", False))
    except Exception:
        return False


class ImuReader:
    """The runtime's own Imu class (same axis remap the policy sees), so
    'upright' here means what the walk calls upright: accel ~ [0, 0, +9.8]."""

    def __init__(self):
        from mini_bdx_runtime.raw_imu import Imu
        self.imu = Imu(sampling_freq=50, user_pitch_bias=0, upside_down=config_upside_down())
        self.ok = True

    def sample(self):
        d = self.imu.get_data()
        a = [float(x) for x in d["accelero"]]
        g = [float(x) for x in d["gyro"]]
        return a, g

    def pitch_roll(self, n=20, dt=0.02):
        """Mean over n samples: (pitch_deg, roll_deg, |a|). Nose-down = +pitch,
        right side down = +roll, by the accel convention a = R^T (0,0,+g)."""
        acc = []
        for _ in range(n):
            a, _g = self.sample()
            acc.append(a)
            time.sleep(dt)
        ax = sum(a[0] for a in acc) / n
        ay = sum(a[1] for a in acc) / n
        az = sum(a[2] for a in acc) / n
        mag = math.sqrt(ax * ax + ay * ay + az * az)
        pitch = math.degrees(math.atan2(-ax, az)) if mag > 1.0 else 0.0
        roll = math.degrees(math.atan2(ay, az)) if mag > 1.0 else 0.0
        return pitch, roll, mag


class FakeImu:
    """Body tilt from the fake robot's true joint angles: pitch follows the
    ankles, roll the hip rolls, each with a mounting bias and a sign the
    leveling loop must discover (that is what the adaptive step is for)."""

    def __init__(self, bus, pitch_bias=3.0, roll_bias=-2.0, kp=-1.0, kr=1.0):
        self.bus = bus
        self.pitch_bias, self.roll_bias, self.kp, self.kr = pitch_bias, roll_bias, kp, kr
        self.on_ground = False
        self.ok = True

    def tilt(self):
        if not self.on_ground:
            return 0.0, 0.0
        b = self.bus
        ank = sum(b.q_true(n) - INIT_POS[n] for n in ("left_ankle", "right_ankle")) / 2
        rol = sum(b.q_true(n) - INIT_POS[n] for n in ("left_hip_roll", "right_hip_roll")) / 2
        return (self.pitch_bias + self.kp * math.degrees(ank),
                self.roll_bias + self.kr * math.degrees(rol))

    def sample(self):
        p, r = (math.radians(v) for v in self.tilt())
        g = 9.81
        a = [-g * math.sin(p), g * math.sin(r) * math.cos(p), g * math.cos(r) * math.cos(p)]
        return a, [0.0, 0.0, 0.0]

    def pitch_roll(self, n=20, dt=0.0):
        p, r = self.tilt()
        return p, r, 9.81


# ------------------------------------------------------------------- feet --

class Feet:
    def __init__(self):
        from mini_bdx_runtime.feet_contacts import FeetContacts
        self.fc = FeetContacts()

    def get(self):
        try:
            l, r = self.fc.get()
            return [bool(l), bool(r)]
        except Exception:
            return None


class FakeFeet:
    def __init__(self, imu):
        self.imu = imu

    def get(self):
        return [self.imu.on_ground, self.imu.on_ground]


# ------------------------------------------------------------------ robot --

class Robot:
    """Everything the session needs, opened lazily by connect()."""

    def __init__(self, fake=False):
        self.fake = fake
        self.bus = None
        self.mover = None
        self.imu = None
        self.feet = None
        self.port = None
        self.voltage = None
        self.voltage_detail = ""
        self.imu_error = ""
        self.feet_error = ""

    def connect(self):
        if self.mover is not None:
            self.mover.stop()
            self.mover = None
            self.bus = None
            gc.collect()          # rustypot has no close(): drop the fd before pypot opens the port
            time.sleep(0.3)
        if self.fake:
            self.bus = FakeBus()
            self.port = "fake"
            self.voltage, self.voltage_detail = 7.6, "fake"
            self.imu = FakeImu(self.bus)
            self.feet = FakeFeet(self.imu)
        else:
            port = detect_port()
            if port is None:
                raise RuntimeError("no serial device: is the servo board's USB cable in the Pi's "
                                   "USB data port (the inner one, next to mini-HDMI)?")
            self.port = port
            self.voltage, self.voltage_detail = read_voltage(port)
            self.bus = Bus(port)
            if self.imu is None:
                try:
                    self.imu = ImuReader()
                    self.imu_error = ""
                except Exception as exc:
                    self.imu = None
                    self.imu_error = "IMU not available: %s" % exc
            if self.feet is None:
                try:
                    self.feet = Feet()
                    self.feet_error = ""
                except Exception as exc:
                    self.feet = None
                    self.feet_error = "foot switches not available: %s" % exc
        self.mover = Mover(self.bus)
        time.sleep(0.15)
        scan = {}
        pres = self.bus.read(ALL_IDS)
        if pres is None:
            for i in ALL_IDS:
                one = self.bus.read([i])
                scan[ID2NAME[i]] = None if one is None else round(one[0], 3)
        else:
            scan = {ID2NAME[i]: round(p, 3) for i, p in zip(ALL_IDS, pres)}
        return scan

    def connected(self):
        return self.mover is not None

    def present(self):
        """{name: raw} from the mover's last tick (fresh read if the mover is idle)."""
        if self.mover is None:
            return {}
        if time.time() - self.mover.present_t > 0.5:
            pres = self.bus.read(ALL_IDS)
            if pres is not None:
                self.mover.present = dict(zip(ALL_IDS, pres))
                self.mover.present_t = time.time()
        return dict(self.mover.present)

    def voltage_gate(self, min_v=VOLT_BLOCK):
        v = self.voltage
        if v is None:
            return True, "battery voltage unknown (%s)" % self.voltage_detail
        if v < min_v:
            return False, ("battery %.2f V (read at Connect) is below the %.1f V limit for this step: charge the "
                           "pack, then press Connect again" % (v, min_v))
        if v < VOLT_BLOCK:
            return True, ("battery %.2f V is very low: fine while the legs are in the air, but charge before "
                          "the robot stands on the ground" % v)
        if v < VOLT_WARN:
            return True, "battery %.2f V is low; fine for calibration, charge before walking" % v
        return True, "battery %.2f V" % v

    def estop(self):
        if self.mover is not None:
            self.mover.release()
