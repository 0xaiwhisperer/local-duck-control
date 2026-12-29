"""Calibration session: the wizard's state and every action it can take. Pure logic on top
of robot.Robot.

Steps (the UI mirrors this order):
  connect  - open the bus and sensors, read voltage
  stand    - robot on the stand, legs in the air; torque on, holding wherever the legs are
  legs     - which leg is which: the believed right knee bends, the user says which leg moved
  signs    - "Check movements": each leg servo is moved +delta from where it rests; same/opposite
  verify   - "Joint directions": each joint moved the way the crouch moves it, with the learned sign
  home     - "Auto homing": one joint at a time creeps into its mechanical stop under a bounded
             push; the servo reading there and the design's angle for that stop (stops.json, from
             the sim survey of the printed parts) give the zero; two rigid stops -> midpoint + span
             check; the joint then stands straight by its new zero. "Use these zeros" records them.
             Optional final adjustment by eye afterwards: joints are released, set straight by
             hand and saved as the zeros (the zeros from the stops are kept, for Undo).
  crouch   - slow move to the policy's home crouch (still on the stand), user checks it
  save     - write joints_offsets + joints_signs + servo_ids to duck_config.json
"""
import json
import math
import os
import re
import shutil
import threading
import time

import robot as R

STEPS = ["connect", "stand", "legs", "signs", "verify", "home", "crouch", "save"]
# Check-movements step: each joint is driven in the direction that is free with the
# legs hanging straight: pitch joints toward the home crouch, hip rolls AWAY from the
# other leg (left -, right +), hip yaws toes-out (left +, right -). (The other way the
# legs or feet touch each other, which looked like a "blocked" joint.)
VERIFY_DIR = {"left_hip_yaw": 1, "left_hip_roll": -1, "left_hip_pitch": -1, "left_knee": 1, "left_ankle": -1,
              "right_hip_yaw": -1, "right_hip_roll": 1, "right_hip_pitch": 1, "right_knee": 1, "right_ankle": -1}
for _n in ("left_hip_pitch", "right_hip_pitch", "left_knee", "right_knee", "left_ankle", "right_ankle"):
    assert VERIFY_DIR[_n] == (1 if R.INIT_POS[_n] >= 0 else -1), _n
STATE_DIR = os.path.expanduser(os.environ.get("ODC_CALIB_STATE", "~/duck_calib"))
STATE_PATH = os.path.join(STATE_DIR, "calibration.json")
HWI_PATH = os.path.join(os.path.expanduser(os.environ.get("ODC_RUNTIME", "~/Open_Duck_Mini_Runtime")),
                        "mini_bdx_runtime/mini_bdx_runtime/rustypot_position_hwi.py")

WIGGLE_DELTA = 0.30          # rad (~17 deg): visible, inside every leg joint's range from zero
WIGGLE_SMALL = 0.20          # rad for the hip rolls: the leg swings toward the stand between the legs
WIGGLE_RATE = 0.35           # rad/s for the direction test
MOVE_RATE = 0.25             # rad/s for pose changes (~14 deg/s)
KP_HOLD = 8.0                # holding on the stand
KP_ZERO = 20.0               # the nine held joints while one is homed; the straight pose afterwards
KP_CROUCH = 16.0             # moving to the crouch in the air
KP_HEAD = 32.0               # holding the head where it is: the stiffness the walk gives every joint
ADJ_KEEP_DEG = 0.5           # final adjustment by hand: a released joint left this close to its zero keeps that zero
ADJ_WARN_DEG = 5.0           # a hand adjustment beyond this is more than a leftover: flagged
ADJ_STILL_RAD = 0.01         # the released joints must be this still while their pose is read
OFFSET_PLAUSIBLE = 1.5       # rad: beyond this at the zero pose = half-turn assembly error
SEAM_MARGIN = 0.35           # rad: warn when a pose target gets this close to +-pi

ROLL_OUT = {"left": -1, "right": 1}       # model direction that swings the leg AWAY from the other leg
ANKLE_TOES_UP = {"left": 1, "right": 1}   # model direction that lifts the toes (MJCF: +0.2 rad lifts a toe point 12 mm)
for _n in ("left_hip_roll", "right_hip_roll"):
    assert VERIFY_DIR[_n] == ROLL_OUT[_n.split("_")[0]], _n


# Home on the stops. Each leg joint is crept into its mechanical stop (two printed parts meeting,
# as in the design) and the joint's zero is derived from the servo reading there and the angle
# the design gives for that stop (stops.json: the sim survey of the creator's full-resolution
# parts). The push is bounded by a low kp and a cap on how far the goal may run ahead of the
# measured position: this build of rustypot exposes no torque-limit or load register. The reading
# is taken under that push (the stops are stiff: on the real duck a firm push, kp 24 with a 3.5 deg
# lead, pressed the ankle stops only ~0.3 deg further than a light touch, 2026-12-06).
STOPS_PATH = os.path.join(os.path.dirname(os.path.abspath(__file__)), "stops.json")
HOME_KP = 24.0               # push: kp of the creeping joint (the other joints hold at KP_ZERO); firm, as the manual stop checks
HOME_KP_CHOICES = {"gentle": 12.0, "normal": 16.0, "firm": 24.0}
HOME_RATE_DEG_S = 5.0        # creep speed
HOME_SLEW = 5.0              # rad/s: the mover's own slew for the per-tick goal updates (never the limit)
HOME_LAG_CAP_DEG = 3.5       # the goal never runs further ahead of the measured position than this
HOME_LAG_MIN_DEG = 1.5       # a stall needs at least this much goal lead (else the servo is only slow)
HOME_STALL_WIN_S = 0.5       # window of the no-motion test
HOME_STALL_MOVE_DEG = 0.25   # less motion than this over the window, with the lead, = at the stop
HOME_SETTLE_S = 0.5          # after the stall, before the reading (goal stays where it stalled)
HOME_MEASURE_S = 0.4         # the reading is the median over this long
HOME_BACKOFF_DEG = 3.0       # unload after the reading
HOME_START_MIN_DEG = 3.0     # a stall before this much travel = the joint did not move (blocked / too weak)
HOME_OVERSHOOT_DEG = 20.0    # this far beyond the joint's whole design range without a stall = no stop found: give up
HOME_SPAN_TOL_DEG = 4.0      # both stops: measured span vs design span, ok within this (the real duck runs 3-3.7 deg wide)
HOME_SPAN_FAIL_DEG = 12.0    # beyond this a part is not where the design puts it: no zero from that joint
HOME_SEAM_MARGIN = 0.25      # rad: a stop this close to the servo's +-pi seam is not driven
HOME_PLAN = [                # one joint at a time, in this order: the hips first (they straighten the thigh),
                             # then the ankle (the foot is flat before the knee folds), the knee, and the hip
                             # yaws last with both legs otherwise straight (toes-in brings the feet together)
    {"joints": ["left_hip_pitch"], "label": "left hip pitch"},
    {"joints": ["right_hip_pitch"], "label": "right hip pitch"},
    {"joints": ["left_hip_roll"], "label": "left hip roll"},
    {"joints": ["right_hip_roll"], "label": "right hip roll"},
    {"joints": ["left_ankle"], "label": "left ankle"},
    {"joints": ["right_ankle"], "label": "right ankle"},
    {"joints": ["left_knee"], "label": "left knee"},
    {"joints": ["right_knee"], "label": "right knee"},
    {"joints": ["left_hip_yaw"], "label": "left hip yaw"},
    {"joints": ["right_hip_yaw"], "label": "right hip yaw"},
]


def load_stops(path=STOPS_PATH):
    """{joint: {"plus": {...}, "minus": {...}}} from stops.json, by full joint name."""
    try:
        with open(path) as f:
            raw = json.load(f)
    except Exception:
        return {}
    out = {}
    for side, joints in (raw.get("stops") or {}).items():
        for j, v in joints.items():
            out["%s_%s" % (side, j)] = v
    return out


STOPS = load_stops()


def home_dirs(name):
    """Model directions (+1/-1) homed for this joint: the stops the survey rates rigid and that are
    free on the stand (no stand post, no other leg, no flexible thigh cover in the way)."""
    side, kind = name.split("_", 1)
    if kind == "hip_yaw":
        return [1, -1]                  # toes out, toes in: both against the trunk, rigid
    if kind == "hip_roll":
        return [ROLL_OUT[side]]         # outward only: inward swings the leg into the stand post
    if kind == "hip_pitch":
        return [-VERIFY_DIR[name]]      # thigh forward only: the backward stop is the flexible cover
    if kind == "knee":
        return [1]                      # the fold: shank spacer on the knee servo case, rigid
    return [1, -1]                      # ankle: toes up and toes down, both rigid


HOME_STOPS_VIEW = {}
for _n in R.LEG:
    if _n in STOPS:
        HOME_STOPS_VIEW[_n] = {"dirs": home_dirs(_n)}
        for _k in ("plus", "minus"):
            _s = STOPS[_n].get(_k) or {}
            if _s.get("stop_deg") is not None:
                HOME_STOPS_VIEW[_n][_k] = {"deg": _s["stop_deg"], "trust": _s.get("trust", "?"),
                                           "direction": _s.get("direction", _k)}


def wiggle_delta(name):
    return WIGGLE_SMALL if name.endswith("hip_roll") else WIGGLE_DELTA


def _now():
    return time.strftime("%Y-%m-%d %H:%M:%S")


class Session:
    def __init__(self, rob):
        self.rob = rob
        self.lock = threading.RLock()
        self.log = []
        self.home_thread = None
        self.home_stop = False
        self.rest = {}                # servo ID -> raw the tests return to (where the legs were locked)
        self.adj_free = []            # joints released for the final adjustment by hand
        self.data = self._fresh()
        self._load()

    # ------------------------------------------------------------ state --
    @staticmethod
    def _fresh_home():
        return {"state": "idle", "message": "", "kp": HOME_KP, "rate_deg_s": HOME_RATE_DEG_S,
                "current": None, "results": {}, "started": None, "finished": None, "applied": None}

    @staticmethod
    def _fresh_adjust():
        # base: str(servo ID) -> the zero from the stops before a hand adjustment (kept for Undo);
        # delta_deg: joint -> how far the hand-set zero is from it, in the model's direction
        return {"base": {}, "delta_deg": {}, "time": None}

    def _fresh(self):
        return {
            "created": _now(),
            "step": "connect",
            "done": [],
            "ids": {n: R.JOINTS[n] for n in R.LEG},   # joint -> servo ID (belief, then confirmed)
            "confirmed": {},          # str(servo ID) -> joint seen moving on it
            "raw_zero": {},           # str(servo ID) -> raw rad at the straight pose (its zero)
            "zero_captured": {},      # joint -> {"id", "raw", "time", "source"} from the homing
            "home": self._fresh_home(),                                                    # auto-homing step
            "adjust": self._fresh_adjust(),                                                # final adjustment by hand
            "signs": {},              # joint -> +1/-1 (legs)
            "sign_answers": {},       # joint -> {"answer", "peak_raw", "time"}
            "verified": {},           # joint -> True once seen moving like the animation with the learned sign
            "verify_answers": {},     # joint -> {"peak_raw", "sign", "answer", "time"} from the check step
            "stand_confirmed": False,
            "legs_checked": None,     # "right" (map as believed) or "swapped" after the which-leg step
            "crouch_ok": None,
            "applied": None,
            "hwi_patched": None,
            "warnings": [],
            "head": {"zero": {}, "time": None},   # head joint -> raw rad at its zero, set by hand in the Head card
        }

    def _load(self):
        try:
            with open(STATE_PATH) as f:
                saved = json.load(f)
        except FileNotFoundError:
            return
        except Exception as exc:
            self.say("could not load %s: %s" % (STATE_PATH, exc))
            return
        base = self._fresh()
        stale = [n for n in R.LEG if saved.get("verified", {}).get(n)
                 and saved.get("verify_answers", {}).get(n, {}).get("dir") != VERIFY_DIR[n]]
        if stale:
            saved.setdefault("verified", {})
            for n in stale:
                saved["verified"].pop(n, None)
            if "verify" in saved.get("done", []):
                saved["done"].remove("verify")
            print("check step changed its drive direction: re-check %s" % ", ".join(stale), flush=True)
        for k in ("created", "done", "ids", "confirmed", "raw_zero", "signs", "sign_answers",
                  "crouch_ok", "applied", "hwi_patched", "warnings", "zero_captured", "legs_checked",
                  "verified", "verify_answers"):
            if k in saved:
                base[k] = saved[k]
        if not isinstance(base.get("zero_captured"), dict):
            base["zero_captured"] = {}
        base["done"] = [st for st in base["done"] if st in STEPS]      # steps that no longer exist
        if base["raw_zero"] and not all(v.get("source") == "stops" for v in base["zero_captured"].values()):
            base["raw_zero"] = {}           # hand-set zeros from the old flow: the homing sets them anew
            base["zero_captured"] = {}
            base["done"] = [st for st in base["done"] if st not in ("home", "crouch", "save")]
            print("zeros from the old hand-set step dropped: run the auto homing", flush=True)
        hm = saved.get("home") or {}
        for k in ("message", "kp", "rate_deg_s", "results", "started", "finished", "applied"):
            if k in hm:
                base["home"][k] = hm[k]
        if hm.get("state") in ("done", "failed", "stopped"):
            base["home"]["state"] = hm["state"]      # a run that was still going is simply over
        aj = saved.get("adjust")
        if base["raw_zero"] and isinstance(aj, dict) and isinstance(aj.get("base"), dict) and isinstance(aj.get("delta_deg"), dict):
            base["adjust"] = {"base": {str(k): float(v) for k, v in aj["base"].items()},
                              "delta_deg": {n: float(v) for n, v in aj["delta_deg"].items() if n in R.LEG},
                              "time": aj.get("time")}
        base["ids"] = {n: int(base["ids"].get(n, R.JOINTS[n])) for n in R.LEG}
        base["signs"] = {n: int(v) for n, v in base["signs"].items() if n in R.LEG}
        if "home" not in base["done"] and base["home"]["state"] == "idle" and self._zeros_in_use(base):
            # Discard used to un-do the homing step although the zeros stayed in use (until 2026-12-09)
            base["done"] = [st for st in STEPS if st in base["done"] or st == "home"]
            print("auto homing counted as done: all ten zeros from the stops are in use", flush=True)
        hd = saved.get("head")
        if isinstance(hd, dict) and isinstance(hd.get("zero"), dict):
            base["head"] = {"zero": {n: float(v) for n, v in hd["zero"].items() if n in R.HEAD},
                            "time": hd.get("time")}
        base["step"] = "connect"      # hardware must be reconnected after a restart
        self.data = base
        self.say("loaded previous calibration from %s" % STATE_PATH)

    def save(self):
        os.makedirs(STATE_DIR, exist_ok=True)
        tmp = STATE_PATH + ".tmp"
        with open(tmp, "w") as f:
            json.dump(self.data, f, indent=2)
            f.flush()
            os.fsync(f.fileno())      # the robot loses power without warning: the file must be on the card
        os.replace(tmp, STATE_PATH)

    def reset(self):
        with self.lock:
            self.stop_home()
            self.data = self._fresh()
            self.save()
            self.say("calibration data cleared")

    def say(self, msg):
        line = "%s  %s" % (time.strftime("%H:%M:%S"), msg)
        self.log.append(line)
        del self.log[:-60]
        print(line, flush=True)

    def warn(self, msg):
        if msg not in self.data["warnings"]:
            self.data["warnings"].append(msg)
        self.say("WARNING " + msg)

    def mark_done(self, step):
        """Record the step and point the wizard at the next step still to do (re-locking the
        legs after the servo map is done points at the homing, not back at 'legs')."""
        if step not in self.data["done"]:
            self.data["done"].append(step)
        later = STEPS[STEPS.index(step) + 1:]
        todo = [st for st in later if st not in self.data["done"]]
        self.data["step"] = todo[0] if todo else STEPS[-1]
        self.save()

    def goto_step(self, step):
        if step in STEPS:
            self.data["step"] = step
            self.save()

    # ---------------------------------------------------------- helpers --
    def jid(self, name):
        return int(self.data["ids"][name]) if name in R.LEG else R.JOINTS[name]

    def sign(self, name):
        return int(self.data["signs"].get(name, 1))

    def offset(self, name):
        return float(self.data["raw_zero"].get(str(self.jid(name)), 0.0))

    def has_zero(self):
        return all(str(i) in self.data["raw_zero"] for i in R.LEG_IDS)

    def raw_for(self, name, q):
        """Model angle -> raw servo target (clamped to the model's joint range)."""
        lo, hi = R.RANGE[name]
        q = max(lo, min(hi, q))
        return self.sign(name) * q + self.offset(name)

    def present_by_name(self):
        """{joint: raw} using the session's ID map (head: fixed IDs)."""
        pres = self.rob.present() if self.rob.connected() else {}
        out = {}
        for n in R.JOINTS:
            i = self.jid(n)
            if i in pres:
                out[n] = pres[i]
        return out

    def model_positions(self):
        pres = self.present_by_name()
        return {n: round(self.sign(n) * (pres[n] - self.offset(n)), 3)
                for n in R.LEG if n in pres and str(self.jid(n)) in self.data["raw_zero"]}

    def zero_remaining(self):
        return [n for n in R.LEG if str(self.jid(n)) not in self.data["raw_zero"]]

    def _rest_of(self, jid):
        """Where a leg servo rests between tests: its zero once set, else where it was locked."""
        if str(jid) in self.data["raw_zero"]:
            return float(self.data["raw_zero"][str(jid)])
        mv = self.rob.mover
        return float(self.rest.get(jid, mv.target.get(jid, mv.cmd.get(jid, 0.0))))

    def _hold_all(self, kp=KP_HOLD):
        """Every leg servo under torque at kp. Servos not yet controlled are held exactly where
        they are, and that position becomes their rest pose."""
        mv = self.rob.mover
        missing = [i for i in R.LEG_IDS if i not in mv.controlled]
        if missing:
            self._gate_torque()
            mv.enable(missing, kp)
            for i in missing:
                self.rest[i] = float(mv.target[i])
        mv.set_kp(R.LEG_IDS, kp)
        for i in R.LEG_IDS:
            self.rest.setdefault(i, float(mv.target[i]))

    def signs_complete(self):
        return all(n in self.data["signs"] for n in R.LEG)

    def ids_complete(self):
        c = self.data["confirmed"]
        return all(c.get(str(self.jid(n))) == n for n in R.LEG)

    def _require(self, connected=True, zero=False, signs=False):
        if self.home_thread and self.home_thread.is_alive():
            raise RuntimeError("auto homing is running: wait for it, or press its Stop")
        if connected and not self.rob.connected():
            raise RuntimeError("not connected: press Connect first")
        if zero and not self.has_zero():
            raise RuntimeError("not every joint has its zero yet (run the auto homing): %s" % ", ".join(self.zero_remaining()))
        if signs and not self.signs_complete():
            missing = [n for n in R.LEG if n not in self.data["signs"]]
            raise RuntimeError("direction not answered for: %s" % ", ".join(missing))

    def _gate_torque(self, min_v=R.VOLT_STAND):
        ok, why = self.rob.voltage_gate(min_v)
        if not ok:
            raise RuntimeError(why)
        return why

    # ---------------------------------------------------------- actions --
    def connect(self):
        with self.lock:
            self.stop_home()
            scan = self.rob.connect()
            self.rest = {}
            self.adj_free = []
            missing = [n for n, v in scan.items() if v is None]
            self.say("connected on %s, voltage %s (%s)" % (
                self.rob.port, self.rob.voltage, self.rob.voltage_detail))
            if missing:
                self.warn("motors not answering: %s" % ", ".join(missing))
            if self.rob.imu is None:
                self.warn(self.rob.imu_error or "IMU missing")
            self.mark_done("connect")
            return {"port": self.rob.port, "voltage": self.rob.voltage, "scan": scan,
                    "missing": missing, "imu": self.rob.imu is not None,
                    "feet": self.rob.feet is not None}

    def confirm_stand(self, confirmed):
        with self.lock:
            self.data["stand_confirmed"] = bool(confirmed)
            self.save()

    def release_legs(self):
        """Leg torque off (all ten). Head untouched (a held head stays held)."""
        with self.lock:
            self._require()
            self.stop_home()
            self.rob.mover.release()
            self.say("leg torque released; head servos untouched%s" % (
                " (the head is still held)" if self.rob.mover.head_hold else ""))

    def lock_legs(self, kp=KP_HOLD):
        """Stand step: torque on, holding exactly where the legs are. Nothing moves. From here
        on the wizard moves the legs itself; the zeros come from the auto homing."""
        with self.lock:
            self._require()
            if not self.data["stand_confirmed"]:
                raise RuntimeError("confirm the robot is on its stand (feet in the air) first")
            self.stop_home()
            self.rest = {}
            why = self._gate_torque()
            mv = self.rob.mover
            mv.enable(R.LEG_IDS, kp)          # reads where each servo is and holds it there
            for i in R.LEG_IDS:
                self.rest[i] = float(mv.target[i])
            self.say("legs locked where they are at kp %g (%s)" % (kp, why))
            self.mark_done("stand")
            return {"rest": {R.ID2NAME[i]: round(v, 3) for i, v in self.rest.items()}}

    # ------------------------------------------------------------- head --
    # The app never MOVES the head. It can read it, make the present position its zero, and
    # switch its four servos on exactly where they are (hold) or off (release).
    def head_zero(self):
        """({joint: raw}, source) of the head's zero: the one set here ("app"), else the one in
        duck_config.json ("config"); (None, None) when neither has all four."""
        z = (self.data.get("head") or {}).get("zero") or {}
        if all(n in z for n in R.HEAD):
            return {n: float(z[n]) for n in R.HEAD}, "app"
        try:
            mt = os.path.getmtime(R.CONFIG_PATH)
            if getattr(self, "_cfg_head", (None, None))[0] != mt:
                with open(R.CONFIG_PATH) as f:
                    offs = json.load(f).get("joints_offsets", {})
                self._cfg_head = (mt, {n: float(offs[n]) for n in R.HEAD} if all(n in offs for n in R.HEAD) else None)
            if self._cfg_head[1]:
                return dict(self._cfg_head[1]), "config"
        except Exception:
            pass
        return None, None

    def head_set_zero(self):
        """The head's present position becomes its zero (kept here; Save & apply writes it to the
        config). The four head servos are only read: nothing moves."""
        with self.lock:
            self._require()
            rows = []
            for _ in range(6):
                v = self.rob.bus.read(R.HEAD_IDS)
                if v is not None:
                    rows.append(v)
                time.sleep(0.04)
            if len(rows) < 3:
                raise RuntimeError("could not read the head servos")
            cols = list(zip(*rows))
            if max(max(c) - min(c) for c in cols) > 0.01:
                raise RuntimeError("the head is moving: keep it still (or press Hold the head here) and try again")
            zero = {n: round(sum(c) / len(c), 4) for n, c in zip(R.HEAD, cols)}
            self.data["head"] = {"zero": zero, "time": _now()}
            self.save()
            self.say("head zero set where the head is now: %s" % ", ".join("%s %+.4f" % (n, zero[n]) for n in R.HEAD))
            near = [n for n in R.HEAD if abs(zero[n]) > math.pi - 0.79]
            if near:
                self.warn("the head zero of %s is less than 45 deg from the end of that servo's range: fine for "
                          "holding the head still, a limit if the head has to turn that way" % ", ".join(near))
            return {"zero": zero, "time": self.data["head"]["time"]}

    def head_hold(self, kp=KP_HEAD):
        """Head servos on, holding exactly where the head is now. Nothing moves."""
        with self.lock:
            self._require()
            why = self._gate_torque()
            held = self.rob.mover.hold_head(float(kp))
            self.say("head held where it is at kp %g (%s)" % (kp, why))
            return {"held": {R.ID2NAME[i]: round(v, 4) for i, v in held.items()}}

    def head_release(self):
        """Head servos off. Allowed at any time, also while the homing runs."""
        if not self.rob.connected():
            raise RuntimeError("not connected: press Connect first")
        self.rob.mover.release_head()
        self.say("head released")

    def _park_all(self):
        """Every leg servo back to its rest pose: its zero once set, else where it was locked."""
        mv = self.rob.mover
        mv.set_targets({i: self._rest_of(i) for i in R.LEG_IDS if i in mv.controlled}, rate=MOVE_RATE)
        mv.wait(8)

    def _nudge(self, jid, delta, what):
        """Drive servo `jid` +delta raw from its rest position and back. If it barely moves
        (a joint against its mechanical stop), try -delta. Returns (dir, peak, moved)."""
        mv = self.rob.mover
        zero = self._rest_of(jid)
        peak = None
        for d in (1, -1):
            mv.set_targets({jid: zero + d * delta}, rate=WIGGLE_RATE)
            mv.wait(6)
            time.sleep(0.8)
            pres = self.rob.bus.read([jid])
            peak = None if pres is None else pres[0] - zero
            mv.set_targets({jid: zero}, rate=WIGGLE_RATE)
            mv.wait(6)
            if peak is not None and abs(peak) > 0.4 * delta:
                if d < 0:
                    self.say("%s: the first direction was blocked, so servo %d was moved the other way" % (what, jid))
                return d, peak, True
            if d > 0:
                self.say("%s: servo %d barely moved (%s), trying the other direction"
                         % (what, jid, "no reply" if peak is None else "%.3f rad" % peak))
        return 1, peak, False

    def legs_move(self):
        """Which leg is which: bend the knee of what we believe is the RIGHT leg."""
        with self.lock:
            self._require()
            mv = self.rob.mover
            jid = self.jid("right_knee")
            self._hold_all(KP_HOLD)
            self._park_all()
            self.say("which-leg test: bending the knee on servo %d (believed right knee)" % jid)
            d, peak, moved = self._nudge(jid, WIGGLE_DELTA, "which-leg test")
            if not moved:
                self.warn("servo %d did not move in either direction (read %s): bus power or a loose cable"
                          % (jid, "none" if peak is None else "%.3f rad" % peak))
            return {"id": jid, "moved": moved, "peak_raw": peak, "dir": d}

    def legs_answer(self, which):
        """which: 'right' (the right leg moved, map is right), 'left' (legs are swapped), 'none'."""
        with self.lock:
            ids = self.data["ids"]
            if which == "none":
                self.warn("which-leg test: nothing moved; check the cable of servo %d and bus power" % ids["right_knee"])
                self.save()
                return {"ids": ids, "legs_checked": None}
            if which not in ("left", "right"):
                raise RuntimeError("answer must be left, right or none")
            if which == "left":
                for base in ("hip_yaw", "hip_roll", "hip_pitch", "knee", "ankle"):
                    l, r = "left_" + base, "right_" + base
                    ids[l], ids[r] = ids[r], ids[l]
                self.data["confirmed"] = {}
                self.data["signs"] = {}
                self.data["sign_answers"] = {}
                self._unverify()
                self.data["legs_checked"] = "swapped"
                self.say("the LEFT leg moved: both legs' servo chains swapped (left leg = 10-14, right leg = 20-24)")
            else:
                self.data["legs_checked"] = "right"
                self.say("the RIGHT leg moved: servo chains are as the runtime assumes")
            self.data["crouch_ok"] = None
            self.mark_done("legs")
            return {"ids": ids, "legs_checked": self.data["legs_checked"]}

    def _unverify(self, name=None):
        """A sign or servo change makes the movement check stale (for one joint or all)."""
        v = self.data.setdefault("verified", {})
        if name is None:
            v.clear()
        else:
            v.pop(name, None)
        if "verify" in self.data["done"]:
            self.data["done"].remove("verify")

    def verify_remaining(self):
        return [n for n in R.LEG if not self.data.get("verified", {}).get(n)]

    def verify_complete(self):
        return not self.verify_remaining()

    def verify_move(self, name):
        """Direction step: drive `name` the way the crouch will move it, from its rest position,
        using its learned servo and sign (no zero needed: the move is relative)."""
        with self.lock:
            self._require(signs=True)
            if name not in R.LEG:
                raise RuntimeError("not a leg joint: %s" % name)
            if not self.ids_complete():
                raise RuntimeError("servo map not complete: %s still unconfirmed" % ", ".join(self.remaining()))
            mv = self.rob.mover
            jid = self.jid(name)
            self._hold_all(KP_HOLD)
            self._park_all()
            delta = wiggle_delta(name)
            d = VERIFY_DIR[name]
            zero = self._rest_of(jid)
            target = zero + self.sign(name) * d * delta
            self.say("check: %s = servo %d, model %+.2f rad with sign %+d -> raw %+.2f"
                     % (name, jid, d * delta, self.sign(name), target - zero))
            mv.set_targets({jid: target}, rate=WIGGLE_RATE)
            mv.wait(6)
            time.sleep(0.8)
            pres = self.rob.bus.read([jid])
            peak = None if pres is None else pres[0] - zero
            mv.set_targets({jid: zero}, rate=WIGGLE_RATE)
            mv.wait(6)
            moved = peak is not None and abs(peak) > 0.4 * delta
            if not moved:
                self.warn("check: servo %d (%s) barely moved (%s). This direction should be free; if the joint "
                          "pushed against something, answer 'opposite'. If nothing moved at all, check its cable"
                          % (jid, name, "no reply" if peak is None else "%.3f rad" % peak))
            self.data.setdefault("verify_answers", {})[name] = {
                "peak_raw": None if peak is None else round(peak, 3), "sign": self.sign(name), "dir": d, "time": _now()}
            self.save()
            return {"joint": name, "id": jid, "moved": moved, "peak_raw": peak, "dir": d, "delta": delta,
                    "sign": self.sign(name)}

    def verify_answer(self, name, ans):
        """same: the joint followed the animation. opposite: flip its sign. other: back to directions."""
        with self.lock:
            if name not in R.LEG:
                raise RuntimeError("not a leg joint: %s" % name)
            v = self.data.setdefault("verified", {})
            va = self.data.setdefault("verify_answers", {})
            if ans == "same":
                v[name] = True
                va.setdefault(name, {})["answer"] = "same"
                self.say("check: %s moves like the animation" % name)
            elif ans == "opposite":
                old = self.sign(name)
                self.data["signs"][name] = -old
                self._unverify(name)
                va.setdefault(name, {})["answer"] = "opposite"
                self.data["sign_answers"].setdefault(name, {}).update({"answer": "flipped-in-check", "time": _now()})
                self.data["crouch_ok"] = None
                self.say("check: %s went the opposite way; sign flipped %+d -> %+d. Press Move again to confirm"
                         % (name, old, -old))
            elif ans == "other":
                jid = self.jid(name)
                self._unverify(name)
                va.pop(name, None)
                self.data["confirmed"].pop(str(jid), None)
                self.data["signs"].pop(name, None)
                self.data["crouch_ok"] = None
                if "signs" in self.data["done"]:
                    self.data["done"].remove("signs")
                self.data["step"] = "signs"
                self.warn("check: a different joint moved for %s (servo %d): answer it again in Joint directions"
                          % (name, jid))
            else:
                raise RuntimeError("answer must be same, opposite or other")
            if self.verify_complete():
                self.say("all ten joints move like the animations")
                self.mark_done("verify")
            else:
                self.save()
            return {"verified": v, "signs": self.data["signs"], "remaining": self.verify_remaining()}

    def wiggle(self, name):
        """Move the servo currently mapped to `name` +delta (raw) and back, slowly."""
        with self.lock:
            self._require()
            if name not in R.LEG:
                raise RuntimeError("not a leg joint: %s" % name)
            mv = self.rob.mover
            jid = self.jid(name)
            self._hold_all(KP_HOLD)
            self._park_all()
            delta = wiggle_delta(name)
            self.say("direction test: %s = servo %d, +%.2f rad" % (name, jid, delta))
            d, peak, moved = self._nudge(jid, delta, name)
            if not moved:
                self.warn("servo %d (%s) did not move in either direction (read %s): bus power or a loose cable"
                          % (jid, name, "none" if peak is None else "%.3f rad" % peak))
            self.data["sign_answers"].setdefault(name, {}).update(
                {"peak_raw": None if peak is None else round(peak, 3), "dir": d})
            self.save()
            return {"joint": name, "id": jid, "moved": moved, "peak_raw": peak, "delta": delta, "dir": d}

    def _confirm(self, jid, name):
        """Record that servo `jid` is physically `name`; drop any older claim on either side."""
        c = self.data["confirmed"]
        for k, v in list(c.items()):
            if v == name and k != str(jid):
                del c[k]
        c[str(jid)] = name

    def answer(self, name, ans):
        """The tested joint itself moved: same/opposite confirms its servo and sets the sign."""
        with self.lock:
            if name not in R.LEG:
                raise RuntimeError("not a leg joint: %s" % name)
            if ans not in ("same", "opposite"):
                raise RuntimeError("answer must be same or opposite (use /api/moved for another joint)")
            jid = self.jid(name)
            d = int(self.data["sign_answers"].get(name, {}).get("dir", 1))
            self.data["signs"][name] = d * (1 if ans == "same" else -1)
            self._unverify(name)
            self._confirm(jid, name)
            self.data["sign_answers"].setdefault(name, {}).update({"answer": ans, "id": jid, "time": _now()})
            self.data["crouch_ok"] = None
            self._finish_signs_if_done()
            self.save()
            return {"signs": self.data["signs"], "ids": self.data["ids"], "remaining": self.remaining()}

    def moved(self, tested, moved):
        """While testing `tested`, the user saw `moved` move (or nothing).
        Re-maps: servo(tested) is really `moved`; `tested` takes over the servo
        that `moved` was believed to be on (a swap, the usual assembly mistake)."""
        with self.lock:
            if tested not in R.LEG:
                raise RuntimeError("not a leg joint: %s" % tested)
            jid = self.jid(tested)
            if moved in (None, "", "none"):
                self.data["signs"].pop(tested, None)
                self.data["sign_answers"].setdefault(tested, {}).update({"answer": "none", "id": jid, "time": _now()})
                self.warn("servo %d (%s): nothing moved; check that servo's cable and bus power" % (jid, tested))
                self.save()
                return {"ids": self.data["ids"], "remapped": False}
            if moved not in R.LEG:
                raise RuntimeError("not a leg joint: %s" % moved)
            if moved == tested:
                raise RuntimeError("that is the joint under test: answer same or opposite instead")
            ids = self.data["ids"]
            conf = self.data["confirmed"]
            mirror = tested.replace("left_", "right_", 1) if tested.startswith("left_") else tested.replace("right_", "left_", 1)
            if moved == mirror:
                # The same joint on the other leg moved: each leg's five servos are one
                # daisy chain, so the whole chain is on the other leg. Swap every pair
                # that has not been seen on its servo yet, in one go.
                swapped = []
                for base in ("hip_yaw", "hip_roll", "hip_pitch", "knee", "ankle"):
                    l, r = "left_" + base, "right_" + base
                    if conf.get(str(ids[l])) == l or conf.get(str(ids[r])) == r:
                        continue
                    ids[l], ids[r] = ids[r], ids[l]
                    swapped.append(base)
                    self.data["signs"].pop(l, None)
                    self.data["signs"].pop(r, None)
                self._confirm(jid, moved)
                self._carry_dir(tested, moved)
                self._unverify()
                self.data["sign_answers"].setdefault(tested, {}).update({"answer": "other:" + moved, "id": jid, "time": _now()})
                self.data["crouch_ok"] = None
                self.say("servo %d is the %s: the two legs' servo chains are swapped; swapped pairs %s"
                         % (jid, moved, ", ".join(swapped) or "none (all already confirmed)"))
                self.save()
                return {"ids": ids, "remapped": True, "servo": jid, "is": moved, "legs_swapped": swapped,
                        "next_for": tested, "next_servo": ids[tested]}
            old_of_moved = ids[moved]
            ids[moved] = jid
            ids[tested] = old_of_moved
            self._confirm(jid, moved)
            # the swapped-in servo for `tested` is only a guess until it is seen moving
            if conf.get(str(old_of_moved)) == tested:
                del conf[str(old_of_moved)]
            self.data["signs"].pop(tested, None)
            self.data["signs"].pop(moved, None)      # its direction must be answered on its real servo
            self._carry_dir(tested, moved)
            self._unverify()
            self.data["sign_answers"].setdefault(tested, {}).update({"answer": "other:" + moved, "id": jid, "time": _now()})
            self.data["crouch_ok"] = None
            self.say("servo %d is the %s (not %s); %s now believed on servo %d"
                     % (jid, moved, tested, tested, old_of_moved))
            self.save()
            return {"ids": ids, "remapped": True, "servo": jid, "is": moved, "next_for": tested,
                    "next_servo": old_of_moved}

    def _carry_dir(self, tested, moved):
        """The raw direction just driven on servo(tested) now belongs to `moved`."""
        sa = self.data["sign_answers"]
        d = sa.get(tested, {}).pop("dir", 1)
        sa.setdefault(moved, {})["dir"] = d

    def remaining(self):
        return [n for n in R.LEG if n not in self.data["signs"]
                or self.data["confirmed"].get(str(self.jid(n))) != n]

    def _finish_signs_if_done(self):
        if self.remaining():
            return
        ids = self.data["ids"]
        if len(set(ids.values())) != len(R.LEG):
            self.warn("two joints share one servo ID: %s" % ids)
            return
        diff_ids = {n: ids[n] for n in R.LEG if ids[n] != R.JOINTS[n]}
        diff_sg = {n: self.data["signs"][n] for n in R.LEG if self.data["signs"][n] != R.HWI_SIGNS[n]}
        if diff_ids:
            self.warn("servo IDs differ from the runtime's table: %s"
                      % ", ".join("%s is servo %d (runtime says %d)" % (n, i, R.JOINTS[n]) for n, i in diff_ids.items()))
        if diff_sg:
            self.warn("signs differ from the runtime's hard-coded ones for: %s"
                      % ", ".join("%s (wizard %+d, runtime %+d)" % (n, s, R.HWI_SIGNS[n]) for n, s in diff_sg.items()))
        if not diff_ids and not diff_sg:
            self.say("all 10 joints identified; IDs and signs match the runtime")
        self.mark_done("signs")

    def goto_pose(self, pose, kp=None, rate=MOVE_RATE, fraction=1.0):
        """Slow synchronized move of all legs to 'zero' (straight) or 'crouch' (INIT_POS).
        fraction < 1 goes only part of the way to the crouch (a safe first look)."""
        with self.lock:
            self._require(zero=True, signs=(pose == "crouch"))
            if pose == "crouch" and not self.ids_complete():
                raise RuntimeError("servo map not complete: %s still unconfirmed" % ", ".join(self.remaining()))
            self._gate_torque()
            mv = self.rob.mover
            if any(i not in mv.controlled for i in R.LEG_IDS):
                mv.enable(R.LEG_IDS, kp or KP_HOLD)
            if kp:
                mv.set_kp(R.LEG_IDS, kp)
            if pose == "zero":
                targets = {i: float(self.data["raw_zero"][str(i)]) for i in R.LEG_IDS}
            elif pose == "crouch":
                fraction = max(0.0, min(1.0, float(fraction)))
                q = {n: fraction * R.INIT_POS[n] for n in R.LEG}
                targets = {self.jid(n): self.raw_for(n, q[n]) for n in R.LEG}
                if fraction < 1:
                    pose = "%.0f%% crouch" % (100 * fraction)
            else:
                raise RuntimeError("pose must be zero or crouch")
            seam = [i for i, v in targets.items() if abs(v) > math.pi - SEAM_MARGIN]
            if seam:
                self.warn("raw target close to the +-180 deg seam for servo(s) %s" % seam)
            T = mv.set_targets(targets, rate=rate)
            self.say("moving to %s over %.1f s at kp %g" % (pose, T, kp or mv.kp.get(R.LEG_IDS[0], 0)))
            return {"seconds": round(T, 1)}

    # ---------------------------------------------------------- auto homing --
    def home_targets(self):
        """Per joint, the stops the homing drives to: model direction, design angle, trust."""
        out = {}
        for n in R.LEG:
            st = STOPS.get(n)
            if not st:
                continue
            out[n] = []
            for d in home_dirs(n):
                s = st.get("plus" if d > 0 else "minus") or {}
                if s.get("stop_deg") is None:
                    continue
                span = None
                try:
                    span = float(st["plus"]["stop_deg"]) - float(st["minus"]["stop_deg"])
                except (KeyError, TypeError, ValueError):
                    pass
                out[n].append({"dir": d, "stop_deg": float(s["stop_deg"]), "trust": str(s.get("trust", "?")),
                               "direction": str(s.get("direction", "+" if d > 0 else "-")),
                               "span_deg": span if span is not None else 2 * abs(float(s["stop_deg"]))})
        return out

    def start_home(self, kp=HOME_KP, rate_deg_s=HOME_RATE_DEG_S, stand=False):
        """Auto homing: a thread creeps every leg joint, one at a time, into its design stop(s)
        under a bounded push and derives each zero from the reading there; each joint then stands
        straight by its new zero. Nothing is recorded until home_apply."""
        with self.lock:
            self._require(signs=True)
            if not self.ids_complete():
                raise RuntimeError("servo map not complete: %s still unconfirmed" % ", ".join(self.remaining()))
            if not self.verify_complete():
                raise RuntimeError("joint directions not all checked yet (step 'verify'): %s"
                                   % ", ".join(self.verify_remaining()))
            if not STOPS:
                raise RuntimeError("stops.json is missing next to calib.py: no design stop angles to home against")
            if not stand:
                raise RuntimeError("confirm first that the duck is on its stand with the legs free all round")
            if self.rob.feet is not None:
                fc = self.rob.feet.get()
                if fc and all(fc):
                    raise RuntimeError("both foot switches are pressed: the duck is standing on something. "
                                       "Put it on its stand, feet in the air, before homing")
            kp = float(kp)
            if not 6.0 <= kp <= 32.0:
                raise RuntimeError("homing kp is 6 to 32")
            rate_deg_s = float(rate_deg_s)
            if not 1.0 <= rate_deg_s <= 60.0:
                raise RuntimeError("homing speed is 1 to 60 deg/s")
            why = self._gate_torque()
            self.data["stand_confirmed"] = True
            self.home_stop = False
            self.data["home"] = self._fresh_home()
            self.data["home"].update({"state": "running", "kp": kp, "rate_deg_s": rate_deg_s, "started": _now()})
            self.data["done"] = [st for st in self.data["done"] if st not in ("home", "crouch")]
            self.data["step"] = "home"          # the zeros are open again until "Use these zeros"
            self.data["crouch_ok"] = None
            self.save()
            self.say("auto homing started: kp %g, %.0f deg/s, one joint at a time (%s)" % (kp, rate_deg_s, why))
            self.home_thread = threading.Thread(target=self._home_run, daemon=True)
            self.home_thread.start()
            return {"kp": kp, "rate_deg_s": rate_deg_s, "runs": [r["label"] for r in HOME_PLAN]}

    def stop_home(self):
        self.home_stop = True
        t = self.home_thread
        if t and t.is_alive():
            t.join(timeout=30)

    def _home_goto(self, targets, rate, timeout=40):
        """Move the given servos (raw targets) and wait for the mover."""
        mv = self.rob.mover
        tg = {i: float(v) for i, v in targets.items() if i in mv.controlled}
        if not tg:
            return
        mv.set_targets(tg, rate=rate)
        t0 = time.time()
        while mv.moving() and time.time() - t0 < timeout:
            time.sleep(0.05)
        time.sleep(0.3)

    def _home_run(self):
        hm = self.data["home"]
        mv = self.rob.mover
        kp = float(hm["kp"])
        rate = math.radians(float(hm["rate_deg_s"]))
        park_rate = max(MOVE_RATE, rate)
        try:
            self._hold_all(KP_ZERO)           # every leg servo holds where it is at the hold gain
            self.say("home: each joint in turn creeps to its stop at %.0f deg/s, kp %g, goal never more than %.1f deg "
                     "ahead of the reading; the other nine hold at kp %g" % (math.degrees(rate), kp, HOME_LAG_CAP_DEG, KP_ZERO))
            targets = self.home_targets()
            for run in HOME_PLAN:
                joints = [n for n in run["joints"] if targets.get(n)]
                if not joints:
                    continue
                ids = [self.jid(n) for n in joints]
                pres = self.rob.present()
                start = {i: float(pres.get(i, mv.cmd.get(i, 0.0))) for i in ids}
                for k in range(max(len(targets[n]) for n in joints)):
                    todo = {n: targets[n][k] for n in joints if k < len(targets[n])}
                    if not todo:
                        continue
                    hm["current"] = {"label": run["label"], "joints": list(todo), "dir": next(iter(todo.values()))["dir"],
                                     "phase": "creep", "stop_deg": {n: t["stop_deg"] for n, t in todo.items()},
                                     "travel_deg": {n: 0.0 for n in todo}}
                    self.say("home: %s, %s" % (run["label"], "; ".join(
                        "%s %s to the design's %+.1f deg" % (n, t["direction"], t["stop_deg"]) for n, t in todo.items())))
                    mv.set_kp(ids, kp)
                    try:
                        self._home_creep(todo, rate)
                    finally:
                        mv.set_kp(ids, KP_ZERO)
                    if self.home_stop:
                        raise RuntimeError("stopped")
                # this joint's zero from its stop(s): it stands straight by it, or goes back where it started
                park = {}
                for n in joints:
                    r = self._home_eval(n)
                    i = self.jid(n)
                    park[i] = float(r["new_zero_raw"]) if r.get("new_zero_raw") is not None else start[i]
                hm["current"] = {"label": run["label"], "joints": list(joints), "dir": 0, "phase": "straight",
                                 "stop_deg": {}, "travel_deg": {}}
                self._home_goto(park, park_rate)
                if self.home_stop:
                    raise RuntimeError("stopped")
                self.save()
            self._home_finish()
            self.say("home finished: " + hm["message"])
        except Exception as exc:
            stopped = str(exc) == "stopped"
            hm["state"] = "stopped" if stopped else "failed"
            hm["message"] = ("Stopped." if stopped else "Failed: %s." % exc) + (
                " The legs hold where they are." if mv.controlled else " The legs are released.")
            self.say("home %s: %s" % (hm["state"], exc))
            try:
                if mv.controlled:
                    mv.set_kp(R.LEG_IDS, KP_ZERO)
                    pres = mv.present
                    mv.set_targets({i: float(pres.get(i, mv.cmd.get(i, 0.0))) for i in R.LEG_IDS if i in mv.controlled},
                                   rate=park_rate)
            except Exception as exc2:
                self.say("home: could not hold the legs: %s" % exc2)
        finally:
            hm["current"] = None
            self.save()

    def _home_creep(self, todo, rate):
        """Creep every joint in todo ({name: target}) toward its stop at once. Per joint: the goal
        advances at the creep rate but never more than the lead cap ahead of the measured position
        (that bounds the push); no motion over the window with the lead present = at the stop;
        the position is then read under that push (median over HOME_MEASURE_S) and the joint
        unloads. Returns when every joint is read or has failed, or on the stop flag."""
        mv = self.rob.mover
        hm = self.data["home"]
        dt = 1.0 / mv.HZ
        cap = math.radians(HOME_LAG_CAP_DEG)
        pres0 = self.rob.present()
        st = {}
        for n, t in todo.items():
            i = self.jid(n)
            p = float(pres0.get(i, mv.cmd.get(i, 0.0)))
            st[n] = {"id": i, "drv": self.sign(n) * t["dir"], "t": t, "start": p, "goal": float(mv.cmd.get(i, p)),
                     "last": p, "hist": [], "phase": "creep", "t0": time.time(), "reads": []}
            if abs(p) > math.pi - HOME_SEAM_MARGIN:
                st[n]["phase"] = "fail"
                self._home_result(n, t, None, "fail", "the servo sits within %.0f deg of its +-180 seam (raw %.2f rad): "
                                  "re-seat the horn nearer the centre" % (math.degrees(HOME_SEAM_MARGIN), p))
        while True:
            if self.home_stop:
                return
            if not mv.controlled:
                raise RuntimeError("the legs were released")
            now = time.time()
            if now - mv.present_t > 1.0:
                raise RuntimeError("no servo readings for a second (%s)" % (mv.fault or self.rob.bus.last_error or "bus"))
            pres = mv.present
            targets = {}
            active = False
            for n, s in st.items():
                i, drv, tg = s["id"], s["drv"], s["t"]
                if i not in pres:
                    continue
                p = float(pres[i])
                if s["phase"] == "creep":
                    active = True
                    if abs(p - s["last"]) > math.pi:
                        s["phase"] = "fail"
                        s["goal"] = p
                        self._home_result(n, tg, None, "fail", "the reading wrapped through +-180 deg (raw %.2f -> %.2f): "
                                          "re-seat the horn nearer the centre" % (s["last"], p))
                        targets[i] = p
                        continue
                    s["last"] = p
                    travel = math.degrees(drv * (p - s["start"]))
                    hm["current"]["travel_deg"][n] = round(travel, 2)
                    if travel > float(tg.get("span_deg") or 0.0) + HOME_OVERSHOOT_DEG:
                        s["phase"] = "fail"
                        s["goal"] = p
                        self._home_result(n, tg, None, "fail", "no stop found: moved %.1f deg, more than the joint's whole "
                                          "range in the design (%.1f deg)" % (travel, float(tg.get("span_deg") or 0.0)))
                        targets[i] = p
                        continue
                    goal = s["goal"] + drv * rate * dt
                    if drv * (goal - p) > cap:
                        goal = p + drv * cap
                    s["goal"] = goal
                    targets[i] = goal
                    s["hist"].append((now, p))
                    while s["hist"] and now - s["hist"][0][0] > HOME_STALL_WIN_S:
                        s["hist"].pop(0)
                    lag = math.degrees(drv * (goal - p))
                    if now - s["t0"] >= HOME_STALL_WIN_S + 0.2 and s["hist"]:
                        moved = math.degrees(drv * (p - s["hist"][0][1]))
                        if moved < HOME_STALL_MOVE_DEG and lag >= HOME_LAG_MIN_DEG:
                            if travel < HOME_START_MIN_DEG:
                                s["phase"] = "fail"
                                s["goal"] = p
                                self._home_result(n, tg, None, "fail", "did not move (%.1f deg): blocked, or the push "
                                                  "is too weak for this joint; try a firmer push" % travel)
                                targets[i] = p
                                continue
                            s["phase"] = "settle"        # the goal stays where it stalled: the reading is under the push
                            s["t1"] = now
                            s["travel"] = travel
                elif s["phase"] == "settle":
                    active = True
                    targets[i] = s["goal"]
                    if now - s["t1"] >= HOME_SETTLE_S:
                        s["phase"] = "measure"
                        s["t2"] = now
                        s["reads"] = []
                elif s["phase"] == "measure":
                    active = True
                    targets[i] = s["goal"]
                    s["reads"].append(p)
                    if now - s["t2"] >= HOME_MEASURE_S:
                        rd = sorted(s["reads"])
                        raw = rd[len(rd) // 2]
                        s["phase"] = "done"
                        s["goal"] = raw - drv * math.radians(HOME_BACKOFF_DEG)
                        targets[i] = s["goal"]
                        self._home_result(n, tg, raw, travel_deg=s.get("travel"))
                else:
                    targets[i] = s["goal"]
            if targets:
                mv.set_targets(targets, rate=HOME_SLEW)
            if not active:
                return
            time.sleep(max(0.0, dt - (time.time() - now)))

    def _home_result(self, name, t, raw, status=None, note=None, travel_deg=None):
        """Record one stop for one joint (new dicts throughout: status() reads these lock-free)."""
        hm = self.data["home"]
        key = "plus" if t["dir"] > 0 else "minus"
        rec = {"dir": t["dir"], "design_deg": t["stop_deg"], "trust": t["trust"], "direction": t["direction"],
               "raw": None if raw is None else round(float(raw), 4),
               "travel_deg": None if travel_deg is None else round(float(travel_deg), 2),
               "status": status or "ok", "note": note or ""}
        res = dict(hm["results"])
        r = dict(res.get(name) or {"stops": {}, "status": None, "note": "", "new_zero_raw": None, "shift_deg": None,
                                   "span_meas_deg": None, "span_design_deg": None, "span_err_deg": None})
        stops = dict(r.get("stops") or {})
        stops[key] = rec
        r["stops"] = stops
        res[name] = r
        hm["results"] = res
        if raw is None:
            self.say("home: %s %s: %s" % (name, t["direction"], note))
        else:
            self.say("home: %s %s stop at raw %.4f rad after %.1f deg of travel (design %+.2f deg)"
                     % (name, t["direction"], rec["raw"], travel_deg or 0.0, t["stop_deg"]))

    def _home_eval(self, name):
        """This joint's zero from its stop(s): one stop -> zero = raw - sign*design; two -> the mean
        of both estimates (midpoint) and the measured span checked against the design span."""
        hm = self.data["home"]
        r = dict(hm["results"].get(name) or {"stops": {}, "note": "not homed"})
        good = {k: s for k, s in r.get("stops", {}).items() if s.get("raw") is not None}
        r.update({"new_zero_raw": None, "shift_deg": None, "span_meas_deg": None, "span_design_deg": None,
                  "span_err_deg": None})
        if not good:
            r["status"] = "fail"
            r["note"] = ("; ".join(s["note"] for s in r.get("stops", {}).values() if s.get("note"))
                         or r.get("note") or "no stop measured")
        else:
            ests = {k: s["raw"] - self.sign(name) * math.radians(s["design_deg"]) for k, s in good.items()}
            new_zero = sum(ests.values()) / len(ests)
            status = "ok"
            notes = []
            if len(good) == 2:
                span = math.degrees(self.sign(name) * (good["plus"]["raw"] - good["minus"]["raw"]))
                design = good["plus"]["design_deg"] - good["minus"]["design_deg"]
                err = span - design
                r["span_meas_deg"], r["span_design_deg"], r["span_err_deg"] = round(span, 2), round(design, 2), round(err, 2)
                if abs(err) > HOME_SPAN_FAIL_DEG:
                    status = "fail"
                    notes.append("the stops are %.1f deg apart, the design says %.1f: a part is not where the design "
                                 "puts it (loose horn, missing spacer, something touching); no zero from this joint"
                                 % (span, design))
                elif abs(err) > HOME_SPAN_TOL_DEG:
                    status = "warn"
                    notes.append("the stops are %.1f deg apart, the design says %.1f: the printed parts differ from "
                                 "the model there; the midpoint zero is still used" % (span, design))
            elif len(home_dirs(name)) == 2:
                status = "warn"
                notes.append("one stop only (the other failed): no span check, zero from that one stop")
            if status != "fail":
                r["new_zero_raw"] = round(new_zero, 4)
                key = str(self.jid(name))
                if key in self.data["raw_zero"]:
                    r["shift_deg"] = round(math.degrees(self.sign(name) * (float(self.data["raw_zero"][key]) - new_zero)), 2)
            r["status"] = status
            r["note"] = "; ".join(notes)
        res = dict(hm["results"])
        res[name] = r
        hm["results"] = res
        self.say("home: %s -> %s%s" % (name, ("zero raw %.4f" % r["new_zero_raw"]) if r["new_zero_raw"] is not None else "no zero",
                                      (" (%s)" % r["note"]) if r["note"] else ""))
        return r

    def _home_finish(self):
        hm = self.data["home"]
        res = dict(hm["results"])
        for n in R.LEG:
            if n not in res:
                res[n] = {"stops": {}, "status": "fail", "note": "not homed", "new_zero_raw": None, "shift_deg": None,
                          "span_meas_deg": None, "span_design_deg": None, "span_err_deg": None}
        hm["results"] = res
        hm["state"] = "done"
        hm["finished"] = _now()
        ok = [n for n in R.LEG if res[n].get("new_zero_raw") is not None]
        bad = [n for n in R.LEG if res[n].get("status") == "fail"]
        warn = [n for n in R.LEG if res[n].get("status") == "warn"]
        hm["message"] = "%d of %d joints homed on their stops%s%s. %s" % (
            len(ok), len(R.LEG), ("; look at " + ", ".join(warn)) if warn else "",
            ("; failed: " + ", ".join(bad)) if bad else "",
            "Use these zeros to make them the joints' zeros." if not bad else
            "A failed joint has no zero: check it (something touching, a cable, a loose horn) and run the homing again.")

    def home_apply(self):
        """The zeros from the stops become the joints' zeros and the legs stand straight by them."""
        with self.lock:
            self._require(signs=True)
            hm = self.data["home"]
            if hm.get("state") != "done":
                raise RuntimeError("run the homing first")
            use = {n: r for n, r in hm["results"].items()
                   if r.get("new_zero_raw") is not None and r.get("status") in ("ok", "warn")}
            if not use:
                raise RuntimeError("no joint produced a usable zero")
            mv = self.rob.mover
            self._hold_all(KP_ZERO)
            shifts = {}
            for n, r in use.items():
                jid = self.jid(n)
                new = round(float(r["new_zero_raw"]), 4)
                shifts[n] = r.get("shift_deg")
                self.data["raw_zero"][str(jid)] = new
                self.data.setdefault("zero_captured", {})[n] = {"id": jid, "raw": new, "time": _now(), "source": "stops",
                                                                "status": r.get("status"), "span_err_deg": r.get("span_err_deg")}
                self.rest[jid] = new
                adj = self.data.setdefault("adjust", self._fresh_adjust())      # a new homing replaces a hand adjustment
                adj["base"].pop(str(jid), None)
                adj["delta_deg"].pop(n, None)
                if not adj["delta_deg"]:
                    adj["time"] = None
            self.data["crouch_ok"] = None
            self.data["done"] = [st for st in self.data["done"] if st != "crouch"]
            skipped = [n for n in R.LEG if n not in use]
            hm["applied"] = {"time": _now(), "joints": sorted(use), "shifts_deg": shifts, "skipped": skipped}
            mv.set_targets({i: float(self.data["raw_zero"][str(i)]) for i in R.LEG_IDS
                            if i in mv.controlled and str(i) in self.data["raw_zero"]}, rate=MOVE_RATE)
            self.say("home: zeros from the stops applied for %s%s" % (
                ", ".join(sorted(use)), ("; no zero yet for " + ", ".join(skipped)) if skipped else ""))
            if self.has_zero():
                self.say("all ten zeros set by the stops: the legs stand straight by the design")
                self.mark_done("home")
            else:
                self.warn("no zero for %s: run the auto homing again for them before the crouch" % ", ".join(skipped))
                if "home" in self.data["done"]:
                    self.data["done"].remove("home")
                self.save()
            return hm["applied"]

    def _zeros_in_use(self, d=None):
        """All ten leg zeros from the stops are stored and every step before the homing is done:
        the homing step is done then, whatever happened to the result table of the last run."""
        d = d or self.data
        return (all(str(int(d["ids"].get(n, R.JOINTS[n]))) in d["raw_zero"] for n in R.LEG)
                and all(n in d["signs"] for n in R.LEG)
                and all(st in d["done"] for st in STEPS[:STEPS.index("home")]))

    def home_clear(self):
        """Discard: the result table of the last homing run goes. Zeros that are in use are not part
        of it: they stay, and with all ten of them the step stays done (the final adjustment and
        the crouch go on working)."""
        with self.lock:
            self.stop_home()
            self.data["home"] = self._fresh_home()
            kept = self._zeros_in_use()
            if kept:
                self.data["done"] = [st for st in STEPS if st in self.data["done"] or st == "home"]
            else:
                self.data["done"] = [st for st in self.data["done"] if st != "home"]
            self.save()
            self.say("home: results discarded%s" % ("; the ten zeros in use are kept" if kept else ""))
            return {"cleared": True, "zeros_kept": kept}

    # ------------------------------------------------ final adjustment by hand --
    # After the homing the legs stand straight by the design. What the eye still catches is set by
    # hand: joints are released, straightened, and their position becomes the zero. No motor moves a
    # joint for this. The zeros from the stops are kept, so the adjustment can be undone.
    def _adj_free(self):
        """Joints released for the adjustment and still limp (whatever powers a joint again ends
        its adjustment)."""
        mv = self.rob.mover
        if mv is None:
            return []
        return [n for n in self.adj_free if self.jid(n) not in mv.controlled]

    def adjust_free(self, joints=None):
        """Release leg joints (all ten when none are named) to be set straight by hand. Joints that
        are not released are held where they are, so the rest of the leg stays rigid."""
        with self.lock:
            self._require(zero=True, signs=True)
            if "home" not in self.data["done"]:
                raise RuntimeError("run the auto homing and press Use these zeros first")
            if not self.data["stand_confirmed"]:
                raise RuntimeError("tick the box first: the duck is on its stand, feet in the air (released legs go limp)")
            if self.rob.feet is not None:
                fc = self.rob.feet.get()
                if fc and all(fc):
                    raise RuntimeError("both foot switches are pressed: the duck is standing on something. "
                                       "Put it on its stand before the legs are released")
            unknown = [str(n) for n in (joints or []) if n not in R.LEG]
            if unknown:
                raise RuntimeError("not a leg joint: %s" % ", ".join(unknown))
            names = [n for n in R.LEG if not joints or n in joints]
            mv = self.rob.mover
            free = set(self._adj_free()) | set(names)
            keep = [self.jid(n) for n in R.LEG if n not in free and self.jid(n) not in mv.controlled]
            if keep:                          # the joints that stay: on, exactly where they are
                self._gate_torque()
                mv.enable(keep, KP_ZERO)
                for i in keep:
                    self.rest.setdefault(i, float(mv.target[i]))
            mv.release([self.jid(n) for n in names])
            self.adj_free = [n for n in R.LEG if n in free]
            every = len(self.adj_free) == len(R.LEG)
            self.say("adjust: %s released to be set straight by hand%s" % (
                "all ten leg joints" if every else ", ".join(self.adj_free), "" if every else "; the other joints hold"))
            return {"free": list(self.adj_free)}

    def adjust_save(self):
        """The released joints' positions become their zeros (a joint left within ADJ_KEEP_DEG of
        its zero keeps it); then every leg joint is held again, straight by the zeros."""
        with self.lock:
            self._require(zero=True, signs=True)
            names = self._adj_free()
            if not names:
                raise RuntimeError("no joint is released for adjustment")
            ids = [self.jid(n) for n in names]
            rows = []
            for _ in range(8):
                v = self.rob.bus.read(ids)
                if v is not None:
                    rows.append(v)
                time.sleep(0.05)
            if len(rows) < 4:
                raise RuntimeError("could not read the leg servos")
            cols = list(zip(*rows))
            moving = [n for n, c in zip(names, cols) if max(c) - min(c) > ADJ_STILL_RAD]
            if moving:
                raise RuntimeError("still moving: %s. Keep the legs still, then press Save again" % ", ".join(moving))
            pose = {n: round(sum(c) / len(c), 4) for n, c in zip(names, cols)}
            seam = [n for n in names if abs(pose[n]) > math.pi - HOME_SEAM_MARGIN]
            if seam:
                raise RuntimeError("%s sits at the end of its servo's range: that cannot be its zero" % ", ".join(seam))
            adj = self.data.setdefault("adjust", self._fresh_adjust())
            changed, deltas = [], {}
            for n in names:
                jid = self.jid(n)
                key = str(jid)
                now_zero = float(self.data["raw_zero"][key])
                if abs(math.degrees(pose[n] - now_zero)) < ADJ_KEEP_DEG:
                    continue                  # as good as on its zero: gear play, not an adjustment
                base = adj["base"].setdefault(key, now_zero)
                d = round(math.degrees(self.sign(n) * (pose[n] - base)), 2)
                self.data["raw_zero"][key] = pose[n]
                self.rest[jid] = pose[n]
                adj["delta_deg"][n] = d
                zc = self.data.setdefault("zero_captured", {}).setdefault(
                    n, {"id": jid, "raw": base, "time": _now(), "source": "stops"})
                zc["hand"] = {"raw": pose[n], "deg": d, "time": _now()}
                changed.append(n)
                deltas[n] = d
            self.adj_free = []
            if changed:
                adj["time"] = _now()
                self.data["crouch_ok"] = None
                self.data["done"] = [st for st in self.data["done"] if st not in ("crouch", "save")]
                self.say("adjust: zeros set by hand: %s (against the zeros from the stops)"
                         % ", ".join("%s %+.2f deg" % (n, deltas[n]) for n in changed))
                big = [n for n in changed if abs(deltas[n]) > ADJ_WARN_DEG]
                if big:
                    self.warn("hand adjustment of more than %g deg on %s: that is more than a leftover. Check that "
                              "joint, or undo it and run the homing again" % (ADJ_WARN_DEG, ", ".join(big)))
            else:
                self.say("adjust: no released joint was more than %g deg from its zero: zeros unchanged" % ADJ_KEEP_DEG)
            self.save()
            try:
                self._hold_all(KP_ZERO)       # on again, exactly where they are; then exactly on the zeros
                self.rob.mover.set_targets({self.jid(n): float(self.data["raw_zero"][str(self.jid(n))]) for n in names},
                                           rate=MOVE_RATE)
            except Exception as exc:
                self.warn("the zeros are saved, but the legs could not be switched on again: %s" % exc)
            if changed:
                self.mark_done("home")        # points the wizard at the crouch again
            return {"joints": changed, "delta_deg": deltas, "kept": [n for n in names if n not in changed]}

    def adjust_cancel(self):
        """Forget the released pose: every leg joint on again and back to straight by the zeros."""
        with self.lock:
            self._require(zero=True)
            if not self._adj_free():
                raise RuntimeError("no joint is released for adjustment")
            self.adj_free = []
            self._hold_all(KP_ZERO)
            T = self.rob.mover.set_targets({i: float(self.data["raw_zero"][str(i)]) for i in R.LEG_IDS}, rate=MOVE_RATE)
            self.say("adjust: cancelled, zeros unchanged; the legs go back to straight (%.1f s)" % T)
            return {"seconds": round(T, 1)}

    def adjust_undo(self, joints=None):
        """Back to the zeros from the stops for the named joints (every hand-adjusted one when none
        are named). A held joint keeps its pose and so moves by the difference."""
        with self.lock:
            self._require(zero=True, signs=True)
            if self._adj_free():
                raise RuntimeError("joints are released for adjustment: Save or Cancel first")
            adj = self.data.setdefault("adjust", self._fresh_adjust())
            names = [n for n in R.LEG if n in adj["delta_deg"] and (not joints or n in joints)]
            if not names:
                raise RuntimeError("no hand adjustment to undo")
            mv = self.rob.mover
            targets = {}
            for n in names:
                jid = self.jid(n)
                key = str(jid)
                base = adj["base"].pop(key, None)
                adj["delta_deg"].pop(n, None)
                (self.data.get("zero_captured", {}).get(n) or {}).pop("hand", None)
                if base is None:
                    continue
                old = float(self.data["raw_zero"][key])
                self.data["raw_zero"][key] = round(float(base), 4)
                self.rest[jid] = float(base)
                if jid in mv.controlled:
                    targets[jid] = float(mv.target[jid]) + (float(base) - old)
            if not adj["delta_deg"]:
                adj["time"] = None
            self.data["crouch_ok"] = None
            self.data["done"] = [st for st in self.data["done"] if st not in ("crouch", "save")]
            T = mv.set_targets(targets, rate=MOVE_RATE) if targets else 0.0
            self.say("adjust: hand adjustment undone for %s: the zeros from the stops are back" % ", ".join(names))
            self.mark_done("home")
            return {"joints": names, "seconds": round(T, 1)}

    def crouch_result(self, ok):
        with self.lock:
            self.data["crouch_ok"] = bool(ok)
            self.save()
            if ok:
                self.mark_done("crouch")

    # --------------------------------------------------------------- save --
    def final_offsets(self):
        """Offsets by joint name (raw = sign*q + offset): the zeros from the stops."""
        out = {}
        for n in R.JOINTS:
            key = str(self.jid(n))
            out[n] = None if key not in self.data["raw_zero"] else round(self.offset(n), 4)
        return out

    def summary(self):
        with self.lock:
            return {
                "ids": {n: self.jid(n) for n in R.LEG},
                "runtime_ids": {n: R.JOINTS[n] for n in R.LEG},
                "offsets_zero": {n: (self.offset(n) if str(self.jid(n)) in self.data["raw_zero"] else None)
                                 for n in R.LEG},
                "offsets_final": self.final_offsets(),
                "signs": {n: self.data["signs"].get(n) for n in R.LEG},
                "hwi_signs": {n: R.HWI_SIGNS[n] for n in R.LEG},
                "zero_captured": self.data.get("zero_captured", {}),
                "adjust_deg": dict((self.data.get("adjust") or {}).get("delta_deg") or {}),
                "applied": self.data["applied"],
                "hwi_patched": self.data["hwi_patched"],
            }

    @staticmethod
    def _hwi_dict(src, var):
        m = re.search(r"self\.%s\s*=\s*\{(.*?)\n\s*\}" % var, src, re.S)
        if not m:
            return None, None
        return m, {k: int(v) for k, v in re.findall(r'"(\w+)"\s*:\s*(-?\d+)', m.group(1))}

    def hwi_on_disk(self):
        """(joints, joints_signs) dicts parsed from the deployed HWI, or (None, None)."""
        try:
            src = open(HWI_PATH).read()
        except Exception:
            return None, None
        # A runtime whose HWI takes "servo_ids" and "joints_signs" from duck_config.json
        # (the TNKR runtime does) is governed by the config just written: nothing to compare.
        if '"servo_ids"' in src and '"joints_signs"' in src and "duck_config" in src:
            return None, None
        _, joints = self._hwi_dict(src, "joints")
        _, signs = self._hwi_dict(src, "joints_signs")
        return joints, signs

    def apply(self):
        """Write joints_offsets, joints_signs and servo_ids into ~/duck_config.json with a backup.
        Head offsets: the head zero set in the Head card if there is one, else whatever the file
        already has."""
        with self.lock:
            self._require(connected=False, zero=True, signs=True)
            try:
                cfg = json.load(open(R.CONFIG_PATH))
            except FileNotFoundError:
                cfg = {"start_paused": True, "imu_upside_down": False,
                       "phase_frequency_factor_offset": 0.0, "expression_features": {}}
            old = dict(cfg.get("joints_offsets", {}))
            new = dict(old)
            final = self.final_offsets()
            for n in R.LEG:
                new[n] = final[n]
            hz, hsrc = self.head_zero()
            for n in R.HEAD:
                if hsrc == "app":
                    new[n] = round(hz[n], 4)
                else:
                    new.setdefault(n, 0.0)
            cfg["joints_offsets"] = new
            signs = {n: self.sign(n) for n in R.LEG}
            signs.update({n: 1 for n in R.HEAD})
            cfg["joints_signs"] = signs
            servo_ids = {n: self.jid(n) for n in R.LEG}
            servo_ids.update({n: R.JOINTS[n] for n in R.HEAD})
            cfg["servo_ids"] = servo_ids
            backup = None
            if os.path.exists(R.CONFIG_PATH):
                backup = "%s.bak.%s" % (R.CONFIG_PATH, time.strftime("%Y%m%d-%H%M%S"))
                shutil.copy2(R.CONFIG_PATH, backup)
            tmp = R.CONFIG_PATH + ".tmp"
            with open(tmp, "w") as f:
                json.dump(cfg, f, indent=4)
            os.replace(tmp, R.CONFIG_PATH)
            disk_ids, disk_signs = self.hwi_on_disk()
            mismatch = {}
            if disk_signs:
                for n in R.LEG:
                    if disk_signs.get(n) is not None and disk_signs.get(n) != signs[n]:
                        mismatch.setdefault(n, {})["sign"] = {"wizard": signs[n], "hwi": disk_signs[n]}
            if disk_ids:
                for n in R.LEG:
                    if disk_ids.get(n) is not None and disk_ids.get(n) != servo_ids[n]:
                        mismatch.setdefault(n, {})["id"] = {"wizard": servo_ids[n], "hwi": disk_ids[n]}
            self.data["applied"] = {"time": _now(), "path": R.CONFIG_PATH, "backup": backup,
                                    "changed": {n: [old.get(n), new[n]] for n in R.LEG if old.get(n) != new[n]},
                                    "head": {n: [old.get(n), new[n]] for n in R.HEAD},
                                    "head_source": hsrc or "none",
                                    "mismatch_vs_hwi": mismatch}
            self.mark_done("save")
            self.say("applied to %s (backup %s)" % (R.CONFIG_PATH, backup))
            if mismatch:
                self.warn("the runtime's HWI hard-codes different IDs/signs for %s; the walk uses the HWI's "
                          "values until 'Patch runtime HWI' is pressed" % ", ".join(mismatch))
            return self.data["applied"]

    def patch_hwi(self):
        """Rewrite the ID and sign tables inside the deployed HWI to the wizard's values.
        Backup first, compile check, atomic replace. Explicit user action only."""
        with self.lock:
            self._require(connected=False, zero=True, signs=True)
            if not os.path.exists(HWI_PATH):
                raise RuntimeError("runtime HWI not found at %s" % HWI_PATH)
            src = open(HWI_PATH).read()
            out = src
            for var, values in (("joints", {n: self.jid(n) for n in R.LEG}),
                                ("joints_signs", {n: self.sign(n) for n in R.LEG})):
                m, _ = self._hwi_dict(out, var)
                if m is None:
                    raise RuntimeError("could not find self.%s = {...} in the HWI" % var)
                block = m.group(0)
                new_block = block
                for n, v in values.items():
                    new_block, k = re.subn(r'("%s"\s*:\s*)-?\d+' % n, r"\g<1>%d" % v, new_block)
                    if k != 1:
                        raise RuntimeError("joint %s not found exactly once in self.%s" % (n, var))
                out = out.replace(block, new_block)
            compile(out, HWI_PATH, "exec")
            backup = "%s.bak.%s" % (HWI_PATH, time.strftime("%Y%m%d-%H%M%S"))
            shutil.copy2(HWI_PATH, backup)
            tmp = HWI_PATH + ".tmp"
            with open(tmp, "w") as f:
                f.write(out)
            os.replace(tmp, HWI_PATH)
            self.data["hwi_patched"] = {"time": _now(), "path": HWI_PATH, "backup": backup,
                                        "ids": {n: self.jid(n) for n in R.LEG},
                                        "signs": {n: self.sign(n) for n in R.LEG}}
            self.say("runtime HWI patched (backup %s)" % backup)
            self.save()
            return self.data["hwi_patched"]

    def estop(self):
        self.home_stop = True
        self.rob.estop()
        mv = self.rob.mover
        self.say("E-STOP: leg torque released (%s)" % (
            "the head is still held: Release the head lets it go" if mv and mv.head_hold else "head untouched"))

    # ------------------------------------------------------------- status --
    def status(self):
        rob = self.rob
        mv = rob.mover
        pres = self.present_by_name()
        imu = None
        if rob.connected() and rob.imu is not None:
            try:
                a, g = rob.imu.sample()
                mag = math.sqrt(sum(x * x for x in a))
                imu = {"accel": [round(x, 2) for x in a], "gyro": [round(x, 3) for x in g],
                       "pitch": round(math.degrees(math.atan2(-a[0], a[2])), 2) if mag > 1 else None,
                       "roll": round(math.degrees(math.atan2(a[1], a[2])), 2) if mag > 1 else None,
                       "mag": round(mag, 2)}
            except Exception as exc:
                imu = {"error": str(exc)}
        feet = None
        if rob.connected() and rob.feet is not None:
            feet = rob.feet.get()
        d = self.data   # deliberately lock-free: a snapshot that lags a write by one poll is fine
        ctrl = [R.ID2NAME[i] for i in mv.controlled] if mv else []
        hz, hsrc = self.head_zero()
        head = {"joints": R.HEAD, "ids": {n: R.JOINTS[n] for n in R.HEAD},
                "zero": hz, "zero_source": hsrc,
                "zero_time": (d.get("head") or {}).get("time") if hsrc == "app" else None,
                "held": bool(mv and mv.head_hold), "kp": (mv.head_kp if mv else None),
                "angle": ({n: round(pres[n] - hz[n], 4) for n in R.HEAD if n in pres} if hz else {})}
        aj = d.get("adjust") or {}
        adjust = {"can": "home" in d["done"] and self.has_zero(), "free": self._adj_free(),
                  "held": [n for n in R.LEG if mv and self.jid(n) in mv.controlled],
                  "delta_deg": dict(aj.get("delta_deg") or {}), "time": aj.get("time"),
                  "keep_deg": ADJ_KEEP_DEG, "warn_deg": ADJ_WARN_DEG}
        return {
            "fake": rob.fake,
            "steps": STEPS,
            "step": d["step"],
            "done": d["done"],
            "connected": rob.connected(),
            "port": rob.port,
            "voltage": rob.voltage,
            "voltage_gate": rob.voltage_gate() if rob.connected() else None,
            "present": {n: round(v, 3) for n, v in pres.items()},
            "model": self.model_positions() if rob.connected() else {},
            "targets": ({n: round(mv.target[self.jid(n)], 3) for n in R.LEG if mv and self.jid(n) in mv.target} if mv else {}),
            "controlled": ctrl,
            "moving": mv.moving() if mv else False,
            "kp": (mv.kp.get(R.LEG_IDS[0]) if mv else None),
            "bus_errors": (sum(rob.bus.errors.values()) if rob.bus else 0),
            "read_fail": (mv.read_fail if mv else 0),
            "fault": (mv.fault if mv else ""),
            "imu": imu,
            "imu_error": rob.imu_error,
            "feet": feet,
            "head": head,
            "ids": {n: self.jid(n) for n in R.LEG},
            "confirmed": d["confirmed"],
            "has_zero": self.has_zero(),
            "zero_remaining": self.zero_remaining(),
            "zero_captured": d.get("zero_captured", {}),
            "kp_zero": KP_ZERO,
            "home": d.get("home"),
            "adjust": adjust,
            "home_stops": HOME_STOPS_VIEW,
            "home_kp_choices": HOME_KP_CHOICES,
            "offsets": {n: (self.offset(n) if str(self.jid(n)) in d["raw_zero"] else None) for n in R.LEG},
            "signs": d["signs"],
            "sign_answers": d["sign_answers"],
            "remaining": self.remaining(),
            "verified": d.get("verified", {}),
            "verify_answers": d.get("verify_answers", {}),
            "verify_remaining": self.verify_remaining(),
            "verify_dir": VERIFY_DIR,
            "verify_complete": self.verify_complete(),
            "stand_confirmed": d["stand_confirmed"],
            "legs_checked": d.get("legs_checked"),
            "crouch_ok": d["crouch_ok"],
            "applied": d["applied"],
            "hwi_patched": d["hwi_patched"],
            "warnings": d["warnings"][-8:],
            "log": self.log[-25:],
            "wiggle_delta": {n: wiggle_delta(n) for n in R.LEG},
            "init_pos": R.INIT_POS,
            "leg": R.LEG,
        }
