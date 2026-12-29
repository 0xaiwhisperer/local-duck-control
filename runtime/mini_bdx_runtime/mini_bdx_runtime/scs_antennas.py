"""Antenna servos (Feetech SC0009, SCS protocol) on the duck's shared servo bus.

rustypot drives the 14 STS3215 joints and opens the serial port exclusively, and it
cannot speak SCS (big-endian registers). So the antennas ride on rustypot's own file
descriptor, from the same thread as the control loop, using SYNC WRITE only: a sync
write never gets a reply, so nothing lands in the input buffer that rustypot's next
read would trip over. Each packet is ~13 bytes (0.13 ms at 1 Mbaud).

Commands come from ANTENNA_FILE, written by the puppet dashboard:
    {"left": -1..1, "right": -1..1, "t": unix_time}
0 is the antenna's centre, +/-1 its configured range. Until that file exists the
antennas are left alone (torque untouched), so a duck without them is unaffected.

Config, duck_config.json "antenna_servos" (an int id is also accepted per side):
    {"left_antenna":  {"id": 34, "center": 532, "range": 100, "sign": 1},
     "right_antenna": {"id": 35, "center": 614, "range": 100, "sign": -1},
     "max_speed": 700}
center/range are raw counts (1024 counts = 300 deg); range 100 is ~29 deg each way.
"""
import json
import os
import re
import time

ANTENNA_FILE = "/dev/shm/odc_antennas.json"
CONFIG_PATH = os.path.expanduser(os.environ.get("DUCK_CONFIG", "~/duck_config.json"))
SIDES = ("left", "right")
DEFAULTS = {
    "left": {"id": 34, "center": 532, "range": 100, "sign": 1},
    "right": {"id": 35, "center": 614, "range": 100, "sign": -1},
}
MAX_SPEED_DEFAULT = 1500.0  # counts/s, ~440 deg/s (SC0009 no-load ~600 deg/s)
RANGE_MAX = 250  # counts, ~73 deg each way: a hard cap whatever the config says
REG_TORQUE, REG_GOAL = 40, 42
POLL_S = 0.04  # read the command file at 25 Hz
_TTY = re.compile(r"^/dev/tty(ACM|USB)\d+$")


def load_config(path=CONFIG_PATH):
    """{"left": {id, center, range, sign}, "right": {...}, "max_speed": f} or None."""
    try:
        with open(path) as f:
            block = json.load(f).get("antenna_servos")
    except (OSError, ValueError):
        return None
    if not isinstance(block, dict):
        return None
    out = {"max_speed": MAX_SPEED_DEFAULT}
    try:
        out["max_speed"] = min(3000.0, max(50.0, float(block.get("max_speed", MAX_SPEED_DEFAULT))))
    except (TypeError, ValueError):
        pass
    for side in SIDES:
        raw = block.get(f"{side}_antenna")
        cfg = dict(DEFAULTS[side])
        if isinstance(raw, (int, float)):
            cfg["id"] = int(raw)
        elif isinstance(raw, dict):
            for k in cfg:
                if k in raw:
                    try:
                        cfg[k] = int(raw[k])
                    except (TypeError, ValueError):
                        pass
        elif raw is None:
            return None
        cfg["range"] = max(0, min(RANGE_MAX, cfg["range"]))
        cfg["sign"] = -1 if cfg["sign"] < 0 else 1
        cfg["center"] = max(0, min(1023, cfg["center"]))
        out[side] = cfg
    return out


def to_counts(cfg, value):
    """-1..1 -> raw goal counts for one side, clipped to its range and 0..1023."""
    v = max(-1.0, min(1.0, float(value)))
    c = cfg["center"] + cfg["sign"] * v * cfg["range"]
    return int(round(max(0, min(1023, c))))


def read_command():
    """{"left", "right" (-1..1), "mode", "energy", "react"} from ANTENNA_FILE, or None.
    mode "manual" = the sliders; any personality adds the sliders as an offset."""
    try:
        with open(ANTENNA_FILE) as f:
            d = json.load(f)
        out = {s: float(d[s]) for s in SIDES}
        out["mode"] = str(d.get("mode", "manual"))
        out["energy"] = float(d.get("energy", 1.0))
        out["react"] = float(d.get("react", 1.0))
        for k in ("playlist", "shuffle", "gap", "hold", "play"):
            if k in d:
                out[k] = d[k]
    except (OSError, ValueError, KeyError, TypeError):
        return None
    if any(out[k] != out[k] for k in ("left", "right", "energy", "react")):
        return None
    for s in SIDES:
        out[s] = max(-1.0, min(1.0, out[s]))
    return out


def write_command(left, right, mode="manual", energy=1.0, react=1.0):
    tmp = ANTENNA_FILE + ".tmp"
    with open(tmp, "w") as f:
        json.dump({"left": float(left), "right": float(right), "mode": mode, "energy": float(energy),
                   "react": float(react), "t": time.time()}, f)
    os.replace(tmp, ANTENNA_FILE)


MOOD_OFFSET = 0.5   # in a personality, the sliders shift the pose by up to this much


def blend(cmd, brain, dt, ctx):
    """One step of what the antennas should do: (left, right) in -1..1."""
    if brain is None:
        return cmd["left"], cmd["right"]
    l, r = brain.step(cmd, dt, ctx)
    if cmd["mode"] == "manual" and not brain.oneshot:
        return l, r
    return (max(-1.0, min(1.0, l + MOOD_OFFSET * cmd["left"])),
            max(-1.0, min(1.0, r + MOOD_OFFSET * cmd["right"])))


def make_mood():
    """The antenna brain (personalities, keyed animations, cycle), or None."""
    try:
        from mini_bdx_runtime.antenna_moods import AntennaBrain
    except ImportError:
        try:
            from antenna_moods import AntennaBrain
        except ImportError:
            return None
    return AntennaBrain()


def sync_write_packet(addr, items):
    """SCS/STS SYNC WRITE to broadcast: items = [(id, bytes), ...], all same length."""
    n = len(items[0][1])
    params = [addr, n]
    for sid, data in items:
        params += [sid, *data]
    body = bytes([0xFE, len(params) + 2, 0x83, *params])
    return b"\xff\xff" + body + bytes([(~sum(body)) & 0xFF])


def be16(v):
    return [(v >> 8) & 0xFF, v & 0xFF]


def find_bus_fd():
    """The fd rustypot opened for the servo adapter in this process, or None."""
    for name in os.listdir("/proc/self/fd"):
        try:
            target = os.readlink(f"/proc/self/fd/{name}")
        except OSError:
            continue
        if _TTY.match(target):
            return int(name)
    return None


class ScsAntennas:
    """Call update() from the control loop thread after each joint write."""

    def __init__(self, config_path=CONFIG_PATH, log=print):
        self.log = log
        self.config_path = config_path
        self._next_cfg = 0.0
        try:
            self._cfg_mtime = os.stat(config_path).st_mtime_ns
        except OSError:
            self._cfg_mtime = None
        self.cfg = load_config(config_path)
        self.fd = None
        self.enabled = False
        self.torque = False
        self.pos = {}  # side -> float counts last sent (for rate limiting)
        self.sent = {}
        self.want = None
        self.cmd = None
        self.mood = make_mood()
        self._next_poll = 0.0
        self._last_t = None
        self.errors = 0
        if self.cfg is None:
            log("[ANTENNA] no antenna_servos in duck_config.json: antennas off")
            return
        self.fd = find_bus_fd()
        if self.fd is None:
            log("[ANTENNA] servo bus fd not found: antennas off")
            return
        self.enabled = True
        log(
            "[ANTENNA] SC0009 ids L%d R%d, centre %d/%d, range +/-%d/%d counts"
            % (self.cfg["left"]["id"], self.cfg["right"]["id"], self.cfg["left"]["center"],
               self.cfg["right"]["center"], self.cfg["left"]["range"], self.cfg["right"]["range"])
        )

    def _maybe_reload(self, now):
        """Pick up centre/range/direction edits from the dashboard (ids stay fixed)."""
        if now < self._next_cfg:
            return
        self._next_cfg = now + 1.0
        try:
            m = os.stat(self.config_path).st_mtime_ns
        except OSError:
            return
        if m == self._cfg_mtime:
            return
        self._cfg_mtime = m
        cfg = load_config(self.config_path)
        if cfg is None:
            return
        for s in SIDES:
            cfg[s]["id"] = self.cfg[s]["id"]
        self.cfg = cfg

    def _send(self, pkt):
        try:
            os.write(self.fd, pkt)
            return True
        except OSError as e:
            self.errors += 1
            if self.errors in (1, 10, 100):
                self.log(f"[ANTENNA] write failed ({self.errors}): {e}")
            return False

    def _set_torque(self, on):
        ids = [self.cfg[s]["id"] for s in SIDES]
        if self._send(sync_write_packet(REG_TORQUE, [(i, [1 if on else 0]) for i in ids])):
            self.torque = on

    def update(self, now=None, ctx=None):
        """ctx (optional): {"head": [4] rad, "vel": [3], "gyro": [3]} for the personalities."""
        if not self.enabled:
            return
        now = time.monotonic() if now is None else now
        if now >= self._next_poll:
            self._next_poll = now + POLL_S
            self._maybe_reload(now)
            cmd = read_command()
            if cmd is not None:
                self.cmd = cmd
        if self.cmd is None:
            return
        dt = 0.02 if self._last_t is None else min(0.1, max(0.0, now - self._last_t))
        self._last_t = now
        try:                     # never let an antenna bug take down the balance loop
            l, r = blend(self.cmd, self.mood, dt, ctx)
        except Exception as e:
            if not getattr(self, "_warned", False):
                self._warned = True
                print(f"[ANTENNA] motion error (holding pose): {type(e).__name__}: {e}", flush=True)
            return
        self.want = {"left": to_counts(self.cfg["left"], l), "right": to_counts(self.cfg["right"], r)}
        step = self.cfg["max_speed"] * dt
        for s in SIDES:
            cur = self.pos.get(s, float(self.cfg[s]["center"]))
            goal = self.want[s]
            self.pos[s] = cur + max(-step, min(step, goal - cur))
        goals = {s: int(round(self.pos[s])) for s in SIDES}
        if goals == self.sent and self.torque:
            return
        items = [(self.cfg[s]["id"], be16(goals[s])) for s in SIDES]
        if self._send(sync_write_packet(REG_GOAL, items)):
            self.sent = goals
            if not self.torque:
                self._set_torque(True)

    def stop(self, limp=False):
        """Leave the antennas where they are (holding), or limp."""
        if self.enabled and limp and self.torque:
            self._set_torque(False)

    def status(self):
        return {"enabled": self.enabled, "torque": self.torque, "goal": self.sent or None,
                "mode": (self.cmd or {}).get("mode"),
                "playing": self.mood.now_playing(self.cmd) if (self.mood and self.cmd) else None}
