"""Antenna personalities: procedural, lively motion for the two antennas.

AntennaMood(mode).step(dt, ctx) -> (left, right) in -1..1, where +1 = up/perked and
-1 = down/drooped (after calibration on the dashboard). Pure Python, no I/O.

A personality is a resting pose + breathing + a small tremble + random gestures
(twitch, perk, wiggle, droop, tilt, ...), all passed through a damped spring so the
motion overshoots and settles like something soft and alive. It also reacts to
the context (optional): the head puppet input, walking speed and sudden bumps.

ctx keys (all optional): head = [neck_pitch, head_pitch, head_yaw, head_roll] rad,
vel = [vx, vy, wz], gyro = [x, y, z] rad/s.
"""
import math


def _vec(v, n):
    """ctx values may be lists, tuples or numpy arrays (never use `v or default` on arrays)."""
    out = [] if v is None else [float(x) for x in list(v)[:n]]
    return out + [0.0] * (n - len(out))
import random

# pose: resting (left, right). breathe: (amp, hz, phase between sides in turns: 0 =
# together, 0.5 = alternating). jitter: (amp, hz). gap: seconds between gestures.
# gestures: weights. spring: (omega rad/s, zeta). react: how much the context moves them.
MOODS = {
    "calm": dict(label="Calm", pose=(0.15, 0.15), breathe=(0.22, 0.13, 0.0), jitter=(0.0, 0),
                 gap=(5, 11), gestures={"twitch": 3, "perk": 1, "tilt": 1}, spring=(9, 0.8), react=0.6,
                 help="Slow breathing sway with the odd twitch. A relaxed resting duck."),
    "happy": dict(label="Happy", pose=(0.4, 0.4), breathe=(0.18, 1.6, 0.0), jitter=(0.0, 0),
                  gap=(2, 5), gestures={"wiggle": 3, "bounce": 3, "perk": 2, "twitch": 1}, spring=(16, 0.35),
                  react=1.0, help="Perky and bouncy, with frequent excited wiggles."),
    "curious": dict(label="Curious", pose=(0.3, 0.1), breathe=(0.1, 0.3, 0.25), jitter=(0.0, 0),
                    gap=(1.5, 4), gestures={"tilt": 4, "twitch": 3, "double": 2, "perk": 1}, spring=(12, 0.5),
                    react=1.3, help="Asymmetric and searching: one antenna perks, the other dips, and they "
                                    "follow where the head looks."),
    "alert": dict(label="Alert", pose=(0.85, 0.85), breathe=(0.03, 0.5, 0.0), jitter=(0.04, 7),
                  gap=(1.2, 3.5), gestures={"twitch": 4, "double": 3, "flick": 2}, spring=(22, 0.6),
                  react=1.5, help="Straight up and listening, with sharp twitches. Startles at bumps."),
    "sleepy": dict(label="Sleepy", pose=(-0.6, -0.6), breathe=(0.12, 0.08, 0.1), jitter=(0.0, 0),
                   gap=(7, 15), gestures={"yawn": 3, "droop": 2, "twitch": 1}, spring=(5, 0.9), react=0.3,
                   help="Drooping and slow; now and then a yawn lifts them before they sag again."),
    "shy": dict(label="Shy", pose=(-0.35, -0.35), breathe=(0.05, 0.4, 0.0), jitter=(0.05, 3.5),
                gap=(3, 7), gestures={"hide": 3, "peek": 3, "twitch": 1}, spring=(10, 0.7), react=0.8,
                help="Low and trembling. Hides (drops) when startled, then slowly peeks back up."),
    "grumpy": dict(label="Grumpy", pose=(-0.1, -0.1), breathe=(0.0, 0, 0), jitter=(0.0, 0),
                   gap=(2.5, 6), gestures={"flick": 4, "tilt": 1, "twitch": 2}, spring=(25, 0.75), react=0.5,
                   help="Flat and still, then sharp annoyed flicks."),
    "party": dict(label="Party", pose=(0.2, 0.2), breathe=(0.65, 2.0, 0.5), jitter=(0.0, 0),
                  gap=(2, 4), gestures={"wiggle": 3, "bounce": 2, "perk": 1}, spring=(14, 0.4), react=0.7,
                  help="Big alternating dance at 2 Hz with wiggle breaks."),
}
MODES = ["manual"] + list(MOODS)


def _clip(v, lo=-1.0, hi=1.0):
    return lo if v < lo else hi if v > hi else v


def _bump(x):
    """0..1 -> smooth 0->1->0."""
    return math.sin(math.pi * _clip(x, 0.0, 1.0)) if 0.0 < x < 1.0 else 0.0


class _Spring:
    def __init__(self, x=0.0):
        self.x, self.v = x, 0.0

    def step(self, target, dt, omega, zeta):
        # semi-implicit Euler in small substeps: stable for omega*dt up to ~0.5
        n = max(1, int(math.ceil(dt * omega / 0.3)))
        h = dt / n
        for _ in range(n):
            a = omega * omega * (target - self.x) - 2.0 * zeta * omega * self.v
            self.v += a * h
            self.x += self.v * h
        return self.x


class AntennaMood:
    def __init__(self, mode="calm", energy=1.0, react=1.0, seed=None):
        self.rng = random.Random(seed)
        self.t = 0.0
        self.springs = (_Spring(), _Spring())
        self.gesture = None          # (name, start, duration, side, size)
        self.next_gesture = 0.0
        self.startle = 0.0           # decays; set by a bump
        self.head_f = [0.0, 0.0, 0.0, 0.0]
        self.set(mode, energy, react)

    def set(self, mode, energy=None, react=None):
        mode = mode if mode in MOODS else "calm"
        if getattr(self, "mode", None) != mode:
            self.mode, self.p = mode, MOODS[mode]
            self.gesture = None
            self.next_gesture = self.t + self.rng.uniform(0.5, 1.5)
        if energy is not None:
            self.energy = _clip(float(energy), 0.2, 1.5)
        if react is not None:
            self.react = _clip(float(react), 0.0, 2.0)

    # gesture shapes: (duration s, fn(u, side, size) -> (dl, dr)) with u in 0..1
    def _shape(self, name, u, side, size):
        one = (1.0, 0.0) if side == 0 else (0.0, 1.0)
        if name == "twitch":            # one side, quick up and back
            b = _bump(u) * size
            return one[0] * b, one[1] * b
        if name == "double":            # two quick twitches of one side
            b = (_bump(u * 2) if u < 0.5 else _bump(u * 2 - 1)) * size
            return one[0] * b, one[1] * b
        if name == "flick":             # both down sharp, snap back
            b = -_bump(u) * size
            return b, b
        if name == "perk":              # both up fast, ease back
            b = size * (u / 0.2 if u < 0.2 else 1.0 - (u - 0.2) / 0.8)
            return b, b
        if name == "wiggle":            # fast alternating
            w = math.sin(2 * math.pi * 4.0 * u * self._dur) * size * _bump(u)
            return w, -w
        if name == "bounce":            # in-phase bounces
            w = abs(math.sin(math.pi * 3 * u)) * size
            return w, w
        if name == "tilt":              # one up, one down, hold, return
            env = _clip(min(u / 0.15, (1 - u) / 0.15), 0, 1)
            s = 1 if side == 0 else -1
            return s * size * env, -s * size * env
        if name in ("droop", "hide"):   # drop, hold, recover slowly
            env = _clip(min(u / 0.1, (1 - u) / 0.5), 0, 1)
            return -size * env, -size * env
        if name in ("yawn", "peek"):    # rise slowly, hold, sag back
            env = _clip(min(u / 0.4, (1 - u) / 0.4), 0, 1)
            return size * env, size * env
        return 0.0, 0.0

    DURATIONS = {"twitch": 0.3, "double": 0.6, "flick": 0.28, "perk": 1.1, "wiggle": 0.9, "bounce": 0.9,
                 "tilt": (1.5, 3.0), "droop": (2.0, 3.5), "hide": (1.5, 2.5), "yawn": (2.5, 4.0), "peek": (2.0, 3.0)}
    SIZES = {"twitch": (0.35, 0.6), "double": (0.3, 0.5), "flick": (0.5, 0.8), "perk": (0.3, 0.5),
             "wiggle": (0.35, 0.55), "bounce": (0.2, 0.35), "tilt": (0.3, 0.55), "droop": (0.3, 0.5),
             "hide": (0.5, 0.7), "yawn": (0.8, 1.2), "peek": (0.4, 0.6)}

    def _start_gesture(self, name=None):
        g = self.p["gestures"]
        if name is None:
            names, w = zip(*g.items())
            name = self.rng.choices(names, w)[0]
        d = self.DURATIONS[name]
        d = self.rng.uniform(*d) if isinstance(d, tuple) else d
        d /= max(0.5, self.energy) ** 0.5           # more energy, snappier
        self._dur = d
        self.gesture = (name, self.t, d, self.rng.randrange(2), self.rng.uniform(*self.SIZES[name]))
        lo, hi = self.p["gap"]
        self.next_gesture = self.t + d + self.rng.uniform(lo, hi) / max(0.3, self.energy)

    def step(self, dt, ctx=None):
        p, e = self.p, self.energy
        self.t += dt
        t = self.t
        ctx = ctx or {}
        # resting pose + breathing + tremble
        amp, hz, ph = p["breathe"]
        hz *= 0.6 + 0.4 * e
        bl = amp * e * math.sin(2 * math.pi * hz * t)
        br = amp * e * math.sin(2 * math.pi * (hz * t - ph))
        ja, jh = p["jitter"]
        if ja:
            bl += ja * math.sin(2 * math.pi * jh * t + 1.3) * (0.6 + 0.4 * math.sin(2.1 * t))
            br += ja * math.sin(2 * math.pi * jh * 1.07 * t) * (0.6 + 0.4 * math.sin(1.7 * t))
        l, r = p["pose"][0] + bl, p["pose"][1] + br
        # gestures
        if self.gesture is None and t >= self.next_gesture:
            self._start_gesture()
        if self.gesture is not None:
            name, t0, d, side, size = self.gesture
            u = (t - t0) / d
            if u >= 1.0:
                self.gesture = None
            else:
                dl, dr = self._shape(name, u, side, size * min(1.3, e))
                l, r = l + dl, r + dr
        # reactions to the context
        k = self.react * p["react"]
        if k > 0:
            head = _vec(ctx.get("head"), 4)
            a = min(1.0, dt * 4.0)
            self.head_f = [f + a * (h - f) for f, h in zip(self.head_f, head[:4])]
            neck, hp, yaw, roll = self.head_f
            # look left (+yaw): the left antenna swings back (down), the right forward
            l += k * (-0.5 * yaw + 0.6 * roll)
            r += k * (0.5 * yaw - 0.6 * roll)
            # head up (negative pitch on this duck feels like "looking up"): antennas rise
            lift = -0.6 * (hp + neck)
            l += k * lift
            r += k * lift
            vel = _vec(ctx.get("vel"), 3)
            sweep = -1.5 * max(0.0, vel[0])            # walking forward: swept back
            l += k * (sweep - 0.25 * vel[2])
            r += k * (sweep + 0.25 * vel[2])
            gyro = ctx.get("gyro")
            if gyro is not None:
                jolt = math.sqrt(sum(float(g) ** 2 for g in list(gyro)[:3]))
                if jolt > 2.5 and self.startle < 0.2 and not (self.gesture and self.gesture[0] == "hide"):
                    if "hide" in p["gestures"]:   # shy: duck down instead of perking up
                        self._start_gesture("hide")
                    else:
                        self.startle = 1.0
            if self.startle > 0:
                s = self.startle * k * 0.6
                l, r = l + s, r + s
                self.startle = max(0.0, self.startle - dt * 1.5)
        om, ze = p["spring"]
        om *= 0.7 + 0.3 * e
        l = self.springs[0].step(_clip(l), dt, om, ze)
        r = self.springs[1].step(_clip(r), dt, om, ze)
        return _clip(l), _clip(r)


# ── Keyed animations ────────────────────────────────────────────────────────────
# Each is a list of keys (t seconds, left, right), eased between keys (smoothstep).
def _alternate(n, hz, amp, rest=0.4):
    keys, step = [(0.0, 0.0, 0.0)], 0.5 / hz
    for i in range(n):
        s = amp if i % 2 == 0 else -amp
        keys.append((step * (i + 1), s, -s))
    keys.append((step * (n + 1) + rest, 0.0, 0.0))
    return keys


ANIMATIONS = {
    "wave": dict(label="Wave", help="Left then right, like waving hello.",
                 keys=[(0, 0, 0), (.3, .8, -.2), (.6, -.2, .8), (.9, .8, -.2), (1.2, -.2, .8), (1.6, 0, 0)]),
    "boing": dict(label="Boing", help="Spring up, overshoot, settle.",
                  keys=[(0, 0, 0), (.15, 1, 1), (.32, -.35, -.35), (.48, .5, .5), (.64, -.12, -.12), (.85, 0, 0)]),
    "heartbeat": dict(label="Heartbeat", help="Two quick lifts, a rest, twice.",
                      keys=[(0, 0, 0), (.1, .6, .6), (.2, 0, 0), (.3, .45, .45), (.45, 0, 0), (1.0, 0, 0),
                            (1.1, .6, .6), (1.2, 0, 0), (1.3, .45, .45), (1.45, 0, 0), (2.0, 0, 0)]),
    "question": dict(label="Question?", help="One up, one down, a little bob, back.",
                     keys=[(0, 0, 0), (.4, .9, -.3), (1.4, .9, -.3), (1.5, 1, -.3), (1.6, .85, -.3), (2.3, 0, 0)]),
    "sad": dict(label="Sad droop", help="Slowly droop, sag, recover.",
                keys=[(0, 0, 0), (1.2, -.9, -.9), (2.4, -.85, -.9), (2.8, -.95, -.95), (3.8, 0, 0)]),
    "excited": dict(label="Excited", help="Fast alternating flutter.", keys=_alternate(10, 5.0, .6)),
    "flipflop": dict(label="Flip-flop", help="Swap up and down four times.",
                     keys=[(0, 0, 0), (.3, .8, -.8), (.8, .8, -.8), (1.1, -.8, .8), (1.6, -.8, .8), (1.9, .8, -.8),
                           (2.4, .8, -.8), (2.7, -.8, .8), (3.2, -.8, .8), (3.6, 0, 0)]),
    "semaphore": dict(label="Semaphore", help="Held poses: up, split, other split, down.",
                      keys=[(0, 0, 0), (.3, 1, 1), (.8, 1, 1), (1.1, 1, -1), (1.6, 1, -1), (1.9, -1, 1), (2.4, -1, 1),
                            (2.7, -1, -1), (3.2, -1, -1), (3.6, 0, 0)]),
    "ticktock": dict(label="Tick-tock", help="Metronome, small and even.", keys=_alternate(8, 1.0, .35, rest=.5)),
    "peek": dict(label="Peek", help="Sneak one up slowly, drop it fast, then the other.",
                 keys=[(0, -.4, -.4), (1.2, .7, -.4), (1.35, -.4, -.4), (1.8, -.4, -.4), (3.0, -.4, .7), (3.15, -.4, -.4),
                       (3.8, 0, 0)]),
    "stretch": dict(label="Stretch", help="Slow reach all the way up, hold, relax.",
                    keys=[(0, 0, 0), (1.5, 1, 1), (2.3, 1, 1), (2.5, .9, .9), (3.8, 0, 0)]),
}


def _smooth(u):
    return u * u * (3 - 2 * u)


class KeyedPlayer:
    def __init__(self, name):
        self.name = name
        self.keys = ANIMATIONS[name]["keys"]
        self.duration = self.keys[-1][0]

    def at(self, t):
        k = self.keys
        if t <= k[0][0]:
            return k[0][1], k[0][2]
        for a, b in zip(k, k[1:]):
            if t <= b[0]:
                u = _smooth((t - a[0]) / max(1e-6, b[0] - a[0]))
                return a[1] + (b[1] - a[1]) * u, a[2] + (b[2] - a[2]) * u
        return k[-1][1], k[-1][2]


class Cycler:
    """Plays a playlist of keyed animations and personalities, one after another.
    playlist: names from ANIMATIONS or MOODS (empty = every keyed animation).
    hold: seconds a personality item lasts. gap: rest between items (calm idle)."""

    def __init__(self, rng):
        self.rng = rng
        self.order, self.idx = [], -1
        self.item, self.t, self.length = None, 0.0, 0.0
        self.resting = 0.0
        self.sig = None
        self.mood = AntennaMood("calm", seed=rng.random())
        self.rest_mood = AntennaMood("calm", energy=0.5, seed=rng.random())

    def _items(self, playlist):
        items = [n for n in (playlist or []) if n in ANIMATIONS or n in MOODS]
        return items or list(ANIMATIONS)

    def _next(self, items, shuffle, hold):
        if self.idx + 1 >= len(self.order):
            self.order = list(items)
            if shuffle:
                self.rng.shuffle(self.order)
                if len(self.order) > 1 and self.item and self.order[0] == self.item[0]:
                    self.order.append(self.order.pop(0))
            self.idx = -1
        self.idx += 1
        name = self.order[self.idx]
        if name in ANIMATIONS:
            p = KeyedPlayer(name)
            self.item, self.length = (name, p), p.duration
        else:
            self.mood.set(name)
            self.item, self.length = (name, None), hold
        self.t = 0.0

    def current(self):
        return None if self.item is None or self.resting > 0 else self.item[0]

    def step(self, dt, cmd, ctx):
        items = self._items(cmd.get("playlist"))
        shuffle, gap = bool(cmd.get("shuffle")), _clip(float(cmd.get("gap", 1.5)), 0.0, 30.0)
        hold = _clip(float(cmd.get("hold", 8.0)), 2.0, 60.0)
        energy = _clip(float(cmd.get("energy", 1.0)), 0.2, 1.5)
        sig = (tuple(items), shuffle)
        if sig != self.sig:                 # playlist changed: start over
            self.sig, self.order, self.idx, self.item, self.resting = sig, [], -1, None, 0.0
        if self.resting > 0:
            self.resting -= dt
            return self.rest_mood.step(dt, ctx)
        if self.item is None:
            self._next(items, shuffle, hold)
        speed = 0.6 + 0.4 * energy
        self.t += dt * (speed if self.item[1] is not None else 1.0)
        if self.item[1] is not None:
            l, r = self.item[1].at(self.t)
            amp = min(1.3, 0.7 + 0.3 * energy)
            out = (_clip(l * amp), _clip(r * amp))
        else:
            self.mood.set(self.item[0], energy, cmd.get("react", 1.0))
            out = self.mood.step(dt, ctx)
        if self.t >= self.length:
            self.item = None
            self.resting = gap
        return out


class AntennaBrain:
    """Everything the antennas can do, from one command dict:
    mode "manual" | a personality | "cycle"; plus a one-shot "play": {"name", "t"}."""

    def __init__(self, seed=None):
        self.rng = random.Random(seed)
        self.mood = AntennaMood("calm", seed=self.rng.random())
        self.cycler = Cycler(self.rng)
        self.oneshot = None          # (KeyedPlayer, t)
        self.played_t = None
        self.first = True

    def now_playing(self, cmd):
        if self.oneshot:
            return self.oneshot[0].name
        if cmd.get("mode") == "cycle":
            return self.cycler.current()
        return cmd.get("mode")

    def step(self, cmd, dt, ctx=None):
        play = cmd.get("play") if isinstance(cmd.get("play"), dict) else None
        if play and play.get("name") in ANIMATIONS:
            pt = play.get("t")
            if self.first:
                self.played_t = pt              # don't replay an old request on start
            elif pt != self.played_t:
                self.played_t = pt
                self.oneshot = (KeyedPlayer(play["name"]), 0.0)
        self.first = False
        mode = cmd.get("mode", "manual")
        if self.oneshot:
            p, t = self.oneshot
            t += dt
            self.oneshot = (p, t) if t < p.duration else None
            return p.at(t)
        if mode == "cycle":
            return self.cycler.step(dt, cmd, ctx)
        if mode in MOODS:
            self.mood.set(mode, cmd.get("energy", 1.0), cmd.get("react", 1.0))
            return self.mood.step(dt, ctx)
        return cmd.get("left", 0.0), cmd.get("right", 0.0)
