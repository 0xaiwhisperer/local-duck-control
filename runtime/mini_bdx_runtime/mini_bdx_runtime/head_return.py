"""Gentle head motion for puppeting, so a heavy head doesn't upset balance.

Two stages, applied in this order to the head commands Studio sends:

1. HeadReturn: when a key is released (its value drops to 0), ease that axis
   back to 0 over `head_return_seconds` instead of snapping. Any new non-zero
   command wins at once, mid-return included.

2. HeadSlew: limit how fast (deg/s) and how hard (deg/s^2) each head joint may
   move toward whatever stage 1 asks for. Every movement, press or release,
   starts gently, cruises at most `head_max_speed`, and slows into its target
   without overshoot. This is what keeps the body from being thrown by the
   head's inertia.

duck_config.json keys (0 turns that stage off, i.e. the stock behaviour):
    "head_return_seconds": 2.0
    "head_max_speed": 40      degrees per second
    "head_max_accel": 120     degrees per second squared
"""

import math

DEFAULT_SECONDS = 2.0
MAX_SECONDS = 10.0
DEFAULT_MAX_SPEED_DPS = 40.0
DEFAULT_MAX_ACCEL_DPS2 = 120.0


def _clamped(raw, default, lo, hi):
    try:
        value = float(raw)
    except (TypeError, ValueError):
        return default
    if value != value:  # NaN
        return default
    return min(max(value, lo), hi)


def seconds_from_config(raw) -> float:
    """head_return_seconds -> 0..10 s; junk -> default."""
    return _clamped(raw, DEFAULT_SECONDS, 0.0, MAX_SECONDS)


def speed_from_config(raw) -> float:
    """head_max_speed (deg/s) -> 0..720; 0 = unlimited; junk -> default."""
    return _clamped(raw, DEFAULT_MAX_SPEED_DPS, 0.0, 720.0)


def accel_from_config(raw) -> float:
    """head_max_accel (deg/s^2) -> 0..5000; 0 = unlimited; junk -> default."""
    return _clamped(raw, DEFAULT_MAX_ACCEL_DPS2, 0.0, 5000.0)


class HeadReturn:
    """Stage 1: ease released axes back to 0 over `seconds` (cosine)."""

    def __init__(self, n: int = 4, seconds: float = DEFAULT_SECONDS):
        self.seconds = seconds_from_config(seconds)
        self.value = [0.0] * n
        # per axis: (release time, value at release) while returning, else None
        self._release = [None] * n

    @property
    def returning(self) -> bool:
        return any(r is not None for r in self._release)

    def update(self, target, now: float) -> list:
        for i in range(len(self.value)):
            try:
                t = float(target[i])
            except (IndexError, TypeError, ValueError):
                t = 0.0
            if t != t:  # NaN
                t = 0.0
            if t != 0.0 or self.seconds <= 0.0:
                self.value[i] = t
                self._release[i] = None
                continue
            if self.value[i] == 0.0:
                self._release[i] = None
                continue
            if self._release[i] is None:
                self._release[i] = (now, self.value[i])
            t0, v0 = self._release[i]
            f = (now - t0) / self.seconds
            if f >= 1.0:
                self.value[i] = 0.0
                self._release[i] = None
            else:
                self.value[i] = v0 * 0.5 * (1.0 + math.cos(math.pi * max(f, 0.0)))
        return list(self.value)


class HeadSlew:
    """Stage 2: speed- and acceleration-limited tracking, in radians.

    Each axis moves toward its target with |velocity| <= max_speed and
    |acceleration| <= max_accel, braking early enough to stop on the target.
    max_speed / max_accel are given in degrees (per s, per s^2); 0 = no limit.
    """

    def __init__(self, initial, max_speed_dps=DEFAULT_MAX_SPEED_DPS,
                 max_accel_dps2=DEFAULT_MAX_ACCEL_DPS2):
        self.value = [float(v) for v in initial]
        self.vel = [0.0] * len(self.value)
        self.max_speed = math.radians(speed_from_config(max_speed_dps))
        self.max_accel = math.radians(accel_from_config(max_accel_dps2))
        self._last = None
        self._target = list(self.value)

    @property
    def enabled(self) -> bool:
        return self.max_speed > 0.0 or self.max_accel > 0.0

    @property
    def moving(self) -> bool:
        return any(v != 0.0 for v in self.vel) or any(
            abs(a - b) > 1e-6 for a, b in zip(self.value, self._target)
        )

    def update(self, target, now: float) -> list:
        tgt = []
        for i in range(len(self.value)):
            try:
                t = float(target[i])
            except (IndexError, TypeError, ValueError):
                t = self.value[i]
            tgt.append(self.value[i] if t != t else t)
        self._target = tgt
        if not self.enabled:
            self.value = list(tgt)
            self.vel = [0.0] * len(tgt)
            self._last = now
            return list(self.value)
        dt = 0.0 if self._last is None else min(max(now - self._last, 0.0), 0.1)
        self._last = now
        if dt == 0.0:
            return list(self.value)
        vmax = self.max_speed if self.max_speed > 0.0 else float("inf")
        amax = self.max_accel if self.max_accel > 0.0 else float("inf")
        for i, t in enumerate(tgt):
            err = t - self.value[i]
            if abs(err) < 1e-6 and abs(self.vel[i]) < 1e-3:
                self.value[i], self.vel[i] = t, 0.0
                continue
            # fastest speed that can still brake to a stop on the target
            brake = math.sqrt(2.0 * amax * abs(err)) if amax != float("inf") else vmax
            v_want = math.copysign(min(vmax, brake, abs(err) / dt), err)
            dv = v_want - self.vel[i]
            if amax != float("inf"):
                dv = max(-amax * dt, min(amax * dt, dv))
            self.vel[i] += dv
            step = self.vel[i] * dt
            if (err > 0 and step >= err) or (err < 0 and step <= err):
                self.value[i], self.vel[i] = t, 0.0  # arrived, no overshoot
            else:
                self.value[i] += step
        return list(self.value)
