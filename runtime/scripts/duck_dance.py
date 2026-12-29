"""Head dance for the Open Duck Mini (numpy only): beat-synced head targets for a balancing policy.

The legs are left to the policy (lively: stand and balance; step: step in place); the dance is all head. Feed
head_target(t) to PuppetPolicy.step() as the puppeteer input:

    dance = HeadDance(bpm=110)                  # or HeadDance(bpm, routine=[("nod", 8), ("tilt", 8), ...])
    t = 0.0
    while not dance.done(t):
        targets = policy.step(gyro, gravity, joint_pos, joint_vel, feet_contact, dance.head_target(t))
        t += 0.02

Head order and units as in duck_puppet_policy: (neck_pitch, head_pitch, head_yaw, head_roll) in rad, 0 = home.

Limits. Every target goes through the same slew limits as the robot runner (180 deg/s, 720 deg/s^2) and is clipped
to the range the lively policy was trained on AND the runner's safe head range, so what the policy sees in sim is
what the robot will do. Those limits allow about +-5 deg for a nod that must finish within one beat at 110 BPM, so
most moves take two beats per cycle (down on one beat, up on the next): every beat still gets a hit.

    python duck_dance.py --bpm 110 --plot dance.png      # preview the targets

On the robot (puppet_policy_runner.py with a lively or step policy running, duck_dance.py next to it):
    python3 duck_dance.py --play --bpm 110 --intensity 0.5   # start the dance now (start your music with it)
    python3 duck_dance.py --play --bpm 120 --intensity 1.2 --fast   # dance-trained policy only
    python3 duck_dance.py --stop
"""
from __future__ import annotations

import argparse
import json
import math
import os

import numpy as np

CONTROL_DT = 0.02
DANCE_FILE = "/dev/shm/odc_policy_dance.json"   # puppet_policy_runner.py starts a dance on each write
MAX_SPEED = math.radians(180.0)      # rad/s, runner head slew limits
MAX_ACCEL = math.radians(720.0)      # rad/s^2
# the head range the lively and dance policies were trained on (rad); the runner also applies its own range
HEAD_LO = np.array([-0.25, -0.55, -1.20, -0.38], np.float32)
HEAD_HI = np.array([0.70, 0.55, 1.20, 0.38], np.float32)
N, P, Y, R = 0, 1, 2, 3              # neck_pitch, head_pitch, head_yaw, head_roll


# --- moves -------------------------------------------------------------------------------------------------
# Every move is, per head joint j (neck_pitch, head_pitch, head_yaw, head_roll):
#     target_j(b) = center_j + cos_j * cos(2 pi b / period_j) + sin_j * sin(2 pi b / period_j)
# with b = beats since the move started. One table, used both here (robot playback) and by the dance training
# task (isaaclab/duck_tasks/dance_mdp.py), so what the policy trains on is what the robot plays.
#            center                    cos amplitude            sin amplitude           period (beats)
MOVE_TABLE = {
    # look down on the beat, up on the next: the classic groove nod
    "nod":    ((0.05, -0.12, 0.0, 0.0), (0.0, -0.28, 0.0, 0.0), (0.0, 0.0, 0.0, 0.0), (2, 2, 2, 2)),
    # pigeon: neck pushes forward and back, head counter-rotates to keep looking ahead
    "pigeon": ((0.25, -0.10, 0.0, 0.0), (0.25, -0.20, 0.0, 0.0), (0.0, 0.0, 0.0, 0.0), (2, 2, 2, 2)),
    # tilt the head side to side, one side per beat
    "tilt":   ((0.0, -0.05, 0.0, 0.0), (0.0, 0.0, 0.0, 0.0), (0.0, 0.0, 0.0, 0.30), (2, 2, 2, 2)),
    # look left, look right over four beats, nodding along
    "look":   ((0.0, -0.10, 0.0, 0.0), (0.0, -0.15, 0.0, 0.0), (0.0, 0.0, 0.85, 0.0), (2, 2, 4, 2)),
    # roll the head round in a circle (pitch and roll a quarter cycle apart), one circle per two beats
    "circle": ((0.10, -0.12, 0.0, 0.0), (0.0, -0.22, 0.0, 0.0), (0.0, 0.0, 0.0, 0.26), (2, 2, 2, 2)),
    # slow sway with a nod on every beat and a side lean every two
    "groove": ((0.10, -0.12, 0.0, 0.0), (0.0, -0.18, 0.0, 0.0), (0.0, 0.0, 0.50, 0.15), (2, 2, 8, 4)),
    # dip the whole neck down and spring back up
    "bounce": ((0.35, 0.0, 0.0, 0.0), (-0.30, 0.05, 0.0, 0.0), (0.0, 0.0, 0.0, 0.0), (2, 2, 2, 2)),
    # proud pose: chin up, a little head turn
    "pose":   ((-0.20, 0.25, 0.40, -0.15), (0.0, 0.0, 0.0, 0.0), (0.0, 0.0, 0.0, 0.0), (2, 2, 2, 2)),
    "home":   ((0.0, 0.0, 0.0, 0.0), (0.0, 0.0, 0.0, 0.0), (0.0, 0.0, 0.0, 0.0), (2, 2, 2, 2)),
}
MOVE_NAMES = list(MOVE_TABLE)
_TAB = {k: tuple(np.asarray(v, np.float32) for v in row) for k, row in MOVE_TABLE.items()}


def move_target(name: str, b: float, tempo: float = 1.0) -> np.ndarray:
    """Head target of move `name` at b beats; tempo 2 runs every cycle twice as fast (one-beat hits)."""
    c, a, sn, per = _TAB[name]
    w = 2 * math.pi * b * tempo / per
    return c + a * np.cos(w) + sn * np.sin(w)


MOVES = {k: (lambda b, _k=k: move_target(_k, b)) for k in MOVE_TABLE}

DEFAULT_ROUTINE = [
    ("home", 4), ("nod", 8), ("tilt", 8), ("pigeon", 8), ("look", 8), ("circle", 8),
    ("groove", 16), ("bounce", 8), ("nod", 4), ("pose", 4), ("home", 4),
]


class HeadDance:
    def __init__(self, bpm: float = 110.0, routine=None, blend_beats: float = 1.0, intensity: float = 1.0,
                 tempo: float = 1.0, max_speed: float = MAX_SPEED, max_accel: float = MAX_ACCEL):
        """routine: list of (move name, beats). blend_beats: crossfade between moves. intensity scales every move
        around home (lively: up to 1, try 0.5 first; dance policy: up to 1.4). tempo 2 = one-beat hits (dance
        policy only). max_speed / max_accel (rad/s, rad/s^2): the head slew limits."""
        self.bpm = float(bpm)
        self.beat_s = 60.0 / self.bpm
        self.routine = list(DEFAULT_ROUTINE if routine is None else routine)
        for name, _ in self.routine:
            if name not in MOVES:
                raise ValueError(f"unknown move {name!r}; moves: {sorted(MOVES)}")
        self.blend = float(blend_beats)
        self.intensity = float(intensity)
        self.tempo = float(tempo)
        self.max_speed, self.max_accel = float(max_speed), float(max_accel)
        self.starts = np.cumsum([0] + [b for _, b in self.routine])  # in beats
        self.total_beats = float(self.starts[-1])
        self.reset()

    @property
    def duration(self) -> float:
        return self.total_beats * self.beat_s

    def reset(self):
        self._pos = np.zeros(4, np.float32)
        self._vel = np.zeros(4, np.float32)
        self._last_t = None

    def done(self, t: float) -> bool:
        return t >= self.duration + 1.0

    def move_at(self, t: float) -> str:
        b = t / self.beat_s
        i = int(np.searchsorted(self.starts, b, side="right") - 1)
        return self.routine[min(max(i, 0), len(self.routine) - 1)][0]

    def raw_target(self, t: float) -> np.ndarray:
        """Choreographed target before slew limiting."""
        b = t / self.beat_s
        if b >= self.total_beats:
            return np.zeros(4, np.float32)
        i = int(np.searchsorted(self.starts, b, side="right") - 1)
        name = self.routine[i][0]
        local = b - self.starts[i]
        cur = move_target(name, local, self.tempo)
        if i > 0 and local < self.blend:  # crossfade from the previous move (smoothstep)
            prev_name = self.routine[i - 1][0]
            prev = move_target(prev_name, b - self.starts[i - 1], self.tempo)
            w = local / self.blend
            w = w * w * (3 - 2 * w)
            cur = (1 - w) * prev + w * cur
        return np.clip(self.intensity * cur, HEAD_LO, HEAD_HI)

    def head_target(self, t: float) -> np.ndarray:
        """Target at time t (s), slew-limited like the robot runner. Call once per control step, t increasing."""
        dt = CONTROL_DT if self._last_t is None else max(t - self._last_t, 1e-4)
        self._last_t = t
        goal = self.raw_target(t)
        # accel-limited approach that can still stop in time (as a servo slew limiter would)
        err = goal - self._pos
        sp, ac = self.max_speed, self.max_accel
        v_stop = np.sqrt(2 * ac * np.abs(err)) * np.sign(err)
        v_want = np.clip(np.clip(err / dt, -sp, sp), -np.abs(v_stop), np.abs(v_stop))
        dv = np.clip(v_want - self._vel, -ac * dt, ac * dt)
        self._vel = np.clip(self._vel + dv, -sp, sp)
        self._pos = np.clip(self._pos + self._vel * dt, HEAD_LO, HEAD_HI)
        return self._pos.copy()

    def track(self):
        """(t, raw, limited) over the whole dance at the control rate, for previews."""
        self.reset()
        ts = np.arange(0.0, self.duration + 1.0, CONTROL_DT)
        raw = np.array([self.raw_target(t) for t in ts])
        lim = np.array([self.head_target(t) for t in ts])
        self.reset()
        return ts, raw, lim


def _plot(dance: HeadDance, path: str):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    ts, raw, lim = dance.track()
    names = ["neck_pitch", "head_pitch", "head_yaw", "head_roll"]
    fig, axes = plt.subplots(4, 1, figsize=(13, 8), sharex=True)
    for k, ax in enumerate(axes):
        ax.plot(ts, np.degrees(raw[:, k]), color="#bbb", lw=1, label="choreography")
        ax.plot(ts, np.degrees(lim[:, k]), color="#2a6fdb", lw=1.6, label="sent (slew-limited)")
        ax.set_ylabel(f"{names[k]}\n(deg)")
        for s in dance.starts[:-1]:
            ax.axvline(s * dance.beat_s, color="#eee", lw=0.8, zorder=0)
    for i, (name, _) in enumerate(dance.routine):
        axes[0].text(dance.starts[i] * dance.beat_s + 0.1, axes[0].get_ylim()[1], name, va="top", fontsize=8)
    axes[0].legend(loc="lower right", fontsize=8)
    axes[-1].set_xlabel(f"time (s)  -  {dance.bpm:.0f} BPM, {dance.duration:.0f} s")
    fig.tight_layout()
    fig.savefig(path, dpi=110)


if __name__ == "__main__":
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--bpm", type=float, default=110.0)
    ap.add_argument("--intensity", type=float, default=1.0)
    ap.add_argument("--plot", help="save a preview PNG")
    ap.add_argument("--play", action="store_true", help="tell the running policy runner to dance now")
    ap.add_argument("--stop", action="store_true", help="stop a dance in progress")
    ap.add_argument("--fast", action="store_true", help="one-beat moves (dance-trained policies only)")
    a = ap.parse_args()
    if a.play or a.stop:
        msg = {"stop": True} if a.stop else {"bpm": a.bpm, "intensity": max(a.intensity, 0.0), "fast": a.fast}
        tmp = DANCE_FILE + ".tmp"
        with open(tmp, "w") as f:
            json.dump(msg, f)
        os.replace(tmp, DANCE_FILE)
        print("stop sent" if a.stop else f"dance sent: {msg} ({HeadDance(a.bpm).duration:.0f} s)")
        raise SystemExit(0)
    # a fast dance plays with the dance policy's head limits (its manifest: 300 deg/s, 2000 deg/s^2)
    lim_kw = {"max_speed": math.radians(300.0), "max_accel": math.radians(2000.0)} if a.fast else {}
    d = HeadDance(a.bpm, intensity=a.intensity, tempo=2.0 if a.fast else 1.0, **lim_kw)
    ts, raw, lim = d.track()
    lag = np.abs(raw - lim).max(axis=0)
    print(f"{len(d.routine)} moves, {d.total_beats:.0f} beats, {d.duration:.1f} s at {d.bpm:.0f} BPM")
    print("largest gap choreography -> sent (deg):", np.round(np.degrees(lag), 1))
    if a.plot:
        _plot(d, a.plot)
        print("preview:", a.plot)
