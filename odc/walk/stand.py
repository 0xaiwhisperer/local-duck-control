"""Stand: ease the duck from wherever its joints are to the walk's crouch (HWI.init_pos) and hold
it there, streaming the IMU, until told to stop. Uses the ODC runtime's own HWI and Imu classes
with $DUCK_CONFIG, so offsets, signs, servo ids, axis remap and imu_level are what the walk uses.

  status   /dev/shm/odc_stand.json   (~10 Hz: phase, IMU raw + corrected, joints, errors)
  SIGTERM  ease the stiffness down, then switch the servos off (legs go limp: hold the duck)
  SIGUSR1  exit and leave the servos holding the crouch (hand-over to the walk, no drop)

Run with cwd = ~/odc/runtime/scripts (imu_calib_data.pkl lives there).
Safety: if the body tips more than 50 deg from upright while standing, the servos are switched off.
"""
import json
import math
import os
import signal
import sys
import time
from collections import deque

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from imu_sample import level_rotation, tilt_of  # noqa: E402

CONFIG = os.path.expanduser(os.environ.get("DUCK_CONFIG", "~/duck_config.json"))
STATUS = "/dev/shm/odc_stand.json"
EASE_S = 3.0          # pose ramp
KP_EASE = 8.0         # stiffness while easing into the crouch
KP_HOLD = 30.0        # the walk's own kp (v2_rl_walk_mujoco -p default)
TIP_DEG = 50.0

mode = {"stop": None}
signal.signal(signal.SIGTERM, lambda *a: mode.update(stop="release"))
signal.signal(signal.SIGINT, lambda *a: mode.update(stop="release"))
signal.signal(signal.SIGUSR1, lambda *a: mode.update(stop="handover"))


def write_status(d):
    d["t"] = time.time()
    tmp = STATUS + ".tmp"
    with open(tmp, "w") as f:
        json.dump(d, f)
    os.replace(tmp, STATUS)


def main():
    from mini_bdx_runtime.duck_config import DuckConfig
    from mini_bdx_runtime.rustypot_position_hwi import HWI
    from mini_bdx_runtime.raw_imu import Imu

    st = {"phase": "starting", "error": None}
    write_status(st)
    cfg_json = json.load(open(CONFIG))
    dc = DuckConfig(config_json_path=CONFIG)
    hwi = HWI(dc)
    imu = Imu(sampling_freq=50, user_pitch_bias=0, upside_down=dc.imu_upside_down)
    names = list(hwi.joints.keys())
    goal = dict(hwi.init_pos)

    # start from where the joints are, so nothing jumps
    start = hwi.get_present_positions()
    if start is None or len(start) != len(names):
        raise SystemExit("could not read all joints (servo bus): nothing switched on")
    start = dict(zip(names, [float(x) for x in start]))
    n = len(names)
    hwi.set_kps(np.ones(n) * KP_EASE)
    hwi.set_position_all(start)        # goal = where it is, before torque comes on: no snap
    for name in names:
        hwi.set_joint_torque(name, True)

    acc = deque(maxlen=40)
    lvl_mtime, R = None, None
    t0 = time.time()
    cur = dict(start)                  # the commanded pose, streamed for the dashboard's 3D twin
    phase = "easing"
    last_status = 0.0
    try:
        while mode["stop"] is None:
            now = time.time()
            if phase == "easing":
                a = min(1.0, (now - t0) / EASE_S)
                a = a * a * (3 - 2 * a)   # smoothstep
                cur = {k: start[k] + (goal[k] - start[k]) * a for k in names}
                hwi.set_position_all(cur)
                if now - t0 >= EASE_S:
                    hwi.set_kps(np.ones(n) * KP_HOLD)
                    phase = "holding"
            d = imu.get_data()
            if d and d.get("accelero") is not None:
                acc.append([float(x) for x in d["accelero"]])
            if now - last_status > 0.1 and acc:
                last_status = now
                try:   # the zero can change while standing: re-read it when the file changes
                    m = os.stat(CONFIG).st_mtime_ns
                    if m != lvl_mtime:
                        lvl_mtime = m
                        lv = json.load(open(CONFIG)).get("imu_level")
                        R = level_rotation(lv["g"]) if lv and len(lv.get("g", [])) == 3 else None
                except Exception:
                    pass
                A = np.array(acc)
                mean = A[-10:].mean(axis=0)
                raw = dict(zip(("pitch", "roll", "tilt"), tilt_of(mean)))
                st = {"phase": phase, "error": None, "raw": raw,
                      "accel": [round(float(x), 3) for x in A.mean(axis=0)],
                      "spread": round(float(A.std(axis=0).max()), 3),
                      "norm": round(float(np.linalg.norm(A.mean(axis=0))), 3), "n": len(acc),
                      "corrected": dict(zip(("pitch", "roll", "tilt"), tilt_of(R @ mean))) if R is not None else None,
                      "elapsed": round(now - t0, 1), "joints": {k: round(float(v), 4) for k, v in cur.items()}}
                write_status(st)
                if phase == "holding" and raw["tilt"] > TIP_DEG:
                    st.update(phase="tipped", error="body tipped %.0f deg: servos off" % raw["tilt"])
                    write_status(st)
                    mode["stop"] = "release"
            time.sleep(0.02)
    except Exception as e:
        st.update(phase="error", error="%s: %s" % (type(e).__name__, e))
        write_status(st)
        mode["stop"] = "release"
    finally:
        try:
            imu.stop()
        except Exception:
            pass
        if mode["stop"] == "handover":
            st.update(phase="handed over (servos holding)")
            write_status(st)
            hwi.close()
        else:
            try:
                for kp in (16.0, 8.0, 4.0):
                    hwi.set_kps(np.ones(n) * kp)
                    time.sleep(0.25)
            finally:
                hwi.turn_off()
                st.update(phase="released" if st.get("phase") not in ("tipped", "error") else st["phase"])
                write_status(st)


if __name__ == "__main__":
    main()
