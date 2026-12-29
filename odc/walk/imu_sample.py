"""Read the IMU once, the way the walk sees it (the runtime's own Imu class, same axis remap and
saved chip offsets), and print one JSON line: mean accel, spread, pitch/roll, and what the walk
would see after the config's current imu_level correction.

Run with cwd = ~/odc/runtime/scripts (imu_calib_data.pkl lives there) and DUCK_CONFIG set.
Only while the walk is stopped: two programs driving the BNO055 confuse it.
"""
import json
import math
import os
import sys
import time

import numpy as np

CONFIG = os.path.expanduser(os.environ.get("DUCK_CONFIG", "~/duck_config.json"))
N = int(sys.argv[1]) if len(sys.argv) > 1 else 25


def level_rotation(g_level):   # same as v2_rl_walk_mujoco._level_rotation
    g = np.asarray(g_level, np.float64)
    g = g / np.linalg.norm(g)
    t = np.array([0.0, 0.0, -1.0])
    v = np.cross(g, t)
    s, c = float(np.linalg.norm(v)), float(np.dot(g, t))
    if s < 1e-9:
        return None
    k = v / s
    K = np.array([[0, -k[2], k[1]], [k[2], 0, -k[0]], [-k[1], k[0], 0]])
    a = math.atan2(s, c)
    return np.eye(3) + math.sin(a) * K + (1 - math.cos(a)) * K @ K


def tilt_of(a):
    """pitch (+ nose down), roll (+ right side down), tilt from upright, deg; as the wizard shows it."""
    ax, ay, az = a
    n = math.sqrt(ax * ax + ay * ay + az * az) or 1.0
    return (round(math.degrees(math.atan2(-ax, az)), 2), round(math.degrees(math.atan2(ay, az)), 2),
            round(math.degrees(math.acos(max(-1.0, min(1.0, az / n)))), 2))


def main():
    cfg = json.load(open(CONFIG))
    from mini_bdx_runtime.raw_imu import Imu
    imu = Imu(sampling_freq=50, user_pitch_bias=0, upside_down=cfg.get("imu_upside_down", True))
    time.sleep(1.5)
    acc = []
    for _ in range(N):
        d = imu.get_data()
        if d and d.get("accelero") is not None:
            acc.append([float(x) for x in d["accelero"]])
        time.sleep(0.04)
    try:
        imu.stop()
    except Exception:
        pass
    if len(acc) < N // 2:
        print(json.dumps({"error": "no IMU readings"}))
        return
    A = np.array(acc)
    mean = A.mean(axis=0)
    spread = float(A.std(axis=0).max())
    out = {"accel": [round(float(x), 3) for x in mean], "spread": round(spread, 3),
           "norm": round(float(np.linalg.norm(mean)), 3), "n": len(acc)}
    out["pitch"], out["roll"], out["tilt"] = tilt_of(mean)
    lvl = cfg.get("imu_level")
    R = level_rotation(lvl["g"]) if lvl and len(lvl.get("g", [])) == 3 else None
    if R is not None:
        c = R @ mean
        out["corrected"] = dict(zip(("pitch", "roll", "tilt"), tilt_of(c)))
    out["imu_level"] = lvl
    print(json.dumps(out))


if __name__ == "__main__":
    main()
