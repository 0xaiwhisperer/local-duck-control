"""Puts the FAKE robot's session at any step, one named action at a time, so every screen of the
page can be looked at without clicking through the steps before it.

    python server.py --fake --host 127.0.0.1          # first, in another terminal
    python ui_drive.py connect stand legs signs verify
    python ui_drive.py bend homestartfast homewait homeapply     # the auto homing, quickly
    python ui_drive.py crouch crouchok apply                     # all eight steps done
    python ui_drive.py reset                                     # back to an empty session

Actions run in the order given: reset connect stand standtick legsmove legs signs signs3 verify
verify4 bend homestart homestartfast homestop homewait homeapply free1 freeall adjcancel adjsave
crouchq crouch straight crouchok apply headhold headzero headrel estop release.
It answers the direction questions from the fake robot's hidden truth. It refuses a server that was
not started with --fake. CALIB_URL picks another address (default http://127.0.0.1:5002).
"""
import json, math, sys, time, urllib.request, urllib.error, os

BASE = os.environ.get("CALIB_URL", "http://127.0.0.1:5002")
INIT = ["left_hip_yaw", "left_hip_roll", "left_hip_pitch", "left_knee", "left_ankle",
        "right_hip_yaw", "right_hip_roll", "right_hip_pitch", "right_knee", "right_ankle"]
BENT = {"left_knee": 0.35, "right_knee": -0.2, "left_ankle": -0.3, "right_hip_pitch": 0.15, "left_hip_yaw": -0.12,
        "right_hip_roll": 0.1}


def call(path, body=None):
    data = None if body is None else json.dumps(body).encode()
    req = urllib.request.Request(BASE + path, data=data, method="POST" if body is not None else "GET",
                                 headers={"Content-Type": "application/json"})
    try:
        with urllib.request.urlopen(req, timeout=60) as r:
            return json.loads(r.read().decode())
    except urllib.error.HTTPError as e:
        return json.loads(e.read().decode())


def post(path, body=None):
    j = call(path, body or {})
    if not j.get("ok"):
        print("   ! %s refused: %s" % (path, j.get("error")))
    return j.get("result")


def status():
    return call("/api/status")


def still(timeout=40):
    t0 = time.time()
    while time.time() - t0 < timeout:
        if not status()["moving"]:
            break
        time.sleep(0.1)
    time.sleep(0.3)


def truth():
    return call("/api/fake/truth")


def do_signs(limit=99):
    t = truth(); joint_of = {i: n for n, i in t["ids"].items()}
    k = 0
    while k < limit:
        rem = status()["remaining"]
        if not rem:
            break
        n = rem[0]; k += 1
        w = post("/api/wiggle", {"joint": n})
        really = joint_of[w["id"]]
        if really == n:
            post("/api/answer", {"joint": n, "answer": "same" if t["signs"][n] > 0 else "opposite"})
        else:
            post("/api/moved", {"joint": n, "moved": really})


def do_verify(limit=99):
    k = 0
    for n in INIT:
        if status()["verified"].get(n):
            continue
        if k >= limit:
            break
        k += 1
        post("/api/verify/move", {"joint": n})
        post("/api/verify/answer", {"joint": n, "answer": "same"})


def homewait():
    t0 = time.time()
    while time.time() - t0 < 300:
        st = status()
        if st["home"]["state"] != "running":
            break
        time.sleep(0.3)
    print("   home:", st["home"]["state"], "|", st["home"]["message"], "(%.0f s)" % (time.time() - t0))


ACTIONS = {
    "reset": lambda: post("/api/reset"),
    "connect": lambda: post("/api/connect"),
    "stand": lambda: (post("/api/stand", {"confirmed": True}), post("/api/lock")),
    "standtick": lambda: post("/api/stand", {"confirmed": True}),
    "legsmove": lambda: post("/api/legs/move"),
    "legs": lambda: (post("/api/legs/move"), post("/api/legs/answer", {"which": "left"})),
    "signs": do_signs,
    "signs3": lambda: do_signs(3),
    "verify": do_verify,
    "verify4": lambda: do_verify(4),
    "bend": lambda: (post("/api/release"), [post("/api/fake/hand", {"joint": n, "q": q}) for n, q in BENT.items()], post("/api/lock")),
    "homestart": lambda: post("/api/home/start", {"kp": 24, "stand": True}),
    "homestartfast": lambda: post("/api/home/start", {"kp": 24, "rate_deg_s": 40, "stand": True}),
    "homestop": lambda: post("/api/home/stop"),
    "homewait": homewait,
    "homeapply": lambda: (post("/api/home/apply"), still()),
    "free1": lambda: (post("/api/adjust/free", {"joints": ["right_knee"]}), post("/api/fake/hand", {"joint": "right_knee", "q": 0.05})),
    "freeall": lambda: (post("/api/adjust/free"), post("/api/fake/hand", {"joint": "left_ankle", "q": -0.04}),
                        post("/api/fake/hand", {"joint": "right_hip_roll", "q": 0.03})),
    "adjcancel": lambda: (post("/api/adjust/cancel"), still()),
    "adjsave": lambda: (post("/api/adjust/save"), still()),
    "crouchq": lambda: (post("/api/goto", {"pose": "crouch", "kp": 16, "fraction": 0.25}), still()),
    "crouch": lambda: (post("/api/goto", {"pose": "crouch", "kp": 16}), still()),
    "straight": lambda: (post("/api/goto", {"pose": "zero", "kp": 8}), still()),
    "crouchok": lambda: post("/api/crouch_result", {"ok": True}),
    "apply": lambda: post("/api/apply"),
    "headhold": lambda: post("/api/head/hold"),
    "headzero": lambda: post("/api/head/zero"),
    "headrel": lambda: post("/api/head/release"),
    "estop": lambda: post("/api/estop"),
    "release": lambda: post("/api/release"),
}

if __name__ == "__main__":
    st = status()
    assert st["fake"], "not a fake server: refusing to drive it"
    for a in sys.argv[1:]:
        print(a)
        ACTIONS[a]()
    st = status()
    print("-> step %s | done %s | connected %s | home %s" % (st["step"], st["done"], st["connected"], (st.get("home") or {}).get("state")))
