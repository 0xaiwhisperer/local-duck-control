"""End-to-end check of the wizard against the FAKE robot (no hardware).

    python server.py --fake          # in one terminal
    python selftest.py               # in another

Walks every step through the HTTP API the way the UI does, answering the
direction questions from the fake robot's hidden truth, and checks: the servo
map and signs recovered, the auto homing finds every zero from the fake's
stops (from a bent starting pose), the crouch lands on INIT_POS in the fake's
true model space, apply writes the config, and the leg steps never touch the
head servos. Last, the Head card: hold the head where it is, make that its zero,
E-STOP leaves it held, release. The head is never moved.
"""
import json
import math
import os
import sys
import time
import urllib.error
import urllib.request

BASE = os.environ.get("CALIB_URL", "http://127.0.0.1:5002")   # e.g. CALIB_URL=http://127.0.0.1:5003 for a server on --port 5003
INIT = {"left_hip_yaw": 0.002, "left_hip_roll": 0.053, "left_hip_pitch": -0.63, "left_knee": 1.368,
        "left_ankle": -0.784, "right_hip_yaw": -0.003, "right_hip_roll": -0.065,
        "right_hip_pitch": 0.635, "right_knee": 1.379, "right_ankle": -0.796}
# where the user leaves the legs before the homing: bent, not straight (model rad)
BENT = {"left_knee": 0.35, "right_knee": -0.2, "left_ankle": -0.3, "right_hip_pitch": 0.15, "left_hip_yaw": -0.12,
        "right_hip_roll": 0.1}


def call(path, body=None, method=None):
    data = None if body is None else json.dumps(body).encode()
    req = urllib.request.Request(BASE + path, data=data, method=method or ("POST" if body is not None else "GET"),
                                 headers={"Content-Type": "application/json"})
    try:
        with urllib.request.urlopen(req, timeout=60) as r:
            return json.loads(r.read().decode())
    except urllib.error.HTTPError as e:
        return json.loads(e.read().decode())


def post(path, body=None):
    j = call(path, body or {})
    assert j.get("ok"), "%s failed: %s" % (path, j.get("error"))
    return j.get("result")


def status():
    return call("/api/status")


def check(cond, msg):
    print(("  ok   " if cond else "  FAIL ") + msg)
    if not cond:
        sys.exit(1)


def settle(timeout=30):
    """Mover finished AND the fake servo caught up with its goal (it moves at a finite speed)."""
    ok = wait_still(timeout)
    time.sleep(0.3)
    return ok


def wait_still(timeout=30):
    t0 = time.time()
    while time.time() - t0 < timeout:
        if not status()["moving"]:
            return True
        time.sleep(0.1)
    return False


def main():
    for _ in range(50):
        try:
            st = status(); break
        except Exception:
            time.sleep(0.2)
    check(st["fake"], "server is in fake mode")
    post("/api/reset")
    st = status()
    check(st["steps"] == ["connect", "stand", "legs", "signs", "verify", "home", "crouch", "save"], "eight steps: %s" % st["steps"])
    print("1 connect")
    r = post("/api/connect")
    check(not r["missing"], "all motors answered")
    print("2 stand / lock")
    post("/api/stand", {"confirmed": True})
    before = status()["present"]
    post("/api/lock")
    st = status(); check(len(st["controlled"]) == 10, "10 leg joints locked")
    check(all(abs(st["present"][n] - before[n]) < 1e-3 for n in INIT), "locking moved nothing")
    check("stand" in st["done"] and not st["has_zero"], "stand done, no zero yet")
    truth = call("/api/fake/truth")
    print("4a which leg (the fake duck has swapped legs)")
    joint_of = {i: n for n, i in truth["ids"].items()}
    r = post("/api/legs/move")
    check(r["moved"], "servo %d bent (believed right knee)" % r["id"])
    really = joint_of[r["id"]]
    r = post("/api/legs/answer", {"which": "left" if really.startswith("left") else "right"})
    check(r["legs_checked"] == "swapped", "legs recognised as swapped")
    st = status(); check("legs" in st["done"], "legs step marked done")
    print("4b directions (left hip yaw/roll IDs are also swapped)")
    questions = 0
    while True:
        st = status()
        rem = st["remaining"]
        if not rem:
            break
        n = rem[0]
        questions += 1
        check(questions <= 24, "not stuck (%d questions)" % questions)
        w = post("/api/wiggle", {"joint": n})
        really = joint_of[w["id"]]
        dq = truth["signs"][really] * w["dir"]                 # model direction of this move on the real joint
        lim = abs(math.radians(truth["stops"][really]["plus" if dq > 0 else "minus"]))
        expect = min(w["delta"], lim)                          # the fake has real stops: a short move there is physics
        check(w["moved"] and abs(abs(w["peak_raw"]) - expect) < 0.05, "servo %d moved %+.2f raw (peak %.3f%s)"
              % (w["id"], w["dir"] * w["delta"], w["peak_raw"], "" if lim >= w["delta"] else ", at its %.0f deg stop" % math.degrees(lim)))
        if really == n:
            post("/api/answer", {"joint": n, "answer": "same" if truth["signs"][n] > 0 else "opposite"})
        else:
            r = post("/api/moved", {"joint": n, "moved": really})
            check(r["remapped"] and r["is"] == really, "   servo %d re-labelled as %s (was asked as %s)" % (w["id"], really, n))
    st = status()
    print("   %d questions for 10 joints" % questions)
    check(all(st["ids"][n] == truth["ids"][n] for n in INIT), "servo map recovered: %s" % st["ids"])
    check(all(st["signs"][n] == truth["signs"][n] for n in INIT), "signs recovered: %s" % st["signs"])
    check("signs" in st["done"], "signs step marked done")
    r = call("/api/home/start", {"kp": 24, "rate_deg_s": 40, "stand": True})
    check(not r.get("ok") and "verify" in (r.get("error") or ""), "homing refuses before the directions are checked")
    print("4c check movements (each joint toward the crouch with the learned sign)")
    for n in INIT:
        r = post("/api/verify/move", {"joint": n})
        mp = truth["signs"][n] * r["peak_raw"]          # model-space peak: the fake follows its true sign
        check(r["moved"] and mp * r["dir"] > 0.1, "%s moved %+.2f rad in model space, toward %+d" % (n, mp, r["dir"]))
        if n == "left_knee":
            r2 = post("/api/verify/answer", {"joint": n, "answer": "opposite"})
            check(r2["signs"][n] == -truth["signs"][n], "'opposite' flipped the left_knee sign")
            r = post("/api/verify/move", {"joint": n})
            mp = truth["signs"][n] * r["peak_raw"]
            check(mp * r["dir"] < -0.1, "with the flipped sign the fake knee goes the wrong way (%+.2f)" % mp)
            post("/api/verify/answer", {"joint": n, "answer": "opposite"})
            r = post("/api/verify/move", {"joint": n})
            mp = truth["signs"][n] * r["peak_raw"]
            check(mp * r["dir"] > 0.1, "flipped back: knee toward the crouch again (%+.2f)" % mp)
        post("/api/verify/answer", {"joint": n, "answer": "same"})
    st = status()
    check(all(st["verified"].get(n) for n in INIT), "all ten joints verified")
    check("verify" in st["done"] and st["verify_complete"], "verify step marked done")
    check(all(st["signs"][n] == truth["signs"][n] for n in INIT), "signs still equal truth after the checks")
    r = call("/api/goto", {"pose": "crouch", "kp": 16, "fraction": 0.25})
    check(not r.get("ok") and "zero" in (r.get("error") or ""), "the crouch is refused without zeros")
    print("5 auto homing from a bent pose (every joint finds its zero from the design)")
    post("/api/home/clear")
    st = status()
    check("home" not in st["done"] and not st["adjust"]["can"], "discard with no zeros in use: the homing step is not done")
    post("/api/release")
    for n, q in BENT.items():
        post("/api/fake/hand", {"joint": n, "q": q})
    post("/api/lock")
    q = call("/api/fake/truth")["q_true"]
    check(all(abs(q[n] - BENT[n]) < 0.01 for n in BENT), "legs locked in a bent pose (knees %.2f / %.2f rad)" % (q["left_knee"], q["right_knee"]))
    r = call("/api/home/start", {"kp": 24, "rate_deg_s": 40})
    check(not r.get("ok"), "homing refuses without the stand confirmation")
    r = post("/api/home/start", {"kp": 24, "rate_deg_s": 40, "stand": True})
    check(len(r["runs"]) == 10 and r["runs"][0] == "left hip pitch" and r["runs"][-1] == "right hip yaw", "ten runs, hips first, yaws last")
    time.sleep(0.5)
    r = call("/api/verify/move", {"joint": "left_knee"})
    check(not r.get("ok") and "homing" in (r.get("error") or ""), "other moves are refused while homing runs")
    t0 = time.time()
    while time.time() - t0 < 300:
        st = status()
        if st["home"]["state"] != "running":
            break
        time.sleep(0.3)
    print("   home state: %s | %s (%.0f s)" % (st["home"]["state"], st["home"]["message"], time.time() - t0))
    check(st["home"]["state"] == "done", "homing finished")
    check(st["kp"] == 20, "the other joints held at kp 20, all back to kp 20 after")
    stops = truth["stops"]
    for n in INIT:
        r = st["home"]["results"][n]
        check(r["status"] in ("ok", "warn"), "%s: %s %s" % (n, r["status"], r["note"]))
        ests = []
        for key, s in r["stops"].items():
            raw_true = truth["zero"][n] + truth["signs"][n] * math.radians(stops[n][key])
            check(abs(s["raw"] - raw_true) < 0.004, "%s %s read at the fake's stop (%.4f vs %.4f after %.1f deg, design %+.2f)"
                  % (n, key, s["raw"], raw_true, s["travel_deg"], s["design_deg"]))
            ests.append(raw_true - truth["signs"][n] * math.radians(s["design_deg"]))
        expect = sum(ests) / len(ests)
        check(abs(r["new_zero_raw"] - expect) < 0.004, "%s zero from the stops %.4f == expected %.4f" % (n, r["new_zero_raw"], expect))
        check(r["shift_deg"] is None, "%s: no previous zero to compare with" % n)
    la = st["home"]["results"]["left_ankle"]
    check(la["span_err_deg"] is not None and abs(la["span_err_deg"] - 0.8) < 0.3 and la["status"] == "ok",
          "left ankle span check sees the +0.8 deg print error (%s), within tolerance" % la["span_err_deg"])
    check(abs(la["new_zero_raw"] - truth["zero"]["left_ankle"]) < 0.004, "symmetric print errors cancel in the midpoint (left ankle zero exact)")
    check(all(len(st["home"]["results"][n]["stops"]) == 1 for n in ("left_knee", "right_hip_pitch", "left_hip_roll")),
          "knee / hip pitch / hip roll homed on one stop only (fold, forward, outward)")
    q = call("/api/fake/truth")["q_true"]
    check(max(abs(v) for v in q.values()) < 0.03, "every joint stands straight after its homing (max %.3f rad)" % max(abs(v) for v in q.values()))
    st = status()
    check(not st["has_zero"] and st["step"] == "home", "nothing applied yet")
    post("/api/home/apply")
    check(settle(), "legs at the homed straight pose")
    st = status()
    check(st["has_zero"] and "home" in st["done"] and st["step"] == "crouch", "home step done, next is the crouch")
    for n in INIT:
        err = truth["signs"][n] * (st["offsets"][n] - truth["zero"][n])
        tol = 0.005 if n == "left_hip_yaw" else 0.002     # the one-sided 0.3 deg print error leaves 0.15 deg
        check(abs(err) < tol, "%s offset within %.2f deg of the true zero (%+.2f deg)" % (n, math.degrees(tol), math.degrees(err)))
    q = call("/api/fake/truth")["q_true"]
    check(max(abs(q[n]) for n in INIT) < 0.006, "fake robot physically straight on every joint (max %.2f deg)" % math.degrees(max(abs(q[n]) for n in INIT)))
    check(st["zero_captured"]["right_knee"]["source"] == "stops", "zero record says where it came from")
    check(all(abs(st["model"][n]) < 0.006 for n in INIT), "the solid duck reads straight (0) on every joint")
    print("5b homing again: the change against the previous zero is reported")
    post("/api/home/start", {"kp": 16, "rate_deg_s": 40, "stand": True})
    t0 = time.time()
    while time.time() - t0 < 300:
        st = status()
        if st["home"]["state"] != "running":
            break
        time.sleep(0.3)
    check(st["home"]["state"] == "done", "second homing finished (%.0f s)" % (time.time() - t0))
    check(all(st["home"]["results"][n]["shift_deg"] is not None and abs(st["home"]["results"][n]["shift_deg"]) < 0.3 for n in INIT),
          "second homing agrees with the first within 0.3 deg on every joint")
    check("home" not in st["done"] and st["step"] == "home", "a new homing run reopens the step until its zeros are used")
    post("/api/home/apply")
    check(settle() and "home" in status()["done"], "applied again")
    print("5c final adjustment by hand (released, set straight by eye, saved; then undone)")
    st = status()
    check(st["adjust"]["can"] and st["adjust"]["free"] == [] and st["adjust"]["delta_deg"] == {},
          "the adjustment is offered after the homing; nothing set by hand yet")
    r = call("/api/adjust/save", {})
    check(not r.get("ok"), "save is refused while no joint is released")
    zero0 = dict(st["offsets"])
    post("/api/adjust/free", {"joints": ["right_knee"]})          # one joint only: the other nine stay held
    truth = call("/api/fake/truth"); st = status()
    check(st["adjust"]["free"] == ["right_knee"] and len(st["adjust"]["held"]) == 9, "one joint released, nine held")
    check(not truth["torque"][str(truth["ids"]["right_knee"])] and sum(truth["torque"].values()) == 9,
          "its servo is limp, the other nine are on")
    post("/api/fake/hand", {"joint": "right_knee", "q": 0.05})
    time.sleep(0.4)
    st = status()
    check(abs(st["model"]["right_knee"] - 0.05) < 0.004,
          "the released joint shows how far it is from its zero (%.2f deg)" % math.degrees(st["model"]["right_knee"]))
    post("/api/adjust/cancel")
    check(settle(), "cancel: held again and back to straight")
    st = status(); q = call("/api/fake/truth")["q_true"]
    check(st["offsets"] == zero0 and st["adjust"]["free"] == [] and len(st["controlled"]) == 10, "cancel changed no zero")
    check(abs(q["right_knee"]) < 0.006, "the joint is back on its zero")
    post("/api/adjust/free")                                       # all ten released
    truth = call("/api/fake/truth"); st = status()
    check(len(st["adjust"]["free"]) == 10 and not any(truth["torque"].values()), "release all: ten joints limp")
    HAND = {"left_knee": 0.03, "right_ankle": -0.02}
    for n, qv in HAND.items():
        post("/api/fake/hand", {"joint": n, "q": qv})
    post("/api/fake/hand", {"joint": "left_hip_roll", "q": 0.004})   # 0.23 deg: gear play, not an adjustment
    r = post("/api/adjust/save")
    check(sorted(r["joints"]) == sorted(HAND), "save: exactly the two joints moved by hand get a new zero (%s)" % r["joints"])
    check("left_hip_roll" in r["kept"] and len(r["kept"]) == 8,
          "the other eight keep the zero from the stops, also the one inside the 0.5 deg band")
    check(settle(), "legs held again")
    st = status(); truth = call("/api/fake/truth")
    check(len(st["controlled"]) == 10 and all(truth["torque"].values()) and st["adjust"]["free"] == [], "all ten on again")
    for n, qv in HAND.items():
        exp = truth["zero"][n] + truth["signs"][n] * qv
        check(abs(st["offsets"][n] - exp) < 0.001, "%s zero is where the hand put it (%.4f vs %.4f)" % (n, st["offsets"][n], exp))
        check(abs(st["adjust"]["delta_deg"][n] - math.degrees(qv)) < 0.3,
              "%s reported as %+.2f deg against the zero from the stops" % (n, st["adjust"]["delta_deg"][n]))
        check(st["zero_captured"][n]["source"] == "stops" and "hand" in st["zero_captured"][n],
              "%s record: from the stops, then set by hand" % n)
    check(all(st["offsets"][n] == zero0[n] for n in INIT if n not in HAND), "the other zeros are untouched")
    check(all(abs(st["model"][n]) < 0.006 for n in INIT), "the legs read straight by the new zeros")
    check("crouch" not in st["done"] and st["step"] == "crouch", "next is the crouch, to be looked at with these zeros")
    post("/api/goto", {"pose": "crouch", "kp": 16})
    check(wait_still(), "crouch with the hand-set zeros")
    q = call("/api/fake/truth")["q_true"]
    check(all(abs(q[n] - INIT[n] - HAND.get(n, 0.0)) < 0.01 for n in INIT),
          "the crouch is built on the hand-set zeros (left knee %+.3f rad from the true crouch)" % (q["left_knee"] - INIT["left_knee"]))
    post("/api/adjust/undo")
    check(wait_still(), "undo while in the crouch")
    st = status(); q = call("/api/fake/truth")["q_true"]
    check(st["offsets"] == zero0 and st["adjust"]["delta_deg"] == {} and "hand" not in st["zero_captured"]["left_knee"],
          "undo: the zeros from the stops are back")
    check(max(abs(q[n] - INIT[n]) for n in INIT) < 0.01,
          "and the held legs kept their pose: now the true crouch (max %.4f rad)" % max(abs(q[n] - INIT[n]) for n in INIT))
    post("/api/goto", {"pose": "zero", "kp": 8})
    check(wait_still(), "straight again")
    print("5d Discard while the zeros are in use: the result table goes, the zeros and the step stay")
    st = status(); zero1 = dict(st["offsets"])
    check(st["home"]["state"] == "done" and len(st["home"]["results"]) == 10, "the last run's table is still shown")
    r = post("/api/home/clear")
    st = status()
    check(r["zeros_kept"] and st["home"]["state"] == "idle" and not st["home"]["results"], "discard: the table is gone")
    check(st["has_zero"] and st["offsets"] == zero1, "the ten zeros in use are untouched")
    check("home" in st["done"] and st["adjust"]["can"], "the homing step stays done; the final adjustment stays available")
    r = post("/api/adjust/free", {"joints": ["left_ankle"]})
    check(r["free"] == ["left_ankle"], "a joint can still be released for adjustment after a discard")
    post("/api/adjust/cancel")
    check(settle() and status()["offsets"] == zero1, "cancelled: nothing changed")
    print("6 crouch on the stand")
    r = post("/api/goto", {"pose": "crouch", "kp": 16, "fraction": 0.25})
    check(wait_still(), "quarter crouch finished (%.1f s planned)" % r["seconds"])
    q = call("/api/fake/truth")["q_true"]
    err = {n: abs(q[n] - 0.25 * INIT[n]) for n in INIT}
    check(max(err.values()) < 0.03, "fake robot at a quarter of INIT_POS (max err %.3f rad)" % max(err.values()))
    r = post("/api/goto", {"pose": "crouch", "kp": 16})
    check(wait_still(), "crouch move finished (%.1f s planned)" % r["seconds"])
    q = call("/api/fake/truth")["q_true"]
    err = {n: abs(q[n] - INIT[n]) for n in INIT}
    check(max(err.values()) < 0.01, "fake robot physically at INIT_POS (max err %.4f rad)" % max(err.values()))
    post("/api/goto", {"pose": "zero", "kp": 8})
    check(wait_still(), "back to straight")
    q = call("/api/fake/truth")["q_true"]
    check(max(abs(q[n]) for n in INIT) < 0.01, "straight again (max %.4f rad)" % max(abs(q[n]) for n in INIT))
    post("/api/crouch_result", {"ok": True})
    st = status(); check("crouch" in st["done"] and st["step"] == "save", "crouch confirmed, next is save")
    print("7 apply")
    s = call("/api/summary"); assert s.get("ok"), s; s = s["result"]
    check(all(abs(s["offsets_final"][n] - s["offsets_zero"][n]) < 1e-9 for n in INIT), "final offsets are the zeros from the stops, nothing folded in")
    a = post("/api/apply")
    cfg = json.load(open(a["path"]))
    check(all(abs(cfg["joints_offsets"][n] - s["offsets_final"][n]) < 1e-6 for n in INIT), "config offsets == final offsets")
    check(all(cfg["joints_signs"][n] == truth["signs"][n] for n in INIT), "config signs == truth")
    check(all(cfg["servo_ids"][n] == truth["ids"][n] for n in INIT), "config servo_ids == truth")
    check("save" in status()["done"], "save step marked done")
    truth = call("/api/fake/truth")
    check(truth["head_touched"] == [], "head servos never written/enabled/disabled by the leg steps")
    print("8 head: hold where it is, zero by hand, release")
    HEAD = ["neck_pitch", "head_pitch", "head_yaw", "head_roll"]
    st = status()
    check(st["head"]["zero_source"] == "config" and not st["head"]["held"], "before: head zero comes from the config, head not held")
    before = {n: truth["head"][n]["raw"] for n in HEAD}
    post("/api/head/hold")
    truth = call("/api/fake/truth"); st = status()
    check(all(truth["head"][n]["torque"] for n in HEAD) and st["head"]["held"], "hold: the four head servos are on")
    check(all(abs(truth["head"][n]["goal"] - before[n]) < 1e-6 and abs(truth["head"][n]["raw"] - before[n]) < 1e-6 for n in HEAD),
          "hold: goal = where the head was, it did not move")
    check(truth["head"]["neck_pitch"]["kp"] == 32.0, "hold: at the walk's stiffness")
    r = call("/api/fake/hand", {"joint": "head_yaw", "q": 0.2})
    check(not r.get("ok"), "held head cannot be pushed by hand")
    post("/api/head/zero")
    st = status()
    check(st["head"]["zero_source"] == "app" and all(abs(st["head"]["zero"][n] - before[n]) < 2e-4 for n in HEAD),
          "zero: the head's present position, read from the servos")
    check(all(abs(st["head"]["angle"][n]) < 2e-3 for n in HEAD), "the head reads 0 from its new zero")
    truth = call("/api/fake/truth")
    check(all(abs(truth["head"][n]["raw"] - before[n]) < 1e-6 for n in HEAD), "setting the zero moved nothing")
    a = post("/api/apply")
    cfg = json.load(open(a["path"]))
    check(all(abs(cfg["joints_offsets"][n] - st["head"]["zero"][n]) < 1e-6 for n in HEAD), "apply writes the head zero into the config")
    check(all(abs(cfg["joints_offsets"][n] - s["offsets_final"][n]) < 1e-6 for n in INIT), "leg offsets unchanged by it")
    post("/api/estop")
    st = status(); truth = call("/api/fake/truth")
    check(st["controlled"] == [], "estop released the legs")
    check(all(truth["head"][n]["torque"] for n in HEAD) and st["head"]["held"], "estop leaves the held head held")
    check("the head is still held" in st["log"][-1], "estop says the head is still held (%s)" % st["log"][-1][10:])
    post("/api/head/release")
    st = status(); truth = call("/api/fake/truth")
    check(not any(truth["head"][n]["torque"] for n in HEAD) and not st["head"]["held"], "release: the four head servos are off")
    r = post("/api/fake/hand", {"joint": "head_yaw", "q": 0.2})
    time.sleep(0.3)
    st = status()
    check(abs(st["head"]["angle"]["head_yaw"] - (truth["signs"]["head_yaw"] * 0.2 + truth["zero"]["head_yaw"] - st["head"]["zero"]["head_yaw"])) < 3e-3,
          "a released head moved by hand shows its angle from the zero")
    print("ALL PASSED")


if __name__ == "__main__":
    main()
