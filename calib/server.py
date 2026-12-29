"""Open Duck calibration wizard: Flask server.

    python server.py            # on the Pi, inside the runtime venv
    python server.py --fake     # anywhere: fake robot, for trying the UI
Open http://<pi>:5002/ from the laptop.
"""
import argparse
import atexit
import os
import sys
import traceback

from flask import Flask, jsonify, request, send_from_directory

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import robot as R          # noqa: E402
import calib               # noqa: E402

HERE = os.path.dirname(os.path.abspath(__file__))
STATIC = os.path.join(HERE, "static")

app = Flask(__name__, static_folder=None)
session = None


def _body():
    return request.get_json(silent=True) or {}


def _run(fn, *a, **kw):
    try:
        out = fn(*a, **kw)
        return jsonify({"ok": True, "result": out})
    except Exception as exc:
        session.say("ERROR %s" % exc)
        traceback.print_exc()
        return jsonify({"ok": False, "error": str(exc)}), 400


@app.route("/")
def index():
    return send_from_directory(STATIC, "index.html")


@app.route("/clips/<path:name>")
def clips(name):
    return send_from_directory(os.path.join(STATIC, "clips"), name)


@app.route("/static/<path:name>")
def static_files(name):
    return send_from_directory(STATIC, name)


@app.route("/api/status")
def status():
    return jsonify(session.status())


@app.route("/api/connect", methods=["POST"])
def connect():
    return _run(session.connect)


@app.route("/api/step", methods=["POST"])
def step():
    return _run(session.goto_step, _body().get("step"))


@app.route("/api/stand", methods=["POST"])
def stand():
    return _run(session.confirm_stand, _body().get("confirmed", False))


@app.route("/api/release", methods=["POST"])
def release():
    return _run(session.release_legs)


@app.route("/api/lock", methods=["POST"])
def lock():
    return _run(session.lock_legs, float(_body().get("kp", calib.KP_HOLD)))


@app.route("/api/legs/move", methods=["POST"])
def legs_move():
    return _run(session.legs_move)


@app.route("/api/legs/answer", methods=["POST"])
def legs_answer():
    return _run(session.legs_answer, _body().get("which"))


@app.route("/api/verify/move", methods=["POST"])
def verify_move():
    return _run(session.verify_move, _body().get("joint"))


@app.route("/api/verify/answer", methods=["POST"])
def verify_answer():
    b = _body()
    return _run(session.verify_answer, b.get("joint"), b.get("answer"))


@app.route("/api/wiggle", methods=["POST"])
def wiggle():
    return _run(session.wiggle, _body().get("joint"))


@app.route("/api/answer", methods=["POST"])
def answer():
    b = _body()
    return _run(session.answer, b.get("joint"), b.get("answer"))


@app.route("/api/moved", methods=["POST"])
def moved():
    b = _body()
    return _run(session.moved, b.get("joint"), b.get("moved"))


@app.route("/api/patch_hwi", methods=["POST"])
def patch_hwi():
    return _run(session.patch_hwi)


@app.route("/api/goto", methods=["POST"])
def goto():
    b = _body()
    kp = b.get("kp")
    return _run(session.goto_pose, b.get("pose"), float(kp) if kp else None,
                fraction=float(b.get("fraction") or 1.0))


@app.route("/api/head/hold", methods=["POST"])
def head_hold():
    return _run(session.head_hold, float(_body().get("kp") or calib.KP_HEAD))


@app.route("/api/head/release", methods=["POST"])
def head_release():
    return _run(session.head_release)


@app.route("/api/head/zero", methods=["POST"])
def head_zero():
    return _run(session.head_set_zero)


@app.route("/api/home/start", methods=["POST"])
def home_start():
    b = _body()
    return _run(session.start_home, float(b.get("kp") or calib.HOME_KP),
                float(b.get("rate_deg_s") or calib.HOME_RATE_DEG_S), bool(b.get("stand", False)))


@app.route("/api/home/stop", methods=["POST"])
def home_stop():
    return _run(session.stop_home)


@app.route("/api/home/apply", methods=["POST"])
def home_apply():
    return _run(session.home_apply)


@app.route("/api/home/clear", methods=["POST"])
def home_clear():
    return _run(session.home_clear)


@app.route("/api/adjust/free", methods=["POST"])
def adjust_free():
    return _run(session.adjust_free, _body().get("joints") or None)


@app.route("/api/adjust/save", methods=["POST"])
def adjust_save():
    return _run(session.adjust_save)


@app.route("/api/adjust/cancel", methods=["POST"])
def adjust_cancel():
    return _run(session.adjust_cancel)


@app.route("/api/adjust/undo", methods=["POST"])
def adjust_undo():
    return _run(session.adjust_undo, _body().get("joints") or None)


@app.route("/api/crouch_result", methods=["POST"])
def crouch_result():
    return _run(session.crouch_result, _body().get("ok", False))


@app.route("/api/summary")
def summary():
    return _run(session.summary)


@app.route("/api/apply", methods=["POST"])
def apply_cfg():
    return _run(session.apply)


@app.route("/api/release_now", methods=["POST"])
def release_now():
    """Plain leg release outside the stand step (end of session)."""
    def go():
        session.stop_home()
        session.rob.mover.release()
        session.say("leg torque released")
    return _run(go)


@app.route("/api/estop", methods=["POST"])
def estop():
    return _run(session.estop)


@app.route("/api/reset", methods=["POST"])
def reset():
    return _run(session.reset)


@app.route("/api/fake/truth")
def fake_truth():
    """Fake mode only: what the fake robot really is (for the self-test)."""
    if not session.rob.fake or session.rob.bus is None:
        return jsonify({"ok": False, "error": "not in fake mode"}), 400
    b = session.rob.bus
    return jsonify({"ok": True, "signs": b.true_signs, "zero": b.true_zero, "ids": b.true_ids,
                    "head_touched": b.head_touched, "torque": {str(i): bool(b.torque[i]) for i in R.LEG_IDS},
                    "head": {n: {"torque": bool(b.torque[R.JOINTS[n]]), "raw": round(b.raw[R.JOINTS[n]], 4),
                                 "goal": round(b.goal[R.JOINTS[n]], 4), "kp": b.kp[R.JOINTS[n]]} for n in R.HEAD},
                    "q_true": {n: round(b.q_true(n), 4) for n in R.LEG}, "stops": b.stops_deg()})


@app.route("/api/fake/hand", methods=["POST"])
def fake_hand():
    """Fake mode only: the user's hand puts a limp joint at model angle q."""
    if not session.rob.fake or session.rob.bus is None:
        return jsonify({"ok": False, "error": "not in fake mode"}), 400
    b = _body()
    return _run(session.rob.bus.hand_set, b.get("joint"), float(b.get("q", 0.0)))


def main():
    global session
    ap = argparse.ArgumentParser()
    ap.add_argument("--fake", action="store_true", help="no hardware: fake robot")
    ap.add_argument("--port", type=int, default=5002)
    ap.add_argument("--host", default="0.0.0.0")
    a = ap.parse_args()
    if a.fake:
        calib.STATE_DIR = os.path.join(HERE, "fake_state")
        calib.STATE_PATH = os.path.join(calib.STATE_DIR, "calibration.json")
        R.CONFIG_PATH = os.path.join(calib.STATE_DIR, "duck_config.json")
        # a fake session never reads or patches the real runtime, also when it runs on the Pi
        calib.HWI_PATH = os.path.join(calib.STATE_DIR, "rustypot_position_hwi.py")
    session = calib.Session(R.Robot(fake=a.fake))
    atexit.register(session.estop)
    session.say("server on http://%s:%d/ (%s)" % (a.host, a.port, "FAKE robot" if a.fake else "real robot"))
    app.run(host=a.host, port=a.port, threaded=True, use_reloader=False)


if __name__ == "__main__":
    main()
