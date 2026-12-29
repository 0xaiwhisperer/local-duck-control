# Open Duck calibration wizard

A small Flask app that walks a person through calibrating the legs of an Open Duck Mini v2 robot,
one step at a time, with a 3D duck that shows what is about to happen. It runs on the robot's
Raspberry Pi and is used from a browser. It also runs on any laptop against a fake robot, which is
how it is developed and tested. The people who use it build robots; they are not programmers. The
page explains each step in plain words and nothing moves by surprise.

**Read `HANDOFF.md` before doing anything else.** It says where the work stands and what is open.

@HANDOFF.md

`README.md` describes every step of the wizard and every file in detail.

## Launch it (no robot needed)

```
python -m venv .venv                                  # once
.venv/bin/pip install -r requirements.txt
.venv/bin/python server.py --fake --host 127.0.0.1    # then open http://127.0.0.1:5002
.venv/bin/python selftest.py                          # second terminal; has to end with ALL PASSED
```

On Windows the same four lines with `.venv\Scripts\` in place of `.venv/bin/`.

- In the Claude desktop app, the Browser pane can start it from `.claude/launch.json` (configuration
  `calibration-fake`). Change `python` there if this machine calls it `python3` or needs the venv's path.
- The fake robot has its two legs swapped on purpose (the step "Which leg is which" has to catch it)
  and a 7.60 V battery. It writes only into `fake_state/`.
- `selftest.py` clears and replays the whole session on whatever fake server listens on port 5002, so
  an open page jumps around while it runs (about 4 minutes). It refuses a server that is not fake.
- `python ui_drive.py connect stand legs signs verify` puts the fake session at a step, so its screen
  can be looked at without clicking through the earlier ones. Its docstring lists the actions.

## On a real robot

- The robot: Open Duck Mini v2, leg servos 10 to 14 and 20 to 24, head servos 30 to 33, a Raspberry Pi
  with the Open Duck Mini runtime in `~/Open_Duck_Mini_Runtime` and its Python environment.
- Copy this folder to the Pi as `~/duck_calib` (the app keeps its state in
  `~/duck_calib/calibration.json`), `pip install flask` once in the runtime's environment, then
  `python server.py` there and open `http://<the Pi>:5002`.
- A page-only change (`static/index.html`, `static/app.js`, `static/viewer.js`) needs no restart:
  static files are read from disk on every request. Copy the files and reload the browser.
- A change to the Python files: put it in a staging copy on the Pi first, compile it, start a fake
  server from that copy on another port, run `selftest.py` against it, and only then copy it into
  `~/duck_calib` and restart.

## Rules that keep the robot and its owner safe

- The app never moves the head (servos 30 to 33). It may hold the head where it is, release it, or
  record its zero. Keep it that way.
- Every leg motion goes through the slow mover in `robot.py` (bounded speed, all joints arrive
  together). Nothing jumps. E-STOP releases all ten leg servos and has to work from every screen and
  on top of every dialog.
- No servo is powered below the battery limits in `robot.py`.
- The only files the app changes on the robot are `~/duck_config.json` (on Apply, with a backup) and,
  on its own button, the two tables inside the runtime's `rustypot_position_hwi.py` (backup and
  syntax check first).
- Anything that changes how the robot moves is tried on the fake robot first and has to pass
  `selftest.py`. On a real robot nothing moves unless the person standing at it knows what is about
  to happen and says go. The robot is on its stand, feet in the air, for every step.
- Say what you are about to run on someone's robot Pi before you run it.
- Restarting the app does not switch the servos off: whatever was holding keeps holding. After a
  restart the person presses Connect again.
- Only one program can use the servo board at a time. Stop the walk before Connect.

## How the page is built

- `static/index.html` holds all the styling and the page skeleton. `static/app.js` holds every screen
  (template strings, a poll of `/api/status` every 400 ms, button handlers on `window`).
  `static/viewer.js` is the 3D duck (three.js, served from `static/vendor/`).
- The look, chosen by the robot's owner: black background; orange (`--accent`) is the only accent
  colour; green only for done and ok; red only for E-STOP and errors; greys for text and surfaces.
  No blue, no yellow. Header and tab title: "Open Duck · Version 3 Calibration".
- Nothing is fetched from the internet, because the robot is often on a phone hotspot: system fonts,
  inline SVG icons, three.js served locally. Do not add CDN links, web fonts or icon packs.
- Left and right always mean the duck's own. The 3D view starts from behind the duck, so its left is
  the viewer's left. Never show it from the front.
- Helpers in `app.js`: `ask(message, {title, ok, cancel, danger})` for every question before an
  action (never the browser's `confirm`; a risky one starts on Cancel); `setHTML(el, html)` writes
  the page only when the markup changed, so hover and selection survive the polling; a guide text
  sends a wide table under the 3D view with the marker `<!--wide-->`.
- Backend: `server.py` (routes) calls `calib.py` (the session, the steps, the homing thread, apply),
  which calls `robot.py` (servo bus, slow mover, tilt sensor, foot switches, and their fake
  stand-ins). The maths is the runtime's: `raw = sign * q + offset`.

## Checking a change

1. `node --check` wants a module: copy `static/app.js` (or `viewer.js`) to a `.mjs` name and check that.
2. `python selftest.py` against the fake server: ALL PASSED (190 checks when this was written).
3. Look at the page itself: every step, a narrow window, and each button you touched. The self-test
   drives the API; it does not see the page.

## Traps already paid for

- Windows lets a second server bind a port that is already in use. If the page does not show your
  change, check which process owns port 5002 before anything else.
- In the page, the last status `S` is module-scoped. From the browser console use
  `fetch('/api/status')`, not `S`.
- On the Pi, `server.log` grows about 6 MB per hour of running (every poll is logged) and contains
  NUL bytes: read it with `grep -a`.
- This folder may have reached you as a zip with only the app in it: the page (`static/`), the back
  end (`server.py`, `calib.py`, `robot.py`, `stops.json`), its self-test, and these notes. The first
  author also keeps helper tools next to it (`stop_check.py`, `floor_test.py`, `sim_compare.py`,
  `export_model.py`, `render_clips.py`). The app does not need them. Where they are present:
  `export_model.py`, `render_clips.py` and `sim_compare.py` carry paths of the first author's machine,
  and `floor_test.py` and `sim_compare.py` default to the first robot's address (pass `--url`).
