# Open Duck calibration wizard

A small Flask app that runs on the duck's Pi and walks you through calibrating the
legs: which servo is which, joint directions, auto homing on the mechanical stops
(the zeros come from the design, not from a hand), the home crouch, save. It is
separate from Tnkr Studio and from the runtime; the only file it changes on the Pi
is `~/duck_config.json` (with a timestamped backup), and only when you press
**Apply**.

Every step is illustrated by a 3D duck (three.js, the MuJoCo model): the **solid**
duck mirrors the real robot's joint angles live once the zero is captured, the
**orange ghost** plays the motion to expect, and the **arrow** marks the turn
of the joint about to move. The ghost is drawn only where it differs from the
solid duck, so the duck keeps its own colours; the link that is about to move is
orange, and the arrow and the joint's axis are drawn over the duck so they are
never hidden inside a leg cover. The camera always starts behind the duck (its
left on your left, LEFT / RIGHT written above its feet); drag to orbit, wheel to
zoom, or use the view buttons.

The page is titled **Open Duck · Version 3 Calibration**. Its look follows one
rule (2026-12-16): black background, orange as the only accent (buttons, the
current step, the ghost, anything that asks for attention), green only for
"done / ok" and red only for E-STOP and errors. No other colours; warnings use
the orange. Questions the app asks before it acts ("Clear the saved
calibration?", "Release all ten joints?") come in the page's own dialog: Cancel,
Escape and a click outside it all mean no, and E-STOP stays usable on top of it.
If the app stops answering (server stopped, Wi-Fi gone), a red note in the top
bar says the values on the page are old. Narrow windows and phones get the same
page as one scrolling column.

The app never moves the head servos (30-33). The **Head** card in the live panel
can do three things with them, and nothing else:

- **Hold the head here**: switches the four head servos on exactly where they are
  (goal = present position, kp 32, the stiffness the walk uses). Nothing moves.
- **Release the head**: switches them off. Support the head first: it will drop.
- **Make this position its zero**: reads the four servos and keeps the reading as
  the head's zero; *Save & apply* then writes it into `joints_offsets` next to the
  legs. Until a zero is set here the card measures from the zero already in
  `~/duck_config.json`, and *Save & apply* leaves the head's offsets as they are.

## Run

**On a laptop, with no robot** (to look at the page, and to work on it). Needs
Python 3 (run so far on 3.13 and 3.14) and Flask:

```
pip install -r requirements.txt
python server.py --fake --host 127.0.0.1     # then open http://127.0.0.1:5002/
python selftest.py          # second terminal: drives every step through the API and checks the maths
python ui_drive.py connect stand legs signs  # optional: puts the fake session at a step, to look at its screen
```

The fake robot has its two legs swapped and a 7.60 V battery on purpose, and it writes
only into `fake_state/` next to the code.

**On the robot** (an Open Duck Mini v2 with a Raspberry Pi and the Open Duck Mini
runtime installed). Copy this folder to the Pi as `~/duck_calib` and start it inside
the runtime's own Python environment, which already has rustypot, pypot and
`mini_bdx_runtime`; Flask is the one extra package (`pip install flask` there, once):

```
source ~/.virtualenvs/open-duck-mini-runtime/bin/activate
cd ~/duck_calib && python server.py            # then open http://<the Pi's name or address>:5002/
```

The app does not start by itself at boot. Only one program can use the servo board at
a time: stop the walk before pressing Connect. What the app expects on the Pi: the
servo board on `/dev/ttyACM*` or `/dev/ttyUSB*`, the robot's `~/duck_config.json`, and
the runtime in `~/Open_Duck_Mini_Runtime`.

## The steps

1. **Connect**: opens the servo bus, reads the pack voltage (blocked below 6.9 V),
   checks all 14 motors, the IMU and the foot switches. Nothing moves.
2. **On the stand**: robot on its stand, feet in the air, legs in any pose. *Lock*
   switches the ten leg servos on and holds them exactly where they are (nothing
   moves). From here on the wizard moves the legs itself; the user's hands come
   back only in step 6.
3. **Which leg is which**: the wizard bends the knee of the leg it believes is the
   RIGHT leg (servo 13 by default) and you say which leg moved. "Left" swaps the
   two legs' servo chains in one go (each leg's five servos are one daisy chain),
   so every later test uses the corrected map. Left and right always mean the
   duck's own: the 3D duck is seen from behind with LEFT and RIGHT written above
   its feet, so its left is your left, as if you were the duck.
4. **Check movements**: for each leg joint, *Move* drives its servo slowly +17 deg
   (hip rolls +11 deg) from where it rests and back, while the ghost shows the
   model's positive direction. You answer *same* or *opposite*: that is the
   joint's sign. If the first direction is blocked (a joint against its mechanical
   stop barely moves), the wizard drives the other way instead and folds that into
   the sign, so you always just compare with the ghost. If a *different* joint
   moved, pick it: that servo is re-labelled and you answer its direction instead.
   Picking the same joint on the other leg swaps both legs' servo chains at once;
   any other pick swaps just that pair. Every joint is finished only once it has
   been seen moving on its servo and its direction answered.
5. **Joint directions**: every joint is moved once more, this time the way the
   crouch will move it (pitch joints toward the crouch, hip rolls away from the
   other leg, hip yaws toes-out: all free on the stand), relative to where it
   rests, using the servo and sign learned so far. The ghost shows the motion to
   expect and you answer yes or no. "No" flips that joint's direction on the spot
   (press Move again to confirm); "a different joint moved" sends that joint back
   to Check movements. No zero is needed for any of this: every move is relative.
6. **Auto homing**: the zeros by the design instead of by hand. Still on the
   stand, with free space all round the legs, every joint is driven slowly (5°/s)
   into its own mechanical stop, where two printed parts meet, under a bounded push:
   the servo gain is the "push" setting (firm = kp 24 by default, as the manual stop
   checks of 2026-12-06; gentle/normal = 12/16) and the goal is never sent more than
   3.5° ahead of the measured position (this build of rustypot exposes no
   torque-limit or load register). When the joint no longer moves it is read right
   there, under that push (median over 0.4 s; on this duck a firm push presses the
   ankle stops only about 0.3° further than a light touch), then unloaded. The
   reading at the stop minus the angle the design gives for that stop (`stops.json`,
   from the simulation survey of the printed parts, servo cases and horns in
   `stop_survey/`) is the joint's zero, and the joint moves to it at once: each joint
   stands straight by the design as soon as it is homed. Ankles and hip yaws use
   both of their stops: the midpoint cancels slop and deflection, and the measured
   distance between the stops is checked against the design (more than 4° off =
   the printed parts differ from the model there, look at that joint, the midpoint
   zero is still used; more than 12° = a part is not where the design puts it, no
   zero from that joint). Knees use the fold, hip pitches the forward stop, hip
   rolls the outward stop (the inward stop would swing the leg into the stand post,
   the backward stops meet the flexible thigh cover). One joint at a time, in this
   order: hip pitches, hip rolls, ankles, knees, hip yaws (the yaws last, with both
   legs straight, because toes-in brings the feet together); about five minutes.
   The table shows, per joint, each stop found (raw reading, travel, the design
   angle and its trust), the span check and the zero. *Use these zeros* records them
   as the joints' zeros. A joint that did not move, found no stop within its whole
   design range, or failed the span check gets no zero: check it and run the homing
   again (the crouch needs all ten). *Discard* clears the result table of the last
   run and asks first. Zeros that are already in use are not part of it: they stay,
   and with all ten of them the step stays done.

   **Final adjustment by eye** (optional, under the result table of this step, once
   the zeros are in use; the button *Adjust by hand* at the top of the step and on
   Home crouch jumps to it): what the homing leaves and only the eye catches is set
   by hand.
   *Release all ten joints* (or one joint's *Release*: the other nine stay held and
   keep the leg rigid) lets the joints go limp; set them straight (thigh and shin in
   one line, feet flat and level, toes ahead, both legs the same) and press *Save
   this pose as the zeros*. The table shows live how far every joint is from its
   present zero. A released joint left within 0.5° of its zero keeps it (gear play
   is not an adjustment); the others get the hand-set zero, reported in degrees
   against the zero from the stops, and more than 5° is flagged. Before anything
   is written, Save asks once and lists exactly which joints get a new zero and by
   how much: with all ten released, a joint nobody touched can have sagged past
   0.5°, and it would be saved where it hangs. To fix one or two joints, their own
   *Release* buttons are the safer way. The legs are then held again and the
   crouch has to be looked at again. *Cancel* forgets the released pose; *Undo*
   brings the zeros from the stops back, for every joint or for one joint from its
   row (they are kept in `calibration.json`). No motor moves a joint for the
   adjustment itself; only *Stand straight*, *Cancel* and *Undo* drive the legs.
   A new homing run that is put to use replaces the hand adjustment of the joints
   it homed. After *Use these zeros* and after a saved adjustment the page stays
   on this step; *Next* leads on to the crouch.

   After a restart of the app the table says *not held by the app* for every
   joint: the servos can still be on from before (the app cannot read that).
   *Stand straight* takes hold of them, *Release* lets them go.
7. **Home crouch**: first a quarter of the way (every joint moves a little in its
   crouch direction, so a wrong one shows without pushing against a stop), then
   all ten joints move slowly (about 6 s) to the policy's start pose, still on
   the stand. Compare with the ghost; if a joint is wrong, go back to Joint
   directions and flip it.
8. **Save & apply**: writes `joints_offsets` (the zeros from the stops,
   `raw = sign * q + offset`), `joints_signs` and `servo_ids` to
   `~/duck_config.json`. The runtime's hand-patched HWI hard-codes its signs and
   IDs; the wizard tells you if they differ and can patch them.

Every captured value is saved to `~/duck_calib/calibration.json` as soon as it is
measured, so a closed browser or a crash loses nothing. **E-STOP** (top right)
releases all ten leg servos at any time, including servos left stiff by an earlier
run of the app (a restart does not touch the servos: whatever was holding keeps
holding until Release or E-STOP). E-STOP does not release a held head (the app
never moves the head, and a head that drops helps nobody): *Release the head* does.
After a restart the Head card says "not held by this session" even when the head
servos are still on from before; *Release the head* switches them off either way.

## Files

- `CLAUDE.md`, `HANDOFF.md`: for a Claude Code session that picks this work up: how
  to launch and check it, the rules, and where the work stands.
- `server.py`: Flask routes, `--fake`, `--port`, `--host`.
- `robot.py`: bus wrapper, the 25 Hz slow mover (bounded rate, all joints arrive
  together), IMU via the runtime's own `Imu` class, feet, fake stand-ins.
- `calib.py`: the session (steps, persistence), every action, the homing thread
  (creep / stall / read / unload / stand straight, one joint at a time), apply with
  backup.
- `stops.json`: the design angle of every leg joint's mechanical stop in both
  directions, with the parts that meet, the lever arm and a trust rating, from the
  simulation survey of the printed parts (the survey itself is not part of this
  folder). The fake robot uses the same angles as its real stops.
- `static/index.html`, `static/app.js`: the UI (vanilla JS modules, polls
  `/api/status` at 2.5 Hz; the step card, the guide texts, the live panel).
  All styling is in `index.html` (the colours are the variables at the top of its
  `<style>`); no fonts, icons or other files are fetched from outside. A guide
  text can put a wide table under the 3D view with the marker `<!--wide-->`.
- `static/viewer.js`: the 3D viewer (`DuckViewer`): loads `static/model/duck.json`
  + `duck.bin`, builds the body tree with a pivot per hinge joint, poses the solid
  duck and the ghost (with part outlines), draws the curved direction arrow around
  a joint's axis,
  camera presets (behind / left / right / above / side, each framing the joint
  under test), the stand, the floor rings for the foot switches and the IMU tilt.
  Frame = MuJoCo's: x forward, y left, z up, metres.
- `static/vendor/`: three.js r0.184 (`three.module.js` + `three.core.js`, which
  the former imports, and `OrbitControls.js`), copied from an npm install of
  three; MIT, see `three-LICENSE`. Served locally so the Pi needs no
  internet. The import map in `index.html` maps `three` to it.
- `static/clips/*.gif`: the older instruction animations rendered from the MuJoCo
  model by `render_clips.py` (laptop only, needs the project venv with mujoco +
  Pillow). The page falls back to them if WebGL or the model fails to load.
  MuJoCo free-camera azimuth 0 looks at the duck from behind; 270 is its left
  side, 90 its right. Nothing is drawn from the front, where left and right flip.
- `selftest.py`: end-to-end check against the fake robot. It drives the server at
  `CALIB_URL` (default `http://127.0.0.1:5002`; start `python server.py --fake`
  there first, on another `--port` if the real app is running), clearing and
  replaying the whole session there. It refuses a server that is not in fake mode.
- `ui_drive.py`: laptop only, fake robot only. Puts the fake session at any step
  from the command line (`python ui_drive.py connect stand legs signs verify`), so
  each screen can be looked at without clicking through the steps before it.

Helper tools. The app does not need them, and they are not in the zip package that is
shared with teammates:

- `export_model.py`: regenerates `static/model/` from the Playground's
  `scene_flat_terrain.xml` (visual meshes, joints, sites, the `home` keyframe).
  Laptop only, needs the project venv with mujoco. The free-floating base body is
  exported at the origin: its `<body pos>` (0.22 m) is not part of the pose.
- `render_clips.py`: renders the clips in `static/clips/` (see above).
- `stop_check.py`: the manual stop check for one leg joint, outside the page (on the
  Pi with the app stopped, or `--fake`). `stop_check_left_leg.html` and
  `stop_check_both_legs.html` are its results on the first robot: the real
  mechanical stops against the design angles in `stops.json`.
- `floor_test.py`: laptop only. The floor check of the home crouch, through the
  running app. `prepare` (duck on its stand): holds the head where it is, moves
  the legs slowly to the crouch at kp 16, then stiffens them to kp 32. `watch`:
  records the tilt sensor, joints and foot switches while the duck is put on the
  ground, lists every still period and compares the one where the legs carry
  weight with the simulation standing on the floor; if the body tips more than
  45° the legs are released. Results in `floor_test/<time>/`. The app's battery
  limit applies: no servo is powered below 6.7 V, and the floor needs 6.9 V.
- `sim_compare.py`: laptop only (needs the project venv with mujoco). Puts the
  lamp-head simulation in the home crouch, reads the real robot's joints through
  the app and prints both side by side (`--send` first asks the app to go to the
  crouch). Results in `sim_compare/<time>/`.
