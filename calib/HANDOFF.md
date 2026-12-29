# Handoff: where the calibration wizard stands (17 December 2026)

Written by the Claude session that built this app together with the robot's owner, for the Claude
session that continues the work with a teammate. If anything here disagrees with the code, the code
is right and this file is out of date.

## In short

The wizard is complete. On 9 December 2026 it calibrated one real robot from start to finish (all
eight steps, Save & apply, the runtime's tables patched), and that robot has been walking on that
calibration since. On 16 December the page got a new look, "Open Duck · Version 3 Calibration":
black and orange. **The new look has only been run against the fake robot.** It has not yet been
opened on a real robot, and the owner has not yet said what they think of it.

## The eight steps

1. Connect: opens the servo board, reads the battery, checks 14 motors, the tilt sensor, the foot switches. Nothing moves.
2. On the stand: the legs are locked exactly where they are.
3. Which leg is which: one knee bends, the person says which leg moved.
4. Check movements: each joint moves a little; same way as the ghost, the opposite way, or a different joint.
5. Joint directions: each joint moves the way the crouch will move it; yes or no.
6. Auto homing: each joint creeps into its own mechanical stop and takes its zero from the design
   angle of that stop (`stops.json`). Under the result table, an optional final adjustment by
   eye: the joints are released, set straight by hand, and that pose is saved as the zeros. The
   button "Adjust by hand" at the top of the step, and on Home crouch, jumps to it.
7. Home crouch: the standing pose, first a quarter of the way, then fully.
8. Save & apply: writes the zeros, directions and servo numbers into the robot's `~/duck_config.json`.

## What the last session did (16 and 17 December)

- New look: `static/index.html` rewritten (all styling and the skeleton), `static/app.js` (the markup
  of every screen, plus the helpers `ask`, `setHTML` and the `<!--wide-->` marker), `static/viewer.js`
  (colours, part outlines, the ghost drawn only where it differs from the solid duck, the direction
  arrow drawn on top). The steps, the API and the Python files did not change.
- The browser's own confirm boxes were replaced by a dialog in the page's style (ten places).
- A red note appears in the top bar when the app stops answering.
- Narrow windows and phones get the same page as one scrolling column.
- 17 December: the owner could not find the final adjustment by eye (it sits under the long result
  table of Auto homing). Once the zeros are in use, a box at the top of Auto homing now says so and
  carries the button "Adjust by hand"; Home crouch has the same button. It opens Auto homing,
  scrolls to the adjustment and outlines it for a moment. Also new: when a note comes or goes in the
  guide, the card under the pointer stays where it is instead of jumping. Page only (`app.js`,
  `index.html`); checked against the fake robot at a desktop, a 900 px and a phone width.
- The page as it was before the new look (the one that ran on the real robot) is kept by the owner,
  in their git history under the tag `ran-on-the-robot-2026-12-09`; `new-look-2026-12-16` is the
  redesign. A copy received as a zip has only the current files: ask the owner for the old page if
  it is ever needed.

## Checked, and not checked

Checked on a laptop against the fake robot: every step and state of the page by eye at six window
sizes from a phone to full HD; real clicks through Connect, Lock, Which leg, the joint picker, both
answers of the new dialog, and E-STOP; the fallback without 3D (the clips in `static/clips/`);
`selftest.py` ALL PASSED (190 checks).

Not checked: the new page on a real robot, or served from a Raspberry Pi. The Python side is the
same code that ran on the real robot on 9 December.

## Open, in the order I would take it

1. **The new page on a real robot.** The owner asked for this last and is still waiting for it; their
   robot's Pi could not be reached from the laptop that evening. On any robot: Connect first (it only
   reads), look at the live panel with real values, press E-STOP, open and cancel a dialog. A full
   calibration only with the person at the robot, the robot on its stand.
2. **The owner's verdict on the look.** Their rule is in `CLAUDE.md` (black, orange as the only accent,
   green and red only for ok and stop). Expect requests to adjust it.
3. Ideas noted but not built:
   - After a restart the page cannot tell which servos are still switched on, so it says "not held
     by the app". pypot's `FeetechSTS3215IO` (already opened at Connect for the battery reading) can
     read torque-enable, load, current and temperature; reading torque-enable at Connect would let
     the page say it truthfully.
   - On the Pi `server.log` grows about 6 MB per hour, because every status poll is logged.
   - The app does not start by itself when the Pi boots. So far that was on purpose.

## A robot that is not the first one

The wizard finds out by itself which servo is which joint and which way each one turns; that is its
job. These things are still tied to the first robot or to the standard design:

- `stops.json` holds the design angles of the mechanical stops of the standard Open Duck Mini v2
  printed leg parts. A robot with different leg parts needs its own numbers. The owner has two
  reports (`stop_check_*.html`, not in the zip) that compare the first robot's real stops with the
  design.
- `HWI_SIGNS` in `robot.py` is the direction table of the first robot's runtime. It is used only to
  tell the person whether the wizard's result agrees with the runtime; servo numbers are compared
  against the runtime file itself.
- The battery limits in `robot.py` (no servo power below 6.7 V on the stand, 6.9 V for the floor)
  are for a two-cell pack.
- Paths on the Pi: `~/duck_config.json`, `~/duck_calib/`, `~/Open_Duck_Mini_Runtime/`.
- The first robot's own calibration values and its Pi are not part of this folder. They stay with
  its owner.
- The first robot's Pi may still carry a helper script `~/duck_calib/switch.sh` that copies an older
  wizard over this one. It must not be run there.

## How to pick this up

1. Start the fake robot and open the page (`CLAUDE.md`, "Launch it"). Run `selftest.py` once.
2. Walk the fake session through the steps with `ui_drive.py` and look at each screen, so you know
   what the person sees.
3. Ask the person what they want from this session: to look at it, to try it on their own robot, or
   to change something. Then follow the rules in `CLAUDE.md`, above all the ones about a real robot.

Before this code is made public: it has no licence file yet, the 3D model in `static/model/`
and the clips come from the Open Duck Mini project's model, and three.js is under the MIT licence
(`static/vendor/three-LICENSE`).
