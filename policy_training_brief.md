# Training brief: push-recovery walk policy for the Open Duck Mini v2

## Goal

Train a walking policy that **catches itself when pushed**. It should take one or more fast, large recovery steps and stay up from trunk tilts of up to about **30°**, while keeping the walk quality of the current walkref policies (smooth-feet-2k@7298, heavy-2k@6299).

On the real duck, today's policies barely react to a push once the trunk passes about 15–20°. Making the IMU input look bigger at runtime does not help, because the network never learned a big catching step. The fix has to come from training.

Start from the existing Isaac Lab project (`open_duck_mini_v2_lamp_v6_isaaclab`, the walkref task: `open_duck_lamp_walkref*`). Fine-tuning from heavy-2k@6299 is fine and probably the fastest route.

## The robot interface must not change

The duck's runtime (`policy_runner.py` + the bundle's `duck_puppet_policy.py`) expects exactly this. Keep every item identical to heavy-2k@6299, or the policy cannot run without hand-adapting.

- **Rate:** 50 Hz control (dt 0.02 s), physics 0.002 s, decimation 10.
- **Joint order (14):**
  1. left_hip_yaw, left_hip_roll, left_hip_pitch, left_knee, left_ankle
  2. neck_pitch, head_pitch, head_yaw, head_roll
  3. right_hip_yaw, right_hip_roll, right_hip_pitch, right_knee, right_ankle
- **Home pose (rad):** `[0.002, 0.053, -0.63, 1.368, -0.784, 0, 0, 0, 0, -0.003, -0.065, 0.635, 1.379, -0.796]`. The right hip pitch is mirrored.
- **Observation `obs` [1, 165]:** 9 terms, 3-step history, term-major, oldest to newest.
  - gyro (3)
  - gravity in the trunk frame from the fused quaternion (3)
  - head_target (4)
  - joint_pos minus home (14)
  - joint_vel (14)
  - feet_contact, left/right (2)
  - last_action (10)
  - gait_phase (sin, cos) (2)
  - velocity_command (vx, vy, yaw_rate) (3)
- **Actions `actions` [1, 10]:** legs only, in joint order without the head. The servo target is `home + 0.25 * action`. Use rsl_rl `clip_actions = 4.0`.
- **Gait clock:** period 0.54 s. The left foot lifts while sin > 0.3, the right while sin < −0.3.
- **Velocity range:** vx −0.15…0.2 m/s, vy ±0.1 m/s, yaw ±1.0 rad/s.
- **Head:** held at home (head_target 0).
- **Sensors:** real foot switches (do not assume contacts are always 1). BNO055 IMU, mounted on the trunk at about (−0.08, 0, 0.05) m.
- **Actuator model:** keep the current STS3215 implicit PD: kp 13.37 Nm/rad, kd 0.56, torque limit 3.23 Nm, velocity limit 5.24 rad/s, armature 0.027, friction 0.068.
- **Fall termination:** tilt 0.8 rad, or the trunk or head touching the ground.

## What to change in training

### 1. Harder pushes, with a curriculum (the main change)

Current training pushes at ±0.6 m/s, every 5–10 s. Change it to:

- **Push strength:** apply pushes as base velocity changes in x and y, and add some yaw. Use a curriculum that starts at ±0.6 m/s and goes up to **±1.2–1.5 m/s**. Raise it once the survival rate at the current level is above about 85%.
- **Push timing:** push more often, every **2–5 s**, and sometimes give two pushes in quick succession (0.5–1 s apart).
- **Push timing in the gait:** apply pushes at random points in the gait cycle, including mid-swing, and in every direction, including from the side and from behind.
- **Push duration:** add some longer, shove-like pushes (a force applied over 0.1–0.3 s), not only instant velocity changes. A hand push on the real duck lasts a while.

### 2. Rewards that pay for catching itself

- **Survival:** keep a strong alive / no-fall term, so a big recovery step is worth more than staying close to the reference gait.
- **Relaxed gait-matching after a push:** loosen the reference-gait, foot-contact-matching and "stay on the spot" rewards for about 1 s after each push. Otherwise they punish the very step that saves it.
- **Light penalties only:** keep the penalties on action rate, joint torque and knee over-bend light during recovery. A catching step is fast by nature.
- **Fewer falls:** aim for a fall rate well below heavy-2k's, measured with the push curriculum at its strongest level.

### 3. Match the real duck's conditions (domain randomization)

The real duck has problems that training does not cover today:

- **IMU dropouts:** the BNO055 drops out mid-walk on the real duck. Several times per episode, hold the gyro and gravity observation at its last value for 1–5 steps. Rarely, hold it for up to 10 steps.
- **Latency:** the control loop runs late fairly often, by 2–5 ms (hundreds of times per walk). Keep actuation latency randomized at 0–50 ms. Add per-step jitter of 0–10 ms, and observation delay of 0–3 steps.
- **Weak servos on a low battery:** the battery often sags. Randomize servo kp to **0.6–1.2×**, the torque limit to **0.7–1.0×**, and the velocity limit to **0.8–1.0×**.
- **Runtime stiffness:** the runtime may run the leg servos stiffer, at Kp 30–38 on the STS3215 scale, so keep kp randomization up to 1.2–1.3×.
- **Existing ranges:** keep them as they are (friction, trunk and head mass, CoM shift, joint friction, sensor noise).
- **IMU mounting tilt:** randomize the IMU tilt by ±5° in pitch and roll. The real IMU sits about 5° off level.

### 4. Check it before export

Write a MuJoCo or Isaac playback test that pushes the standing and walking policy at 0.8, 1.0, 1.2 and 1.5 m/s, from the front, back and sides, at random gait phases. Report:

- the survival rate per push strength and direction
- the largest trunk tilt it recovered from
- the number of recovery steps

Include these numbers in the manifest metrics.

## Deliverable: a bundle the duck can run as-is

Publish it on the training server as usual, but make the bundle **complete**:

- `policy.onnx`, opset 17, input `obs` [1, 165], output `actions` [1, 10].
- `manifest.json` with **`robot_interface` filled in**, in the same schema as heavy-2k@6299:
  - timing, joint_order, home_pose_rad, inputs, outputs, gait_clock, walk, sensors, actuator_model, safety
  - `trained_robustness`, including the new push, dropout and latency ranges
  - `clip_actions: 4.0`
  - a `reference_check` input/output pair taken from **this** network
  - the `onnx.sha256`
- `duck_puppet_policy.py`: the Pi runtime for this policy. Use heavy-2k@6299's version as the base: it applies `ACTION_CLIP = 4.0` before an action acts and before it is fed back as last_action. Update `from_bundle()` if any manifest values move.
- `env.yaml` and `agent.yaml` from the run.
- An experiment name that says what it is, for example `open_duck_lamp_walkref_push`.

The last release came without `duck_puppet_policy.py` and had `robot_interface: null`, so it had to be hand-assembled on the duck. Please avoid that.
