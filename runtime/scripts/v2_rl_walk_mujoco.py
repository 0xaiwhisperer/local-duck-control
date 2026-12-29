import signal
import time
import pickle

import numpy as np
from mini_bdx_runtime.rustypot_position_hwi import HWI
from mini_bdx_runtime.onnx_infer import OnnxInfer

from mini_bdx_runtime.raw_imu import Imu
from mini_bdx_runtime.head_return import HeadReturn, HeadSlew
from mini_bdx_runtime.poly_reference_motion import PolyReferenceMotion
from mini_bdx_runtime.xbox_controller import XBoxController
from mini_bdx_runtime.feet_contacts import FeetContacts
from mini_bdx_runtime.eyes import Eyes
from mini_bdx_runtime.sounds import Sounds
from mini_bdx_runtime.antennas import Antennas
from mini_bdx_runtime.projector import Projector
from mini_bdx_runtime.rl_utils import make_action_dict, LowPassActionFilter
from mini_bdx_runtime.duck_config import DuckConfig
# StateServer removed — cloud telemetry via CloudPublisher; local telemetry is a
# one-slot /dev/shm snapshot the server's /api/state reads while we own the bus
from mini_bdx_runtime import walk_telemetry as local_telemetry

import os
import json
from mini_bdx_runtime import walk_offsets, walk_pause


def _level_rotation(g_level):
    """Rotation taking the gravity measured with the duck level to (0, 0, -1).
    Same as puppet_policy_runner.level_rotation: removes a tilted IMU mounting."""
    import math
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


def _load_imu_level(path):
    """duck_config.json "imu_level" (written by the head-puppet dashboard's
    IMU level -> Zero button) -> (rotation or None, description)."""
    try:
        with open(path) as f:
            z = json.load(f).get("imu_level")
        if not z or len(z.get("g", [])) != 3:
            return None, "imu level: not zeroed (IMU used as mounted)"
        R = _level_rotation(z["g"])
        return R, (f"imu level: correcting {z.get('tilt_deg')} deg "
                   f"(pitch {z.get('pitch_deg')}, roll {z.get('roll_deg')})")
    except Exception as e:
        return None, f"imu level: ignored ({e})"

# Live gait tuning (amplitude / step frequency), written by the puppet dashboard.
GAIT_TUNE_FILE = "/dev/shm/odc_gait_tune.json"
# Puppet-mode switches written by the puppet dashboard: {"walk": bool, "force_feet": bool}
PUPPET_MODE_FILE = "/dev/shm/odc_puppet_mode.json"
# Puppet-mode head speed limit set from the TNKR dashboard: {"speed": deg/s, "accel": deg/s^2}
HEAD_SPEED_FILE = "/dev/shm/odc_head_speed.json"
GAIT_LIMITS = {"amplitude_scale": (0.5, 1.5), "step_frequency_scale": (0.5, 2.0)}

HOME_DIR = os.path.expanduser("~")


class RLWalk:
    def __init__(
        self,
        onnx_model_path: str,
        duck_config_path: str = os.environ.get("DUCK_CONFIG", f"{HOME_DIR}/duck_config.json"),
        serial_port: str = None,  # None -> HWI auto-detects the servo adapter by USB vendor id
        control_freq: float = 50,
        pid=[30, 0, 0],
        action_scale=0.25,
        commands=False,
        remote=False,
        pitch_bias=0,
        save_obs=False,
        replay_obs=None,
        cutoff_frequency=None,
        cloud_channel=None,
        cloud_commands_channel=None,
        supabase_url=None,
        supabase_key=None,
        puppet=False,
        servo_velocity=False,
    ):

        self.duck_config = DuckConfig(config_json_path=duck_config_path)

        self.cloud_publisher = None
        if cloud_channel and supabase_url and supabase_key:
            from mini_bdx_runtime.cloud_publisher import CloudPublisher
            self.cloud_publisher = CloudPublisher(cloud_channel, supabase_url, supabase_key)
            self.cloud_publisher.start()

        self.cloud_command_receiver = None
        if cloud_commands_channel and remote and supabase_url and supabase_key:
            from mini_bdx_runtime.cloud_command_receiver import CloudCommandReceiver
            self.cloud_command_receiver = CloudCommandReceiver(cloud_commands_channel, supabase_url, supabase_key)
            self.cloud_command_receiver.start()

        self.commands = commands
        self.pitch_bias = pitch_bias
        # Joint velocity source: False = change in position since the last tick
        # (saves 14 bus reads, ~14 ms per tick); True = read each servo's speed.
        self.servo_velocity = servo_velocity
        self._prev_pos = None
        self._prev_pos_t = None
        print(f"[LOOP] joint velocity from {'servo reads' if servo_velocity else 'position change'}")
        # Head-puppet mode: stand in place and balance while the head is steered.
        # Both feet are reported as down to the policy (the foot switches are not
        # trusted here) and the velocity commands are pinned to zero.
        self.puppet = puppet
        if self.puppet:
            print("[PUPPET] head puppet mode: feet forced down, velocity commands zeroed")
        self.allow_walk = False
        self.force_feet = False
        self._mode_mtime = None
        self.duck_config_path = duck_config_path
        try:
            self._cfg_mtime = os.stat(duck_config_path).st_mtime_ns
        except OSError:
            self._cfg_mtime = None
        if self.puppet:
            try:
                with open(PUPPET_MODE_FILE + ".tmp", "w") as f:
                    json.dump({"walk": False, "force_feet": False}, f)
                os.replace(PUPPET_MODE_FILE + ".tmp", PUPPET_MODE_FILE)
            except OSError as e:
                print(f"[PUPPET] could not reset mode file: {e}")

        self.onnx_model_path = onnx_model_path
        self.policy = OnnxInfer(self.onnx_model_path, awd=True)

        self.num_dofs = 14
        self.max_motor_velocity = 5.24  # rad/s

        # Control
        self.control_freq = control_freq
        self.pid = pid

        self.save_obs = save_obs
        if self.save_obs:
            self.saved_obs = []

        self.replay_obs = replay_obs
        if self.replay_obs is not None:
            self.replay_obs = pickle.load(open(self.replay_obs, "rb"))

        self.action_filter = None
        if cutoff_frequency is not None:
            self.action_filter = LowPassActionFilter(
                self.control_freq, cutoff_frequency
            )

        self.hwi = HWI(self.duck_config, serial_port)
        # SC0009 antennas ride rustypot's own fd (see mini_bdx_runtime/scs_antennas.py)
        try:
            from mini_bdx_runtime.scs_antennas import ScsAntennas
            self.scs_antennas = ScsAntennas(duck_config_path)
        except Exception as e:
            print(f"[ANTENNA] unavailable: {e}")
            self.scs_antennas = None

        # get_obs stashes each tick's raw positions here so the local telemetry
        # drop costs zero extra bus reads
        self.telemetry_joint_names = [
            k for k in self.hwi.joints.keys() if "antenna" not in k
        ]
        self.last_dof_pos = None
        self.last_imu_data = None

        self.start()

        self.imu = Imu(
            # 2x the loop rate: the newest sample is ~7 ms old instead of ~12 ms
            sampling_freq=int(self.control_freq) * 2,
            user_pitch_bias=self.pitch_bias,
            upside_down=self.duck_config.imu_upside_down,
        )

        self.feet_contacts = FeetContacts()

        # Scales
        self.action_scale = action_scale

        # EXPERIMENTAL gait tuning (duck_config.json "experimental_gait"). With
        # "enabled": false every value below is neutral and the walk is the stock one.
        self.gait = self.duck_config.experimental_gait
        print(f"[GAIT] {self.gait.describe()}")
        # EXPERIMENTAL IMU sensitivity (duck_config.json "imu_sensitivity"); off = raw IMU
        self.imu_sensitivity = self.duck_config.imu_sensitivity
        print(f"[IMU] {self.imu_sensitivity.describe()}")
        self.R_level, level_desc = _load_imu_level(duck_config_path)
        print(f"[IMU] {level_desc}")
        # EXPERIMENTAL head command gain (duck_config.json "head_command_gain"):
        # scales the head commands in the policy's observation only.
        self.head_command_gain = self.duck_config.head_command_gain
        print(f"[HEAD] {self.head_command_gain.describe()}")
        # amplitude applies to the legs only; indices 5:9 are the head/neck joints
        self.amplitude = np.ones(self.num_dofs)
        self.amplitude[0:5] = self.gait.amplitude_scale
        self.amplitude[9:14] = self.gait.amplitude_scale
        # Live tuning state. The walk publishes the values it starts with so a
        # dashboard can show them, then picks up whatever is written back.
        self.live_amp = float(self.amplitude[0])
        self.live_freq = float(self.gait.step_frequency_scale)
        self._gait_mtime = None
        self._trim_target = None
        self.ext_paused = False
        self._live_tick = 0
        self._publish_gait()

        self.last_action = np.zeros(self.num_dofs)
        self.last_last_action = np.zeros(self.num_dofs)
        self.last_last_last_action = np.zeros(self.num_dofs)

        self.init_pos = list(self.hwi.init_pos.values())

        self.motor_targets = np.array(self.init_pos.copy())
        self.prev_motor_targets = np.array(self.init_pos.copy())

        self.last_commands = [0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0]
        # Head commands ease back to 0 over head_return_seconds when released,
        # instead of snapping (see mini_bdx_runtime/head_return.py).
        self.head_return = HeadReturn(seconds=self.duck_config.head_return_seconds)
        print(f"[HEAD] return to default over {self.head_return.seconds:g} s")
        # ...and every head movement is speed/acceleration limited (radians,
        # commands [3:7] are offsets added to the head joint targets).
        self.head_slew = HeadSlew(
            [0.0, 0.0, 0.0, 0.0],
            self.duck_config.head_max_speed,
            self.duck_config.head_max_accel,
        )
        print(
            f"[HEAD] max speed {self.duck_config.head_max_speed:g} deg/s, "
            f"max accel {self.duck_config.head_max_accel:g} deg/s^2"
        )
        if self.puppet:
            # gentle, smooth head motion so the policy can keep up
            self.head_slew = HeadSlew([0.0, 0.0, 0.0, 0.0], 90.0, 360.0)
            print("[PUPPET] head limited to 90 deg/s, 360 deg/s^2")
        self._hs_mtime = None

        self.paused = self.duck_config.start_paused

        self.command_freq = 20  # hz
        self.remote = remote
        if self.commands:
            if self.remote:
                from mini_bdx_runtime.remote_controller import RemoteController
                self.xbox_controller = RemoteController(self.command_freq)
            else:
                self.xbox_controller = XBoxController(self.command_freq)

        # Reference motion, but we only really need the length of one phase
        # TODO
        self.PRM = PolyReferenceMotion("./polynomial_coefficients.pkl")
        self.imitation_i = 0
        self.imitation_phase = np.array([0, 0])
        self.phase_frequency_factor = 1.0
        self.phase_frequency_factor_offset = (
            self.duck_config.phase_frequency_factor_offset
        )

        # Optional expression features — failures must never prevent walking
        if self.duck_config.eyes:
            try:
                self.eyes = Eyes()
            except Exception as e:
                print(f"[Expression] Eyes init failed, disabling: {e}")
                self.duck_config.eyes = False
        if self.duck_config.projector:
            try:
                self.projector = Projector()
            except Exception as e:
                print(f"[Expression] Projector init failed, disabling: {e}")
                self.duck_config.projector = False
        if self.duck_config.speaker:
            try:
                self.sounds = Sounds(
                    volume=1.0, sound_directory="../mini_bdx_runtime/assets/"
                )
            except Exception as e:
                print(f"[Expression] Sounds init failed, disabling: {e}")
                self.duck_config.speaker = False
        if self.duck_config.antennas:
            try:
                self.antennas = Antennas()
            except Exception as e:
                print(f"[Expression] Antennas init failed, disabling: {e}")
                self.duck_config.antennas = False

    def _publish_gait(self):
        try:
            tmp = GAIT_TUNE_FILE + ".tmp"
            with open(tmp, "w") as f:
                json.dump({"amplitude_scale": self.live_amp, "step_frequency_scale": self.live_freq,
                           "from_walk": True, "timestamp": time.time()}, f)
            os.replace(tmp, GAIT_TUNE_FILE)
            self._gait_mtime = os.stat(GAIT_TUNE_FILE).st_mtime_ns
        except OSError as e:
            print(f"[TUNE] could not publish gait values: {e}")

    def _poll_head_speed(self):
        # ODC: head speed for every walk (the dashboard's Head speed slider)
        try:
            m = os.stat(HEAD_SPEED_FILE).st_mtime_ns
            if m == self._hs_mtime:
                return
            self._hs_mtime = m
            with open(HEAD_SPEED_FILE) as f:
                d = json.load(f)
            speed = min(max(float(d.get("speed", 90.0)), 30.0), 400.0)
            accel = min(max(float(d.get("accel", speed * 4)), 100.0), 2000.0)
        except (OSError, ValueError, TypeError, AttributeError):
            return
        import math as _m
        self.head_slew.max_speed = _m.radians(speed)
        self.head_slew.max_accel = _m.radians(accel)
        print(f"[PUPPET] head speed {speed:.0f} deg/s, {accel:.0f} deg/s^2")

    def _poll_puppet_mode(self):
        self._poll_head_speed()
        try:
            m = os.stat(PUPPET_MODE_FILE).st_mtime_ns
            if m == self._mode_mtime:
                return
            self._mode_mtime = m
            with open(PUPPET_MODE_FILE) as f:
                data = json.load(f)
        except (OSError, ValueError):
            return
        walk, feet = bool(data.get("walk", False)), bool(data.get("force_feet", False))
        if (walk, feet) != (self.allow_walk, self.force_feet):
            self.allow_walk, self.force_feet = walk, feet
            print(f"[PUPPET] walk={walk} force_feet={feet}")

    def _poll_config_reload(self):
        """Pick up experimental_gait / imu_sensitivity / head_command_gain edits live."""
        try:
            m = os.stat(self.duck_config_path).st_mtime_ns
        except OSError:
            return
        if m == self._cfg_mtime:
            return
        self._cfg_mtime = m
        try:
            cfg = DuckConfig(config_json_path=self.duck_config_path)
        except Exception as e:
            print(f"[TUNE] config reload failed, keeping current values: {e}")
            return
        self.gait = cfg.experimental_gait
        self.imu_sensitivity = cfg.imu_sensitivity
        self.head_command_gain = cfg.head_command_gain
        self.R_level, level_desc = _load_imu_level(self.duck_config_path)
        print(f"[TUNE] reloaded config: {self.gait.describe()} | {self.imu_sensitivity.describe()} | {self.head_command_gain.describe()} | {level_desc}")

    def _poll_live_tuning(self):
        """~10 Hz: pause flag, joint trim targets, gait amplitude/frequency."""
        if self.puppet:
            self._poll_puppet_mode()
        else:
            self._poll_head_speed()
        self._poll_config_reload()
        self.ext_paused = walk_pause.read()
        trims = walk_offsets.read()
        if trims:
            self._trim_target = {k: v for k, v in trims.items() if k in self.hwi.joints_offsets}
        try:
            m = os.stat(GAIT_TUNE_FILE).st_mtime_ns
        except OSError:
            return
        if m == self._gait_mtime:
            return
        self._gait_mtime = m
        try:
            with open(GAIT_TUNE_FILE) as f:
                data = json.load(f)
            lo, hi = GAIT_LIMITS["amplitude_scale"]
            amp = min(hi, max(lo, float(data["amplitude_scale"])))
            lo, hi = GAIT_LIMITS["step_frequency_scale"]
            freq = min(hi, max(lo, float(data["step_frequency_scale"])))
        except (OSError, ValueError, KeyError, TypeError):
            return
        if amp != amp or freq != freq:
            return
        if (amp, freq) != (self.live_amp, self.live_freq):
            self.live_amp, self.live_freq = amp, freq
            self.amplitude[0:5] = amp
            self.amplitude[9:14] = amp
            print(f"[TUNE] amplitude_scale={amp:.3f} step_frequency_scale={freq:.3f}")

    def _publish_paused_telemetry(self):
        """Frozen: no bus reads, but keep the IMU flowing to viewers."""
        if self.last_dof_pos is None:
            return
        try:
            imu_data = self.imu.get_data()
            local_telemetry.write_snapshot(
                dict(zip(self.telemetry_joint_names, (float(p) for p in self.last_dof_pos))),
                imu={
                    "quaternion": [float(q) for q in imu_data.get("quaternion", [1.0, 0.0, 0.0, 0.0])],
                    "gyro": [float(g) for g in imu_data["gyro"]],
                    "accelero": [float(a) for a in imu_data["accelero"]],
                },
            )
        except Exception as e:
            print(f"[TELEMETRY] paused snapshot failed: {e}")

    def get_obs(self):

        imu_data = self.imu.get_data()

        dof_pos = self.hwi.get_present_positions(
            ignore=[
                "left_antenna",
                "right_antenna",
            ]
        )  # rad

        if self.servo_velocity:
            dof_vel = self.hwi.get_present_velocities(
                ignore=[
                    "left_antenna",
                    "right_antenna",
                ]
            )  # rad/s
        elif dof_pos is None:
            dof_vel = None
        else:
            now = time.perf_counter()
            if self._prev_pos is None or len(self._prev_pos) != len(dof_pos):
                dof_vel = np.zeros(len(dof_pos))
            else:
                dt = max(now - self._prev_pos_t, 0.005)
                dof_vel = (np.asarray(dof_pos) - self._prev_pos) / dt  # rad/s
            self._prev_pos = np.asarray(dof_pos, dtype=float).copy()
            self._prev_pos_t = now

        if dof_pos is None or dof_vel is None:
            return None

        if len(dof_pos) != self.num_dofs:
            print(f"ERROR len(dof_pos) != {self.num_dofs}")
            return None

        if len(dof_vel) != self.num_dofs:
            print(f"ERROR len(dof_vel) != {self.num_dofs}")
            return None

        # stash for the local telemetry drop in the run loop — no extra bus reads
        self.last_dof_pos = dof_pos
        self.last_imu_data = imu_data

        cmds = self.last_commands
        if self.gait.enabled and self.gait.velocity_command_scale != 1.0:
            # forward, sideways, turn; head commands [3:] are left alone
            cmds = np.array(cmds, dtype=float)
            cmds[:3] = cmds[:3] * self.gait.velocity_command_scale
        if self.head_command_gain.active:
            # the policy is told the head moved further than it did, so the legs
            # compensate more; the servos still get the real commands (run loop)
            cmds = np.array(cmds, dtype=float)
            cmds[3:7] = cmds[3:7] * np.array(self.head_command_gain.as_list())

        if self.puppet and self.force_feet:
            feet_contacts = [True, True]
        else:
            feet_contacts = self.feet_contacts.get()

        # Scaled copies for the policy only; telemetry keeps the raw reading.
        gyro_in, accel_in = imu_data["gyro"], imu_data["accelero"]
        if self.R_level is not None:  # IMU zero: undo a tilted mounting
            gyro_in = self.R_level @ np.asarray(gyro_in, dtype=float)
            accel_in = self.R_level @ np.asarray(accel_in, dtype=float)
        obs_gyro, obs_accel = self.imu_sensitivity.apply(gyro_in, accel_in)

        obs = np.concatenate(
            [
                obs_gyro,
                obs_accel,
                cmds,
                dof_pos - self.init_pos,
                dof_vel * 0.05,
                self.last_action,
                self.last_last_action,
                self.last_last_last_action,
                self.motor_targets,
                feet_contacts,
                self.imitation_phase,
            ]
        )

        return obs

    def start(self):
        kps = [self.pid[0]] * 14
        kds = [self.pid[2]] * 14

        # lower head kps
        kps[5:9] = [8, 8, 8, 8]

        self.hwi.set_kps(kps)
        self.hwi.set_kds(kds)
        self.hwi.turn_on()

        time.sleep(2)

    def get_phase_frequency_factor(self, x_velocity):

        max_phase_frequency = 1.2
        min_phase_frequency = 1.0

        # Perform linear interpolation
        freq = min_phase_frequency + (abs(x_velocity) / 0.15) * (
            max_phase_frequency - min_phase_frequency
        )

        return freq

    def run(self):
        # Convert SIGTERM to SystemExit so the finally block runs cleanup
        def handle_sigterm(signum, frame):
            raise SystemExit(0)
        signal.signal(signal.SIGTERM, handle_sigterm)

        i = 0
        try:
            print("Starting")
            start_t = time.time()
            while True:
                left_trigger = 0
                right_trigger = 0
                t = time.time()

                if self.commands:
                    self.last_commands, self.buttons, left_trigger, right_trigger = (
                        self.xbox_controller.get_last_command()
                    )
                    now = time.time()
                    self.last_commands = list(self.last_commands[:3]) + self.head_slew.update(
                        self.head_return.update(list(self.last_commands[3:7]), now), now
                    )
                    if self.puppet and not self.allow_walk:
                        self.last_commands[0:3] = [0.0, 0.0, 0.0]
                    if self.buttons.dpad_up.triggered:
                        self.phase_frequency_factor_offset += 0.05
                        print(
                            f"Phase frequency factor offset {round(self.phase_frequency_factor_offset, 3)}"
                        )

                    if self.buttons.dpad_down.triggered:
                        self.phase_frequency_factor_offset -= 0.05
                        print(
                            f"Phase frequency factor offset {round(self.phase_frequency_factor_offset, 3)}"
                        )

                    if self.buttons.LB.is_pressed:
                        self.phase_frequency_factor = self.gait.sprint_frequency
                    else:
                        self.phase_frequency_factor = 1.0

                    if self.buttons.X.triggered:
                        if self.duck_config.projector:
                            self.projector.switch()

                    if self.buttons.B.triggered:
                        if self.duck_config.speaker:
                            self.sounds.play_random_sound()

                    if self.duck_config.antennas:
                        self.antennas.set_position_left(right_trigger)
                        self.antennas.set_position_right(left_trigger)

                    if self.buttons.A.triggered:
                        self.paused = not self.paused
                        if self.paused:
                            print("PAUSE")
                        else:
                            print("UNPAUSE")

                if self._live_tick % 5 == 0:
                    self._poll_live_tuning()
                self._live_tick += 1
                if self._trim_target:
                    self.hwi.joints_offsets = walk_offsets.ramp_toward(
                        self.hwi.joints_offsets, self._trim_target, 1 / self.control_freq
                    )

                if self.paused or self.ext_paused:
                    self._publish_paused_telemetry()
                    time.sleep(0.1)
                    continue

                obs = self.get_obs()
                if obs is None:
                    continue

                self.imitation_i += 1 * (
                    self.phase_frequency_factor * self.live_freq
                    + self.phase_frequency_factor_offset
                )
                self.imitation_i = self.imitation_i % self.PRM.nb_steps_in_period
                self.imitation_phase = np.array(
                    [
                        np.cos(
                            self.imitation_i / self.PRM.nb_steps_in_period * 2 * np.pi
                        ),
                        np.sin(
                            self.imitation_i / self.PRM.nb_steps_in_period * 2 * np.pi
                        ),
                    ]
                )

                if self.save_obs:
                    self.saved_obs.append(obs)

                if self.replay_obs is not None:
                    if i < len(self.replay_obs):
                        obs = self.replay_obs[i]
                    else:
                        print("BREAKING ")
                        break

                action = self.policy.infer(obs)

                self.last_last_last_action = self.last_last_action.copy()
                self.last_last_action = self.last_action.copy()
                self.last_action = action.copy()

                # action = np.zeros(10)

                self.motor_targets = (
                    self.init_pos + action * self.action_scale * self.amplitude
                )

                # self.motor_targets = np.clip(
                #     self.motor_targets,
                #     self.prev_motor_targets
                #     - self.max_motor_velocity * (1 / self.control_freq),  # control dt
                #     self.prev_motor_targets
                #     + self.max_motor_velocity * (1 / self.control_freq),  # control dt
                # )

                if self.action_filter is not None:
                    self.action_filter.push(self.motor_targets)
                    filtered_motor_targets = self.action_filter.get_filtered_action()
                    if (
                        time.time() - start_t > 1
                    ):  # give time to the filter to stabilize
                        self.motor_targets = filtered_motor_targets

                self.prev_motor_targets = self.motor_targets.copy()

                head_motor_targets = self.last_commands[3:] + self.motor_targets[5:9]
                self.motor_targets[5:9] = head_motor_targets

                action_dict = make_action_dict(
                    self.motor_targets, list(self.hwi.joints.keys())
                )

                self.hwi.set_position_all(action_dict)
                if self.scs_antennas is not None:
                    self.scs_antennas.update(ctx={
                        "head": self.last_commands[3:7], "vel": self.last_commands[0:3],
                        "gyro": (self.last_imu_data or {}).get("gyro")})

                if self.last_dof_pos is not None:
                    local_telemetry.write_snapshot(
                        dict(
                            zip(
                                self.telemetry_joint_names,
                                (float(p) for p in self.last_dof_pos),
                            )
                        ),
                        imu={
                            "quaternion": [
                                float(q)
                                for q in self.last_imu_data.get(
                                    "quaternion", [1.0, 0.0, 0.0, 0.0]
                                )
                            ],
                            "gyro": [float(g) for g in self.last_imu_data["gyro"]],
                            "accelero": [float(a) for a in self.last_imu_data["accelero"]],
                        },
                    )

                if self.cloud_publisher is not None:
                    dof_pos = self.hwi.get_present_positions(
                        ignore=["left_antenna", "right_antenna"]
                    )
                    dof_vel = self.hwi.get_present_velocities(
                        ignore=["left_antenna", "right_antenna"]
                    )
                    imu_data = self.imu.get_data()
                    feet = self.feet_contacts.get()
                    joint_names = [
                        k for k in self.hwi.joints.keys()
                        if "antenna" not in k
                    ]
                    state_snapshot = {
                        "timestamp": time.time(),
                        "joint_positions": dict(zip(joint_names, [float(p) for p in dof_pos])) if dof_pos is not None else {},
                        "joint_velocities": dict(zip(joint_names, [float(v) for v in dof_vel])) if dof_vel is not None else {},
                        "motor_targets": dict(zip(joint_names, [float(m) for m in self.motor_targets])),
                        "imu": {
                            "quaternion": imu_data.get("quaternion", [0, 0, 0, 1]),
                            "gyro": [float(g) for g in imu_data["gyro"]],
                            "accelero": [float(a) for a in imu_data["accelero"]],
                        },
                        "feet_contacts": {
                            "left": bool(feet[0]),
                            "right": bool(feet[1]),
                        },
                        "paused": self.paused,
                        "fps": self.control_freq,
                    }
                    self.cloud_publisher.publish(state_snapshot)

                i += 1

                took = time.time() - t
                # print("Full loop took", took, "fps : ", np.around(1 / took, 2))
                if (1 / self.control_freq - took) < 0:
                    print(
                        "Policy control budget exceeded by",
                        np.around(took - 1 / self.control_freq, 3),
                    )
                time.sleep(max(0, 1 / self.control_freq - took))

        except (KeyboardInterrupt, SystemExit):
            pass
        finally:
            # a leftover snapshot from a dead walk must never read as a live pose
            local_telemetry.clear()
            # Clean up cloud connections
            if self.cloud_command_receiver is not None:
                self.cloud_command_receiver.stop()
            if self.cloud_publisher is not None:
                self.cloud_publisher.stop()
            if self.duck_config.antennas:
                self.antennas.stop()
            if self.duck_config.eyes:
                self.eyes.stop()
            if self.duck_config.projector:
                self.projector.stop()
            self.feet_contacts.stop()
            for _f in (GAIT_TUNE_FILE, PUPPET_MODE_FILE):
                try:
                    os.remove(_f)
                except OSError:
                    pass

            # Disable torque so the robot goes limp
            try:
                if self.scs_antennas is not None:
                    self.scs_antennas.stop(limp=True)
            except Exception:
                pass
            try:
                self.hwi.turn_off()
            except Exception:
                pass

            if self.save_obs:
                pickle.dump(self.saved_obs, open("robot_saved_obs.pkl", "wb"))
            print("TURNING OFF")


if __name__ == "__main__":
    import argparse

    parser = argparse.ArgumentParser()
    parser.add_argument("--onnx_model_path", type=str, required=True)
    parser.add_argument(
        "--duck_config_path",
        type=str,
        required=False,
        default=os.environ.get("DUCK_CONFIG", f"{HOME_DIR}/duck_config.json"),
    )
    parser.add_argument("-a", "--action_scale", type=float, default=0.25)
    parser.add_argument("-p", type=int, default=30)
    parser.add_argument("-i", type=int, default=0)
    parser.add_argument("-d", type=int, default=0)
    parser.add_argument("-c", "--control_freq", type=int, default=50)
    parser.add_argument("--pitch_bias", type=float, default=0, help="deg")
    parser.add_argument(
        "--commands",
        action="store_true",
        default=True,
        help="external commands, keyboard or gamepad. Launch control_server.py on host computer",
    )
    parser.add_argument(
        "--save_obs",
        type=str,
        required=False,
        default=False,
        help="save the run's observations",
    )
    parser.add_argument(
        "--replay_obs",
        type=str,
        required=False,
        default=None,
        help="replay the observations from a previous run (can be from the robot or from mujoco)",
    )
    parser.add_argument(
        "--remote",
        action="store_true",
        default=False,
        help="Use remote commands from TNKR dashboard instead of Xbox controller",
    )
    parser.add_argument("--cutoff_frequency", type=float, default=None)
    parser.add_argument(
        "--servo_velocity",
        action="store_true",
        default=False,
        help="read joint velocities from the servos (slower) instead of differentiating positions",
    )
    parser.add_argument(
        "--puppet",
        action="store_true",
        default=False,
        help="head puppet mode: balance in place, feet forced down, no walking",
    )
    parser.add_argument(
        "--cloud_channel",
        type=str,
        default=None,
        help="Supabase Broadcast channel name for cloud telemetry relay",
    )
    parser.add_argument(
        "--cloud_commands_channel",
        type=str,
        default=None,
        help="Supabase Broadcast channel name for cloud command relay",
    )
    parser.add_argument(
        "--supabase_url",
        type=str,
        default=None,
        help="Supabase project URL for cloud telemetry/commands",
    )
    parser.add_argument(
        "--supabase_key",
        type=str,
        default=None,
        help="Supabase anon key for cloud telemetry/commands",
    )

    args = parser.parse_args()
    pid = [args.p, args.i, args.d]

    print("Done parsing args")
    rl_walk = RLWalk(
        args.onnx_model_path,
        duck_config_path=args.duck_config_path,
        action_scale=args.action_scale,
        pid=pid,
        control_freq=args.control_freq,
        commands=args.commands,
        remote=args.remote,
        pitch_bias=args.pitch_bias,
        save_obs=args.save_obs,
        replay_obs=args.replay_obs,
        cutoff_frequency=args.cutoff_frequency,
        cloud_channel=args.cloud_channel,
        cloud_commands_channel=args.cloud_commands_channel,
        supabase_url=args.supabase_url,
        supabase_key=args.supabase_key,
        puppet=args.puppet,
        servo_velocity=args.servo_velocity,
    )
    print("Done instantiating RLWalk")
    rl_walk.run()
