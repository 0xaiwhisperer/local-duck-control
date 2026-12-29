import json
from typing import Optional
import os

HOME_DIR = os.path.expanduser("~")

# the left/right pairs of the legs, by the part of the name after the side
LEG_PAIRS = ("hip_yaw", "hip_roll", "hip_pitch", "knee", "ankle")

JOINT_NAMES = [
    "left_hip_yaw",
    "left_hip_roll",
    "left_hip_pitch",
    "left_knee",
    "left_ankle",
    "neck_pitch",
    "head_pitch",
    "head_yaw",
    "head_roll",
    "right_hip_yaw",
    "right_hip_roll",
    "right_hip_pitch",
    "right_knee",
    "right_ankle",
]


class DuckConfig:

    def __init__(
        self,
        config_json_path: Optional[str] = os.environ.get("DUCK_CONFIG", f"{HOME_DIR}/duck_config.json"),
        ignore_default: bool = False,
    ):
        """
        Looks for duck_config.json in the home directory by default.
        If not found, uses default values.
        """
        self.default = False
        try:
            self.json_config = (
                json.load(open(config_json_path, "r")) if config_json_path else {}
            )
        except FileNotFoundError:
            print(
                f"Warning : didn't find the config json file at {config_json_path}, using default values"
            )
            self.json_config = {}
            self.default = True

        if config_json_path is None:
            print("Warning : didn't provide a config json path, using default values")
            self.default = True

        if self.default and not ignore_default:
            print("")
            print("")
            print("")
            print("")
            print("======")
            print(
                "WARNING : Running with default values probably won't work well. Please make a duck_config.json file and set the parameters."
            )
            res = input("Do you still want to run ? (y/N)")
            if res.lower() != "y":
                print("Exiting...")
                exit(1)

        self.start_paused = self.json_config.get("start_paused", False)
        self.imu_upside_down = self.json_config.get("imu_upside_down", False)
        self.phase_frequency_factor_offset = self.json_config.get(
            "phase_frequency_factor_offset", 0.0
        )

        # Seconds the head takes to ease back to default after a head key is
        # released (see head_return.py). 0 = snap back, the stock behaviour.
        from mini_bdx_runtime.head_return import seconds_from_config

        self.head_return_seconds = seconds_from_config(
            self.json_config.get("head_return_seconds", 2.0)
        )
        # Speed / acceleration caps on head motion (deg/s, deg/s^2; 0 = no cap),
        # so a heavy head can't swing fast enough to throw the body off balance.
        from mini_bdx_runtime.head_return import accel_from_config, speed_from_config

        self.head_max_speed = speed_from_config(self.json_config.get("head_max_speed", 40.0))
        self.head_max_accel = accel_from_config(self.json_config.get("head_max_accel", 120.0))

        # EXPERIMENTAL gait tuning, off by default. See ExperimentalGait below.
        self.experimental_gait = ExperimentalGait.from_json(
            self.json_config.get("experimental_gait")
        )
        # EXPERIMENTAL IMU sensitivity, off by default. See ImuSensitivity below.
        # Built after the gait, because "auto" mode follows the gait amplitude.
        self.imu_sensitivity = ImuSensitivity.from_json(
            self.json_config.get("imu_sensitivity"), self.experimental_gait
        )
        # EXPERIMENTAL head command gain, off by default. See HeadCommandGain below.
        self.head_command_gain = HeadCommandGain.from_json(
            self.json_config.get("head_command_gain")
        )

        expression_features = self.json_config.get("expression_features", {})

        self.eyes = expression_features.get("eyes", False)
        self.projector = expression_features.get("projector", False)
        self.antennas = expression_features.get("antennas", False)
        self.speaker = expression_features.get("speaker", False)
        self.microphone = expression_features.get("microphone", False)
        self.camera = expression_features.get("camera", False)

        # default joints offsets are 0.0
        self.joints_offset = self.json_config.get(
            "joints_offsets",
            {
                "left_hip_yaw": 0.0,
                "left_hip_roll": 0.0,
                "left_hip_pitch": 0.0,
                "left_knee": 0.0,
                "left_ankle": 0.0,
                "neck_pitch": 0.0,
                "head_pitch": 0.0,
                "head_yaw": 0.0,
                "head_roll": 0.00,
                "right_hip_yaw": 0.0,
                "right_hip_roll": 0.0,
                "right_hip_pitch": 0.0,
                "right_knee": 0.0,
                "right_ankle": 0.0,
            },
        )

        # Per-joint direction, +1 or -1 (see rustypot_position_hwi.joints_signs).
        # Only the inverted joints need listing; every other joint is +1. A value
        # that is not exactly -1 is treated as +1 rather than silently scaling a
        # joint by whatever a hand edit left there.
        signs = self.json_config.get("joints_signs", {}) or {}
        self.joints_signs = {
            name: -1 if _is_minus_one(signs.get(name)) else 1 for name in JOINT_NAMES
        }

        # Left/right pairs whose servo ids this build programmed the other way round:
        # "swapped_pairs": ["hip_yaw", ...]. The HWI swaps those ids by name, so each
        # left_* name drives the physical left joint. Found during the joint
        # calibration, where a released joint going loose on the wrong side names the
        # pair. "legs_swapped": true is the older whole-leg form and means all five.
        pairs = self.json_config.get("swapped_pairs")
        if not pairs and self.json_config.get("legs_swapped"):
            pairs = list(LEG_PAIRS)
        self.swapped_pairs = sorted({str(p) for p in (pairs or []) if str(p) in LEG_PAIRS})
        self.legs_swapped = set(self.swapped_pairs) == set(LEG_PAIRS)

        # "servo_ids": {"left_hip_yaw": 21, ...}: the joints whose servo id differs from
        # the HWI's table, by name. Written by the calibration when a released joint
        # went loose somewhere else: a real build had one leg's hip yaw and hip roll
        # ids programmed onto each other's servos, which no left/right swap can say.
        # Applied after swapped_pairs, and wins over it.
        raw_ids = self.json_config.get("servo_ids") or {}
        self.servo_ids = {}
        for name, servo_id in (raw_ids.items() if isinstance(raw_ids, dict) else []):
            try:
                if str(name) in JOINT_NAMES:
                    self.servo_ids[str(name)] = int(servo_id)
            except (TypeError, ValueError):
                continue


class ExperimentalGait:
    """EXPERIMENTAL knobs for trying to make the walk faster.

    Read from the "experimental_gait" block of duck_config.json:

        "experimental_gait": {
            "enabled": false,
            "amplitude_scale": 1.0,
            "step_frequency_scale": 1.0,
            "sprint_frequency": 1.3,
            "velocity_command_scale": 1.0
        }

    enabled                 master toggle. false = the stock walk, every knob below
                            is ignored and the neutral value is used instead.
    amplitude_scale         multiplies how far the policy moves the LEG joints
                            (action_scale). >1 = bigger, longer steps. Head untouched.
    step_frequency_scale    multiplies how fast the gait phase advances. >1 = quicker
                            steps (higher cadence).
    sprint_frequency        phase speed while sprint (LB / "r") is held. Stock: 1.3.
    velocity_command_scale  multiplies the forward / sideways / turn command the policy
                            is given. >1 asks for more speed than it was trained on.

    The policy was trained at the stock values, so anything far from 1.0 is out of
    its training range: change one knob at a time, in small steps, with the duck on
    a stand or a hand ready. Every value is clamped to RANGES so a typo cannot ask
    for something wild.
    """

    # name: (neutral, min, max)
    RANGES = {
        "amplitude_scale": (1.0, 0.5, 1.5),
        "step_frequency_scale": (1.0, 0.5, 2.0),
        "sprint_frequency": (1.3, 1.0, 2.0),
        "velocity_command_scale": (1.0, 0.5, 2.0),
    }

    def __init__(self, enabled=False, **values):
        self.enabled = bool(enabled)
        self.clamped = []  # names whose configured value was out of range
        for name, (neutral, lo, hi) in self.RANGES.items():
            value = neutral
            if self.enabled:
                raw = values.get(name, neutral)
                try:
                    value = float(raw)
                except (TypeError, ValueError):
                    value = neutral
                if value != value:  # NaN
                    value = neutral
                if value < lo or value > hi:
                    self.clamped.append(name)
                    value = min(max(value, lo), hi)
            setattr(self, name, value)

    @classmethod
    def from_json(cls, block):
        if not isinstance(block, dict):
            return cls(enabled=False)
        return cls(**{k: v for k, v in block.items() if k == "enabled" or k in cls.RANGES})

    def describe(self) -> str:
        if not self.enabled:
            return "experimental gait: OFF (stock walk)"
        parts = [f"{name}={getattr(self, name):g}" for name in self.RANGES]
        text = "experimental gait: ON  " + "  ".join(parts)
        if self.clamped:
            text += f"  (clamped to range: {', '.join(self.clamped)})"
        return text


class ImuSensitivity:
    """EXPERIMENTAL gain on what the walking policy sees from the IMU.

    Read from the "imu_sensitivity" block of duck_config.json:

        "imu_sensitivity": {
            "enabled": false,
            "mode": "manual",
            "gyro_scale": 1.0,
            "tilt_scale": 1.0
        }

    enabled     master toggle. false = the policy sees the raw IMU, exactly as stock.
    mode        "manual": use gyro_scale and tilt_scale as written.
                "auto":   both follow the experimental gait amplitude, as
                          1 / amplitude_scale. A bigger amplitude makes every
                          correction the policy outputs bigger at the joints, so the
                          IMU input is turned down by the same factor to keep the
                          overall balance response roughly where it was trained.
                          With the gait off (amplitude 1.0) auto is neutral.
    gyro_scale  multiplies the angular rates (rad/s). >1 = reacts harder to
                rotation, <1 = calmer.
    tilt_scale  multiplies the sideways/forward part of the accelerometer (x, y),
                which is how the policy perceives lean. Z (mostly gravity) is left
                alone so "which way is up" is unchanged. >1 = lean looks bigger.

    tilt_boost_deg       EARLY-TILT BOOST: extra lean (degrees) the policy is shown
                         on top of the real tilt, so it starts correcting sooner.
                         Unlike tilt_scale it is bounded: small tilts are magnified,
                         big tilts get at most this many degrees added. 0 = off.
    tilt_boost_knee_deg  how quickly the boost comes in. The boost is
                         tilt_boost_deg * tanh(tilt / knee): at small tilts the
                         policy sees (1 + boost/knee) x the real lean; past ~2x the
                         knee the full boost is added. Smaller = reacts to tinier
                         tilts (and to more sensor noise).
                         Example boost 15, knee 10: 5 deg reads 12, 15 deg reads 29,
                         25 deg reads 40, 45 deg reads 60.

    Values are clamped to RANGES. The policy was trained at 1.0 / no boost.
    """

    MODES = ("manual", "auto")
    # name: (neutral, min, max)
    RANGES = {
        "gyro_scale": (1.0, 0.25, 2.0),
        "tilt_scale": (1.0, 0.25, 2.0),
        "tilt_boost_deg": (0.0, 0.0, 40.0),
        "tilt_boost_knee_deg": (10.0, 2.0, 45.0),
    }
    AUTO_KEYS = ("gyro_scale", "tilt_scale")  # what "auto" mode derives from the gait

    def __init__(self, enabled=False, mode="manual", amplitude_scale=1.0, **values):
        self.enabled = bool(enabled)
        self.mode = mode if mode in self.MODES else "manual"
        self.clamped = []
        for name, (neutral, lo, hi) in self.RANGES.items():
            value = neutral
            if self.enabled:
                if self.mode == "auto" and name in self.AUTO_KEYS:
                    try:
                        amp = float(amplitude_scale)
                    except (TypeError, ValueError):
                        amp = 1.0
                    raw = 1.0 / amp if amp > 0 else neutral
                else:
                    raw = values.get(name, neutral)
                try:
                    value = float(raw)
                except (TypeError, ValueError):
                    value = neutral
                if value != value:  # NaN
                    value = neutral
                if value < lo or value > hi:
                    self.clamped.append(name)
                    value = min(max(value, lo), hi)
            setattr(self, name, value)

    @property
    def active(self) -> bool:
        """True only when it would actually change what the policy sees."""
        return self.enabled and (
            self.gyro_scale != 1.0 or self.tilt_scale != 1.0 or self.tilt_boost_deg != 0.0
        )

    @classmethod
    def from_json(cls, block, gait=None):
        if not isinstance(block, dict):
            return cls(enabled=False)
        amplitude = gait.amplitude_scale if gait is not None else 1.0
        kwargs = {k: v for k, v in block.items() if k in ("enabled", "mode") or k in cls.RANGES}
        return cls(amplitude_scale=amplitude, **kwargs)

    def apply(self, gyro, accel):
        """Scaled copies of (gyro, accel). Never modifies the inputs."""
        gyro = [float(g) for g in gyro]
        accel = [float(a) for a in accel]
        if not self.active:
            return gyro, accel
        gyro = [g * self.gyro_scale for g in gyro]
        if self.tilt_boost_deg:
            accel = self.boost_tilt(accel, self.tilt_boost_deg, self.tilt_boost_knee_deg)
        accel = [accel[0] * self.tilt_scale, accel[1] * self.tilt_scale, accel[2]]
        return gyro, accel

    @staticmethod
    def boost_tilt(accel, boost_deg, knee_deg):
        """Rotate the measured gravity vector further from vertical.

        Tilt = angle between the accel vector and the sensor's z axis, in the
        direction it already leans (any mix of pitch and roll). The new tilt is
        tilt + boost * tanh(tilt / knee): monotonic, magnified near upright and
        bounded at large tilts. Magnitude is kept, so the policy still feels 1 g.
        """
        import math
        ax, ay, az = (float(a) for a in accel)
        norm = math.sqrt(ax * ax + ay * ay + az * az)
        horiz = math.hypot(ax, ay)
        if norm < 1e-6 or horiz < 1e-9:
            return [ax, ay, az]
        tilt = math.atan2(horiz, az)  # 0 = upright, pi/2 = lying on its side
        boost = math.radians(boost_deg) * math.tanh(tilt / math.radians(knee_deg))
        new = min(tilt + boost, math.pi)
        s = norm * math.sin(new) / horiz
        return [ax * s, ay * s, norm * math.cos(new)]

    def describe(self) -> str:
        if not self.enabled:
            return "imu sensitivity: OFF (raw IMU)"
        text = (f"imu sensitivity: ON  mode={self.mode}  "
                f"gyro_scale={self.gyro_scale:g}  tilt_scale={self.tilt_scale:g}")
        if self.tilt_boost_deg:
            text += (f"  tilt_boost={self.tilt_boost_deg:g}deg"
                     f" knee={self.tilt_boost_knee_deg:g}deg")
        if self.clamped:
            text += f"  (clamped to range: {', '.join(self.clamped)})"
        return text


class HeadCommandGain:
    """EXPERIMENTAL: exaggerate the head position the walking policy is told about.

    Read from the "head_command_gain" block of duck_config.json:

        "head_command_gain": {
            "enabled": false,
            "gain": 1.0,
            "neck_pitch": null,
            "head_pitch": null,
            "head_yaw": null,
            "head_roll": null
        }

    The policy sees the 4 head commands as part of its input and was trained to
    balance the body against them, for the stock head. A heavier or taller head
    shifts the balance more per degree than the policy expects, so it
    under-corrects. This multiplies the head commands ONLY in what the policy
    sees: the servos still go exactly where you puppet them, but the legs
    compensate as if the head had moved `gain` times as far.

    enabled     master toggle. false = the policy sees the real head commands.
    gain        multiplier for all four head axes.
    neck_pitch / head_pitch / head_yaw / head_roll
                optional per-axis override (null or missing = use gain). Pitch
                axes matter most for front/back balance.

    Values are clamped to RANGE. Start at 1.1-1.2 and go up in small steps.
    """

    AXES = ("neck_pitch", "head_pitch", "head_yaw", "head_roll")
    RANGE = (0.5, 2.0)

    def __init__(self, enabled=False, gain=1.0, **per_axis):
        self.enabled = bool(enabled)
        self.clamped = []
        base = self._value("gain", gain)
        self.gains = {}
        for axis in self.AXES:
            raw = per_axis.get(axis)
            self.gains[axis] = base if raw is None else self._value(axis, raw)
        if not self.enabled:
            self.gains = {axis: 1.0 for axis in self.AXES}
            self.clamped = []

    def _value(self, name, raw):
        try:
            v = float(raw)
        except (TypeError, ValueError):
            return 1.0
        if v != v:  # NaN
            return 1.0
        lo, hi = self.RANGE
        if v < lo or v > hi:
            self.clamped.append(name)
            v = min(max(v, lo), hi)
        return v

    @property
    def active(self) -> bool:
        return self.enabled and any(g != 1.0 for g in self.gains.values())

    def as_list(self) -> list:
        """Gains in command order: neck_pitch, head_pitch, head_yaw, head_roll."""
        return [self.gains[a] for a in self.AXES]

    @classmethod
    def from_json(cls, block):
        if not isinstance(block, dict):
            return cls(enabled=False)
        kwargs = {k: v for k, v in block.items() if k in ("enabled", "gain") or k in cls.AXES}
        return cls(**kwargs)

    def describe(self) -> str:
        if not self.enabled:
            return "head command gain: OFF (policy sees real head commands)"
        parts = "  ".join(f"{a}={g:g}" for a, g in self.gains.items())
        text = f"head command gain: ON  {parts}"
        if self.clamped:
            text += f"  (clamped to range: {', '.join(self.clamped)})"
        return text


def _is_minus_one(value) -> bool:
    try:
        return int(value) == -1
    except (TypeError, ValueError):
        return False
