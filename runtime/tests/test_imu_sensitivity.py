"""EXPERIMENTAL IMU sensitivity: toggle, manual and auto modes, clamps, apply()."""

import json

import numpy as np

from mini_bdx_runtime.duck_config import DuckConfig, ExperimentalGait, ImuSensitivity

GYRO = np.array([0.1, -0.2, 0.3])
ACCEL = np.array([1.0, -2.0, 9.5])


def _gait(amplitude, enabled=True):
    return ExperimentalGait.from_json({"enabled": enabled, "amplitude_scale": amplitude})


def test_missing_block_is_raw_imu():
    s = ImuSensitivity.from_json(None)
    assert s.enabled is False and s.active is False
    g, a = s.apply(GYRO, ACCEL)
    assert g == list(GYRO) and a == list(ACCEL)


def test_disabled_ignores_values():
    s = ImuSensitivity.from_json({"enabled": False, "gyro_scale": 2.0, "tilt_scale": 2.0})
    assert (s.gyro_scale, s.tilt_scale) == (1.0, 1.0)
    assert s.active is False


def test_manual_scales_gyro_and_tilt_but_not_z():
    s = ImuSensitivity.from_json({"enabled": True, "mode": "manual", "gyro_scale": 1.5, "tilt_scale": 0.5})
    g, a = s.apply(GYRO, ACCEL)
    assert np.allclose(g, GYRO * 1.5)
    assert np.allclose(a, [0.5, -1.0, 9.5])


def test_apply_does_not_modify_inputs():
    gyro, accel = GYRO.copy(), ACCEL.copy()
    ImuSensitivity.from_json({"enabled": True, "gyro_scale": 2.0, "tilt_scale": 2.0}).apply(gyro, accel)
    assert np.array_equal(gyro, GYRO) and np.array_equal(accel, ACCEL)


def test_auto_follows_inverse_amplitude():
    s = ImuSensitivity.from_json({"enabled": True, "mode": "auto", "gyro_scale": 9}, _gait(1.25))
    assert np.isclose(s.gyro_scale, 0.8) and np.isclose(s.tilt_scale, 0.8)


def test_auto_is_neutral_when_gait_off():
    s = ImuSensitivity.from_json({"enabled": True, "mode": "auto"}, _gait(1.4, enabled=False))
    assert (s.gyro_scale, s.tilt_scale) == (1.0, 1.0)
    assert s.active is False


def test_auto_clamps_at_small_amplitude():
    # amplitude 0.5 -> 2.0, the top of the range: allowed, not clamped
    s = ImuSensitivity.from_json({"enabled": True, "mode": "auto"}, _gait(0.5))
    assert s.gyro_scale == 2.0 and s.clamped == []


def test_out_of_range_and_garbage():
    s = ImuSensitivity.from_json({"enabled": True, "gyro_scale": 10, "tilt_scale": "x"})
    assert s.gyro_scale == 2.0 and s.tilt_scale == 1.0
    assert s.clamped == ["gyro_scale"]


def test_unknown_mode_falls_back_to_manual():
    s = ImuSensitivity.from_json({"enabled": True, "mode": "turbo", "gyro_scale": 1.2})
    assert s.mode == "manual" and s.gyro_scale == 1.2


def test_duck_config_wires_auto_to_gait(tmp_path):
    p = tmp_path / "duck_config.json"
    p.write_text(json.dumps({
        "experimental_gait": {"enabled": True, "amplitude_scale": 1.25},
        "imu_sensitivity": {"enabled": True, "mode": "auto"},
    }))
    cfg = DuckConfig(config_json_path=str(p))
    assert np.isclose(cfg.imu_sensitivity.gyro_scale, 0.8)


def test_duck_config_without_block_is_off(tmp_path):
    p = tmp_path / "duck_config.json"
    p.write_text("{}")
    assert DuckConfig(config_json_path=str(p)).imu_sensitivity.enabled is False
