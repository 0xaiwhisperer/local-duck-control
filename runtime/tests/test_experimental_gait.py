"""EXPERIMENTAL gait config: the toggle, the neutral defaults, and the clamps."""

import json

from mini_bdx_runtime.duck_config import DuckConfig, ExperimentalGait

NEUTRAL = {
    "amplitude_scale": 1.0,
    "step_frequency_scale": 1.0,
    "sprint_frequency": 1.3,
    "velocity_command_scale": 1.0,
}


def _values(g):
    return {k: getattr(g, k) for k in NEUTRAL}


def test_missing_block_is_stock_walk():
    g = ExperimentalGait.from_json(None)
    assert g.enabled is False
    assert _values(g) == NEUTRAL


def test_disabled_ignores_every_knob():
    g = ExperimentalGait.from_json(
        {"enabled": False, "amplitude_scale": 1.4, "step_frequency_scale": 1.8,
         "sprint_frequency": 1.9, "velocity_command_scale": 1.7}
    )
    assert g.enabled is False
    assert _values(g) == NEUTRAL


def test_enabled_uses_values():
    g = ExperimentalGait.from_json(
        {"enabled": True, "amplitude_scale": 1.1, "step_frequency_scale": 1.2,
         "sprint_frequency": 1.5, "velocity_command_scale": 1.3}
    )
    assert g.enabled is True
    assert _values(g) == {
        "amplitude_scale": 1.1,
        "step_frequency_scale": 1.2,
        "sprint_frequency": 1.5,
        "velocity_command_scale": 1.3,
    }
    assert g.clamped == []


def test_enabled_missing_knobs_stay_neutral():
    g = ExperimentalGait.from_json({"enabled": True, "amplitude_scale": 1.2})
    assert g.amplitude_scale == 1.2
    assert g.step_frequency_scale == 1.0
    assert g.sprint_frequency == 1.3


def test_out_of_range_is_clamped_and_reported():
    g = ExperimentalGait.from_json(
        {"enabled": True, "amplitude_scale": 9, "step_frequency_scale": 0.0}
    )
    assert g.amplitude_scale == 1.5
    assert g.step_frequency_scale == 0.5
    assert set(g.clamped) == {"amplitude_scale", "step_frequency_scale"}
    assert "clamped" in g.describe()


def test_garbage_values_fall_back_to_neutral():
    g = ExperimentalGait.from_json(
        {"enabled": True, "amplitude_scale": "fast", "velocity_command_scale": float("nan")}
    )
    assert g.amplitude_scale == 1.0
    assert g.velocity_command_scale == 1.0


def test_non_dict_block_is_off():
    assert ExperimentalGait.from_json(True).enabled is False
    assert ExperimentalGait.from_json([1, 2]).enabled is False


def test_duck_config_reads_block(tmp_path):
    p = tmp_path / "duck_config.json"
    p.write_text(json.dumps({"experimental_gait": {"enabled": True, "amplitude_scale": 1.2}}))
    cfg = DuckConfig(config_json_path=str(p))
    assert cfg.experimental_gait.enabled is True
    assert cfg.experimental_gait.amplitude_scale == 1.2


def test_duck_config_without_block_is_off(tmp_path):
    p = tmp_path / "duck_config.json"
    p.write_text(json.dumps({"start_paused": False}))
    assert DuckConfig(config_json_path=str(p)).experimental_gait.enabled is False
