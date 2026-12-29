"""EXPERIMENTAL head command gain: toggle, global gain, per-axis overrides, clamps."""

import json

from mini_bdx_runtime.duck_config import DuckConfig, HeadCommandGain


def test_missing_block_is_off():
    g = HeadCommandGain.from_json(None)
    assert g.enabled is False and g.active is False
    assert g.as_list() == [1.0, 1.0, 1.0, 1.0]


def test_disabled_ignores_values():
    g = HeadCommandGain.from_json({"enabled": False, "gain": 1.8, "head_pitch": 2})
    assert g.as_list() == [1.0, 1.0, 1.0, 1.0] and not g.active


def test_global_gain_applies_to_all_axes():
    g = HeadCommandGain.from_json({"enabled": True, "gain": 1.3})
    assert g.as_list() == [1.3, 1.3, 1.3, 1.3] and g.active


def test_per_axis_override_and_null_fallback():
    g = HeadCommandGain.from_json(
        {"enabled": True, "gain": 1.2, "neck_pitch": 1.5, "head_yaw": None}
    )
    assert g.as_list() == [1.5, 1.2, 1.2, 1.2]


def test_order_matches_command_indices():
    # commands[3:7] are neck_pitch, head_pitch, head_yaw, head_roll
    assert HeadCommandGain.AXES == ("neck_pitch", "head_pitch", "head_yaw", "head_roll")


def test_clamped_and_reported():
    g = HeadCommandGain.from_json({"enabled": True, "gain": 5, "head_roll": 0.1})
    assert g.as_list() == [2.0, 2.0, 2.0, 0.5]
    assert set(g.clamped) == {"gain", "head_roll"}
    assert "clamped" in g.describe()


def test_garbage_is_neutral():
    g = HeadCommandGain.from_json({"enabled": True, "gain": "big", "head_pitch": float("nan")})
    assert g.as_list() == [1.0, 1.0, 1.0, 1.0] and not g.active


def test_gain_of_one_is_not_active():
    assert HeadCommandGain.from_json({"enabled": True, "gain": 1.0}).active is False


def test_duck_config_reads_block(tmp_path):
    p = tmp_path / "duck_config.json"
    p.write_text(json.dumps({"head_command_gain": {"enabled": True, "gain": 1.25}}))
    assert DuckConfig(config_json_path=str(p)).head_command_gain.as_list() == [1.25] * 4
    p.write_text("{}")
    assert DuckConfig(config_json_path=str(p)).head_command_gain.enabled is False
