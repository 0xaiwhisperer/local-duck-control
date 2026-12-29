"""Head ease-back: release eases to 0 over `seconds`, new commands win at once."""

import json

import pytest

from mini_bdx_runtime.duck_config import DuckConfig
from mini_bdx_runtime.head_return import HeadReturn, seconds_from_config


def test_held_value_passes_straight_through():
    h = HeadReturn(seconds=2.0)
    assert h.update([0.5, -0.3, 0, 0], 0.0) == [0.5, -0.3, 0.0, 0.0]


def test_release_eases_back_over_two_seconds():
    h = HeadReturn(seconds=2.0)
    h.update([0.6, 0, 0, 0], 0.0)
    assert h.update([0, 0, 0, 0], 10.0)[0] == pytest.approx(0.6)  # release starts
    assert h.update([0, 0, 0, 0], 11.0)[0] == pytest.approx(0.3)  # halfway
    mid = h.update([0, 0, 0, 0], 11.5)[0]
    assert 0.0 < mid < 0.3
    assert h.update([0, 0, 0, 0], 12.0)[0] == 0.0  # done at 2 s
    assert not h.returning


def test_return_is_monotonic():
    h = HeadReturn(seconds=2.0)
    h.update([-0.8, 0, 0, 0], 0.0)
    vals = [h.update([0, 0, 0, 0], t / 10)[0] for t in range(0, 21)]
    assert all(a <= b for a, b in zip(vals, vals[1:]))  # rises toward 0 from -0.8
    assert vals[-1] == 0.0


def test_new_command_interrupts_return():
    h = HeadReturn(seconds=2.0)
    h.update([0.6, 0, 0, 0], 0.0)
    h.update([0, 0, 0, 0], 0.1)
    h.update([0, 0, 0, 0], 0.6)
    assert h.update([-0.4, 0, 0, 0], 0.7)[0] == -0.4
    assert not h.returning


def test_axes_are_independent():
    h = HeadReturn(seconds=2.0)
    h.update([0.5, 0.5, 0, 0], 0.0)
    out = h.update([0, 0.5, 0, 0], 1.0)  # release axis 0 only
    out = h.update([0, 0.5, 0, 0], 2.0)
    assert out[1] == 0.5 and out[0] == pytest.approx(0.25)


def test_zero_seconds_is_stock_snap():
    h = HeadReturn(seconds=0)
    h.update([0.5, 0, 0, 0], 0.0)
    assert h.update([0, 0, 0, 0], 0.01)[0] == 0.0


def test_bad_input_is_safe():
    h = HeadReturn(seconds=2.0)
    assert h.update([float("nan"), "x", None], 0.0) == [0.0, 0.0, 0.0, 0.0]


def test_seconds_from_config():
    assert seconds_from_config(None) == 2.0
    assert seconds_from_config("abc") == 2.0
    assert seconds_from_config(-1) == 0.0
    assert seconds_from_config(99) == 10.0
    assert seconds_from_config(1.5) == 1.5


def test_duck_config_reads_seconds(tmp_path):
    p = tmp_path / "duck_config.json"
    p.write_text(json.dumps({"head_return_seconds": 3}))
    assert DuckConfig(config_json_path=str(p)).head_return_seconds == 3.0
    p.write_text("{}")
    assert DuckConfig(config_json_path=str(p)).head_return_seconds == 2.0



# ---------------- HeadSlew: speed / acceleration limits ----------------

import math

from mini_bdx_runtime.head_return import HeadSlew, accel_from_config, speed_from_config


def _run(slew, target, seconds, dt=0.02, t0=0.0):
    out, t = [], t0
    slew.update(target, t)
    for _ in range(int(seconds / dt)):
        t += dt
        out.append(slew.update(target, t)[0])
    return out, t


def test_slew_respects_max_speed():
    s = HeadSlew([0.0], max_speed_dps=40, max_accel_dps2=0)
    vals, _ = _run(s, [math.radians(60)], 3.0)
    steps = [b - a for a, b in zip([0.0] + vals, vals)]
    assert max(steps) <= math.radians(40) * 0.02 + 1e-9
    assert vals[-1] == pytest.approx(math.radians(60))  # 60 deg at 40 deg/s < 3 s


def test_slew_accelerates_gently_and_never_overshoots():
    s = HeadSlew([0.0], max_speed_dps=40, max_accel_dps2=120)
    target = math.radians(30)
    vals, _ = _run(s, [target], 3.0)
    assert vals[0] < math.radians(40) * 0.02  # first step is below cruise speed
    assert max(vals) <= target + 1e-9
    assert vals[-1] == pytest.approx(target)
    assert not s.moving


def test_slew_is_slower_than_unlimited():
    fast = HeadSlew([0.0], 0, 0)
    assert fast.update([1.0], 0.0) == [1.0]
    slow = HeadSlew([0.0], 40, 120)
    slow.update([1.0], 0.0)
    assert slow.update([1.0], 0.02)[0] < 0.01


def test_slew_reverses_without_jumping():
    s = HeadSlew([0.0], 40, 120)
    _run(s, [math.radians(30)], 0.5)
    v_before = s.value[0]
    s.update([math.radians(-30)], 0.52)
    # one tick later it has not jumped backwards: momentum is bled off gradually
    assert abs(s.value[0] - v_before) < math.radians(40) * 0.03


def test_slew_handles_bad_target():
    s = HeadSlew([0.2], 40, 120)
    assert s.update([float("nan")], 0.0) == [0.2]


def test_limits_from_config():
    assert speed_from_config(None) == 40.0
    assert speed_from_config(-5) == 0.0
    assert accel_from_config("x") == 120.0
    assert accel_from_config(1e9) == 5000.0


def test_duck_config_reads_limits(tmp_path):
    p = tmp_path / "duck_config.json"
    p.write_text(json.dumps({"head_max_speed": 25, "head_max_accel": 80}))
    cfg = DuckConfig(config_json_path=str(p))
    assert (cfg.head_max_speed, cfg.head_max_accel) == (25.0, 80.0)
    p.write_text("{}")
    cfg = DuckConfig(config_json_path=str(p))
    assert (cfg.head_max_speed, cfg.head_max_accel) == (40.0, 120.0)
