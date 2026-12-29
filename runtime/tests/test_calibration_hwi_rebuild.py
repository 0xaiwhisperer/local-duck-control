"""A calibration session must survive the HWI being rebuilt from duck_config.json.

Seen on the robot (2026-12-18): the head-puppet page polls /api/voltage about once a
minute, and every poll released the HWI. The next calibration route built a fresh one
from disk, so the joint being centred was read through its OLD offset (the saved zero
came out near, but not at, where the hands held it) and the joints already centred were
held at their old zero again.
"""

import pytest

import tnkr_server
from test_joint_calibration import FakeHWI, hwi  # noqa: F401  (fixture)
from test_voltage import install_fake_pypot

DISK = {"left_knee": 0.30, "right_knee": -0.25, "head_yaw": 0.05}


def rebuilt_from_disk(monkeypatch, readings):
    """What get_hwi hands back after a release: a new HWI carrying the on-disk offsets."""
    fresh = FakeHWI(readings=dict(readings))
    fresh.joints_offsets = dict(DISK)
    monkeypatch.setattr(tnkr_server, "hwi_instance", fresh)
    monkeypatch.setattr(tnkr_server, "get_hwi", lambda: fresh)
    return fresh


def test_a_rebuild_between_release_and_confirm_does_not_shift_the_zero(client, hwi, monkeypatch):
    monkeypatch.setattr(tnkr_server, "calibration_live_offsets", {})
    assert client.post("/api/calibration/start").status_code == 200
    assert client.post("/api/calibration/begin-joint", json={"jointName": "left_knee"}).status_code == 200

    hwi.readings["left_knee"] = 0.17  # posed straight: raw 0.17 IS the offset
    fresh = rebuilt_from_disk(monkeypatch, hwi.readings)

    r = client.post("/api/calibration/confirm-position", json={"jointName": "left_knee"})
    assert r.status_code == 200
    assert r.json()["offset"] == pytest.approx(0.17)  # not 0.17 - 0.30
    # and the joints not centred yet are still commanded raw, not through disk offsets
    assert fresh.joints_offsets["right_knee"] == 0.0


def test_a_rebuild_keeps_centred_joints_at_their_new_zero(client, hwi, monkeypatch):
    monkeypatch.setattr(tnkr_server, "calibration_live_offsets", {})
    client.post("/api/calibration/start")
    client.post("/api/calibration/begin-joint", json={"jointName": "left_knee"})
    hwi.readings["left_knee"] = 0.17
    client.post("/api/calibration/apply-offset", json={"jointName": "left_knee", "offset": 0.17})
    client.post("/api/calibration/accept", json={"jointName": "left_knee", "offset": 0.17})

    fresh = rebuilt_from_disk(monkeypatch, hwi.readings)
    assert client.post("/api/calibration/begin-joint", json={"jointName": "right_knee"}).status_code == 200
    # the re-asserted hold: left_knee straight at its NEW zero (raw 0.17), not the disk one
    assert fresh.raw_goals[-1]["left_knee"] == pytest.approx(0.17)
    assert fresh.joints_offsets["left_knee"] == pytest.approx(0.17)


def test_voltage_poll_hands_a_holding_sessions_offsets_to_the_next_hwi(client, monkeypatch, tmp_path):
    """The real get_hwi: a battery poll mid-session carries the session offsets over."""
    monkeypatch.setattr(tnkr_server, "CONFIG_PATH", str(tmp_path / "duck_config.json"))
    built = []

    class DiskHWI(FakeHWI):
        servo_adapter_chip = "test"

        def __init__(self, duck_config=None, usb_port=None):
            super().__init__()
            self.joints_offsets = dict(DISK)
            built.append(self)

    monkeypatch.setattr(tnkr_server, "HWI", DiskHWI)
    monkeypatch.setattr(tnkr_server, "DuckConfig", lambda **kw: None)
    monkeypatch.setattr(tnkr_server, "_offsets_for_rebuild", None)
    session = FakeHWI()
    session.joints_offsets = {"left_knee": 0.17, "right_knee": 0.0, "head_yaw": 0.0}
    monkeypatch.setattr(tnkr_server, "hwi_instance", session)
    monkeypatch.setattr(tnkr_server, "calibration_hold", {"left_knee": 0.0})
    install_fake_pypot(monkeypatch, volts_deci=76, temps_c=lambda i: 40)

    assert client.get("/api/voltage").status_code == 200
    assert tnkr_server.hwi_instance is None
    hw = tnkr_server.get_hwi()
    assert hw is built[-1]
    assert hw.joints_offsets == {"left_knee": 0.17, "right_knee": 0.0, "head_yaw": 0.0}

    # a deliberate release (stance start, save, walk) goes back to the file
    tnkr_server.release_hwi(disable_torque=False)
    assert tnkr_server.get_hwi().joints_offsets == DISK


def test_voltage_poll_outside_a_session_still_reloads_from_disk(client, monkeypatch, tmp_path):
    monkeypatch.setattr(tnkr_server, "CONFIG_PATH", str(tmp_path / "duck_config.json"))

    class DiskHWI(FakeHWI):
        servo_adapter_chip = "test"

        def __init__(self, duck_config=None, usb_port=None):
            super().__init__()
            self.joints_offsets = dict(DISK)

    monkeypatch.setattr(tnkr_server, "HWI", DiskHWI)
    monkeypatch.setattr(tnkr_server, "DuckConfig", lambda **kw: None)
    monkeypatch.setattr(tnkr_server, "_offsets_for_rebuild", None)
    old = FakeHWI()
    old.joints_offsets = {"left_knee": 9.0, "right_knee": 9.0, "head_yaw": 9.0}
    monkeypatch.setattr(tnkr_server, "hwi_instance", old)
    monkeypatch.setattr(tnkr_server, "calibration_hold", {})
    monkeypatch.setattr(tnkr_server, "stance_holding", False)
    install_fake_pypot(monkeypatch, volts_deci=76, temps_c=lambda i: 40)

    assert client.get("/api/voltage").status_code == 200
    assert tnkr_server.get_hwi().joints_offsets == DISK
