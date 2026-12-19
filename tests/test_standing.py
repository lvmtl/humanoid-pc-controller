import csv
import json
import xml.etree.ElementTree as ET
from math import cos, sin

import mujoco as mj
import numpy as np
import pytest

from humanoid_pc import IMU
from humanoid_pc.kinematics import leg_fk, leg_ik
from humanoid_pc.stand_report import margin, trial
from humanoid_pc.standing import Attitude, Stand, reference


def test_no_hidden_support():
    with Stand() as s:
        m, d = s.m, s.d
        assert (m.nq, m.nv, m.nu) == (19, 18, 12)
        assert m.jnt_type[0] == mj.mjtJoint.mjJNT_FREE
        assert m.nmocap == m.neq == m.ntendon == 0
        assert not m.dof_armature[:6].any() and not m.dof_damping[:6].any()
        assert not m.dof_frictionloss[:6].any()
        assert m.opt.gravity == pytest.approx([0.0, 0.0, -9.81])
        assert (m.actuator_trnid[:, 0] > 0).all()
        for _ in range(1500):
            s.step()
            assert not d.qfrc_actuator[:6].any()
            assert not d.qfrc_applied.any() and not d.xfrc_applied.any()
        assert d.qpos[2] > 0.68
        assert s.com == pytest.approx(np.average(d.xipos, axis=0, weights=m.body_mass))
        assert sum(s.forces()) == pytest.approx(s.weight, rel=0.01)


def test_passive_robot_sinks():
    with Stand() as s:
        start = s.d.qpos[2]
        for _ in range(250):
            s.plant.advance(np.zeros(12))
        assert s.d.qpos[2] < start - 0.1


@pytest.mark.parametrize("t", [0.0, 1.2, 2.4])
def test_analytic_leg_against_mujoco(t):
    with Stand() as s:
        s.d.qpos[s.plant.qids] = reference(t)
        mj.mj_forward(s.m, s.d)
        for i, side in enumerate(("left", "right")):
            q = s.plant.q[3 + 6 * i : 6 + 6 * i]
            x, z, p = leg_fk(*q)
            delta = s.d.body(side + "_ankle").xpos - s.d.body(side + "_hip").xpos
            assert delta == pytest.approx([x, 0, z], abs=1e-10)
            assert p == pytest.approx(0)
            assert leg_ik(x, z, p) == pytest.approx(q)


@pytest.mark.parametrize(
    "target", [(0.1, -0.7), (0, 0), (0, -0.1), (0, -0.55, 2.0), (float("nan"), -0.55)]
)
def test_ik_rejects_unreachable(target):
    with pytest.raises(ValueError):
        leg_ik(*target)


def test_attitude_uses_imu_only():
    r, p = 0.1, -0.2
    imu = IMU(
        (-9.81 * sin(p), 9.81 * sin(r) * cos(p), 9.81 * cos(r) * cos(p)),
        (0.0, 0.0, 0.0),
    )
    est = Attitude()
    for _ in range(3000):
        est.update(imu, 0.002)
    assert (est.roll, est.pitch) == pytest.approx([r, p], abs=0.0002)
    yaw = Attitude()
    yaw.update(IMU((0.0, 0.0, 0.0), (0.0, 0.0, 1.0)), 0.01)
    assert yaw.yaw == pytest.approx(0.01)
    with pytest.raises(ValueError):
        est.update(imu, 0.0)


def test_contact_polygon():
    points = [(-1, -1), (1, 1), (1, -1), (-1, 1), (0, 0)]
    assert margin(points, (0, 0)) == 1
    assert margin(points, (1.3, 0)) == pytest.approx(-0.3)
    assert margin([], (0, 0)) is None


@pytest.mark.parametrize(
    "backend,push", [("mujoco", 0.0), ("virtual_can", 20.0), ("mujoco", -20.0)]
)
def test_balance_report(tmp_path, backend, push):
    report = trial(backend, tmp_path, seconds=6, push=push)
    assert report["passed"] and report["steps"] == 3000
    assert report["imu_pitch_rmse_deg"] < 0.3
    assert report["min_margin_m"] > 0.05
    assert report["final_peak_tilt_deg"] < 0.2
    if backend == "virtual_can":
        assert report["can"]["ticks"] == 3000
        assert report["can"]["phase"] == "closed"
        assert report["can"]["saturations"] == 0
    assert json.loads((tmp_path / "summary.json").read_text()) == report
    ET.parse(tmp_path / "stand.svg")
    with (tmp_path / "stand.csv").open() as stream:
        rows = list(csv.DictReader(stream))
    assert sum(float(row["push_N"]) for row in rows) == push * 50


def test_standing_fault_stops_group():
    with Stand("virtual_can") as s:
        s.manager.inject("right_knee", "drop")
        with pytest.raises(RuntimeError, match="timeout"):
            s.step()
        assert s.closed and not s.d.ctrl.any()
        assert s.manager.phase == "fault"
        with pytest.raises(RuntimeError, match="closed"):
            s.step()
