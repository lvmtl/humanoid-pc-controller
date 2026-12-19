import json

import mujoco as mj
import numpy as np
import pytest

from humanoid_pc.gait import DT, HEIGHT, LIFT, STEP, Gait, plan, target
from humanoid_pc.gait_report import longest, run_gait


def test_free_plant_and_actuators():
    with Gait() as s:
        assert (s.m.nu, s.m.nv, s.m.nq) == (18, 24, 25)
        assert s.m.jnt_type[0] == mj.mjtJoint.mjJNT_FREE
        assert not (s.m.neq or s.m.nmocap or s.m.ntendon)
        assert sorted(s.m.actuator_trnid[:, 0]) == list(range(1, 19))
        for _ in range(round(s.duration / DT)):
            s.step()
            assert not s.d.qfrc_actuator[:6].any()
            assert not s.d.qfrc_applied.any()
            assert not s.d.xfrc_applied.any()


@pytest.mark.parametrize("mode", ["step", "hold", "march"])
def test_fk_matches_planned_soles(mode):
    with Gait(mode) as s:
        for t in np.linspace(0, s.duration, 50):
            x, y, feet, lift = plan(t, mode)
            s.d.qpos[:3] = [x, y, HEIGHT + 0.095]
            q = target(t, mode)
            for angle, name in zip(q, s.plant.names, strict=True):
                lo, hi = s.m.joint(name).range
                assert lo <= angle <= hi
            s.d.qpos[s.plant.qids] = q
            mj.mj_forward(s.m, s.d)
            for i, center in enumerate(s.centers):
                assert s.d.site_xpos[center] == pytest.approx(
                    [feet[i] + 0.044, 0.076 * (-1) ** i, lift[i]], abs=1e-9
                )
                assert s.d.site_xmat[center].reshape(3, 3) == pytest.approx(
                    np.eye(3), abs=1e-9
                )


def test_reference_and_intervals():
    assert plan(2.7, "step")[3][0] == pytest.approx(LIFT)
    assert plan(6.5, "step")[2] == pytest.approx([STEP, 0])
    assert plan(7.5, "march")[2] == [0, 0]
    assert longest([True, False, True, True, True]) == (2, 5)
    assert longest([False, False]) == (0, 0)
    with pytest.raises(ValueError):
        Gait("fly")


def test_zmp_feedback(monkeypatch):
    with Gait() as s:
        for _ in range(150):
            s.step()
        f, z, _ = s.contacts()
        assert z is not None
        baseline = s.control()
        monkeypatch.setattr(s, "contacts", lambda: (f, z + [0, 0.04], False))
        assert np.max(abs(s.control() - baseline)) > 0.01


def test_can_failure():
    with Gait("step", "virtual_can") as s:
        s.manager.inject("right_ankle_roll", "drop")
        with pytest.raises(RuntimeError, match="timeout"):
            s.step()
        assert s.closed and s.manager.phase == "fault"
        assert not s.d.ctrl.any()
        assert all(not drive.status for drive in s.manager.drives.values())


@pytest.mark.parametrize("mode", ["step", "hold", "march"])
@pytest.mark.parametrize("backend", ["mujoco", "virtual_can"])
def test_gait_trial(tmp_path, mode, backend):
    result = run_gait(mode, backend, tmp_path)
    assert result["passed"], result["checks"]
    assert result["zmp_rmse_m"] < 0.02
    assert result["left"]["stance_zmp_margin_m"] > 0.01
    assert result["left"]["stance_drift_m"] < 0.002
    if mode == "step":
        assert result["left"]["advance_m"] == pytest.approx(0.14, abs=0.003)
        assert result["left"]["air_advance_m"] > 0.12
        assert abs(result["right"]["advance_m"]) < 0.001
    if mode == "hold":
        assert result["left"]["continuous_air_s"] > 2.7
    if mode == "march":
        assert result["left"]["continuous_air_s"] > 0.7
        assert result["right"]["continuous_air_s"] > 0.7
    if backend == "virtual_can":
        assert result["can"]["phase"] == "closed"
        assert len(result["can"]["joints"]) == 18
        assert (
            sum(b["rx"] for b in result["can"]["buses"].values())
            == result["steps"] * 18
        )
    assert "__PAYLOAD__" not in (tmp_path / "index.html").read_text(encoding="utf8")
    assert json.loads((tmp_path / "summary.json").read_text()) == result
