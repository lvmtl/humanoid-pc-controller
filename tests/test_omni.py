import json

import numpy as np
import pytest

from humanoid_pc.omni import OmniPlan, integrate
from humanoid_pc.omni_report import run_omni, sole_gap


@pytest.mark.parametrize(
    "commands",
    [
        [],
        [(0, 0, 0, 2), (0, 0.005, 0, 2)],
        [(0.036, 0, 0, 2)],
        [(0, -0.008, 0, 2)],
        [(0, 0, 0.05, 2)],
        [(0, 0, 0, 3)],
        [(float("nan"), 0, 0, 4)],
        [(0, 0, 0.03, 60), (0, 0, 0, 2)],
    ],
)
def test_reject_commands(commands):
    with pytest.raises(ValueError):
        OmniPlan(commands)


def test_body_frame_and_arc():
    pose = integrate(np.zeros(3), (1, 0, 1), np.pi / 2)
    np.testing.assert_allclose(pose, [1, 1, np.pi / 2])
    np.testing.assert_allclose(integrate(pose, (1, 0, 0), 2), [1, 3, np.pi / 2])


def test_sole_overlap():
    feet = [np.zeros((2, 2)), np.array([[0, 0.15], [0, 0.15]])]
    gaps = sole_gap(feet, [np.zeros(2), np.array([0, np.pi / 2])])
    assert gaps[0] > 0 and gaps[1] < 0


@pytest.mark.parametrize(
    "twist",
    [
        (0.03, 0, 0),
        (-0.03, 0, 0),
        (0, 0.007, 0),
        (0, -0.007, 0),
        (0, 0, 0.045),
        (0, 0, -0.045),
        (0, 0, 0),
    ],
)
def test_axes_and_stop(tmp_path, twist):
    report = run_omni(tmp_path, [(*twist, 4)])
    assert report["passed"], report["checks"]
    np.testing.assert_allclose(
        report["measured_xyyaw"], np.multiply(twist, 4), atol=0.01
    )
    assert report["measured_steps"] == (4 if any(twist) else 0)


@pytest.mark.parametrize("backend", ["mujoco", "virtual_can"])
def test_route(tmp_path, backend):
    commands = [
        (0.035, 0.007, 0.045, 6),
        (-0.025, -0.006, 0, 4),
        (0, 0, -0.04, 4),
        (0, 0, 0, 2),
    ]
    report = run_omni(tmp_path, commands, backend)
    assert report["passed"], report["checks"]
    assert report["measured_steps"] == 9
    assert json.loads((tmp_path / "summary.json").read_text()) == report
    assert "left_yaw_rad" in (tmp_path / "walk.csv").read_text().splitlines()[0]
    assert "__PAYLOAD__" not in (tmp_path / "index.html").read_text()
    if backend == "virtual_can":
        assert report["can"]["phase"] == "closed"


def test_lateral_impulse_during_single_support():
    from humanoid_pc.omni import OmniWalk
    from humanoid_pc.standing import DT

    with OmniWalk([(0.025, 0, 0.03, 4)]) as sim:
        applied = 0
        while sim.clock < round(sim.duration / DT):
            push = 2.10 <= sim.d.time < 2.18
            if push:
                assert sim.contacts()[0][0] < 1
                applied += 1
            sim.d.xfrc_applied[sim.body, 1] = 8 if push else 0
            sim.step()
        assert applied == 40
        assert sim.landed == sim.plan.count
        assert sim.contacts()[0].min() > 0.25 * sim.weight
        assert np.linalg.norm(sim.d.qvel[:3]) < 0.02
        assert sim.d.xmat[sim.body, 8] > np.cos(np.deg2rad(1))
