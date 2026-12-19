import json

import numpy as np
import pytest

from humanoid_pc.standing import DT
from humanoid_pc.walk import Plan, Walk, preview
from humanoid_pc.walk_report import run_walk


def test_preview_anticipates_future():
    ref = np.zeros((600, 2))
    ref[300:, 0] = 0.1
    trajectory = preview(ref)
    assert trajectory[280, 0] > 0.01 and trajectory[50, 0] == 0
    assert abs(trajectory[-1, 0] - 0.1) < 0.0001
    assert not trajectory[:, 1].any()


@pytest.mark.parametrize(
    "option",
    [{"lift": 0.1}, {"length": 0}, {"distance": -1}, {"cadence": float("nan")}],
)
def test_bad_options(option):
    with pytest.raises(ValueError):
        Plan(**option)


def test_missing_touchdown():
    with Walk() as w:
        w.clock = round((0.6 + w.plan.period) / DT) + 1
        with pytest.raises(RuntimeError, match="missing touchdown"):
            for _ in range(252):
                w.control()


def test_tuning_and_schedule():
    plan = Plan(0.4, 0.08, 30, 0.04)
    assert plan.period == 2
    assert plan.count == 7
    assert plan.sample(0.6 + 2 * 0.775)[3][0] == pytest.approx(0.04)
    assert plan.sample(plan.duration)[0] == "stand"
    assert np.allclose(plan.landings[-2:], 0.4)
    assert plan.landings[2] == pytest.approx(0.04)


@pytest.mark.parametrize("backend", ["mujoco", "virtual_can"])
def test_meter(tmp_path, backend):
    report = run_walk(tmp_path, backend)
    assert report["passed"], report["checks"]
    assert report["measured_steps"] == 12
    assert abs(report["distance_m"] - 1) < 0.005
    assert report["last_2s_drift_m"] < 0.003
    assert report["events"][0]["advance_m"] < report["events"][5]["advance_m"]
    assert report["events"][-1]["advance_m"] < report["events"][5]["advance_m"]
    assert json.loads((tmp_path / "summary.json").read_text()) == report
    assert "__PAYLOAD__" not in (tmp_path / "index.html").read_text()
    if backend == "virtual_can":
        assert report["can"]["phase"] == "closed"
