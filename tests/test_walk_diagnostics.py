"""Check diagnostic boundaries, queue initialization and scoring compatibility."""

import csv
import hashlib

import numpy as np
import pytest

from humanoid_pc import portable_walk as walk
from humanoid_pc import walk_suite as suite
from humanoid_pc.topology import TopologyRobot
from humanoid_pc.walk_diagnostics import Diagnostics, phase


@pytest.mark.parametrize(
    "tick, expected",
    [
        (499, (0, "settle")),
        (500, (1, "transfer")),
        (2050, (1, "lift")),
        (2400, (1, "lower")),
        (2750, (2, "transfer")),
        (9500, (4, "hold")),
    ],
)
def test_planned_phase(tick, expected):
    assert phase(tick, 4) == expected


def test_diagnostics_preserve_portable_trace(tmp_path, monkeypatch):
    from pathlib import Path

    monkeypatch.syspath_prepend(str(Path(__file__).resolve().parents[1] / "examples"))
    from compare_walk import read_trial

    plain = walk.run("op3", "mujoco", tmp_path / "plain", steps=2)
    folder = tmp_path / "instrumented"
    result = walk.run("op3", "mujoco", folder, steps=2, diagnostics=True)
    info = result.pop("diagnostics")
    assert plain == result
    assert (folder / "trace.csv").read_bytes() == (
        tmp_path / "plain/trace.csv"
    ).read_bytes()
    trace = folder / "diagnostics.csv"
    assert hashlib.sha256(trace.read_bytes()).hexdigest() == info["sha256"]
    trial = read_trial(folder)
    frames = trial["poses"]["frames"]
    assert len(frames) == 800
    assert frames[0][0] == 0.002
    assert frames[-1][0] == 15.982
    with (folder / "poses.json").open("a") as stream:
        stream.write(" ")
    with pytest.raises(ValueError, match="Pose digest mismatch"):
        read_trial(folder)
    assert info["final_window_s"] == [11.0, 16.0]
    with trace.open() as stream:
        rows = csv.DictReader(stream)
        assert sum(1 for _ in rows) == result["samples"]
        assert "l_knee.command_nm" in rows.fieldnames


@pytest.mark.parametrize("prefill", [False, True])
def test_delay_initialization(tmp_path, prefill, monkeypatch):
    source, profile = walk.load_profile("berkeley-lite")
    rows = []
    monkeypatch.setattr(suite, "TICKS", 5)
    with TopologyRobot(source, feet=profile["feet"]) as robot:
        walker = walk.Walker(robot, profile["seed"])
        with Diagnostics(walker, tmp_path) as recorder:
            suite.measure(
                walker,
                suite.CASES["delay-6ms"],
                rows,
                recorder=recorder,
                prefill=prefill,
            )
    commands = np.asarray(rows)[:, suite.FIELDS.index("command_norm_nm")]
    sent = np.asarray(rows)[:, suite.FIELDS.index("dispatched_norm_nm")]
    np.testing.assert_array_equal(sent[:3], commands[0] if prefill else 0)
    np.testing.assert_array_equal(sent[3:], commands[:2])
    with (tmp_path / "diagnostics.csv").open() as stream:
        assert len(list(csv.DictReader(stream))) == 5


def test_prediction_preserves_live_state(monkeypatch):
    from pathlib import Path

    monkeypatch.syspath_prepend(str(Path(__file__).resolve().parents[1] / "examples"))
    from lite_delay import PredictiveWalker

    if not hasattr(walk.mj, "mj_copyData"):
        pytest.skip("Requires MuJoCo state copying")
    source, profile = walk.load_profile("berkeley-lite")
    with TopologyRobot(source, backend="virtual_can", feet=profile["feet"]) as robot:
        walker = PredictiveWalker(robot, profile["seed"], 8, 0.35, 3)
        initial = robot.data.qpos.copy()
        raw = walker.command(0)
        assert walker.robot is robot
        assert robot.data.time == 0
        assert robot.manager.ticks == 0
        np.testing.assert_array_equal(robot.data.qpos, initial)
        np.testing.assert_array_equal(
            walker.pending[-1], np.clip(raw, -robot.limits, robot.limits)
        )
        assert walker.preview.data.time == pytest.approx(0.006)
