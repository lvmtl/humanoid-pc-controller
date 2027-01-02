"""Check replay integrity, independent sessions and bounded live input."""

import csv
import json
from types import SimpleNamespace

import numpy as np
import pytest

from humanoid_pc import portable_walk
from humanoid_pc.studio import experiment
from humanoid_pc.studio.live import Live


def test_record_and_replay(tmp_path):
    root = tmp_path / "walk"
    assert experiment.run(["op3"], root, steps=2)
    trial = json.loads((root / "experiment.json").read_text())["trials"][0]
    assert trial["result"]["samples"] == 8000
    assert len(trial["frames"]) == 801
    assert trial["frames"][-1]["time"] == pytest.approx(16)
    assert any(len(shape["faces"]) > 100 for shape in trial["shapes"])
    with (root / "0" / "trace.csv").open() as stream:
        samples = list(csv.reader(stream))
    assert len(samples) == 8001
    assert np.array_equal(
        np.array(samples[1][15:], float), trial["frames"][0]["torque"]
    )
    output = tmp_path / "copy.html"
    experiment.replay(root, output)
    assert output.read_bytes() == (root / "studio.html").read_bytes()
    with (root / "0" / "trace.csv").open("a") as stream:
        stream.write("changed")
    with pytest.raises(ValueError, match="Trace digest"):
        experiment.replay(root, tmp_path / "bad.html")


def test_live_controls_are_bounded_and_tick_aligned():
    live = Live()
    live.frames = [[], []]
    walker = SimpleNamespace(weight=100.0, kp=8.0, kd=0.35)
    for invalid in (
        {"index": 2, "push": 0.05},
        {"index": 0, "push": 0.11},
        {"index": 0, "kd": float("nan")},
    ):
        with pytest.raises(ValueError):
            live.update(invalid)
    live.update({"index": 1, "push": 0.05, "kp": 4.0})
    assert live.control(0, walker, 10) == 0
    assert walker.kp == 8
    assert [live.control(1, walker, i) for i in range(10, 61)] == [5.0] * 50 + [0.0]
    assert walker.kp == 4


def test_reject_invalid_controller_count(tmp_path):
    with pytest.raises(ValueError):
        experiment.run(["op3", "op3"], tmp_path, controllers=["baseline"])
    assert not list(tmp_path.iterdir())


def test_studio_matches_reference_samples(tmp_path):
    root = tmp_path / "trial"
    experiment.run("op3", root, steps=2)
    result = portable_walk.run("op3", "mujoco", tmp_path / "ref", steps=2)
    assert result["passed"]
    ref = np.loadtxt(tmp_path / "ref" / "trace.csv", delimiter=",", skiprows=1)
    rows = np.loadtxt(
        root / "0" / "trace.csv", delimiter=",", skiprows=1, usecols=range(12)
    )
    np.testing.assert_array_equal(rows, ref)
