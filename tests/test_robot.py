import csv
import xml.etree.ElementTree as ET

import numpy as np
import pytest
import yaml

from humanoid_pc import DEFAULT_CONFIG, Robot
from humanoid_pc.__main__ import run
from humanoid_pc.demo import march


@pytest.mark.parametrize("backend", ["mock", "mujoco"])
def test_cycle(backend):
    r = Robot(backend=backend)
    errors = []
    for i in range(1, 1001):
        goal = march(i * r.dt)
        s = r.step(goal)
        errors.extend(s.position[n] - goal[n] for n in r.names)
        for n, tau in s.torque.items():
            assert abs(tau) <= (45 if n.endswith(("hip", "knee", "ankle")) else 16)
    assert s.time == 2
    assert np.sqrt(np.mean(np.square(errors))) < 0.11
    assert max(abs(q) for q in s.position.values()) < 0.25


@pytest.mark.parametrize("bad", [float("nan"), float("inf"), 3])
def test_bad_command_does_not_advance(bad):
    r = Robot()
    state = r.get_state()
    with pytest.raises(ValueError):
        r.step({"left_hip": 0})
    with pytest.raises(ValueError):
        r.step(dict(state.position, left_hip=bad))
    assert r.get_state() == state


def test_saturation_and_latched_fault():
    r = Robot(backend="mock")
    goal = r.get_state().position
    assert r.step(dict(goal, left_shoulder=2)).torque["left_shoulder"] == 16
    r.backend.dq[0] = 13
    with pytest.raises(RuntimeError, match="state fault"):
        r.step(goal)
    r.backend.dq[0] = 0
    with pytest.raises(RuntimeError, match="latched"):
        r.step(goal)


def config(tmp_path):
    data = yaml.safe_load(DEFAULT_CONFIG.read_text())
    data["model"] = str(DEFAULT_CONFIG.with_suffix(".xml"))
    return data, tmp_path / "custom.yaml"


def test_mapping_by_name(tmp_path):
    data, p = config(tmp_path)
    data["joints"] = dict(reversed(data["joints"].items()))
    p.write_text(yaml.safe_dump(data, sort_keys=False))
    r, s = Robot(), Robot(p)
    assert s.names != r.names
    for i in range(100):
        goal = march(i * r.dt)
        assert r.step(goal).position == pytest.approx(s.step(goal).position)


@pytest.mark.parametrize(
    "key,value", [("kp", -1), ("kd", float("nan")), ("range", [-1, 1]), ("typo", 2)]
)
def test_bad_spec(tmp_path, key, value):
    data, p = config(tmp_path)
    data["joints"]["left_hip"][key] = value
    p.write_text(yaml.safe_dump(data))
    with pytest.raises(ValueError):
        Robot(p)


def test_duplicate(tmp_path):
    p = tmp_path / "bad.yaml"
    p.write_text("frequency: 500\nfrequency: 1")
    with pytest.raises(ValueError, match="duplicate"):
        Robot(p)


def test_reports(tmp_path):
    run(Robot(), 50, tmp_path)
    with (tmp_path / "trace.csv").open() as f:
        rows = list(csv.DictReader(f))
    assert len(rows) == 50
    assert len(rows[0]) == 49
    assert float(rows[-1]["time_s"]) == 0.1
    assert len(ET.parse(tmp_path / "tracking.svg").findall(".//{*}polyline")) == 24


def test_no_hardware():
    with pytest.raises(ValueError):
        Robot(backend="hardware")


def test_welded_accelerometer_uses_simulated_site_frame(tmp_path):
    data = yaml.safe_load(DEFAULT_CONFIG.read_text())
    tree = ET.parse(DEFAULT_CONFIG.parent / data["model"])
    tree.find("option").set("gravity", "1 2 -3")
    tree.find(".//site[@name='imu']").set("quat", "0 0 0 1")
    tree.write(tmp_path / data["model"])
    profile = tmp_path / "rotated.yaml"
    profile.write_text(yaml.safe_dump(data))
    with Robot(profile) as robot:
        assert robot.get_state().imu.acceleration == pytest.approx([1, 2, 3])
