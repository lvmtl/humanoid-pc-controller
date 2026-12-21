import json

import numpy as np
import pytest

from humanoid_pc.topology import MODELS, TopologyRobot
from humanoid_pc.topology_report import run


@pytest.mark.parametrize("name,count", [("op3", 20), ("berkeley-lite", 32)])
def test_model_import_and_ik(name, count):
    with TopologyRobot(name) as robot:
        assert len(robot.names) == count
        body = robot.model.body(robot.model.nbody - 1).name
        original = robot.position.copy()
        goal = robot.data.body(body).xpos + robot.jacobian(body) @ np.full(count, 0.01)
        targets, error = robot.solve_position(body, goal)
        assert error < 0.002 and set(targets) == set(robot.names)
        np.testing.assert_array_equal(robot.position, original)
        with pytest.raises(ValueError, match="target"):
            robot.step({"invalid": 0})


@pytest.mark.parametrize("backend", ["mujoco", "virtual_can"])
def test_two_open_humanoids(tmp_path, backend):
    report = run(list(MODELS), [backend], tmp_path)
    assert report["passed"], report["trials"]
    assert len(report["trials"]) == 4
    assert json.loads((tmp_path / "benchmark.json").read_text()) == report
    for trial in report["trials"]:
        if backend == "virtual_can":
            assert trial["can"]["phase"] == "closed"


def test_custom_model_unlimited_hinge(tmp_path):
    source = tmp_path / "custom.xml"
    source.write_text(
        '<mujoco><worldbody><body name="root"><geom size=".1"/><body name="arm"><joint name="custom"/><geom size=".1"/></body></body></worldbody></mujoco>'
    )
    with TopologyRobot(source) as robot:
        assert robot.names == ("custom",)
        robot.step({"custom": 0.01})
