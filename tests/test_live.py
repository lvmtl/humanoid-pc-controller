import csv
import json
from types import SimpleNamespace

import numpy as np
import pytest

from humanoid_pc.live import LIMIT, ZERO, Live
from humanoid_pc.mission import run
from humanoid_pc.navigation import Obstacle, navigate
from humanoid_pc.teleop import gamepad_input, keyboard, xbox


def test_keyboard_and_gamepad():
    np.testing.assert_allclose(keyboard({"W", "A", "Q", "SHIFT"}), LIMIT)
    np.testing.assert_allclose(keyboard({"S", "D", "E"}), -LIMIT * 0.55)
    np.testing.assert_allclose(keyboard(set("WASDQE")), ZERO)
    np.testing.assert_allclose(xbox([0.14, 0, -0.14]), ZERO)
    np.testing.assert_allclose(xbox([-1, -1, 1]), LIMIT * [1, 1, -1])
    assert gamepad_input(None) == (ZERO, True, False)
    state = SimpleNamespace(axes=[0, -1, 0], buttons=[0] * 15)
    state.buttons[1] = 1
    assert gamepad_input(state)[1:] == (True, False)
    state.buttons[1], state.buttons[7] = 0, 1
    assert gamepad_input(state)[1:] == (False, True)


def test_watchdog_and_invalid_input():
    with Live() as s:
        s.send(LIMIT)
        for _ in range(130):
            s.step()
        assert s.latched and not s.twist.any()
        s.send(reset=True)
        assert s.latched
        for _ in range(800):
            s.step()
        s.send(LIMIT, reset=True)
        assert s.latched
        s.send(reset=True)
        assert not s.latched
        with pytest.raises(ValueError):
            s.send([0, np.nan, 0])
        assert s.latched


@pytest.mark.parametrize("backend", ["mujoco", "virtual_can"])
def test_live_switch_stop_recover(tmp_path, backend):
    result = run(tmp_path, backend, timeout=23)
    assert result["passed"] and result["settled"]
    with (tmp_path / "trace.csv").open() as stream:
        rows = list(csv.DictReader(stream))
    assert float(rows[100]["vx"]) > float(rows[200]["vx"]) > 0
    assert float(rows[300]["vx"]) < 0
    assert rows[345]["phase"] == "swing"
    assert rows[350]["phase"] == "lower"
    assert all(r["locked"] == "1" and float(r["vx"]) == 0 for r in rows[350:480])
    assert rows[470]["phase"] == "stand"
    assert float(rows[-1]["x_m"]) < 0 < float(rows[240]["x_m"])
    if backend == "virtual_can":
        assert result["can"]["phase"] == "closed"


def test_predict_crossing_and_escape():
    origin = np.zeros(3)
    goal = np.array([1, 0])
    assert navigate(origin, goal, [], 0)[1] == "track"
    crossing = Obstacle(0.6, -0.4, 0, 0.1)
    assert navigate(origin, goal, [crossing], 0)[1] == "yield"
    assert navigate(origin, goal, [crossing], 10)[1] == "track"
    v, mode = navigate(origin, goal, [Obstacle(0.6, 0, -0.04, 0)], 0)
    assert mode == "evade" and v[0] < 0


@pytest.mark.parametrize("backend", ["mujoco", "virtual_can"])
def test_dynamic_navigation(tmp_path, backend):
    result = run(
        tmp_path,
        backend,
        goal=(0.6, 0.04),
        obstacles=[Obstacle(0.62, -1, 0, 0.1)],
        timeout=45,
    )
    assert result["passed"] and result["settled"]
    assert result["error_m"] < 0.02 and result["yield_s"] > 1
    assert result["min_base_margin_m"] > 0
    assert json.loads((tmp_path / "summary.json").read_text()) == result
    assert "__DATA__" not in (tmp_path / "index.html").read_text()


def test_timeout_and_collision(tmp_path):
    assert not run(tmp_path, goal=(1, 0), timeout=0.1)["passed"]
    with pytest.raises(RuntimeError, match="collision"):
        run(tmp_path, goal=(1, 0), obstacles=[Obstacle(0.1, 0, 0, 0)], timeout=0.1)
