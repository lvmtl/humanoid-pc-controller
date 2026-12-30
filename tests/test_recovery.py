"""Boundary cases for the experimental recovery controller and paired analysis."""

import json
from pathlib import Path

import numpy as np
import pytest

from humanoid_pc import recovery


def test_pause_resume_and_shared_budget():
    gate = recovery.SupportGate(True)
    for tick in range(recovery.FIRST_SWING):
        assert gate.next_tick(tick, (0, 0), 100) == tick
    start = recovery.FIRST_SWING
    assert gate.next_tick(start, (100, 79), 100) == start - 1
    assert gate.next_tick(start + 1, (0, 80), 100) == start
    assert [event["action"] for event in gate.events] == ["pause", "resume"]
    second = start + recovery.STRIDE_TICKS
    for tick in range(start + 2, second + 1):
        assert gate.next_tick(tick, (0, 0), 100) == tick - 1
    for tick in range(second + 1, second + recovery.BUDGET):
        assert gate.next_tick(tick, (0, 100), 100) == second - 1
    assert gate.next_tick(second + recovery.BUDGET, (0, 100), 100) is None
    assert gate.events[-1]["action"] == "stop"
    assert gate.waited == recovery.BUDGET


def test_baseline_clock_and_nominal_deadline():
    baseline = recovery.SupportGate(False)
    for tick in range(recovery.DEADLINE):
        assert baseline.next_tick(tick, (0, 0), 100) == tick
    assert baseline.waited == 0
    assert not baseline.events
    assert recovery.DEADLINE == 12500


@pytest.mark.parametrize(
    "tick, push, friction, delay",
    [
        (499, 0.03, 1, 0),
        (5000, 0.03, 1, 0),
        (1900, 0, 1, 0),
        (1900, 0.03, float("nan"), 0),
        (1900, 0.03, 1, -1),
        (1900, 0.03, 1, 2),
    ],
)
def test_reject_bad_scenario(tick, push, friction, delay):
    with pytest.raises(ValueError):
        recovery.Scenario(1, tick, push, friction, delay)


def test_controlled_stop_and_unapplied_push_are_not_recoveries():
    scenario = recovery.Scenario(1, 4300, 0.03, 1, 0)
    rows = np.zeros((1000, len(recovery.FIELDS)))
    rows[:, 0] = np.arange(1, 1001) * recovery.DT
    rows[:, 7:9] = 50
    result = recovery.summarize(rows, scenario, 100, 1, 10, "support_timeout")
    assert result["status"] == "CONTROLLED_STOP"
    assert not result["recovered"] and not result["passed"]
    assert not result["final_hold"] and result["push_ticks"] == 0
    assert result["recovery_s"] is None


def test_frozen_scenarios(monkeypatch):
    root = Path(__file__).resolve().parents[1]
    monkeypatch.syspath_prepend(str(root / "examples"))
    from recovery_pairs import sample_scenarios, scenarios

    manifest = json.loads((root / "docs/benchmarks/recovery-v1.json").read_text())
    evaluation = [s.describe() for s in scenarios("evaluation")]
    development = [s.describe() for s in scenarios("development")]
    assert evaluation == manifest["scenarios"]
    assert development == manifest["development_scenarios"]
    # Fused multiply-add can shift the sampled continuous parameters by one
    # representable float. Replay is exact, only the generator is ULP-checked.
    for split, frozen in (("evaluation", evaluation), ("development", development)):
        for sampled, row in zip(sample_scenarios(split), frozen, strict=True):
            actual = sampled.describe()
            for key in ("push_bw", "friction"):
                np.testing.assert_array_max_ulp(actual.pop(key), row[key], maxulp=1)
            assert actual == {
                k: v for k, v in row.items() if k not in ("push_bw", "friction")
            }
    assert len({s["seed"] for s in evaluation + development}) == 42
    assert {s["phase"] for s in evaluation} == {"transfer", "lift", "lower"}
    assert {s["side"] for s in evaluation} == {"left", "right"}
    assert {s["delay_ticks"] for s in evaluation} == {0, 1, 3}


def test_bootstrap_uses_matched_pairs(monkeypatch):
    monkeypatch.syspath_prepend(str(Path(__file__).resolve().parents[1] / "examples"))
    from audit_recovery import stats

    def outcome(passed):
        return {
            "passed": passed,
            "recovered": passed,
            "recovery_s": 3.5 if passed else None,
            "status": "PASS" if passed else "STOPPED",
            "stop_reason": None if passed else "tilt",
            "push_ticks": 50,
        }

    rows = [
        {"baseline": outcome(i % 2 == 0), "gate": outcome(i % 2 == 0)}
        for i in range(30)
    ]
    bootstrap = {"seed": 1, "resamples": 1000, "percentiles": [2.5, 97.5]}
    assert stats(rows, bootstrap)["interval"] == [0, 0]
    rows[0]["gate"] = outcome(False)
    rows[1]["gate"] = outcome(True)
    report = stats(rows, bootstrap)
    assert report["wins"] == report["losses"] == 1
    assert report["interval"][0] < 0 < report["interval"][1]


def test_nominal_preserves_native_friction(tmp_path, monkeypatch):
    from humanoid_pc import portable_walk as walk

    source, profile = walk.load_profile("op3")
    with recovery.TopologyRobot(source, feet=profile["feet"]) as robot:
        expected = robot.model.geom_friction.copy()

    def measure(walker, scenario, gate, rows):
        np.testing.assert_array_equal(walker.robot.model.geom_friction, expected)
        rows.append([0.002, *([0] * 9), 16, *([0] * 9)])
        return "tilt"

    monkeypatch.setattr(recovery, "measure", measure)
    result = recovery.trial("op3", "mujoco", None, True, tmp_path / "nominal", steps=50)
    assert not result["passed"]


def test_success_needs_both_following_steps_and_final_hold():
    scenario = recovery.Scenario(1, 2350, 0.03, 1, 0)
    rows = np.zeros((recovery.DEADLINE, len(recovery.FIELDS)))
    rows[:, 0] = np.arange(1, len(rows) + 1) * recovery.DT
    rows[:, 14] = np.arange(len(rows))
    rows[:, 7:9] = 50
    rows[9000:, 1] = 0.1
    rows[2350:2400, 16] = 3
    for index, tick in enumerate((2050, 4300, 6550, 8800)):
        side = index % 2
        rows[tick : tick + 100, 7 + side] = 0
        rows[tick : tick + 100, 8 - side] = 100
        rows[tick + 1 : tick + 100, 5 + side] = 0.02
        rows[tick + 100 :, 3 + side] += 0.01
    result = recovery.summarize(rows, scenario, 100, 1, 10, None)
    assert result["recovered"] and result["next_two_steps"] == [True, True]
    assert result["recovery_s"] == pytest.approx(8.402)
    rows[-1, 7] = 20
    assert not recovery.summarize(rows, scenario, 100, 1, 10, None)["recovered"]
    assert not recovery.summarize(rows[:-1], scenario, 100, 1, 10, None)["recovered"]


def test_replay_is_independent_of_prng(monkeypatch):
    monkeypatch.syspath_prepend(str(Path(__file__).resolve().parents[1] / "examples"))
    import recovery_pairs

    def fail(*args):
        raise AssertionError("Replay must use the frozen values")

    monkeypatch.setattr(np.random, "default_rng", fail)
    assert list(recovery_pairs.scenarios("evaluation"))[3].friction == 0.894658479847147
    assert len(list(recovery_pairs.scenarios("development"))) == 12


@pytest.mark.parametrize("delay", [0, 1, 2, 3])
def test_estimate_unknown_torque_delay(delay):
    from humanoid_pc.adaptive import DelayEstimator

    estimator = DelayEstimator()
    commands = np.random.default_rng(17).normal(size=(40, 6))
    for tick, command in enumerate(commands):
        applied = commands[tick - delay - 1] if tick > delay else np.zeros(6)
        estimator.observe(np.round(applied, 2))
        estimator.record(command)
    assert estimator.delay == delay
    assert estimator.samples == 36


def test_adaptive_prediction_ignores_external_force_schedule():
    from humanoid_pc.adaptive import AdaptiveWalker
    from humanoid_pc.portable_walk import load_profile

    source, config = load_profile("berkeley-lite-endurance")
    with recovery.TopologyRobot(source, feet=config["feet"]) as robot:
        walker = AdaptiveWalker(robot, config["seed"], config["kp"], config["kd"])
        robot.data.xfrc_applied[1, 1] = 20.0
        walker.command(0)
        assert not walker.preview.data.xfrc_applied.any()
        assert robot.data.xfrc_applied[1, 1] == 20.0
        assert robot.data.time == 0
