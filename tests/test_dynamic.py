"""Exercise causal delay tracking, fractional preview and replay integrity."""

import hashlib
from pathlib import Path

import numpy as np
import pytest

from humanoid_pc import recovery
from humanoid_pc.dynamic import DynamicWalker, VariableDelay, WindowEstimator


@pytest.mark.parametrize(
    "values", [[-1], [16], [True], [1.5], [float("nan")], [[0]], [0, 1]]
)
def test_invalid_schedule(values):
    with pytest.raises(ValueError):
        VariableDelay(values, 1)


def test_interpolation_zero_history_and_no_aliases():
    ms = np.array([1, 0, 3, 2, 15])
    channel = VariableDelay(ms, 5)
    ms[:] = 0
    command = np.zeros(1)
    for i, value in enumerate([1, 4, 3, 6, 0]):
        command[:] = 2 * (i + 1)
        dispatched = channel.dispatch(command)
        assert dispatched[0] == value
        dispatched[:] = 99
    assert np.ravel(channel.sent).tolist() == [1, 4, 3, 6, 0]


def test_tracking_all_delays_and_reconstructing_known_preview():
    rng = np.random.default_rng(17)
    commands = rng.normal(size=(150, 12))
    estimator = WindowEstimator()
    for tick, cmd in enumerate(commands):
        estimator.record(cmd)
        if tick < 10:
            continue
        ms = (tick * 7) % 16
        k = tick - ms // 2
        applied = commands[k] if ms % 2 == 0 else (commands[k] + commands[k - 1]) / 2
        estimator.observe(np.round(applied, 3))
        assert estimator.delay_ms == ms and estimator.confidence > 0.9
        preview = estimator.preview()
        assert len(preview) == ms // 2
        for j, value in enumerate(preview, k + 1):
            expected = (commands[j] + commands[j - 1]) / 2 if ms % 2 else commands[j]
            np.testing.assert_array_equal(value, expected)


def test_unobservable_delay_retains_last_estimate():
    est = WindowEstimator()
    est.delay_ms = 6
    for _ in range(15):
        est.record(np.zeros(3))
        est.observe(np.zeros(3))
    assert est.confidence == 0 and est.delay_ms == 6
    with pytest.raises(ValueError):
        est.observe(np.array([np.nan, 0, 0]))


def test_gain_recovery_and_preview_isolation():
    src, config = recovery.walk.load_profile("berkeley-lite-endurance")
    with recovery.TopologyRobot(src, feet=config["feet"]) as robot:
        walker = DynamicWalker(robot, config["seed"], 4, 0.25)
        walker.command(0)
        for tick, ms in ((1, 8), (2, 2), (3, 4)):
            walker.estimator.delay_ms = ms
            walker.update_preview(tick)
        assert walker.kd == pytest.approx(0.0875)
        walker.update_preview(102)
        assert walker.kd == 0.25
        assert robot.data.time == 0


def test_reject_mixed_delay_models(tmp_path):
    out = tmp_path / "bad"
    with pytest.raises(ValueError, match="zero fixed"):
        recovery.trial(
            "berkeley-lite",
            "mujoco",
            recovery.Scenario(2, 2300, 0.04, 1, 1),
            False,
            out,
            dynamic=True,
            latency_ms=[0] * 12500,
        )
    assert not out.exists()


def test_auditor_rejects_swapped_joint_commands(tmp_path, monkeypatch):
    monkeypatch.syspath_prepend(str(Path(__file__).resolve().parents[1] / "examples"))
    from audit_recovery import audit_latency

    latency = np.arange(16)
    channel = VariableDelay(latency, 16)
    for i in range(16):
        channel.dispatch(np.array([i + 1.0, -1.0]))
        channel.estimates.append((0, 0))
    path = tmp_path / "latency.npz"
    data = np.zeros((16, 20))
    data[:, 18] = np.linalg.norm(channel.commands, axis=1)
    data[:, 19] = np.linalg.norm(channel.sent, axis=1)

    def audit():
        channel.save(path)
        result = {
            "latency_sha256": hashlib.sha256(path.read_bytes()).hexdigest(),
            "joint_count": 2,
        }
        audit_latency(tmp_path, result, data, latency)

    audit()
    channel.sent[-1] = channel.sent[-1][::-1]
    with pytest.raises(AssertionError):
        audit()


def test_frozen_validation_and_replay_inputs(monkeypatch):
    monkeypatch.syspath_prepend(str(Path(__file__).resolve().parents[1] / "examples"))
    import latency_pairs
    import recovery_pairs

    cases = latency_pairs.validation()
    assert len(cases) == len({s.seed for _, s in cases}) == 30
    assert {m for m, _ in cases} == set(latency_pairs.MODES)
    for mode, scenario in cases:
        values = latency_pairs.schedule(mode, scenario.seed)
        assert (
            len(values) == recovery.DEADLINE
            and values.min() == 0
            and values.max() == 15
        )
        assert scenario.delay_ticks == 0
    assert recovery_pairs.matches_sources(
        recovery_pairs.settings("development", recovery_pairs.LITE)["sources"],
        recovery_pairs.frozen_protocol(),
    )


def test_published_dynamic_results(monkeypatch):
    import json
    from itertools import product

    root = Path(__file__).resolve().parents[1]
    monkeypatch.syspath_prepend(str(root / "examples"))
    import adaptive_pairs
    import latency_pairs

    from humanoid_pc.walk_suite import BACKENDS, CASES, ROBOTS

    evidence = json.loads((root / "docs/benchmarks/dynamic-results.json").read_text())
    fixed = list(adaptive_pairs.held_out())
    rows = evidence["fixed_replay"]
    assert len(rows) == 60
    assert {(r["index"], r["backend"]) for r in rows} == set(
        product(range(30), BACKENDS)
    )
    assert all(
        r["recovered"] and r["estimated_delay"] == fixed[r["index"]].delay_ticks
        for r in rows
    )
    paired = evidence["development"]
    assert len(paired) == 16
    assert {(r["mode"], r["controller"], r["backend"]) for r in paired} == set(
        product(latency_pairs.MODES, ("adaptive", "dynamic"), BACKENDS)
    )
    assert all(r["recovered"] for r in paired if r["controller"] == "dynamic")
    cases = latency_pairs.validation()
    for backend in BACKENDS:
        valid = [r for r in evidence["validation"] if r["backend"] == backend]
        assert [(r["mode"], r["scenario"]) for r in valid] == [
            (mode, s.describe()) for mode, s in cases
        ]
        assert sum(r["recovered"] for r in valid) >= 27
    assert {r["backend"] for r in evidence["nominal"]} == set(BACKENDS)
    assert all(r["passed"] and r["samples"] == 116000 for r in evidence["nominal"])
    matrix = evidence["walk_v1"]
    assert len(matrix) == 28
    assert {(r["model"], r["backend"], r["case"]) for r in matrix} == set(
        product(ROBOTS, BACKENDS, CASES)
    )
    assert all(
        r["status"] == "PASS" and r["comparison"] != "REGRESSION" for r in matrix
    )
