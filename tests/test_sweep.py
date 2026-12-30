"""Verify the protocol independently of the longer release matrix."""

import csv
import itertools
import json
import subprocess
import sys
from copy import deepcopy

import numpy as np
import pytest

from humanoid_pc import sweep
from humanoid_pc.portable_walk import schedule
from humanoid_pc.run_diff import assess, compare
from humanoid_pc.walk_suite import (
    BACKENDS,
    CASES,
    DT,
    FIELDS,
    PROTOCOL,
    PUSH_START,
    ROBOTS,
    TICKS,
    TorqueDelay,
    summarize,
)


def test_factor_isolation_and_schedule():
    assert len(list(itertools.product(ROBOTS, BACKENDS, CASES))) == 28
    for name, case in CASES.items():
        changed = sum([case.step_scale != 1, case.delay_ticks != 0, case.push_bw != 0])
        assert changed == int(name != "nominal")
        for t in (0, 4.6, 9, 14, 25):
            shift, advance, lift = schedule(t, 0.8, case.step_scale)
            base, feet, height = schedule(t, 0.8)
            np.testing.assert_allclose(advance, feet * case.step_scale)
            np.testing.assert_array_equal(lift, height)
            assert shift == base
        np.testing.assert_allclose(advance, 0.084 * 0.8 * case.step_scale)


@pytest.mark.parametrize("name,sign", [("push-left", 1), ("push-right", -1)])
def test_pulse(name, sign):
    values = np.array([CASES[name].force(t, 400.0) for t in range(TICKS)])
    assert PUSH_START == 2300
    np.testing.assert_array_equal(np.flatnonzero(values), np.arange(2300, 2350))
    assert sum(values) * DT == pytest.approx(sign * 1.0)


@pytest.mark.parametrize("ticks", [0, 1, 3])
def test_fifo_has_exact_latency_without_aliases(ticks):
    delay = TorqueDelay(ticks, 2)
    sequence = []
    value = np.empty(2)
    for i in range(1, 9):
        value[:] = [i, -i]
        sequence.append(delay.dispatch(value))
    expected = [[0, 0]] * ticks + [[i, -i] for i in range(1, 9 - ticks)]
    np.testing.assert_array_equal(sequence, expected)


def test_measured_metrics_use_load_mask_and_first_crossing():
    samples = np.zeros((10, len(FIELDS)))
    col = {field: samples[:, i] for i, field in enumerate(FIELDS)}
    col["time_s"][:] = np.arange(1, 11) * DT
    col["left_N"][2:6] = 20
    col["left_x_m"][:] = np.arange(10) * 0.001
    col["left_slip_m_s"][:] = 0.2
    col["right_slip_m_s"][:] = 100
    col["tracking_mse_rad2"][:] = 0.04
    col["tilt_deg"][6:] = 5
    col["clipped_joints"][:2] = 1
    col["limit_margin_rad"][3] = -0.03
    r = summarize(samples, 1, 100, 2, CASES["nominal"], "Test interruption")
    assert r["foot_slip_m"] == pytest.approx(4 * 0.2 * DT)
    assert r["support_drift_m"] == pytest.approx(0.003)
    assert r["tracking_rmse_rad"] == pytest.approx(0.2)
    assert r["saturation_fraction"] == pytest.approx(0.1)
    assert r["min_margin_rad"] == -0.03
    assert r["first_failure_s"] == pytest.approx(0.014)
    assert r["status"] == "STOPPED" and not r["passed"]


@pytest.fixture
def manifest():
    rows = []
    for model, backend, case in itertools.product(ROBOTS, BACKENDS, CASES):
        rows.append(
            dict.fromkeys(sweep.METRICS, 0.0)
            | {
                "model": model,
                "backend": backend,
                "case": case,
                "settings": PROTOCOL["cases"][case],
                "passed": True,
                "status": "PASS",
                "first_failure_s": None,
                "samples": TICKS,
                "duration_s": 25,
                "step_count": 4,
                "asset_sha256": "a" * 64,
                "profile": {"model": model},
                "checks": dict.fromkeys(
                    ("complete", "alternating_steps", "upright", "stopped", "forward"),
                    True,
                ),
            }
        )
    return deepcopy(
        {
            "protocol": PROTOCOL,
            "trials": rows,
            "selection": dict(
                zip(sweep.KEY, [list(ROBOTS), list(BACKENDS), list(CASES)], strict=True)
            ),
            "environment": {"mujoco": "4.2.0"},
            "fixture": {"sim": "a" * 64},
            "controller": {"revision": "sample", "sha256": "b" * 64, "kp_scale": 1.0},
        }
    )


def test_comparison_is_keyed_and_detects_regression(tmp_path, manifest):
    candidate = deepcopy(manifest)
    candidate["trials"].reverse()
    assert assess(manifest, candidate)["regressions"] == 0
    candidate["trials"][0]["peak_tilt_deg"] = 0.6
    candidate["trials"][1]["foot_slip_m"] = 0.001
    candidate["trials"][2]["min_margin_rad"] = -0.1
    candidate["trials"][3].update(
        status="STOPPED",
        passed=False,
        checks={
            **candidate["trials"][3]["checks"],
            "complete": False,
            "alternating_steps": False,
        },
        samples=10,
        duration_s=0.02,
        first_failure_s=0.018,
        step_count=0,
    )
    for label, run in [("before", manifest), ("after", candidate)]:
        (tmp_path / label).mkdir()
        (tmp_path / label / "summary.json").write_text(json.dumps(run))
    diff = compare(tmp_path / "before", tmp_path / "after", tmp_path / "diff")
    assert diff["regressions"] == 3
    assert diff["comparisons"][-1]["regressed"] == ["peak_tilt_deg"]
    assert diff["comparisons"][-2]["verdict"] == "STABLE"
    assert diff["comparisons"][-4]["regressed"] == ["outcome"]
    assert assess(candidate, manifest)["improvements"] == 3
    assert len((tmp_path / "diff" / "diff.csv").read_text().splitlines()) == 29
    assert "REGRESSION" in (tmp_path / "diff" / "report.md").read_text()


@pytest.mark.parametrize(
    "kind", ["protocol", "missing", "duplicate", "settings", "engine", "nan", "error"]
)
def test_incomparable_data_rejected(manifest, kind):
    other = deepcopy(manifest)
    row = other["trials"][0]
    if kind == "protocol":
        other["protocol"]["ticks"] = 20
    elif kind == "missing":
        other["trials"].pop()
    elif kind == "duplicate":
        other["trials"].append(row)
    elif kind == "settings":
        row["settings"] = {"step_scale": 2}
    elif kind == "engine":
        other["environment"]["mujoco"] = "3.10.0"
    elif kind == "nan":
        row["foot_slip_m"] = float("nan")
    elif kind == "error":
        row["status"] = "ERROR"
    with pytest.raises(ValueError):
        assess(manifest, other, allow_input_changes=True)


@pytest.mark.parametrize("field", ["profile", "asset_sha256"])
def test_changed_inputs_require_opt_in(manifest, field):
    other = deepcopy(manifest)
    other["trials"][0][field] = {"model": "new"} if field == "profile" else "f" * 64
    with pytest.raises(ValueError, match="allow-input-changes"):
        assess(manifest, other)
    assert (
        field in assess(manifest, other, allow_input_changes=True)["input_changes"][0]
    )


def test_real_drive_limit_and_cli_exit_codes(tmp_path):
    def cli(*args):
        return subprocess.run(
            [sys.executable, "-m", "humanoid_pc", *args],
            cwd=tmp_path,
            capture_output=True,
            text=True,
            check=False,
        )

    args = [
        "sweep",
        "--model",
        "berkeley-lite",
        "--backend",
        "virtual_can",
        "--case",
        "delay-6ms",
    ]
    assert cli(*args, "--out", "drive", "--strict").returncode == 1
    data = json.loads((tmp_path / "drive/summary.json").read_text())
    row = data["trials"][0]
    assert row["status"] == "STOPPED" and "rad/s" in row["stop_reason"]
    assert data["gate_passed"] and not data["passed"]
    with (tmp_path / "drive" / row["trace"]).open() as f:
        trace = list(csv.DictReader(f))
    assert row["samples"] == len(trace) > 3
    assert [float(v["dispatched_norm_nm"]) for v in trace[:3]] == [0, 0, 0]
    assert trace[3]["dispatched_norm_nm"] == trace[0]["command_norm_nm"]
    assert cli("compare-runs", "drive", "drive", "--out", "self").returncode == 0
    assert cli(*args, "--out", "drive").returncode == 2
    assert cli(*args, "--kp-scale", "nan", "--out", "bad").returncode == 2
    assert not (tmp_path / "bad").exists()


def test_cli_regression_and_protocol_exit_codes(tmp_path, manifest):
    baseline = tmp_path / "baseline.json"
    candidate = tmp_path / "candidate.json"
    baseline.write_text(json.dumps(manifest))
    manifest["trials"][0]["tracking_rmse_rad"] = 0.01
    candidate.write_text(json.dumps(manifest))
    cmd = [sys.executable, "-m", "humanoid_pc", "compare-runs", baseline, candidate]
    result = subprocess.run(
        cmd, cwd=tmp_path, check=False, capture_output=True, text=True
    )
    assert result.returncode == 1 and "regressions 1" in result.stdout
    manifest["trials"].pop()
    candidate.write_text(json.dumps(manifest))
    result = subprocess.run(
        [*cmd, "--out", "invalid"],
        cwd=tmp_path,
        check=False,
        capture_output=True,
        text=True,
    )
    assert result.returncode == 2 and "Missing trials" in result.stderr
    assert not (tmp_path / "invalid").exists()


def test_errors_do_not_look_like_exploratory_failures(monkeypatch, tmp_path):
    def fault(*args):
        raise RuntimeError("injected simulation error")

    monkeypatch.setattr(sweep.walk_suite, "measure", fault)
    report = sweep.run(
        tmp_path, models=["op3"], backends=["mujoco"], cases=["short", "long"]
    )
    assert not report["gate_passed"]
    assert [r["status"] for r in report["trials"]] == ["ERROR", "ERROR"]
    assert "injected simulation error" in (tmp_path / "report.md").read_text()
    with pytest.raises(ValueError, match="runtime error"):
        assess(report, report)


def test_early_stop_timing_and_completed_outcome(manifest):
    row = manifest["trials"][0]
    row.update(
        status="STOPPED",
        passed=False,
        checks={**row["checks"], "complete": False, "alternating_steps": False},
        samples=3000,
        duration_s=6,
        first_failure_s=5,
        step_count=1,
    )
    candidate = deepcopy(manifest)
    candidate["trials"][0].update(samples=2500, duration_s=5, first_failure_s=4)
    diff = assess(manifest, candidate)
    assert diff["comparisons"][0]["regressed"] == ["time_to_stop", "first_failure_s"]


@pytest.mark.parametrize(
    "field,value",
    [
        ("step_count", 3),
        ("step_count", 4.0),
        ("saturation_fraction", 1.1),
        ("peak_tilt_deg", 181),
        ("tracking_rmse_rad", -0.1),
        ("asset_sha256", "z" * 64),
        ("checks", {"complete": True}),
    ],
)
def test_impossible_measurements(manifest, field, value):
    manifest["trials"][0][field] = value
    with pytest.raises(ValueError):
        assess(manifest, manifest, allow_input_changes=True)


@pytest.mark.parametrize("time", [-1, 0, 25.002])
def test_failure_outside_recording(manifest, time):
    row = manifest["trials"][0]
    row["checks"]["forward"] = False
    row.update(status="FAIL", passed=False, first_failure_s=time)
    with pytest.raises(ValueError, match="failure time"):
        assess(manifest, manifest)


def test_invalid_controller_digest(manifest):
    manifest["controller"]["sha256"] = "z" * 64
    with pytest.raises(ValueError, match="controller"):
        assess(manifest, manifest)
