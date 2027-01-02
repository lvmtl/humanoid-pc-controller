import json
import subprocess
import sys
from pathlib import Path

import numpy as np
import pytest

from humanoid_pc.portable_walk import run


@pytest.mark.parametrize("model", ["op3", "berkeley-lite"])
@pytest.mark.parametrize("backend", ["mujoco", "virtual_can"])
def test_walking(tmp_path, model, backend):
    report = run(model, backend, tmp_path)
    assert report["passed"], report
    assert report["samples"] == 12500
    assert report["multiccd"] is False
    assert [step[1] for step in report["steps"]] == [0, 1, 0, 1]
    assert json.loads((tmp_path / "summary.json").read_text())["passed"]
    assert (tmp_path / "trace.csv").exists()


def test_bad_gain(tmp_path):
    profile = tmp_path / "bad.yaml"
    profile.write_text("model: op3\nfeet: [a, b]\nseed: {}\nkp: -1\n")
    with pytest.raises(ValueError, match="gain"):
        run(profile, "mujoco", tmp_path)


def test_endurance_schedule():
    from humanoid_pc.portable_walk import schedule

    for steps in range(2, 101, 2):
        for k in range(steps):
            shift, advance, lift = schedule(4.8 + k * 4.5, 1.0, steps=steps)
            assert shift == (-1) ** k
            assert lift[k % 2] == pytest.approx(0.035)
            assert lift[1 - k % 2] == 0
        shift, advance, lift = schedule(7 + steps * 4.5, 1.0, steps=steps)
        assert shift == 0
        np.testing.assert_allclose(advance, 0.028 * (steps - 1))
        np.testing.assert_allclose(lift, 0)


@pytest.mark.parametrize("steps", [0, 3, 102, True, 4.0])
def test_invalid_horizon(tmp_path, steps):
    with pytest.raises(ValueError, match="even integer"):
        run("op3", "mujoco", tmp_path, steps=steps)


def test_heading_gain_bounds(tmp_path):
    with pytest.raises(ValueError, match="heading gain"):
        run("op3", "mujoco", tmp_path, heading_gain=float("nan"))


def test_endurance_profile_preserves_model_and_joint_seeds():
    from humanoid_pc.portable_walk import load_profile

    source, baseline = load_profile("berkeley-lite")
    tuned_source, tuned = load_profile("berkeley-lite-endurance")
    assert source == tuned_source
    assert tuned == {**baseline, "kp": 4.0, "kd": 0.25}


def test_preserve_existing_trace(tmp_path):
    trace = tmp_path / "trace.csv"
    trace.write_text("previous trial")
    with pytest.raises(FileExistsError):
        run("op3", "mujoco", tmp_path)
    assert trace.read_text() == "previous trial"


def test_scoring_boundaries():
    from humanoid_pc.portable_walk import evaluate

    rows = np.zeros((8000, 12))
    rows[:, 0] = np.arange(1, 8001) / 500
    rows[:, 7:9] = 50
    rows[4000:, 1] = 0.1
    for side, start in enumerate((100, 2000)):
        rows[start : start + 100, 7 + side] = 0
        rows[start : start + 100, 8 - side] = 100
        rows[start + 1 : start + 100, 5 + side] = 0.02
        rows[start + 100 :, 3 + side] = 0.01

    def score(trace):
        return evaluate(trace, 100, 1, 2)

    assert score(rows)["passed"]
    from humanoid_pc.portable_walk import stop_for_tilt

    assert not stop_for_tilt(15)
    assert stop_for_tilt(np.nextafter(15, np.inf))
    tipped = rows[:200].copy()
    tipped[-2:, 10] = [5, 15.01]
    assert score(tipped)["first_failure_s"] == tipped[-2, 0]
    assert score(tipped)["stop_reason"] == "tilt"
    with pytest.raises(ValueError):
        score(np.vstack([tipped, rows[200]]))
    assert not score(rows[:-1])["passed"]
    assert not score(rows[:499])["checks"]["stopped"]
    for index, column, value in [
        (199, 7, 1),
        (150, 8, 80),
        (7999, 7, 20),
        (7999, 9, 0.02),
        (1, 10, 5),
        (1, 10, 15),
        (1, 11, 1),
    ]:
        modified = rows.copy()
        modified[index, column] = value
        assert not score(modified)["passed"]
    missing = rows.copy()
    missing[200:1200, 7] = 0
    assert not score(missing)["passed"]
    repeated = rows.copy()
    repeated[2000:, 3:9] = rows[2000:, [4, 3, 6, 5, 8, 7]]
    assert not score(repeated)["passed"]
    for invalid in (np.inf, np.nan):
        modified = rows.copy()
        modified[0, 1] = invalid
        with pytest.raises(ValueError):
            score(modified)


@pytest.mark.parametrize("seed", ["l_knee: 999", "unknown: 0"])
def test_bad_seed(tmp_path, seed):
    profile = tmp_path / "bad.yaml"
    profile.write_text(
        f"model: op3\nfeet: [l_ank_roll_link, r_ank_roll_link]\nseed: {{{seed}}}\n"
    )
    with pytest.raises(ValueError, match="seed"):
        run(profile, "mujoco", tmp_path / "trial")


EXAMPLES = Path(__file__).resolve().parents[1] / "examples"


def test_partial_trace_on_error(tmp_path, monkeypatch):
    from humanoid_pc.portable_walk import Walker

    step = Walker.step

    def fail(walker, tick):
        if tick == 7:
            raise RuntimeError("injected fault")
        return step(walker, tick)

    monkeypatch.setattr(Walker, "step", fail)
    with pytest.raises(RuntimeError, match="injected fault"):
        run("op3", "mujoco", tmp_path)
    summary = json.loads((tmp_path / "summary.json").read_text())
    assert summary["status"] == "ERROR"
    assert summary["samples"] == 7
    assert len((tmp_path / "trace.csv").read_text().splitlines()) == 8


def test_invalid_profile_batch(tmp_path):
    out = tmp_path / "batch"
    result = subprocess.run(
        [
            sys.executable,
            EXAMPLES / "endurance.py",
            "--steps",
            "2",
            "--out",
            out,
            "--g1",
            tmp_path / "missing.yaml",
        ],
        check=False,
    )
    assert result.returncode == 1
    rows = json.loads((out / "matrix.json").read_text())
    assert len(rows) == 5
    assert rows[-1]["status"] == "INVALID"
    assert (out / "g1-mujoco" / "summary.json").exists()
    assert all(row["samples"] for row in rows[:-1])


def test_audit_rejects_corruption(tmp_path):
    import runpy

    audit = runpy.run_path(str(EXAMPLES / "audit_endurance.py"))["audit"]
    report = json.loads(json.dumps(run("op3", "mujoco", tmp_path, steps=2)))
    trace = tmp_path / "trace.csv"
    audit(trace, report)
    with pytest.raises(ValueError):
        audit(trace, {**report, "first_failure_s": 1.0})
    lines = trace.read_text().splitlines()
    trace.write_text("\n".join(lines[:-1]))
    with pytest.raises(ValueError, match="Truncated"):
        audit(trace, {**report, "samples": 7999, "simulated_s": 7999 * 0.002})
    trace.write_text("\n".join(lines).replace("left_N", "right_N"))
    with pytest.raises(ValueError, match="columns"):
        audit(trace, report)


def test_endurance_documentation():
    subprocess.run(
        [sys.executable, EXAMPLES / "endurance_report.py", "--check"], check=True
    )


def test_cached_stride_boundaries(monkeypatch):
    from humanoid_pc.portable_walk import schedule

    monkeypatch.syspath_prepend(str(Path(__file__).resolve().parents[1] / "examples"))
    from profile_walk import reference

    for steps in (2, 4, 50, 100):
        for k in range(steps):
            for offset in (0, 3.1, 3.2, 3.8, 4.4, 4.5, 7.6):
                t = 1 + k * 4.5 + offset
                for instant in (t - 0.002, t, t + 0.002):
                    a = reference(instant, 0.777, 1.25, steps)
                    b = schedule(instant, 0.777, 1.25, steps)
                    for expected, actual in zip(a, b, strict=True):
                        np.testing.assert_array_equal(actual, expected)


def test_published_comparison_matches_lite_manifest():
    root = EXAMPLES.parent
    page = (root / "docs/reports/lite.html").read_text()
    trials = json.loads(page.split("const trials=", 1)[1].split(", colors=", 1)[0])
    reference = json.loads((root / "docs/benchmarks/lite-v14.json").read_text())
    rows = [
        r
        for r in reference["endurance"]["trials"]
        if r["group"] in ("A", "D") and r["backend"] == "mujoco"
    ]
    for trial, row in zip(trials, rows, strict=True):
        assert trial["digest"] == row["trace_sha256"]
        assert trial["failure"] == row["first_failure_s"]
        assert trial["steps"] == [round(event[0], 3) for event in row["steps"]]
        assert trial["samples"][-1][0] == row["simulated_s"]


@pytest.mark.parametrize("controller", ["baseline", "predictive", "adaptive", "dynamic"])
def test_walking_session_owns_robot_and_applies_profile(controller):
    from humanoid_pc import portable_walk as walk

    source, config = walk.load_profile("berkeley-lite-endurance")
    with walk.walking_session(
        source, config, "mujoco", controller=controller, delay_ticks=1, steps=6
    ) as walker:
        assert walker.steps == 6 and walker.kp == config["kp"]
        raw, clipped = walker.step(0)
        assert raw.shape == clipped.shape == walker.robot.limits.shape
        assert walker.robot.data.time == 0.002
    assert walker.robot.closed
