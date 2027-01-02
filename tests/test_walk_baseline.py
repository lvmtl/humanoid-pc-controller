"""The performance gate must fail even when timing improves."""

import runpy
from pathlib import Path

import pytest

summarize = runpy.run_path(
    str(Path(__file__).resolve().parents[1] / "examples" / "walk_baseline.py")
)["summarize"]


@pytest.mark.parametrize(
    "change",
    [
        {"trace": "c" * 64},
        {"torque": "c" * 64},
        {"samples": 12499},
        {"events": 3},
        {"timestep_s": 0.004},
        {"repeat": 0},
        {"checks": {}},
        {"passed": False},
        {"elapsed_s": float("nan")},
        {"elapsed_s": 0},
    ],
)
def test_inconsistent_pair_rejected(change):
    first = {
        "steps": 4,
        "repeat": 0,
        "elapsed_s": 2,
        "trace": "a" * 64,
        "torque": "b" * 64,
        "checks": dict.fromkeys(
            ("complete", "alternating_steps", "upright", "stopped", "forward"), True
        ),
        "samples": 12500,
        "events": 4,
        "timestep_s": 0.002,
        "passed": True,
    }
    second = dict(first, repeat=1, elapsed_s=1)
    assert summarize([first, second], [4], 2) == {4: 1.5}
    with pytest.raises(ValueError):
        summarize([first, second | change], [4], 2)
    with pytest.raises(ValueError):
        summarize([first], [4], 2)


@pytest.mark.parametrize(
    "options", [["--repeat", "0"], ["--steps", "4", "4"], ["--steps", "4", "101"]]
)
@pytest.mark.parametrize("script", ["walk_baseline.py", "profile_walk.py"])
def test_invalid_matrix_creates_no_files(tmp_path, monkeypatch, script, options):
    import sys

    path = Path(__file__).resolve().parents[1] / "examples" / script
    out = tmp_path / "trials"
    monkeypatch.setattr(sys, "argv", [script, "--out", str(out), *options])
    with pytest.raises((SystemExit, ValueError)) as caught:
        runpy.run_path(str(path), run_name="__main__")
    if isinstance(caught.value, SystemExit):
        assert caught.value.code == 2
    assert not out.exists()


def test_published_op3_evidence():
    import json

    folder = Path(__file__).resolve().parents[1] / "docs" / "benchmarks"
    original = json.loads((folder / "planner-v16.json").read_text())
    report = json.loads((folder / "walk-v161.json").read_text())
    rows = report["trials"]
    summarize(rows, [4, 50, 100], 10)
    for field in ("python", "numpy", "mujoco"):
        assert {row[field] for row in rows} == {original["environment"][field]}
    assert {(r["steps"], r["trace"]) for r in rows} == {
        (r["steps"], r["sha256"]) for r in original["trials"]
    }
    for n, filename in [(4, "walk-v161-serial.json"), (50, "walk-v161-serial50.json")]:
        serial = json.loads((folder / filename).read_text())
        assert serial["jobs"] == 1
        summarize(serial["trials"], [n], 10)
        assert {(r["trace"], r["torque"]) for r in serial["trials"]} == {
            (r["trace"], r["torque"]) for r in rows if r["steps"] == n
        }


def test_native_op3_evidence():
    import json

    folder = Path(__file__).resolve().parents[1] / "docs" / "benchmarks"
    reference = json.loads((folder / "walk-v161.json").read_text())["trials"]
    report = json.loads((folder / "walk-v18.json").read_text())
    assert report["jobs"] == 1 and report["kernel"] == "cpp"
    rows = report["trials"]
    medians = summarize(rows, [4, 50, 100], 10)
    assert medians[50] <= 10
    for row in rows:
        original = next(r for r in reference if r["steps"] == row["steps"])
        for key in (
            "trace",
            "torque",
            "peak_tilt_deg",
            "distance_m",
            "final_speed_m_s",
            "events",
            "samples",
            "timestep_s",
            "checks",
            "python",
            "numpy",
            "mujoco",
        ):
            assert row[key] == original[key], (key, row["steps"], row["repeat"])
