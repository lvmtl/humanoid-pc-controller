"""Model onboarding, bounded gain search and validation on fresh sessions."""

import csv
from pathlib import Path

import numpy as np

from . import portable_walk as walk
from . import walk_suite as suite
from .inspection import _write_profile, inspect_model
from .sweep import prepare


def import_model(model, out, backend):
    root = prepare(out)
    result = inspect_model(
        model, auto=True, backend=backend, write_profile=root / "profile.yaml", out=root
    )
    suite.write_json(root / "report.json", result)
    return result["passed"]


def evaluate_case(source, config, backend, case, folder):
    folder.mkdir()
    rows = []
    with walk.walking_session(source, config, backend) as walker:
        stop = suite.measure(walker, case, rows)
        result = suite.summarize(
            rows, walker.height, walker.weight, len(walker.robot.names), case, stop
        )
    with (folder / "trace.csv").open("x", newline="") as stream:
        writer = csv.writer(stream)
        writer.writerow(suite.FIELDS)
        writer.writerows(rows)
    suite.write_json(folder / "summary.json", result)
    return result


def optimize(profile, out, backend):
    """Rank a small deterministic grid by tilt, tracking error and saturation."""
    source, config = walk.load_profile(profile)
    root = prepare(out)
    results = []
    for index, scale in enumerate((1.0, 0.8, 1.2)):
        candidate = {
            **config,
            "kp": config.get("kp", 8.0) * scale,
            "kd": config.get("kd", 0.35) * np.sqrt(scale).item(),
        }
        result = evaluate_case(
            source, candidate, backend, suite.CASES["nominal"], root / str(index)
        )
        results.append({"scale": scale, "config": candidate, **result})
    passing = [row for row in results if row["passed"]]
    best = min(
        passing,
        key=lambda row: (
            row["peak_tilt_deg"],
            row["tracking_rmse_rad"],
            row["saturation_fraction"],
        ),
        default=None,
    )
    if best:
        _write_profile(root / "profile.yaml", source, best["config"])
    suite.write_json(
        root / "report.json",
        {
            "backend": backend,
            "trials": results,
            "selected_scale": best["scale"] if best else None,
        },
    )
    return bool(best)


def validate(profile, out, backend):
    source, config = walk.load_profile(profile)
    root = prepare(out)
    results = {}
    for name, case in suite.CASES.items():
        results[name] = evaluate_case(source, config, backend, case, root / name)
    passed = all(row["passed"] for row in results.values())
    suite.write_json(
        root / "report.json",
        {"backend": backend, "profile": config, "passed": passed, "cases": results},
    )
    return passed


def register(commands):
    for command, help_text in (
        ("import", "Validate a model and generate a walking profile"),
        ("optimize", "Screen three gain pairs on nominal walking"),
        ("validate", "Run all seven walk-v1 conditions for a profile"),
    ):
        parser = commands.add_parser(command, help=help_text)
        parser.add_argument(
            "input", help="Model path or name for import, profile for other commands"
        )
        parser.add_argument("--out", type=Path, required=True)
        parser.add_argument("--backend", choices=suite.BACKENDS, default="mujoco")


def execute(args):
    operation = {"import": import_model, "optimize": optimize, "validate": validate}[
        args.cmd
    ]
    passed = operation(args.input, args.out, args.backend)
    print(args.out / "report.json")
    return int(not passed)
