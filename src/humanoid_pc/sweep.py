"""Run the portable walking matrix and publish human and machine reports."""

import csv
import hashlib
import itertools
import math
import platform
from concurrent.futures import ProcessPoolExecutor
from importlib.metadata import version
from pathlib import Path

import mujoco
import numpy as np

from . import gait, portable_walk, topology, virtual_can, walk_suite
from .bench import damiao
from .walk_suite import BACKENDS, CASES, PROTOCOL, ROBOTS, trial, write_json

METRICS = (
    "distance_m",
    "travel_in_heights",
    "travel_ratio",
    "peak_tilt_deg",
    "tracking_rmse_rad",
    "foot_slip_m",
    "support_drift_m",
    "saturation_fraction",
    "min_margin_rad",
    "final_speed_m_s",
)
KEY = ("model", "backend", "case")


def prepare(out):
    out = Path(out)
    out.mkdir(parents=True, exist_ok=True)
    if any(out.iterdir()):
        raise ValueError(
            f"Use an empty output directory. Existing files in {out} were preserved."
        )
    return out


def table(path, fields, rows):
    with path.open("w", newline="", encoding="utf-8") as stream:
        writer = csv.DictWriter(stream, fieldnames=fields, extrasaction="ignore")
        writer.writeheader()
        writer.writerows(rows)


def environment():
    return {
        "python": platform.python_version(),
        "system": platform.system(),
        "architecture": platform.machine(),
        "package": version("humanoid-pc-controller"),
        "mujoco": mujoco.__version__,
        "numpy": np.__version__,
    }


def digest(module):
    return hashlib.sha256(Path(module.__file__).read_bytes()).hexdigest()


def describe(row):
    if row["status"] == "ERROR":
        return row["error"]
    failed = [k for k, v in row["checks"].items() if not v]
    if row["status"] == "STOPPED":
        return row["stop_reason"]
    return ", ".join(failed)


def report_files(out, report):
    rows = report["trials"]
    write_json(out / "summary.json", report)
    fields = (
        *KEY,
        "status",
        "step_count",
        *METRICS,
        "first_failure_s",
        "first_violation",
        "samples",
        "duration_s",
        "elapsed_s",
        "reason",
        "trace",
    )
    table(
        out / "results.csv", fields, (dict(row, reason=describe(row)) for row in rows)
    )
    write_json(out / "environment.json", report["environment"])
    passed = sum(r["passed"] for r in rows)
    env = report["environment"]
    label = report["controller"]["revision"]
    lines = [
        "# Walking robustness · walk-v1",
        "",
        f"**{passed}/{len(rows)} passed** · MuJoCo {env['mujoco']} · {env['system']} {env['architecture']}",
        "",
        f"Controller revision `{label}` · Kp × {report['controller']['kp_scale']:g}",
        "",
        "Every case uses a fresh session. Click a case for its trace and a verdict for its checks.",
        "Travel is measured over the logged interval. STOPPED denotes a truncated run.",
        "",
        "| Model | Backend | Case | Result | Steps | Travel (mm) | Tilt (deg) | RMSE (mrad) | Slip (mm) | Clipped (%) | First failure (s) |",
        "| --- | --- | --- | --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: |",
    ]
    for r in rows:
        link = r["trace"]
        detail = link.replace("trace.csv", "summary.json")
        prefix = f"| {r['model']} | {r['backend']} | [{r['case']}]({link}) | [{r['status']}]({detail}) |"
        if r["status"] == "ERROR":
            lines.append(prefix + " – | – | – | – | – | – | – |")
            continue
        first = (
            f"{r['first_failure_s']:.3f}" if r["first_failure_s"] is not None else "–"
        )
        lines.append(
            f"{prefix} {r['step_count']} | {1000 * r['distance_m']:.2f} | {r['peak_tilt_deg']:.3f} | "
            f"{1000 * r['tracking_rmse_rad']:.2f} | {1000 * r['foot_slip_m']:.2f} | "
            f"{100 * r['saturation_fraction']:.3f} | {first} |"
        )
    if passed != len(rows):
        lines += ["", "## Failed or incomplete trials", ""]
        lines.extend(
            f"- {r['model']} / {r['backend']} / {r['case']} — {describe(r)}"
            for r in rows
            if not r["passed"]
        )
    lines += [
        "",
        "[Metrics CSV](results.csv) · [Full manifest](summary.json) · [Runtime](environment.json)",
    ]
    (out / "report.md").write_text("\n".join(lines) + "\n", encoding="utf-8")


def run(
    out,
    *,
    models=ROBOTS,
    backends=BACKENDS,
    cases=tuple(CASES),
    revision=None,
    jobs=1,
    kp_scale=1.0,
    dynamic_lite=False,
):
    """Run a full or filtered matrix. Results always use the selected key order."""
    selection = {}
    for key, values, allowed in zip(
        KEY, (models, backends, cases), (ROBOTS, BACKENDS, CASES), strict=True
    ):
        values = list(values)
        if (
            not values
            or len(set(values)) != len(values)
            or not set(values) <= set(allowed)
        ):
            raise ValueError(f"Invalid or duplicate {key} selection")
        selection[key] = values
    if not 1 <= jobs <= 16 or not math.isfinite(kp_scale) or not 0 < kp_scale <= 10:
        raise ValueError("Use 1 to 16 jobs and a finite kp scale in (0, 10].")
    if revision is not None and (
        not revision
        or len(revision) > 100
        or not all(c.isalnum() or c in "._/-+" for c in revision)
    ):
        raise ValueError("Use a short revision label with letters, numbers or ._/-+")
    out = prepare(out)
    code = digest(portable_walk)
    if dynamic_lite:
        from . import adaptive, dynamic, prediction

        parts = [digest(m) for m in (portable_walk, prediction, adaptive, dynamic)]
        code = hashlib.sha256("".join(parts).encode()).hexdigest()
    report = {
        "protocol": PROTOCOL,
        "selection": selection,
        "environment": environment(),
        "controller": {
            "revision": revision or code[:12],
            "sha256": code,
            "kp_scale": kp_scale,
        },
        "fixture": {
            module.__name__: digest(module)
            for module in (walk_suite, topology, virtual_can, damiao, gait)
        },
    }
    if dynamic_lite:
        report["controller"]["lite"] = "dynamic"
    tasks = [
        (*key, out, kp_scale, dynamic_lite)
        for key in itertools.product(*selection.values())
    ]
    if jobs == 1:
        rows = [trial(*task) for task in tasks]
    else:
        with ProcessPoolExecutor(max_workers=min(jobs, len(tasks))) as workers:
            futures = [workers.submit(trial, *task) for task in tasks]
            rows = [future.result() for future in futures]
    report["trials"] = rows
    report["passed"] = all(r["passed"] for r in rows)
    report["gate_passed"] = all(
        r["status"] != "ERROR" and (r["case"] != "nominal" or r["passed"]) for r in rows
    )
    report_files(out, report)
    return report


def register(commands):
    parser = commands.add_parser(
        "sweep", help="Measure walking under steps, lateral pushes and command delay"
    )
    parser.add_argument(
        "--dynamic-lite",
        action="store_true",
        help="Use experimental dynamic feedback on Berkeley Lite only",
    )
    parser.add_argument("--suite", choices=["walk-v1"], default="walk-v1")
    parser.add_argument("--model", action="append", choices=ROBOTS)
    parser.add_argument("--backend", action="append", choices=BACKENDS)
    parser.add_argument("--case", action="append", choices=CASES)
    parser.add_argument(
        "--revision", help="Controller revision label (default: source hash)"
    )
    parser.add_argument(
        "--kp-scale", type=float, default=1.0, help="Multiply the walking position gain"
    )
    parser.add_argument(
        "--jobs", type=int, default=1, help="Independent worker processes (1 to 16)"
    )
    parser.add_argument(
        "--strict", action="store_true", help="Fail on every unsuccessful stress case"
    )
    parser.add_argument("--out", type=Path, default=Path("runs/sweep"))
    parser = commands.add_parser(
        "compare-runs", help="Compare two walk-v1 reports by model, backend and case"
    )
    parser.add_argument("baseline", type=Path)
    parser.add_argument("candidate", type=Path)
    parser.add_argument(
        "--allow-input-changes",
        action="store_true",
        help="Report and allow deliberate model or profile changes",
    )
    parser.add_argument("--out", type=Path, default=Path("runs/diff"))


def execute(args):
    if args.cmd == "compare-runs":
        from .run_diff import compare

        diff = compare(
            args.baseline,
            args.candidate,
            args.out,
            allow_input_changes=args.allow_input_changes,
        )
        print(
            f"{len(diff['comparisons'])} matched cases | regressions {diff['regressions']} | {args.out}/report.md"
        )
        return int(diff["regressions"] > 0)
    report = run(
        args.out,
        models=args.model or ROBOTS,
        backends=args.backend or BACKENDS,
        cases=args.case or tuple(CASES),
        jobs=args.jobs,
        revision=args.revision,
        kp_scale=args.kp_scale,
        dynamic_lite=args.dynamic_lite,
    )
    rows = report["trials"]
    print(f"{sum(r['passed'] for r in rows)}/{len(rows)} passed | {args.out}/report.md")
    for r in rows:
        if not r["passed"]:
            print(
                f"{r['status']} {r['model']} {r['backend']} {r['case']} | {describe(r)}"
            )
    return int(not report["passed" if args.strict else "gate_passed"])
