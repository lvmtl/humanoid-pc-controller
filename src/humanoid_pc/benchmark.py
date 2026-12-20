"""Reproducible, size-normalized locomotion benchmarks with raw measurements."""

import csv
import json
import platform
import time
from pathlib import Path

import mujoco
import numpy as np

from .gait import Gait, target
from .gait_report import observe
from .models import REGISTRY, load_adapter
from .standing import DT
from .walk import Walk
from .walk_report import evaluate

PROTOCOL = "biped-v1"
LENGTH_FIELDS = (
    "base_x_m",
    "base_z_m",
    "speed_m_s",
    "ref_x_m",
    "ref_y_m",
    "zmp_x_m",
    "zmp_y_m",
    "left_x_m",
    "left_y_m",
    "right_x_m",
    "right_y_m",
    "left_clear_m",
    "right_clear_m",
    "left_zmp_margin_m",
    "right_zmp_margin_m",
)


class Balance(Gait):
    def control(self):
        return self.track(target(0, "step"), 0.5)


def trial(adapter, backend, task, out):
    options = {"xml": adapter.xml, "scale": adapter.scale, "effort": adapter.effort}
    session = (
        Walk(backend, distance=0.4, length=0.08, cadence=30, lift=0.04, **options)
        if task == "walk"
        else Balance("step", backend, **options)
    )
    rows, latency = [], []
    error = None
    with session as s:
        try:
            ticks = round((s.duration if task == "walk" else 6) / DT)
            # Allow contact-gated waits without an unbounded run.
            limit = ticks + (250 * s.plan.count if task == "walk" else 0)
            for i in range(limit):
                if task == "walk" and s.clock >= ticks:
                    break
                if task == "balance":
                    s.d.xfrc_applied[s.body, 1] = (
                        0.025 * s.weight if 2 <= i * DT < 2.1 else 0
                    )
                start = time.perf_counter_ns()
                s.step()
                latency.append((time.perf_counter_ns() - start) / 1000)
                row = observe(s)
                if task == "walk":
                    row.update(phase=s.phase, ref_x_m=s.ref[0], ref_y_m=s.ref[1])
                row["base_y_m"] = float(s.d.qpos[1])
                rows.append(row)
        except (RuntimeError, ValueError) as exc:
            error = str(exc)
    result = {
        "protocol": PROTOCOL,
        **adapter.metadata(),
        "backend": backend,
        "task": task,
        "samples": len(rows),
        "error": error,
        "passed": False,
    }
    if rows:
        result.update(
            peak_tilt_deg=max(r["tilt_deg"] for r in rows),
            step_p95_us=float(np.percentile(latency, 95)),
            simulation_s=len(rows) * DT,
            peak_torque_Nm=max(r["peak_torque_Nm"] for r in rows),
        )
        if task == "walk" and not error and s.clock >= ticks:
            normalized = [
                {
                    k: v / adapter.scale if k in LENGTH_FIELDS else v
                    for k, v in row.items()
                }
                for row in rows
            ]
            report = evaluate(normalized, s.plan, s.weight)
            result.update(
                passed=report["passed"],
                checks=report["checks"],
                measured_steps=report["measured_steps"],
                distance_m=report["distance_m"] * adapter.scale,
                endpoint_error_normalized_m=abs(report["distance_m"] - 0.4),
                zmp_rmse_normalized_m=report["zmp_rmse_m"],
            )
        elif task == "balance" and not error and len(rows) == ticks:
            last = rows[-500:]
            checks = {
                "only_feet": not any(r["other_contact"] for r in rows),
                "upright": result["peak_tilt_deg"] < 5,
                "double_support": min(min(r["left_N"], r["right_N"]) for r in last)
                > 0.25 * s.weight,
                "settled": max(r["speed_m_s"] for r in last) < 0.02 * adapter.scale,
            }
            result.update(
                passed=all(checks.values()),
                checks={k: bool(v) for k, v in checks.items()},
            )
    out.mkdir(parents=True, exist_ok=True)
    if rows:
        with (out / "trace.csv").open("w", newline="") as stream:
            writer = csv.DictWriter(stream, fieldnames=rows[0])
            writer.writeheader()
            writer.writerows(rows)
    (out / "summary.json").write_text(
        json.dumps(result, indent=2, allow_nan=False) + "\n"
    )
    return result


def run(models, backends, out):
    out = Path(out)
    results = []
    for i, model in enumerate(models):
        adapter = load_adapter(model)
        for backend in backends:
            for task in ("balance", "walk"):
                results.append(
                    trial(adapter, backend, task, out / f"{i}-{backend}-{task}")
                )
    report = {
        "protocol": PROTOCOL,
        "environment": {
            "python": platform.python_version(),
            "mujoco": mujoco.__version__,
            "numpy": np.__version__,
            "platform": platform.platform(),
            "machine": platform.machine(),
        },
        "passed": all(r["passed"] for r in results),
        "trials": results,
    }
    (out / "benchmark.json").write_text(
        json.dumps(report, indent=2, allow_nan=False) + "\n"
    )
    columns = sorted(set().union(*(r.keys() for r in results)) - {"checks"})
    with (out / "benchmark.csv").open("w", newline="") as stream:
        writer = csv.DictWriter(stream, fieldnames=columns, extrasaction="ignore")
        writer.writeheader()
        writer.writerows(results)
    lines = [
        "# Benchmark results",
        "",
        "| Model | Backend | Task | Pass | Peak tilt (deg) | Step p95 (us) |",
        "| --- | --- | --- | --- | ---: | ---: |",
    ]
    for r in results:
        lines.append(
            f"| {r['model']} | {r['backend']} | {r['task']} | {r['passed']} | {r.get('peak_tilt_deg', 0):.3f} | {r.get('step_p95_us', 0):.1f} |"
        )
    (out / "benchmark.md").write_text("\n".join(lines) + "\n")
    return report


def register(commands):
    model = commands.add_parser("models", help="List or validate biped adapters")
    model.add_argument("--validate", help="Built-in ID or YAML descriptor")
    bench = commands.add_parser("benchmark", help="Run standardized biped trials")
    bench.add_argument(
        "--model",
        action="append",
        help="Built-in ID or YAML descriptor; repeat to compare",
    )
    bench.add_argument(
        "--backend", choices=["mujoco", "virtual_can", "both"], default="both"
    )
    bench.add_argument("--out", type=Path, default=Path("runs/benchmark"))


def execute(args):
    if args.cmd == "models":
        print(
            json.dumps(
                load_adapter(args.validate).metadata()
                if args.validate
                else list(REGISTRY),
                indent=2,
            )
        )
        return
    backends = ("mujoco", "virtual_can") if args.backend == "both" else (args.backend,)
    report = run(args.model or list(REGISTRY), backends, args.out)
    print(f"{len(report['trials'])} trials | {args.out}/benchmark.md")
    if not report["passed"]:
        raise RuntimeError("benchmark acceptance failed")
