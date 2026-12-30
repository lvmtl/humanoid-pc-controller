"""Measure OP3 timing and trace equivalence against the original planner."""

import argparse
import hashlib
import importlib.util
import json
import resource
import subprocess
import sys
import tempfile
from pathlib import Path
from time import perf_counter

import numpy as np

from humanoid_pc import portable_walk as walk
from humanoid_pc.gait import smooth
from humanoid_pc.sweep import environment, prepare


def reference(t, height, step_scale=1.0, steps=4):
    shift = 0.0
    advance = np.zeros(2)
    lift = np.zeros(2)
    for k in range(steps):
        a = t - 1 - k * 4.5
        side = k % 2
        shift += (-1) ** side * (smooth(a / 3.1) - smooth((a - 4.5) / 3.1))
        lift[side] += (
            0.035 * height * (smooth((a - 3.1) / 0.7) - smooth((a - 3.8) / 0.7))
        )
        advance[side] += (
            0.028
            * height
            * step_scale
            * (1 if k in (0, steps - 1) else 2)
            * smooth((a - 3.2) / 1.2)
        )
    return shift, advance, lift


def benchmark(folder, steps, planner):
    times = dict.fromkeys(("schedule", "command", "physics", "observe"), 0.0)

    def timed(name, function):
        def measure(*args, **kwargs):
            start = perf_counter()
            result = function(*args, **kwargs)
            times[name] += perf_counter() - start
            return result

        return measure

    saved = walk.schedule, walk.Walker.command, walk.Walker.apply, walk.observe
    walk.schedule = timed("schedule", planner)
    walk.Walker.command = timed("command", saved[1])
    walk.Walker.apply = timed("physics", saved[2])
    walk.observe = timed("observe", saved[3])
    start = perf_counter()
    try:
        result = walk.run("op3", "mujoco", folder, steps=steps)
    finally:
        walk.schedule, walk.Walker.command, walk.Walker.apply, walk.observe = saved
    elapsed = perf_counter() - start
    return {
        "steps": steps,
        "elapsed_s": elapsed,
        "times": times,
        "export_and_overhead_s": elapsed
        - times["command"]
        - times["physics"]
        - times["observe"],
        "peak_rss_bytes": resource.getrusage(resource.RUSAGE_SELF).ru_maxrss
        * (1 if sys.platform == "darwin" else 1024),
        "passed": result["passed"],
        "events": result["steps"],
        "sha256": hashlib.sha256((folder / "trace.csv").read_bytes()).hexdigest(),
    }


def original_controller():
    """Use the released IK with the original uncached stride planner."""
    source = subprocess.check_output(
        ["git", "show", "v1.6.0:src/humanoid_pc/portable_walk.py"],
        cwd=Path(__file__).resolve().parents[1],
    )
    with tempfile.TemporaryDirectory() as directory:
        path = Path(directory) / "original_walk.py"
        path.write_bytes(source)
        spec = importlib.util.spec_from_file_location("humanoid_pc.original_walk", path)
        original = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(original)
    original.PROFILES = walk.PROFILES
    return original


def main():
    global walk
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--out", type=Path, required=True)
    parser.add_argument("--repeat", type=int, default=5)
    modes = parser.add_mutually_exclusive_group()
    modes.add_argument("--full-controller", action="store_true")
    modes.add_argument("--against-v16", action="store_true")
    parser.add_argument("--steps", type=int, nargs="+", default=[4, 50, 100])
    args = parser.parse_args()
    if args.repeat < 1 or len(set(args.steps)) != len(args.steps):
        parser.error("Use a positive repetition count and unique step counts")
    for steps in args.steps:
        walk.validate_steps(steps)
    candidate = walk
    baseline = (
        original_controller() if args.full_controller or args.against_v16 else candidate
    )
    reference_planner = baseline.schedule if args.against_v16 else reference
    root = prepare(args.out)
    rows = []
    for index in range(args.repeat):
        for steps in args.steps:
            variants = [
                ("reference", baseline, reference_planner),
                ("candidate", candidate, candidate.schedule),
            ]
            for name, controller, planner in variants[::-1] if index % 2 else variants:
                walk = controller
                row = benchmark(root / f"{index}-{steps}-{name}", steps, planner)
                rows.append(dict(row, planner=name, repeat=index))
                (root / "timings.json").write_text(
                    json.dumps({"environment": environment(), "trials": rows}, indent=2)
                )
                print(
                    index,
                    steps,
                    name,
                    round(row["elapsed_s"], 2),
                    row["passed"],
                    flush=True,
                )
            if (
                not all(row["passed"] for row in rows[-2:])
                or rows[-2]["sha256"] != rows[-1]["sha256"]
            ):
                raise ValueError("Trace regression")


if __name__ == "__main__":
    main()
