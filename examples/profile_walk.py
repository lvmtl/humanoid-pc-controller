"""Measure OP3 timing and trace equivalence against the original planner."""

import argparse
import hashlib
import json
import resource
import sys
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


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--out", type=Path, required=True)
    parser.add_argument("--repeat", type=int, default=5)
    args = parser.parse_args()
    root = prepare(args.out)
    rows = []
    for index in range(args.repeat):
        for steps in (4, 50, 100):
            variants = [("reference", reference), ("candidate", walk.schedule)]
            for name, planner in variants[::-1] if index % 2 else variants:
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
            if rows[-2]["sha256"] != rows[-1]["sha256"]:
                raise ValueError("Trace regression")


if __name__ == "__main__":
    main()
