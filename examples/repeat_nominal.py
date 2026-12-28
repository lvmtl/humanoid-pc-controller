"""Check three independent nominal runs per robot and backend."""

import argparse
from pathlib import Path

from humanoid_pc.run_diff import compare
from humanoid_pc.sweep import run


def repeat(out, jobs):
    for index in range(3):
        target = out / f"run-{index}"
        report = run(target, cases=["nominal"], jobs=jobs)
        if not report["passed"]:
            raise RuntimeError(f"Nominal trial failed in {target}")
        if index:
            diff = compare(out / "run-0", target, out / f"diff-{index}")
            if diff["regressions"] or diff["improvements"]:
                raise RuntimeError(
                    f"Variation exceeds comparison thresholds in {target}"
                )
    print("All four nominal cases passed three times within the published tolerances.")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--out", type=Path, default=Path("runs/repeat"))
    parser.add_argument("--jobs", type=int, default=1)
    args = parser.parse_args()
    repeat(args.out, args.jobs)
