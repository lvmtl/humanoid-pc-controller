"""Run the endurance matrix and retain failed trials alongside successful ones."""

import argparse
import json
import subprocess
import sys
import time
from pathlib import Path

from humanoid_pc.portable_walk import run


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--out", type=Path, default=Path("runs/endurance"))
    parser.add_argument(
        "--repeat", type=int, default=1, help="Run each batch in a fresh process"
    )
    parser.add_argument("--steps", type=int, default=50)
    parser.add_argument(
        "--g1", type=Path, help="Path to the external G1 walking profile"
    )
    parser.add_argument("--heading-gain", type=float, default=0.0)
    parser.add_argument(
        "--baseline",
        action="store_true",
        help="Use the original Lite gains for comparison",
    )
    args = parser.parse_args()
    lite = "berkeley-lite" if args.baseline else "berkeley-lite-endurance"
    cases = [
        (name, lite if name == "berkeley-lite" else name, backend)
        for name in ("op3", "berkeley-lite")
        for backend in ("mujoco", "virtual_can")
    ]
    if args.baseline:
        cases = [case for case in cases if case[0] == "berkeley-lite"]
    elif args.g1:
        cases.append(("g1", args.g1, "mujoco"))
    if args.steps not in range(2, 101, 2) or not 0 <= args.heading_gain <= 1:
        parser.error("expected even steps from 2 to 100 and heading gain in [0, 1]")
    args.out.mkdir(parents=True, exist_ok=True)
    if any(args.out.iterdir()):
        parser.error("output directory must be empty")
    if args.repeat < 1:
        parser.error("repeat must be positive")
    if args.repeat > 1:
        failed = False
        for index in range(1, args.repeat + 1):
            command = [
                sys.executable,
                __file__,
                "--out",
                str(args.out / str(index)),
                "--steps",
                str(args.steps),
                "--heading-gain",
                str(args.heading_gain),
            ]
            if args.baseline:
                command.append("--baseline")
            elif args.g1:
                command.extend(["--g1", str(args.g1)])
            failed |= subprocess.run(command, check=False).returncode != 0
        return int(failed)
    with (args.out / "matrix.json").open("x") as stream:
        stream.write("[]")
    results = []
    for name, profile, backend in cases:
        folder = args.out / f"{name}-{backend}"
        start = time.perf_counter()
        try:
            result = run(
                profile,
                backend,
                folder,
                steps=args.steps,
                heading_gain=args.heading_gain,
            )
        except Exception as error:  # noqa: BLE001 - isolate each simulation
            summary = folder / "summary.json"
            result = (
                json.loads(summary.read_text())
                if summary.exists()
                else {
                    "status": "INVALID"
                    if isinstance(error, (ValueError, FileNotFoundError))
                    else "ERROR",
                    "requested_steps": args.steps,
                    "samples": 0,
                    "passed": False,
                    "error": type(error).__name__,
                    "message": str(error),
                }
            )
            if not summary.exists():
                folder.mkdir(exist_ok=True)
                summary.write_text(json.dumps(result, indent=2) + "\n")
        (folder / "timing.json").write_text(
            json.dumps({"elapsed_s": time.perf_counter() - start}) + "\n"
        )
        results.append(
            {"model": name, "backend": backend, "profile_id": str(profile), **result}
        )
        pending = args.out / "matrix.tmp"
        pending.write_text(json.dumps(results, indent=2) + "\n")
        pending.replace(args.out / "matrix.json")
        if "error" in result:
            print(f"{name} {backend}: {result['message']}", flush=True)
            continue
        print(
            f"{name} {backend}: {len(result['steps'])}/{args.steps} steps, "
            f"{result['simulated_s']:.3f} s, peak tilt {result['peak_tilt_deg']:.2f}°, "
            f"{'PASS' if result['passed'] else 'FAIL'}",
            flush=True,
        )

    return int(not all(row["passed"] for row in results))


if __name__ == "__main__":
    raise SystemExit(main())
