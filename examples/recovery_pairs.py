"""Run matched, seeded recovery trials in separate MuJoCo sessions."""

import argparse
import hashlib
import json
from concurrent.futures import ProcessPoolExecutor, as_completed
from pathlib import Path

import numpy as np

from humanoid_pc import portable_walk, recovery, topology, virtual_can, walk_suite
from humanoid_pc.sweep import digest, environment, prepare

LITE = [("berkeley-lite-endurance", backend) for backend in walk_suite.BACKENDS]
OTHER = [("op3", backend) for backend in walk_suite.BACKENDS] + [("g1", "mujoco")]
SEEDS = {"development": 150031, "evaluation": 150071}
NOMINAL = LITE + OTHER


FROZEN = Path(__file__).resolve().parents[1] / "docs/benchmarks/recovery-v1.json"
FROZEN_SHA256 = "1651fe2467ddd43557720fcbee88902d27bb836fef6ab1dd73bcad5200fe8441"


def frozen_protocol():
    content = FROZEN.read_bytes()
    if hashlib.sha256(content).hexdigest() != FROZEN_SHA256:
        raise ValueError("Frozen recovery protocol changed")
    return json.loads(content)


def recorded_scenarios(rows):
    for row in rows:
        case = recovery.Scenario(
            **{
                k: row[k]
                for k in ("seed", "tick", "push_bw", "friction", "delay_ticks")
            }
        )
        if case.describe() != row:
            raise ValueError("Inconsistent frozen trial metadata")
        yield case


def scenarios(split):
    """Replay the exact inputs used for the published trials on every platform."""
    key = {"development": "development_scenarios", "evaluation": "scenarios"}[split]
    yield from recorded_scenarios(frozen_protocol()[key])


def sample_scenarios(split, *, seed=None):
    """Reconstruct the original draws for independent verification only."""
    rng = np.random.default_rng(SEEDS[split] if seed is None else seed)
    count = 12 if split == "development" else 30
    # Balance directions and sample all three phases on both early strides.
    sides = rng.permutation([-1, 1] * (count // 2))
    phases = rng.permutation([0, 1, 2] * (count // 3))
    delays = rng.permutation(
        [0] * (count // 2) + [1] * (count // 3) + [3] * (count // 6)
    )
    for i in range(count):
        seed = int(rng.integers(2**32))
        sampler = np.random.default_rng(seed)
        start, end = [(1150, 1550), (1550, 1900), (1900, 2200)][phases[i]]
        tick = 500 + 2250 * int(sampler.integers(2)) + int(sampler.integers(start, end))
        yield recovery.Scenario(
            seed,
            tick,
            float(sides[i] * sampler.uniform(0.015, 0.075)),
            float(sampler.uniform(0.65, 1.25)),
            int(delays[i]),
        )


def settings(split, models):
    return {
        "protocol": "recovery-v1",
        "split": split,
        "seed": SEEDS[split],
        "models": models,
        "scenarios": [s.describe() for s in scenarios(split)],
        "deadline_ticks": recovery.DEADLINE,
        "dt_s": recovery.DT,
        "budget_ticks": recovery.BUDGET,
        "support_bw": recovery.SUPPORT,
        "pulse_ticks": recovery.PULSE,
        "environment": environment(),
        "sources": {
            m.__name__: digest(m)
            for m in (recovery, portable_walk, walk_suite, topology, virtual_can)
        },
    }


def matches_sources(sources, frozen):
    # The nominal-only fix preserves native friction in the absence of a
    # disturbance. The frozen disturbance path is identical.
    reviewed = {
        **frozen["sources"],
        "humanoid_pc.recovery": "c00b99e55a882c5290a4e1da3fc06b4d1eab67f72219fc2c4f2c5b41f525091d",
    }
    # v1.6 caches the completed strides. The comparison benchmark checks
    # exact trace equality against the original planner.
    cached = {
        **reviewed,
        "humanoid_pc.portable_walk": "95fcc3918beb283466951a0cdd33ecc4af3b4b850ac0ba6294b0ff20ed42173f",
    }
    # IK uses the position stages only. Prediction is opt-in and the
    # original gate and baseline still use the same feedback path.
    position_only = {
        **cached,
        "humanoid_pc.recovery": "dfbfa674b14f922470f808222ce3aa900dcce2df7fdfbb7c461e965fbd739f94",
        "humanoid_pc.portable_walk": "7e98cfedc6326b4afab0595b0dc69ab3906b31a029c3fb66ef6e2528bc66a428",
    }
    # v1.7 preserves the original fixed delay line and walker by default.
    selectable = {
        **position_only,
        "humanoid_pc.walk_suite": "518e3ad037d50b417a1ccaab74b23c9ea4170713f294eb471e4e6bbe1e12dcb4",
        "humanoid_pc.recovery": "677bce5a0631508aaebef506365a18623e7d87e6f7e5b729e2630040be9da30c",
    }
    # The native loop is opt-in. Recovery continues to use Walker.command.
    native_option = {
        **selectable,
        "humanoid_pc.portable_walk": "8bfcc6c9aabe38d24defc29a6713cc47b62a72ee3d998dc13c0ecdafc489bee6",
    }
    # v1.9 shares controller setup and dispatch across the walking experiments.
    unified = {
        **native_option,
        "humanoid_pc.portable_walk": "9c335813c38b43d65b2d83b540489b57dbdaf62dcd86ccc4edbf780d3c7c9b83",
        "humanoid_pc.walk_suite": "77103fa017f36aaf2836e0c0ed5a87e88ca6462f631727d8ed4e0dfe0557ec88",
        "humanoid_pc.recovery": "03a0546bfd4e5ac6075768a8f5c56358ace7832bcca28d252ff0a288977dd6db",
    }
    return sources in (
        frozen["sources"],
        reviewed,
        cached,
        position_only,
        selectable,
        native_option,
        unified,
    )


def pair(task):
    root, name, profile, backend, index, scenario = task
    folder = root / name / backend / f"{index:02}"
    result = {"model": name, "backend": backend, "index": index}
    for arm in ("baseline", "gate"):
        result[arm] = recovery.trial(
            profile, backend, scenario, arm == "gate", folder / arm
        )
    print(
        name,
        backend,
        index,
        result["baseline"]["status"],
        result["gate"]["status"],
        result["gate"]["waited_ticks"],
        flush=True,
    )
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("split", choices=[*SEEDS, "nominal"])
    parser.add_argument("--out", type=Path, required=True)
    parser.add_argument("--jobs", type=int, default=2)
    parser.add_argument(
        "--other", action="store_true", help="Run OP3 and G1 after the Lite screen"
    )
    parser.add_argument("--g1", type=Path)
    args = parser.parse_args()
    if args.jobs < 1 or ((args.other or args.split == "nominal") and not args.g1):
        parser.error("Expected positive jobs and a G1 profile for the external model")
    if args.split == "nominal":
        root = prepare(args.out)
        with ProcessPoolExecutor(max_workers=args.jobs) as pool:
            futures = [
                pool.submit(
                    recovery.trial,
                    args.g1 if model == "g1" else model,
                    backend,
                    None,
                    True,
                    root / model / backend,
                    steps=50,
                )
                for model, backend in NOMINAL
            ]
            cases = [
                dict(f.result(), model=name)
                for (name, _), f in zip(NOMINAL, futures, strict=True)
            ]
        walk_suite.write_json(root / "nominal.json", cases)
        return int(not all(row["passed"] for row in cases))
    models = OTHER if args.other else LITE
    root = prepare(args.out)
    data = settings(args.split, models)
    if args.split == "evaluation":
        frozen = frozen_protocol()
        if not matches_sources(data["sources"], frozen) or any(
            data[k] != frozen[k]
            for k in (
                "scenarios",
                "support_bw",
                "budget_ticks",
                "deadline_ticks",
                "pulse_ticks",
                "dt_s",
            )
        ):
            raise ValueError("Evaluation differs from the frozen protocol")
    walk_suite.write_json(root / "protocol.json", data)
    tasks = [
        (root, name, args.g1 if name == "g1" else name, backend, index, scenario)
        for name, backend in models
        for index, scenario in enumerate(scenarios(args.split))
    ]
    results = []
    with ProcessPoolExecutor(max_workers=args.jobs) as pool:
        futures = [pool.submit(pair, task) for task in tasks]
        for future in as_completed(futures):
            results.append(future.result())
            results.sort(key=lambda r: (r["model"], r["backend"], r["index"]))
            walk_suite.write_json(root / "pairs.json", results)


if __name__ == "__main__":
    raise SystemExit(main())
