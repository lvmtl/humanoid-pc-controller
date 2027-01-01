"""Audit matched recovery traces and estimate paired success differences."""

import argparse
import csv
import hashlib
import itertools
import json
from pathlib import Path

import numpy as np
from recovery_pairs import (
    LITE,
    NOMINAL,
    OTHER,
    frozen_protocol,
    matches_sources,
    scenarios,
    settings,
)

from humanoid_pc import portable_walk as walk
from humanoid_pc import recovery, walk_suite

ROOT = Path(__file__).resolve().parents[1]


def read(path):
    return json.loads(path.read_text())


def require(condition, message):
    if not condition:
        raise ValueError(message)


def read_trace(folder, summary):
    path = folder / "trace.csv"
    require(
        hashlib.sha256(path.read_bytes()).hexdigest() == summary["trace_sha256"],
        f"Digest mismatch {path}",
    )
    with path.open() as stream:
        require(
            stream.readline().strip().split(",") == recovery.FIELDS,
            f"Wrong header {path}",
        )
        data = np.loadtxt(stream, delimiter=",", ndmin=2)
    require(
        data.shape == (summary["samples"], len(recovery.FIELDS))
        and np.isfinite(data).all(),
        f"Bad samples {path}",
    )
    return data


def verify_clock(data, result, protocol):
    waits = data[:, 15]
    require(np.isin(waits, [0, 1]).all(), "Invalid waiting state")
    require(
        sum(waits) == result["waited_ticks"] <= protocol["budget_ticks"],
        "Invalid pause budget",
    )
    np.testing.assert_array_equal(data[:, 14], np.arange(len(data)) - np.cumsum(waits))
    require(result["controller"] == "gate" or not waits.any(), "Baseline paused")
    timeline = []
    waiting = False
    for tick, plan in enumerate(data[:, 14]):
        swing = int(plan + waits[tick])
        if (
            not waiting
            and not waits[tick]
            and (
                result["controller"] != "gate"
                or (swing - 2050) not in range(0, 9000, 2250)
            )
        ):
            continue
        require(
            (swing - 2050) in range(0, 9000, 2250), "Paused outside a swing boundary"
        )
        stance = 1 - ((swing - 2050) // 2250) % 2
        load = data[tick - 1, 7 + stance] / result["weight_N"]
        require(
            (load < protocol["support_bw"]) == bool(waits[tick]),
            "Incorrect load decision",
        )
        if waiting != bool(waits[tick]):
            waiting = bool(waits[tick])
            timeline.append(
                {
                    "action": "pause" if waiting else "resume",
                    "tick": tick,
                    "load_bw": load,
                    "stance": stance,
                }
            )
    if result["stop_reason"] == "support_timeout":
        require(
            waiting and sum(waits) == protocol["budget_ticks"],
            "Unexpected support timeout",
        )
        load = data[-1, 7 + stance] / result["weight_N"]
        require(load < protocol["support_bw"], "Stopped with adequate support")
        timeline.append(
            {"action": "stop", "tick": len(data), "load_bw": load, "stance": stance}
        )
    require(timeline == result["events"], "Event timeline mismatch")


def audit_latency(folder, result, data, latency_ms):
    path = folder / "latency.npz"
    require(
        hashlib.sha256(path.read_bytes()).hexdigest() == result["latency_sha256"],
        "Latency digest mismatch",
    )
    n = len(data)
    with np.load(path) as recorded:
        cmd, sent, estimates = (
            recorded[k] for k in ("commands", "dispatched", "estimates")
        )
        ms = recorded["latency_ms"]
        np.testing.assert_array_equal(ms, latency_ms[:n])
    require(
        cmd.shape == sent.shape == (n, result["joint_count"])
        and estimates.shape == (n, 2),
        "Invalid latency recording",
    )
    require(
        np.isfinite(estimates).all()
        and np.all((0 <= estimates[:, 0]) & (estimates[:, 0] <= 15))
        and np.all((0 <= estimates[:, 1]) & (estimates[:, 1] <= 1)),
        "Invalid latency estimate",
    )
    padded = np.pad(cmd, ((8, 0), (0, 0)))
    indices = np.arange(n) + 8 - ms // 2
    expected = padded[indices].copy()
    odd = ms % 2 == 1
    expected[odd] = (expected[odd] + padded[indices[odd] - 1]) / 2
    np.testing.assert_array_equal(sent, expected)
    np.testing.assert_allclose(np.linalg.norm(cmd, axis=1), data[:, 18], rtol=1e-12)
    np.testing.assert_allclose(np.linalg.norm(sent, axis=1), data[:, 19], rtol=1e-12)


def audit_trial(folder, result, scenario, protocol, *, latency_ms=None):
    require(read(folder / "summary.json") == result, f"Summary mismatch {folder}")
    data = read_trace(folder, result)
    require(result["scenario"] == scenario.describe(), f"Scenario mismatch {folder}")
    ticks = np.arange(len(data))
    pulse = (ticks >= scenario.tick) & (ticks < scenario.tick + protocol["pulse_ticks"])
    np.testing.assert_array_equal(
        data[:, 16], pulse * scenario.push_bw * result["weight_N"]
    )
    if latency_ms is not None:
        audit_latency(folder, result, data, latency_ms)
    else:
        require(
            "latency_sha256" not in result, "Variable trial requires its delay schedule"
        )
        expected = np.pad(data[:, 18], (scenario.delay_ticks, 0))[: len(data)]
        np.testing.assert_array_equal(data[:, 19], expected)
    verify_clock(data, result, protocol)
    stop = result["stop_reason"]
    require(len(data) == protocol["deadline_ticks"] or stop, "Unexplained truncation")
    if stop == "tilt":
        require(data[-1, 10] > 15, "Tilt stop below limit")
    if stop and stop not in ("tilt", "support_timeout"):
        require(
            result["backend"] == "virtual_can" and "feedback" in stop, "Unknown stop"
        )
    score = recovery.summarize(
        data,
        scenario,
        result["weight_N"],
        result["height_m"],
        result["joint_count"],
        stop,
    )
    require(
        json.loads(json.dumps(score)) == {k: result[k] for k in score},
        f"Scoring mismatch {folder}",
    )
    if result["recovered"]:
        require(
            result["passed"]
            and result["push_ticks"] == 50
            and all(result["next_two_steps"])
            and result["final_hold"]
            and result["recovery_s"] is not None,
            "False recovery",
        )


def audit_batch(root, split, models):
    protocol = read(root / "protocol.json")
    expected = settings(split, models)
    for key in (
        "seed",
        "split",
        "scenarios",
        "models",
        "deadline_ticks",
        "dt_s",
        "pulse_ticks",
        "budget_ticks",
        "support_bw",
    ):
        require(
            protocol[key] == json.loads(json.dumps(expected[key])), f"Unexpected {key}"
        )
    if split == "evaluation":
        require(
            matches_sources(protocol["sources"], frozen_protocol()),
            "Controller changed",
        )
    pairs = read(root / "pairs.json")
    cases = list(scenarios(split))
    require(len(pairs) == len(cases) * len(models), "Incomplete batch")
    keys = {(r["model"], r["backend"], r["index"]) for r in pairs}
    require(
        keys == {(*key, i) for key in models for i in range(len(cases))},
        "Unexpected pair keys",
    )
    for pair in pairs:
        model, backend, index = pair["model"], pair["backend"], pair["index"]
        folder = root / model / backend / f"{index:02}"
        for arm in ("baseline", "gate"):
            row = pair[arm]
            require(row["backend"] == backend and row["controller"] == arm, "Wrong arm")
            audit_trial(folder / arm, row, cases[index], protocol)
        for field in (
            "profile",
            "source_sha256",
            "weight_N",
            "height_m",
            "joint_count",
        ):
            require(pair["baseline"][field] == pair["gate"][field], f"Changed {field}")
    return pairs


def stats(pairs, bootstrap):
    baseline, gate = ([p[arm] for p in pairs] for arm in ("baseline", "gate"))
    diff = np.array(
        [
            int(b["recovered"]) - int(a["recovered"])
            for a, b in zip(baseline, gate, strict=True)
        ]
    )
    rng = np.random.default_rng(bootstrap["seed"])
    indices = rng.integers(len(diff), size=(bootstrap["resamples"], len(diff)))
    interval = np.percentile(diff[indices].mean(axis=1), bootstrap["percentiles"])
    result = {
        "pairs": len(diff),
        "wins": int(sum(diff > 0)),
        "losses": int(sum(diff < 0)),
        "difference": float(diff.mean()),
        "interval": interval.tolist(),
        "tilt_to_stop": sum(
            a["stop_reason"] == "tilt" and b["status"] == "CONTROLLED_STOP"
            for a, b in zip(baseline, gate, strict=True)
        ),
    }
    for label, rows in (("baseline", baseline), ("gate", gate)):
        times = [r["recovery_s"] for r in rows if r["recovered"]]
        result[label] = {
            "passed": sum(r["passed"] for r in rows),
            "recovered": len(times),
            "unrecovered": len(rows) - len(times),
            "controlled_stops": sum(r["status"] == "CONTROLLED_STOP" for r in rows),
            "before_push": sum(r["push_ticks"] == 0 for r in rows),
            "tilt_stops": sum(r["stop_reason"] == "tilt" for r in rows),
            "median_recovery_s": float(np.median(times)) if times else None,
        }
    return result


def nominal(root, *, cross_platform=False):
    rows = read(root / "nominal.json")
    require(
        [(r["model"], r["backend"]) for r in rows] == NOMINAL,
        "Incomplete nominal matrix",
    )
    prior = read(ROOT / "docs/benchmarks/endurance-v13.json")["trials"]
    for row in rows:
        folder = root / row["model"] / row["backend"]
        data = read_trace(folder, row)
        require(
            row["passed"] and not row["events"] and len(data) == 116000,
            "Nominal regression",
        )
        verdict = walk.evaluate(data[:, :12], row["weight_N"], row["height_m"], 50)
        require(verdict["passed"], "Failed nominal score")
        reference = next(
            r
            for r in prior
            if r["backend"] == row["backend"]
            and (r["profile_id"] == row["model"] or row["model"] == r["model"] == "g1")
        )
        require(
            row["source_sha256"] == reference["source_sha256"]
            and row["profile"] == reference["profile"],
            "Model changed",
        )
        if cross_platform:
            require(len(verdict["steps"]) == 50, "Missing nominal steps")
            require(
                verdict["peak_tilt_deg"] <= reference["peak_tilt_deg"] + 0.25,
                "Peak tilt regression",
            )
            require(
                verdict["final_speed_m_s"] <= reference["final_speed_m_s"] + 0.005,
                "Final speed regression",
            )
        else:
            require(
                json.loads(json.dumps(verdict["steps"])) == reference["steps"],
                "Nominal event regression",
            )
        with (folder / "trace.csv").open() as stream:
            original = hashlib.sha256()
            for values in csv.reader(stream):
                original.update((",".join(values[:12]) + "\r\n").encode())
        row["original_trace_sha256"] = original.hexdigest()
        row["matches_reference"] = (
            row["original_trace_sha256"] == reference["trace_sha256"]
        )
        if not cross_platform:
            require(row["matches_reference"], "Nominal trace regression")
    return rows


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("root", type=Path)
    modes = parser.add_mutually_exclusive_group()
    modes.add_argument("--screen", action="store_true")
    modes.add_argument("--development-only", action="store_true")
    parser.add_argument(
        "--cross-platform",
        action="store_true",
        help="Use nominal verdicts and metric tolerances across platforms",
    )
    args = parser.parse_args()
    root = args.root
    protocol = frozen_protocol()
    development = audit_batch(root / "development", "development", LITE)
    if args.development_only:
        walk_suite.write_json(
            root / "development-audited.json",
            {"protocol": protocol, "development": development},
        )
        print(f"Audited {len(development)} development pairs")
        return
    rows = audit_batch(root / "lite", "evaluation", LITE)
    if not args.screen:
        rows += audit_batch(root / "other", "evaluation", OTHER)
    counts = {}
    for key, batch in itertools.groupby(
        sorted(rows, key=lambda r: (r["model"], r["backend"])),
        key=lambda r: (r["model"], r["backend"]),
    ):
        counts["/".join(key)] = stats(list(batch), protocol["bootstrap"])
    print(json.dumps(counts, indent=2))
    report = {
        "protocol": protocol,
        "development": development,
        "evaluation": rows,
        "counts": counts,
    }
    if not args.screen:
        report["nominal"] = nominal(
            root / "nominal", cross_platform=args.cross_platform
        )
    report["batch_sources"] = {
        name: read(root / name / "protocol.json")["sources"]
        for name in ("development", "lite", "other")
        if (root / name / "protocol.json").exists()
    }
    walk_suite.write_json(
        root / ("screen.json" if args.screen else "audited.json"), report
    )


if __name__ == "__main__":
    main()
