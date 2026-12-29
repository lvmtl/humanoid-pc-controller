"""Verify the Lite gain study and compare matched short trials against group A."""

import argparse
import hashlib
import itertools
import json
from pathlib import Path

import numpy as np
from audit_endurance import audit
from lite_gains import GAINS

from humanoid_pc import portable_walk as walk
from humanoid_pc import walk_suite as suite
from humanoid_pc.run_diff import _pair
from humanoid_pc.sweep import digest
from humanoid_pc.topology import TopologyRobot


def verify_short(path, row):
    with path.open() as stream:
        if stream.readline().strip().split(",") != suite.FIELDS:
            raise ValueError(f"Unexpected columns in {path}")
        data = np.loadtxt(stream, delimiter=",", ndmin=2)
    case = suite.CASES[row["case"]]
    if data.shape != (row["samples"], len(suite.FIELDS)) or not np.isfinite(data).all():
        raise ValueError(f"Invalid samples in {path}")
    if len(data) < suite.TICKS and not row["stop_reason"]:
        raise ValueError(f"Missing stop reason in {path}")
    pulse = (np.arange(len(data)) >= suite.PUSH_START) & (
        np.arange(len(data)) < suite.PUSH_START + suite.PUSH_TICKS
    )
    np.testing.assert_allclose(data[:, 16], pulse * case.push_bw * row["weight_n"])
    metrics = suite.summarize(
        data,
        row["height_m"],
        row["weight_n"],
        row["joint_count"],
        case,
        row["stop_reason"],
    )
    if json.loads(json.dumps(metrics)) != {key: row[key] for key in metrics}:
        raise ValueError(f"Summary mismatch in {path}")
    return hashlib.sha256(path.read_bytes()).hexdigest()


def verify_telemetry(folder, row, limits):
    path = folder / "diagnostics.csv"
    info = row["diagnostics"]
    with path.open("rb") as stream:
        if hashlib.file_digest(stream, "sha256").hexdigest() != info["sha256"]:
            raise ValueError(f"Digest mismatch in {path}")
    names = row["joint_names"]
    delay = suite.CASES[row["case"]].delay_ticks if "case" in row else 0
    with path.open() as stream:
        header = stream.readline().strip().split(",")
        if header[13:] != [
            f"{name}.{field}"
            for field in ("error_rad", "command_nm", "dispatched_nm")
            for name in names
        ]:
            raise ValueError(f"Unexpected torque fields in {path}")
        values = np.loadtxt(
            stream, delimiter=",", usecols=[0, 8, 11, *range(13, len(header))], ndmin=2
        )
    if len(values) != row["samples"] or not np.isfinite(values).all():
        raise ValueError(f"Invalid diagnostics in {path}")
    np.testing.assert_allclose(
        values[:, 0], (np.arange(len(values)) + 1) * 0.002, rtol=0, atol=1e-7
    )
    error, raw, sent = np.split(values[:, 3:], 3, axis=1)
    clipped = np.clip(raw, -limits, limits)
    expected = np.zeros_like(clipped)
    expected[delay:] = clipped[: len(clipped) - delay]
    if row.get("delay_fill") == "first_command":
        expected[:delay] = clipped[0]
    np.testing.assert_array_equal(sent, expected)
    np.testing.assert_array_equal(values[:, 1], (clipped != raw).mean(axis=1))
    np.testing.assert_array_equal(values[:, 2], np.abs(error).max(axis=1))
    np.testing.assert_allclose(info["saturation_fraction"], values[:, 1].mean())
    if "case" in row:
        np.testing.assert_allclose(
            row["tracking_rmse_rad"], np.sqrt(np.square(error).mean())
        )
        np.testing.assert_allclose(row["foot_slip_m"], info["foot_slip_m"])
    first = info["first_failure"]
    if first is not None:
        np.testing.assert_allclose(first["time_s"], row["first_failure_s"], atol=1e-7)
        tick = round(first["time_s"] / 0.002) - 1
        if first["worst_joint"] != names[np.argmax(np.abs(error[tick]))]:
            raise ValueError(f"Unexpected joint in {path}")


def verify(root):
    source, original = walk.load_profile("berkeley-lite")
    with TopologyRobot(source, feet=original["feet"]) as robot:
        limits = robot.limits
        model = robot.metadata()
    result = {}
    for protocol, groups, cases in [
        ("short", GAINS, suite.CASES),
        ("endurance", GAINS, ["endurance"]),
        ("prefill", ["A", "D"], ["delay-2ms", "delay-6ms"]),
        ("predictive", ["A", "D"], ["delay-2ms", "delay-6ms"]),
    ]:
        batch = json.loads((root / protocol / "matrix.json").read_text())
        # Editable installs may retain old distribution metadata. Preserve it
        # and check actual simulator versions, model and loaded source separately.
        environment = batch["environment"]
        reference = result.get("short", batch)["environment"]
        if any(
            environment[key] != reference[key]
            for key in ("python", "system", "architecture", "mujoco", "numpy")
        ):
            raise ValueError("Mismatched environments")
        for field, module in (("controller_sha256", walk), ("fixture_sha256", suite)):
            if field in batch and batch[field] != digest(module):
                raise ValueError(f"Unexpected source for {field}")
        if batch.get(
            "asset_sha256", suite.signature("berkeley-lite")
        ) != suite.signature("berkeley-lite"):
            raise ValueError("Unexpected Lite assets")
        trials = batch["trials"]
        keys = [(r["group"], r["backend"], r.get("case", "endurance")) for r in trials]
        if keys != list(itertools.product(groups, suite.BACKENDS, cases)):
            raise ValueError(f"Incomplete {protocol} matrix")
        for key, entry in zip(keys, trials, strict=True):
            group, backend, case = key
            folder = root / protocol / group / backend / case
            row = json.loads((folder / "summary.json").read_text())
            if dict(row, group=group) != entry or any(
                row[k] != v for k, v in model.items()
            ):
                raise ValueError(f"Unexpected trial in {folder}")
            kp, kd = GAINS[group]
            if row["profile"] != dict(original, kp=kp, kd=kd):
                raise ValueError(f"Unexpected gains in {folder}")
            if protocol == "endurance":
                if row["requested_steps"] != 50 or row["heading_gain"] != 0:
                    raise ValueError("Unexpected endurance settings")
                trace_hash = audit(folder / "trace.csv", row)
            else:
                fill = "first_command" if protocol == "prefill" else "zero_torque"
                if row["delay_fill"] != fill:
                    raise ValueError("Unexpected delay setup")
                trace_hash = verify_short(folder / "trace.csv", row)
            verify_telemetry(folder, row, limits)
            entry["trace_sha256"] = trace_hash
            print(protocol, *key, "verified", flush=True)
        result[protocol] = batch
    baseline = {
        (r["backend"], r["case"]): r
        for r in result["short"]["trials"]
        if r["group"] == "A"
    }
    for row in result["short"]["trials"]:
        before = baseline[row["backend"], row["case"]]
        diff = _pair(dict(before, model="berkeley-lite"), row)
        row["comparison"] = diff["verdict"]
        row["regressed"] = diff["regressed"]
        row["improved"] = diff["improved"]
    controls = {
        (r["group"], r["backend"], r["case"]): r for r in result["short"]["trials"]
    }
    for protocol in ("prefill", "predictive"):
        for row in result[protocol]["trials"]:
            before = controls[row["group"], row["backend"], row["case"]]
            diff = _pair(dict(before, model="berkeley-lite"), row)
            row["comparison"] = diff["verdict"]
            row["regressed"] = diff["regressed"]
            row["improved"] = diff["improved"]
    return result


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("root", type=Path)
    args = parser.parse_args()
    suite.write_json(args.root / "audited.json", verify(args.root))
