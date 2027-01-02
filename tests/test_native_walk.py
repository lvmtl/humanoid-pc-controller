"""Run the native loop against the installed reference and independent scorer."""

import hashlib
import json
import runpy
from pathlib import Path

import mujoco as mj
import numpy as np
import pytest

from humanoid_pc import portable_walk as walk

ROOT = Path(__file__).resolve().parents[1]


@pytest.mark.parametrize(
    "backend,extras",
    [
        ("virtual_can", {}),
        ("mujoco", {"diagnostics": True}),
        ("mujoco", {"heading_gain": 0.4}),
    ],
)
def test_fast_rejects_incompatible_options_before_output(tmp_path, backend, extras):
    with pytest.raises(ValueError, match="Fast mode"):
        walk.run("op3", backend, tmp_path, fast=True, **extras)
    assert not list(tmp_path.iterdir())


@pytest.mark.skipif(
    mj.__version__ != "4.2.0", reason="Native kernel targets MuJoCo 4.2.0"
)
@pytest.mark.parametrize("profile", ["op3", "berkeley-lite-endurance"])
def test_native_trajectory(tmp_path, monkeypatch, profile):
    pytest.importorskip("humanoid_pc._fast")
    digest = hashlib.sha256()
    apply = walk.Walker.apply

    def capture(self, cmd):
        digest.update(cmd.astype("<f8", copy=False).tobytes())
        apply(self, cmd)

    monkeypatch.setattr(walk.Walker, "apply", capture)
    ref = walk.run(profile, "mujoco", tmp_path / "ref", steps=2)
    candidate = walk.run(profile, "mujoco", tmp_path / "cpp", steps=2, fast=True)
    assert (
        candidate["kernel"] == "cpp"
        and candidate["torque_sha256"] == digest.hexdigest()
    )
    for field in (
        "steps",
        "checks",
        "samples",
        "stop_reason",
        "passed",
        "contact",
        "timestep_s",
        "distance_m",
    ):
        assert candidate[field] == ref[field]

    def trace(folder):
        return np.loadtxt(tmp_path / folder / "trace.csv", delimiter=",", skiprows=1)

    a, b = trace("ref"), trace("cpp")
    np.testing.assert_array_equal(a[:, :9], b[:, :9])
    np.testing.assert_array_equal(a[:, 11], b[:, 11])
    # BLAS norms and vector acos may round differently from scalar operations.
    np.testing.assert_allclose(a[:, 9:11], b[:, 9:11], rtol=1e-14, atol=1e-15)
    audit = runpy.run_path(str(ROOT / "examples" / "audit_endurance.py"))["audit"]
    audit(
        tmp_path / "cpp" / "trace.csv",
        json.loads((tmp_path / "cpp" / "summary.json").read_text()),
    )
