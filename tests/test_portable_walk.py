import json

import pytest

from humanoid_pc.portable_walk import run


@pytest.mark.parametrize("model", ["op3", "berkeley-lite"])
@pytest.mark.parametrize("backend", ["mujoco", "virtual_can"])
def test_walking(tmp_path, model, backend):
    report = run(model, backend, tmp_path)
    assert report["passed"], report
    assert report["samples"] == 12500
    assert report["multiccd"] is False
    assert [step[1] for step in report["steps"]] == [0, 1, 0, 1]
    assert json.loads((tmp_path / "summary.json").read_text())["passed"]
    assert (tmp_path / "trace.csv").exists()


def test_bad_gain(tmp_path):
    profile = tmp_path / "bad.yaml"
    profile.write_text("model: op3\nfeet: []\nseed: {}\nkp: -1\n")
    with pytest.raises(ValueError, match="gain"):
        run(profile, "mujoco", tmp_path)


def test_endurance_schedule():
    import numpy as np

    from humanoid_pc.portable_walk import schedule

    for steps in (2, 4, 50, 100):
        for k in range(steps):
            shift, advance, lift = schedule(4.8 + k * 4.5, 1.0, steps=steps)
            assert shift == (-1) ** k
            assert lift[k % 2] == pytest.approx(0.035)
            assert lift[1 - k % 2] == 0
        shift, advance, lift = schedule(7 + steps * 4.5, 1.0, steps=steps)
        assert shift == 0
        np.testing.assert_allclose(advance, 0.028 * (steps - 1))
        np.testing.assert_allclose(lift, 0)


@pytest.mark.parametrize("steps", [0, 3, 102])
def test_invalid_horizon(tmp_path, steps):
    with pytest.raises(ValueError, match="even integer"):
        run("op3", "mujoco", tmp_path, steps=steps)


def test_heading_gain_bounds(tmp_path):
    with pytest.raises(ValueError, match="heading gain"):
        run("op3", "mujoco", tmp_path, heading_gain=float("nan"))


def test_endurance_profile_preserves_model_and_joint_seeds():
    from humanoid_pc.portable_walk import load_profile

    source, baseline = load_profile("berkeley-lite")
    tuned_source, tuned = load_profile("berkeley-lite-endurance")
    assert source == tuned_source
    assert tuned == {**baseline, "kp": 4.0, "kd": 0.25}
