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
