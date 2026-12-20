import json
from pathlib import Path

import pytest
import yaml

from humanoid_pc.benchmark import run
from humanoid_pc.models import REGISTRY, load_adapter


def test_registry_and_model_aliases():
    finch, sparrow = map(load_adapter, REGISTRY)
    assert finch.scale == 1 and sparrow.scale == 0.9
    assert finch.mass > sparrow.mass
    assert finch.metadata()["model_sha256"] != sparrow.metadata()["model_sha256"]
    assert "sparrow_left_hip" not in sparrow.xml


def test_invalid_model(tmp_path):
    path = REGISTRY["sparrow"]
    descriptor = yaml.safe_load(path.read_text())
    descriptor["mjcf"] = str(path.parent / descriptor["mjcf"])
    descriptor["aliases"]["unknown_joint"] = "left_hip"
    invalid = tmp_path / "invalid.yaml"
    invalid.write_text(yaml.safe_dump(descriptor))
    with pytest.raises(ValueError, match="alias"):
        load_adapter(invalid)


@pytest.mark.parametrize("backend", ["mujoco", "virtual_can"])
def test_benchmark_matrix(tmp_path, backend):
    report = run(["finch", "sparrow"], [backend], tmp_path)
    assert report["passed"], report["trials"]
    assert len(report["trials"]) == 4
    for result in report["trials"]:
        assert result["passed"] and result["samples"] > 0
        if result["task"] == "walk":
            assert result["measured_steps"] == 7
            assert result["endpoint_error_normalized_m"] < 0.005
    assert json.loads((tmp_path / "benchmark.json").read_text()) == report
    assert len(list(Path(tmp_path).glob("*/trace.csv"))) == 4
