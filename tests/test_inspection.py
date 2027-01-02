"""Hardware-free inspection, repair and portability checks."""

import json
import subprocess
import sys
from pathlib import Path

import pytest
import yaml

from humanoid_pc.inspection import inspect_model
from humanoid_pc.portable_walk import load_profile
from humanoid_pc.topology import MODELS, TopologyRobot

EXAMPLE = Path(__file__).resolve().parents[1] / "examples" / "broken-foot.yaml"
LEFT = "l_ank_roll_link"
RIGHT = "r_ank_roll_link"
SMALL = """
<mujoco>
  <compiler angle="radian"/>
  <worldbody>
    <body name="base" pos="0 0 1">
      <geom size=".05"/>
      <body name="left" pos="0 .1 -.4">
        <joint name="left_knee" range="0 2" axis="0 1 0"/>
        <geom size=".05"/>
      </body>
      <body name="right" pos="0 -.1 -.4">
        <joint name="right_knee" range="-2 0" axis="0 1 0"/>
        <geom name="sole" size=".05"/>
      </body>
    </body>
  </worldbody>
</mujoco>"""


def cli(cwd, *args):
    return subprocess.run(
        [sys.executable, "-m", "humanoid_pc", *args],
        cwd=cwd,
        check=False,
        capture_output=True,
        text=True,
    )


def finding(result, code, status="FAIL"):
    assert result["passed"] == (status in {"PASS", "WARN"}), result
    matches = [
        entry
        for entry in result["checks"]
        if entry["code"] == code and entry["status"] == status
    ]
    assert matches, result["checks"]
    if status != "PASS":
        assert matches[0]["fix"]
    return matches[0]


@pytest.mark.parametrize("model", list(MODELS))
@pytest.mark.parametrize("backend", ["mujoco", "virtual_can"])
def test_packaged_models(tmp_path, model, backend):
    profile = tmp_path / "my-model.yaml"
    result = inspect_model(model, backend=backend, write_profile=profile)
    finding(result, "BASE_POSE", "PASS")
    if backend == "virtual_can":
        finding(result, "VIRTUAL_CAN", "PASS")
    assert len(result["joints"]) == result["model"]["joint_count"]
    assert len(result["leg_chains"]) == 2
    assert load_profile(profile) == load_profile(model)
    assert inspect_model(profile=profile, backend=backend)["passed"]
    assert json.loads(json.dumps(result, allow_nan=False)) == result


def test_raw_urdf_relative_profile(tmp_path, monkeypatch):
    path = tmp_path / "robot files" / "custom.urdf"
    path.parent.mkdir()
    path.write_bytes(MODELS["berkeley-lite"].read_bytes())
    path.chmod(0o444)
    target = tmp_path / "profiles" / "lite.yaml"
    report = inspect_model(path, write_profile=target)
    finding(report, "FEET_INFERRED", "WARN")
    source, config = load_profile(target)
    assert not Path(config["model"]).is_absolute() and source.resolve() == path
    assert config["seed"] == load_profile("berkeley-lite")[1]["seed"]
    assert config["feet"] == ["left_foot", "right_foot"]
    assert len(report["leg_chains"]["left_foot"]) == 7
    monkeypatch.chdir(path.parent)
    assert inspect_model(profile=target)["passed"]
    assert path.read_bytes() == MODELS["berkeley-lite"].read_bytes()


def test_raw_mjcf_seeds_and_no_overwrite(tmp_path):
    path = tmp_path / "input.xml"
    path.write_text(SMALL)
    target = tmp_path / "new.yaml"
    result = inspect_model(path, write_profile=target)
    assert result["passed"], result
    assert load_profile(target)[1]["seed"] == {"left_knee": 0.25, "right_knee": -0.25}
    target.write_text("user data")
    finding(inspect_model(path, write_profile=target), "PROFILE_EXISTS")
    assert target.read_text() == "user data"


@pytest.mark.parametrize(
    "before,after,code,location",
    [
        ('range="0 2"', 'range="2 0"', "JOINT_RANGE", "left_knee"),
        ('range="0 2"', 'type="slide"', "JOINT_TYPE", "left_knee"),
        ('name="sole"', 'contype="0" conaffinity="0"', "SOLE_MISSING", "right"),
        (
            'name="sole" size=".05"',
            'type="capsule" size=".05 .1"',
            "SOLE_SHAPE",
            "right",
        ),
        (
            "<worldbody>",
            '<asset><mesh file="missing.stl"/></asset><worldbody>',
            "ASSET",
            "missing.stl",
        ),
        ("</mujoco>", "", "XML", "line"),
    ],
)
def test_bad_mjcf(tmp_path, before, after, code, location):
    model = tmp_path / "fault.xml"
    model.write_text(SMALL.replace(before, after))
    result = inspect_model(model, feet=["left", "right"], support=True, walk=True)
    assert location in finding(result, code)["message"]
    finding(result, "SUPPORT", "BLOCKED")
    finding(result, "WALK", "BLOCKED")
    assert str(tmp_path) not in json.dumps(result)


@pytest.mark.parametrize(
    "element,code",
    [
        ('<mimic joint="b"/>', "MIMIC"),
        ('<limit effort="-1"/>', "EFFORT"),
        ('<limit lower="2" upper="0"/>', "JOINT_RANGE"),
        ('<limit lower="nan" upper="2"/>', "JOINT_RANGE"),
    ],
)
def test_bad_urdf(tmp_path, element, code):
    model = tmp_path / "invalid.urdf"
    model.write_text(
        f'<robot><joint name="toe" type="revolute">{element}</joint></robot>'
    )
    assert "toe" in finding(inspect_model(model), code)["message"]


def test_ambiguous_feet_are_left_unresolved(tmp_path):
    path = tmp_path / "model.xml"
    path.write_text(SMALL.replace('name="sole"', 'contype="0" conaffinity="0"'))
    profile = tmp_path / "draft.yaml"
    result = inspect_model(path, write_profile=profile)
    finding(result, "FEET_AMBIGUOUS", "BLOCKED")
    assert result["foot_candidates"] == ["left"]
    assert yaml.safe_load(profile.read_text())["feet"] == [None, None]


@pytest.mark.parametrize(
    "override,code",
    [
        ({"feet": [LEFT, LEFT]}, "FEET_PAIR"),
        ({"feet": [RIGHT, LEFT]}, "FOOT_ORDER"),
        ({"feet": [LEFT, "typo"]}, "FOOT_UNKNOWN"),
        ({"seed": {"head_pan": 0.25}}, "SEED_JOINT"),
        ({"seed": {"l_knee": 20}}, "SEED_RANGE"),
        ({"seed": {"r_knee": float("nan")}}, "SEED_RANGE"),
        ({"kp": -1}, "PROFILE"),
    ],
)
def test_bad_profile(tmp_path, override, code):
    path = tmp_path / "profile.yaml"
    path.write_text(yaml.safe_dump(load_profile("op3")[1] | override))
    finding(inspect_model(profile=path), code)


def test_encoder_overflow_preserves_direct_result(tmp_path):
    path = tmp_path / "profile.yaml"
    path.write_text(yaml.safe_dump(load_profile("op3")[1] | {"torque_limit": 60}))
    direct = inspect_model(profile=path)
    finding(direct, "ENCODER_RANGE", "WARN")
    result = inspect_model(profile=path, backend="virtual_can", walk=True)
    finding(result, "ENCODER_RANGE")
    finding(result, "WALK", "BLOCKED")
    assert result["joints"]["l_knee"]["ratio"] == 6
    assert result["joints"]["l_knee"]["encoder_rad"][1] > 12.5
    with pytest.raises(ValueError, match="encoder"):
        TopologyRobot("op3", torque_limit=60, backend="virtual_can")


def test_repair_from_another_directory(tmp_path):
    broken = cli(tmp_path, "inspect", "--profile", EXAMPLE, "--walk")
    assert broken.returncode == 1, broken
    out = tmp_path / "runs" / "inspect"
    result = json.loads((out / "report.json").read_text())
    assert result["schema"] == "inspection-v1"
    assert RIGHT in finding(result, "FOOT_UNKNOWN")["fix"]
    assert "FOOT_UNKNOWN" in (out / "report.md").read_text()
    assert not (out / "walk").exists()
    repaired = cli(
        tmp_path,
        "inspect",
        "--profile",
        EXAMPLE,
        "--feet",
        LEFT,
        RIGHT,
        "--write-profile",
        "fixed.yaml",
        "--support",
    )
    assert repaired.returncode == 0, repaired
    assert load_profile(tmp_path / "fixed.yaml") == load_profile("op3")
    assert (out / "support" / "trace.csv").is_file()
    assert cli(tmp_path, "inspect").returncode == 2


def test_file_and_yaml_errors(tmp_path):
    path = tmp_path / "input.yaml"
    finding(inspect_model(profile=path), "FILE")
    for text in ["model: [", "model: op3\nmodel: op3"]:
        path.write_text(text)
        finding(inspect_model(profile=path), "PROFILE")


def test_demo_entry_point(tmp_path):
    result = cli(tmp_path, "demo", "--seconds", "0.1")
    assert result.returncode == 0, result
    assert (tmp_path / "runs/finch/trace.csv").is_file()


def test_overlap_warning_identifies_each_body_pair_once():
    result = inspect_model("berkeley-lite")
    contacts = [c for c in result["checks"] if c["code"] == "INITIAL_CONTACT"]
    assert result["passed"] and len(contacts) == 2
    for side in ("left", "right"):
        assert any(
            "pelvis" in c["message"]
            and f"{side}_hip_roll" in c["message"]
            and "mm" in c["message"]
            and c["status"] == "WARN"
            for c in contacts
        )


def test_unsupported_lower_feet_do_not_select_upper_legs(tmp_path):
    path = tmp_path / "capsules.xml"
    source = SMALL
    for side in ("left", "right"):
        upper = f'<joint name="{side}_knee"'
        start = source.index("<geom", source.index(upper))
        end = source.index("/>", start) + 2
        source = (
            source[:end]
            + f"""
        <body name="{side}_ankle" pos="0 0 -.2">
          <joint name="{side}_ankle_joint" type="hinge"/>
          <geom type="capsule" size=".03 .06"/>
        </body>"""
            + source[end:]
        )
    path.write_text(source)
    report = inspect_model(path)
    assert report["foot_candidates"] == ["left_ankle", "right_ankle"]
    finding(report, "SOLE_SHAPE")


def test_auto_validates_before_publishing(tmp_path):
    target = tmp_path / "verified.yaml"
    result = inspect_model("op3", auto=True, write_profile=target, out=tmp_path)
    assert result["passed"] and result["adaptation"]["method"] == "catalog"
    assert result["requested"] == {"support": True, "walk": True}
    assert load_profile(target) == load_profile("op3")
    original = target.read_bytes()
    with pytest.raises(ValueError, match="new"):
        inspect_model("op3", auto=True, write_profile=target, out=tmp_path)
    assert target.read_bytes() == original


def test_auto_rejects_ambiguous_model_without_draft(tmp_path):
    source = tmp_path / "bad.xml"
    source.write_text("<mujoco><worldbody><body name='base'/></worldbody></mujoco>")
    target = tmp_path / "profile.yaml"
    result = inspect_model(source, auto=True, write_profile=target, out=tmp_path)
    assert not result["passed"] and not target.exists()
    assert result["adaptation"]["method"] == "inference"


def test_auto_unknown_model_uses_geometry(tmp_path):
    from humanoid_pc.topology import MODELS

    source = tmp_path / "renamed.urdf"
    source.write_bytes(MODELS["berkeley-lite"].read_bytes() + b"\n")
    target = tmp_path / "profile.yaml"
    result = inspect_model(source, auto=True, write_profile=target, out=tmp_path)
    assert result["adaptation"]["method"] == "inference"
    assert result["passed"] and load_profile(target)[0] == source
