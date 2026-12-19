import threading

import numpy as np
import pytest
import yaml

from humanoid_pc import Robot
from humanoid_pc.bench.bus import Frame, VirtualBus
from humanoid_pc.demo import march
from humanoid_pc.virtual_can import DEFAULT_MAP


def test_synchronized_cycle():
    errors = []
    with Robot() as direct, Robot(backend="virtual_can") as virtual:
        assert direct.names == virtual.names
        assert virtual.manager.phase == "ready"
        assert all(
            abs(d.zero.zero_rad - d.offset) < 0.0004
            for d in virtual.manager.drives.values()
        )
        for i in range(1, 1001):
            target = march(i * virtual.dt)
            a = direct.step(target)
            b = virtual.step(dict(reversed(target.items())))
            assert a.time == b.time == i * virtual.dt
            assert a.imu == b.imu
            errors.append([a.position[n] - b.position[n] for n in virtual.names])
        assert 0.0001 < np.max(np.abs(errors)) < 0.003
        assert virtual.get_state().imu.acceleration == pytest.approx([0, 0, 9.81])
        assert virtual.get_state().imu.angular_velocity == (0.0, 0.0, 0.0)
        assert virtual.manager.phase == "running"
    diag = virtual.manager.diagnostics()
    assert diag["phase"] == "closed" and diag["ticks"] == 1000
    assert len(diag["buses"]) == 4
    assert all(b == {"tx": 3006, "rx": 3000} for b in diag["buses"].values())
    assert all(not d["enabled"] for d in diag["joints"].values())
    with pytest.raises(RuntimeError, match="closed"):
        virtual.step(target)


@pytest.mark.parametrize(
    "fault,match",
    [("drop", "timeout"), ("duplicate", "duplicate"), ("overcurrent", "overcurrent")],
)
@pytest.mark.parametrize("joint", ["left_shoulder", "right_ankle"])
def test_incomplete_batch_never_published(joint, fault, match):
    r = Robot(backend="virtual_can")
    state = r.step(march(0.1))
    r.manager.inject(joint, fault)
    with pytest.raises(RuntimeError, match=match):
        r.step(march(0.102))
    after = r.get_state()
    assert after.time == state.time and after.position == state.position
    assert after.velocity == state.velocity and after.imu == state.imu
    assert not any(after.torque.values())
    assert not np.any(r.simulation.data.ctrl)
    assert r.fault and r.manager.phase == "fault"
    assert all(d.status == 0 and d.torque == 0 for d in r.manager.drives.values())
    with pytest.raises(RuntimeError, match="latched"):
        r.step(march(0.104))
    r.close()
    assert r.manager.phase == "fault"


def test_torque_must_travel_over_wire(monkeypatch):
    with Robot(backend="virtual_can") as r:
        host = r.manager.networks["limb0"].host
        send = host.send

        def rewrite(frame):
            if frame.id == 1 and frame.data[:7] != b"\xff" * 7:
                frame = Frame(1, bytes.fromhex("7f ff 7f f0 00 00 00 00"))
            send(frame)

        monkeypatch.setattr(host, "send", rewrite)
        s = r.step(dict(march(0), left_shoulder=1.0))
        assert s.torque["left_shoulder"] == 10
        assert r.simulation.data.actuator("left_shoulder").ctrl[0] == -10
        assert r.manager.saturations == 1


def test_feedback_must_travel_over_wire(monkeypatch):
    with Robot(backend="virtual_can") as r:
        peer = r.manager.networks["limb0"].peer
        send = peer.send

        def rewrite(frame):
            if frame.id == 17:
                frame = Frame(
                    17, frame.data[:1] + bytes.fromhex("80 00") + frame.data[3:]
                )
            send(frame)

        monkeypatch.setattr(peer, "send", rewrite)
        state = r.step(march(0))
        assert state.position["left_shoulder"] == pytest.approx(-0.025, abs=0.0005)
        assert abs(r.simulation.q[0]) < 0.001


def test_bad_targets_do_not_transmit(monkeypatch):
    r = Robot(backend="virtual_can")

    def unexpected(*args):
        pytest.fail("unexpected transmission")

    monkeypatch.setattr(VirtualBus, "send", unexpected)
    for bad in [
        {},
        dict(march(0), left_elbow=3),
        dict(march(0), right_ankle=float("nan")),
    ]:
        with pytest.raises(ValueError):
            r.step(bad)
    assert r.manager.phase == "ready"


@pytest.mark.parametrize(
    "key,value",
    [
        ("direction", 0),
        ("motor_id", 2),
        ("feedback_id", 3),
        ("encoder_bias", 13),
        ("bus", ""),
    ],
)
def test_bad_route(tmp_path, key, value):
    routes = yaml.safe_load(DEFAULT_MAP.read_text())
    routes["left_shoulder"][key] = value
    path = tmp_path / "routes.yaml"
    path.write_text(yaml.safe_dump(routes))
    with pytest.raises(ValueError):
        Robot(backend="virtual_can", can_map=path)


def test_native_pacing_and_policy_failure():
    thread = threading.get_ident()

    def policy(state):
        assert threading.get_ident() != thread
        return march(state.time + 0.002)

    r = Robot(backend="virtual_can")
    stats = r.run_periodic(policy, 8)
    assert stats["steps"] == 8 and stats["max_callback_us"] > 0
    assert r.get_state().time == 0.016
    with pytest.raises(ValueError):
        r.run_periodic(lambda state: {}, 1)
    assert r.closed and r.manager.phase == "closed"


def test_report(tmp_path):
    from humanoid_pc.compare import compare

    stats = compare(0.2, tmp_path)
    assert len(stats["per_joint_max_rad"]) == 12
    assert stats["can"]["phase"] == "closed"
    assert stats["steps"] == 100
    html = (tmp_path / "index.html").read_text(encoding="utf8")
    assert "__DATA__" not in html and "left_knee" in html
    assert (tmp_path / "summary.json").is_file()


def test_single_bus_with_unique_addresses(tmp_path):
    routes = yaml.safe_load(DEFAULT_MAP.read_text())
    for i, route in enumerate(routes.values(), 1):
        route.update(bus="shared", motor_id=i, feedback_id=16 + i)
    path = tmp_path / "routes.yaml"
    path.write_text(yaml.safe_dump(routes))
    with Robot(backend="virtual_can", can_map=path) as r:
        for i in range(10):
            r.step(march(i * r.dt))
    assert r.manager.diagnostics()["buses"] == {"shared": {"tx": 144, "rx": 120}}


def test_missing_route(tmp_path):
    routes = yaml.safe_load(DEFAULT_MAP.read_text())
    routes.pop("left_ankle")
    path = tmp_path / "routes.yaml"
    path.write_text(yaml.safe_dump(routes))
    with pytest.raises(ValueError, match="every joint"):
        Robot(backend="virtual_can", can_map=path)
