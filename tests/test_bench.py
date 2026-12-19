import json
import socket
import struct
import sys
from dataclasses import replace
from unittest.mock import Mock

import pytest

from humanoid_pc.__main__ import main
from humanoid_pc.bench.bus import Frame, SocketCAN, VirtualBus
from humanoid_pc.bench.damiao import Damiao, Profile
from humanoid_pc.bench.emulator import MotorEmulator
from humanoid_pc.bench.tools import Calibration, calibrate

P = Profile.load()


def test_vectors():
    host, peer = VirtualBus.pair()
    m = Damiao(host, P)
    m.enable()
    assert peer.recv(0.1) == Frame(1, bytes.fromhex("ff ff ff ff ff ff ff fc"))
    m.command(0, 0, 0, 0, 0)
    assert peer.recv(0.1) == Frame(1, bytes.fromhex("7f ff 7f f0 00 00 07 ff"))
    m.command(-12.5, 30, 0, 5, -10)
    assert peer.recv(0.1) == Frame(1, bytes.fromhex("00 00 ff f0 00 ff f0 00"))
    m.disable()
    assert peer.recv(0.1) == Frame(1, bytes.fromhex("ff ff ff ff ff ff ff fd"))
    peer.send(Frame(3, b""))
    peer.send(Frame(17, bytes.fromhex("12 00 00 ff f0 00 1a 22")))
    peer.send(Frame(17, bytes.fromhex("11 00 00 ff f0 00 1a 22")))
    f = m.read()
    assert (f.status, f.position, f.velocity, f.torque, f.mos_c, f.winding_c) == (
        1,
        -12.5,
        30,
        -10,
        26,
        34,
    )


@pytest.mark.parametrize(
    "cmd",
    [
        (13, 0, 0, 0, 0),
        (0, 0, 501, 0, 0),
        (0, float("nan"), 0, 0, 0),
        (12.5, 30, 500, 5, 10),
    ],
)
def test_bad_command_never_sent(cmd):
    host, peer = VirtualBus.pair()
    with pytest.raises(ValueError):
        Damiao(host, P).command(*cmd)
    with pytest.raises(TimeoutError):
        peer.recv(0.002)


@pytest.mark.parametrize(
    "change",
    [
        {"direction": True},
        {"p_max": float("inf")},
        {"motor_id": 16},
        {"feedback_id": 1},
        {"model": "other"},
    ],
)
def test_bad_config(change):
    with pytest.raises(ValueError):
        replace(P, **change)


def test_frame_errors():
    with pytest.raises(ValueError):
        Frame.unpack(bytes(15))
    with pytest.raises(ValueError):
        Frame.unpack(struct.pack("=IB3x8s", 1, 9, b""))
    with pytest.raises(ValueError):
        Frame(0x800, b"")
    host, peer = VirtualBus.pair()
    peer.send(Frame(17, b"bad"))
    with pytest.raises(ValueError):
        Damiao(host, P).read()


def test_socketcan_abi(monkeypatch):
    sock = Mock()
    for name in ["AF_CAN", "CAN_RAW"]:
        monkeypatch.setattr(socket, name, 42, raising=False)
    monkeypatch.setattr(socket, "socket", lambda *args: sock)
    good = struct.pack("=IB3x8s", 17, 3, b"abc")
    sock.recv.side_effect = [
        struct.pack("=IB3x8s", flag | 17, 0, b"")
        for flag in [1 << 31, 1 << 30, 1 << 29]
    ] + [good]
    with SocketCAN("test0") as bus:
        sock.bind.assert_called_once_with(("test0",))
        assert bus.recv(0.1) == Frame(17, b"abc")
        with pytest.raises(PermissionError):
            bus.send(Frame(17, b"abc"))
        sock.send.assert_not_called()
    sock.close.assert_called_once()
    with SocketCAN("test0", allow_tx=True) as bus:
        sock.send.return_value = 16
        bus.send(Frame(17, b"abc"))
        sock.send.assert_called_once_with(good)


def test_offset(tmp_path):
    p = replace(P, direction=-1)
    host, peer = VirtualBus.pair()
    sim = MotorEmulator(peer, p)
    motor = Damiao(host, p)
    c = calibrate(motor, "virtual", emit=lambda i: sim.publish())
    assert c.zero_rad == pytest.approx(0.35, abs=0.0004)
    path = tmp_path / "cal.json"
    c.save(path)
    with pytest.raises(FileExistsError):
        c.save(path)
    for other, src in [(P, "virtual"), (p, "socketcan/can0")]:
        with pytest.raises(ValueError):
            Calibration.load(path, other, src)
    assert Calibration.load(path, p, "virtual").position(
        c.zero_rad + 0.5
    ) == pytest.approx(-0.5)
    sim.status = 1
    with pytest.raises(RuntimeError):
        calibrate(motor, "virtual", emit=lambda i: sim.publish())


@pytest.mark.parametrize("problem", ["timeout", "moving", "drift", "overcurrent"])
def test_no_calibration_on_error(problem, tmp_path, monkeypatch, capsys):
    path = tmp_path / "fail.json"
    monkeypatch.setattr(
        sys,
        "argv",
        [
            "hpc",
            "can",
            "calibrate",
            "--out",
            str(path),
            "--inject",
            problem,
            "--timeout",
            ".02",
        ],
    )
    with pytest.raises(SystemExit) as err:
        main()
    assert err.value.code == 1 and not path.exists()
    assert not json.loads(capsys.readouterr().err)["ok"]


def test_cli(tmp_path, monkeypatch, capsys):
    path = str(tmp_path / "test.json")

    def call(*args):
        monkeypatch.setattr(sys, "argv", ["hpc", "can", *args])
        main()
        return json.loads(capsys.readouterr().out)

    assert call("demo")["disabled"]
    assert call("calibrate", "--out", path)["ok"]
    assert call("doctor", "--calibration", path)["joint_rad"] == 0


def test_link_info(tmp_path):
    from humanoid_pc.bench.bus import _link_info

    dev = tmp_path / "vcan0"
    (dev / "statistics").mkdir(parents=True)
    (dev / "type").write_text("280")
    (dev / "flags").write_text("0x0")
    with pytest.raises(OSError, match="down"):
        _link_info("vcan0", tmp_path)
    (dev / "flags").write_text("0x1")
    (dev / "operstate").write_text("unknown")
    for key in ["rx_packets", "rx_errors", "rx_dropped", "tx_errors"]:
        (dev / "statistics" / key).write_text("45")
    assert _link_info("vcan0", tmp_path)["rx_packets"] == 45


@pytest.mark.parametrize("action", ["doctor", "calibrate"])
def test_socket_cli_listens_only(monkeypatch, tmp_path, capsys, action):
    from humanoid_pc.bench import cli

    bus = Mock()
    bus.recv.return_value = Frame(17, bytes.fromhex("01 7f ff 7f f7 ff 1e 1c"))
    from contextlib import nullcontext

    factory = Mock(return_value=nullcontext(bus))
    monkeypatch.setattr(cli, "SocketCAN", factory)
    monkeypatch.setattr(cli, "link_info", lambda name: {"interface": name})
    args = ["hpc", "can", action, "--bus", "socketcan", "--channel", "test0"]
    if action == "calibrate":
        args.extend(["--out", str(tmp_path / "result.json")])
    monkeypatch.setattr(sys, "argv", args)
    main()
    assert json.loads(capsys.readouterr().out)["ok"]
    factory.assert_called_once_with("test0")
    bus.send.assert_not_called()
    assert bus.recv.call_count == 25
