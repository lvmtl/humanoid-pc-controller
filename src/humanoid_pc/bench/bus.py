"""Classic CAN, standard data frames only."""

import math
import socket
import struct
from dataclasses import dataclass
from pathlib import Path
from queue import Empty, Queue
from time import monotonic

_FRAME = struct.Struct("=IB3x8s")


@dataclass(frozen=True)
class Frame:
    id: int
    data: bytes

    def __post_init__(self):
        if type(self.id) is not int or not 0 <= self.id <= 0x7FF:
            raise ValueError("expected an 11-bit CAN ID")
        if not isinstance(self.data, bytes) or len(self.data) > 8:
            raise ValueError("expected up to 8 CAN data bytes")

    def pack(self):
        return _FRAME.pack(self.id, len(self.data), self.data)

    @classmethod
    def unpack(cls, raw):
        if len(raw) != _FRAME.size:
            raise ValueError("invalid classic CAN frame size")
        ident, n, data = _FRAME.unpack(raw)
        if n > 8:
            raise ValueError("invalid classic CAN DLC")
        return cls(ident, data[:n])


def deadline(timeout):
    if not math.isfinite(timeout) or not 0 < timeout <= 60:
        raise ValueError("timeout must be in (0,60] seconds")
    return monotonic() + timeout


class VirtualBus:
    """Two FIFO endpoints. No loopback. Same wire serialization as SocketCAN."""

    def __init__(self, rx, tx):
        self.rx, self.tx = rx, tx

    @classmethod
    def pair(cls):
        a, b = Queue(), Queue()
        return cls(a, b), cls(b, a)

    def send(self, frame):
        self.tx.put(frame.pack())

    def recv(self, timeout):
        deadline(timeout)
        try:
            return Frame.unpack(self.rx.get(timeout=timeout))
        except Empty:
            raise TimeoutError("CAN receive timeout") from None


class SocketCAN:
    """One Linux CAN_RAW socket. Application sends are blocked by default."""

    def __init__(self, channel, *, allow_tx=False):
        if not hasattr(socket, "AF_CAN"):
            raise OSError("SocketCAN requires Linux. Use --bus virtual.")
        if not channel or not channel.strip():
            raise ValueError("interface required")
        self.allow_tx = allow_tx is True
        self.sock = socket.socket(socket.AF_CAN, socket.SOCK_RAW, socket.CAN_RAW)
        try:
            self.sock.bind((channel,))
        except BaseException:
            self.close()
            raise

    def send(self, frame):
        if not self.allow_tx:
            raise PermissionError("SocketCAN TX disabled")
        self.sock.settimeout(0.1)
        if self.sock.send(frame.pack()) != _FRAME.size:
            raise OSError("short CAN write")

    def recv(self, timeout):
        end = deadline(timeout)
        while (remaining := end - monotonic()) > 0:
            self.sock.settimeout(remaining)
            raw = self.sock.recv(72)
            if len(raw) == 16 and struct.unpack_from("=I", raw)[0] & 0xE0000000:
                continue  # Extended, remote and error frames are not MIT feedback.
            return Frame.unpack(raw)
        raise TimeoutError("CAN receive timeout")

    def close(self):
        self.sock.close()

    def __enter__(self):
        return self

    def __exit__(self, *args):
        self.close()


def link_info(channel):
    """Read Linux netdev flags and counters. CAN devices may report UNKNOWN operstate."""
    return _link_info(channel, Path("/sys/class/net"))


def _link_info(channel, root):
    if not channel or "/" in channel or channel in {".", ".."}:
        raise ValueError("invalid interface name")
    path = root / channel
    if not path.is_dir():
        raise OSError(f"interface {channel} missing or sysfs unavailable")
    if (path / "type").read_text().strip() != "280":
        raise ValueError(f"{channel} is not a CAN network device")
    if not int((path / "flags").read_text(), 0) & 1:
        raise OSError(f"{channel} is administratively down")
    counters = {
        name: int((path / "statistics" / name).read_text())
        for name in ("rx_packets", "rx_errors", "rx_dropped", "tx_errors")
    }
    return {
        "interface": channel,
        "operstate": (path / "operstate").read_text().strip(),
        **counters,
    }
