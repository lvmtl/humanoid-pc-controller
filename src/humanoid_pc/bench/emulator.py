"""Deterministic one-axis fixture. Each command advances one 2 ms tick."""

from .bus import Frame
from .damiao import DISABLE, ENABLE, _decode, _encode


class MotorEmulator:
    def __init__(self, bus, profile, position=0.35):
        self.bus, self.profile = bus, profile
        self.position = position
        self.velocity = self.torque = 0.0
        self.status = 0

    def publish(self):
        p = self.profile
        values = _encode(p.feedback_layout, (self.position, self.velocity, self.torque))
        data = bytes([self.status << 4 | p.motor_id]) + values + bytes([30, 28])
        self.bus.send(Frame(p.feedback_id, data))

    def process(self, timeout=0.5):
        f = self.bus.recv(timeout)
        p = self.profile
        if f.id != p.motor_id:
            return
        if len(f.data) != 8:
            raise ValueError("invalid command length")
        if f.data == DISABLE:
            if self.status == 1:
                self.status = 0
            self.velocity = self.torque = 0.0
        elif f.data == ENABLE:
            if self.status == 0:
                self.status = 1
        elif f.data[:7] == b"\xff" * 7:
            raise ValueError("unsupported special command")
        elif self.status == 1:
            q, dq, kp, kd, tau = _decode(p.layout, f.data)
            tau += kp * (q - self.position) + kd * (dq - self.velocity)
            self.torque = max(-p.t_max, min(p.t_max, tau))
            self.velocity += 0.002 * (self.torque - 0.2 * self.velocity) / 0.08
            self.position += 0.002 * self.velocity
        self.publish()
