"""Causal torque latency tracking for simulation at 500 Hz."""

from collections import deque

import numpy as np

from .adaptive import AdaptiveWalker

MAX_MS = 15
HISTORY = 1 + (MAX_MS + 1) // 2


class WindowEstimator:
    """Match applied torque to recent commands on a 1 ms grid.

    Use the newest observation for clear matches and a short rolling window
    under quantization. Repeated identical commands carry no timing evidence.
    """

    def __init__(self):
        self.history = deque(maxlen=HISTORY)
        self.errors = deque(maxlen=3)
        self.delay_ms = 0
        self.confidence = 0.0

    @property
    def delay(self):
        # The physics preview advances in whole ticks only.
        return self.delay_ms // 2

    def preview(self):
        """Only predict complete ticks whose inputs are already known."""
        n = self.delay
        history = list(self.history)
        if not n:
            return deque(maxlen=0)
        if len(history) <= n:
            history = [np.zeros_like(history[0])] * (n + 1 - len(history)) + history
        if self.delay_ms % 2:
            return deque(
                (
                    0.5 * (history[i - 1] + history[i])
                    for i in range(len(history) - n, len(history))
                ),
                maxlen=n,
            )
        return deque(history[-n:], maxlen=n)

    def record(self, command):
        self.history.append(command.copy())

    def observe(self, applied):
        if not np.isfinite(applied).all():
            raise ValueError("Invalid actuator feedback")
        if not self.history:
            return
        commands = np.zeros((HISTORY, len(applied)))
        commands[: len(self.history)] = list(reversed(self.history))
        candidates = np.empty((MAX_MS + 1, len(applied)))
        candidates[::2] = commands[:-1]
        candidates[1::2] = (commands[:-1] + commands[1:]) * 0.5
        residual = candidates - applied
        error = np.einsum("ij,ij->i", residual, residual)
        self.errors.append(error)
        for scores in (error, np.sum(self.errors, axis=0)):
            best, second = np.argsort(scores)[:2]
            self.confidence = float(
                (scores[second] - scores[best]) / (scores[second] + 1e-16)
            )
            if self.confidence >= 0.4:
                self.delay_ms = int(best)
                break


class DynamicWalker(AdaptiveWalker):
    """Use the measured latency to rebuild the prediction queue online."""

    def __init__(self, robot, seed, kp, kd):
        super().__init__(robot, seed, kp, kd)
        self.estimator = WindowEstimator()
        self.nominal_kd = kd
        self.previous_ms = 0
        self.last_jump = -100
        self.reduce_until = 0

    def update_preview(self, tick):
        # Repeated large jumps make high velocity feedback destabilizing.
        # Keep the lower gain for 200 ms after the last burst.
        ms = self.estimator.delay_ms
        if abs(ms - self.previous_ms) >= 4:
            if tick - self.last_jump <= 12:
                self.reduce_until = tick + 100
            self.last_jump = tick
        self.previous_ms = ms
        self.kd = self.nominal_kd * (0.35 if tick < self.reduce_until else 1.0)
        if self.estimator.delay != self.pending.maxlen:
            self.changes.append([tick, self.estimator.delay])
        self.pending = self.estimator.preview()

    def solve(self, t, advance, lateral, lift):
        return super().solve(t, advance, 0.8 * lateral, lift)


class VariableDelay:
    """Simulate a time-varying delay line, including half-tick interpolation."""

    def __init__(self, schedule, ticks):
        values = np.asarray(schedule)
        if (
            values.shape != (ticks,)
            or values.dtype.kind not in "iu"
            or np.any(values < 0)
            or np.any(values > MAX_MS)
        ):
            raise ValueError("Provide one integer latency in 0..15 ms per tick")
        self.schedule = values.copy()
        self.history = deque(maxlen=HISTORY)
        self.commands = []
        self.sent = []
        self.estimates = []

    def dispatch(self, command):
        ms = int(self.schedule[len(self.commands)])
        if not self.history:
            self.history.extend(np.zeros_like(command) for _ in range(HISTORY))
        self.history.appendleft(command.copy())
        tick = ms // 2
        value = self.history[tick]
        if ms % 2:
            value = 0.5 * (value + self.history[tick + 1])
        self.commands.append(self.history[0])
        self.sent.append(value)
        return value.copy()

    def save(self, path):
        np.savez(
            path,
            latency_ms=self.schedule[: len(self.commands)],
            commands=self.commands,
            dispatched=self.sent,
            estimates=self.estimates,
        )
