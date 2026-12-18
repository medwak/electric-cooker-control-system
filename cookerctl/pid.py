"""Simple PID controller with anti-windup, output clamping and derivative-on-measurement."""

from __future__ import annotations


class PID:
    def __init__(self, kp: float, ki: float, kd: float,
                 out_min: float = 0.0, out_max: float = 1.0):
        self.kp, self.ki, self.kd = kp, ki, kd
        self.out_min, self.out_max = out_min, out_max
        self.reset()

    def reset(self) -> None:
        self._integral = 0.0
        self._last_meas: float | None = None

    def update(self, setpoint: float, measurement: float, dt: float) -> float:
        if dt <= 0:
            return self.out_min
        error = setpoint - measurement

        p = self.kp * error

        # Integrate only while output is not saturated in the direction of the error.
        candidate = self._integral + self.ki * error * dt
        d = 0.0
        if self._last_meas is not None:
            d = -self.kd * (measurement - self._last_meas) / dt
        self._last_meas = measurement

        out = p + candidate + d
        if self.out_min < out < self.out_max or \
                (out >= self.out_max and error < 0) or \
                (out <= self.out_min and error > 0):
            self._integral = candidate
            out = p + self._integral + d

        return max(self.out_min, min(self.out_max, out))
