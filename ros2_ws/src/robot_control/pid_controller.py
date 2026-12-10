from __future__ import annotations


class PIDController:
    """Discrete-time Proportional-Integral-Derivative (PID) controller."""

    def __init__(
        self,
        kp: float,
        ki: float,
        kd: float,
        setpoint: float = 0.0,
    ) -> None:
        self.kp = kp
        self.ki = ki
        self.kd = kd
        self.setpoint = setpoint
        self._integral = 0.0
        self._prev_error: float | None = None

    def reset(self) -> None:
        """Reset integral accumulator and previous error state."""
        self._integral = 0.0
        self._prev_error = None

    def compute(self, measurement: float, dt: float) -> float:
        """Compute PID control output from current measurement and time step."""
        error = self.setpoint - measurement
        p_term = self.kp * error

        self._integral += error * dt
        i_term = self.ki * self._integral

        if self._prev_error is None:
            derivative = 0.0
        else:
            derivative = (error - self._prev_error) / dt
        d_term = self.kd * derivative

        self._prev_error = error
        return p_term + i_term + d_term
