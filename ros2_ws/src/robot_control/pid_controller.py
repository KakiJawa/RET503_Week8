from __future__ import annotations


class PIDController:
    """Discrete-time Proportional-Integral-Derivative (PID) controller."""

    def __init__(
        self,
        kp: float,
        ki: float,
        kd: float,
        setpoint: float = 0.0,
        output_limits: tuple[float | None, float | None] | None = None,
        anti_windup: bool = True,
    ) -> None:
        if output_limits is not None:
            min_out, max_out = output_limits
            if min_out is not None and max_out is not None and min_out > max_out:
                raise ValueError("min output limit cannot exceed max output limit")

        self.kp = kp
        self.ki = ki
        self.kd = kd
        self.setpoint = setpoint
        self.output_limits = output_limits
        self.anti_windup = anti_windup
        self._integral = 0.0
        self._prev_error: float | None = None

    @property
    def integral(self) -> float:
        """Return current integral accumulator value."""
        return self._integral

    def reset(self) -> None:
        """Reset integral accumulator and previous error state."""
        self._integral = 0.0
        self._prev_error = None

    def _clamp_output(self, value: float) -> float:
        if self.output_limits is None:
            return value
        min_out, max_out = self.output_limits
        if max_out is not None and value > max_out:
            return max_out
        if min_out is not None and value < min_out:
            return min_out
        return value

    def _should_update_integral(self, unclamped_output: float, error: float) -> bool:
        if not self.anti_windup or self.output_limits is None:
            return True
        min_out, max_out = self.output_limits
        if max_out is not None and unclamped_output > max_out and error > 0.0:
            return False
        if min_out is not None and unclamped_output < min_out and error < 0.0:
            return False
        return True

    def compute(self, measurement: float, dt: float) -> float:
        """Compute PID control output from current measurement and time step."""
        if dt <= 0.0:
            raise ValueError("dt must be positive")

        error = self.setpoint - measurement
        p_term = self.kp * error

        if self._prev_error is None:
            derivative = 0.0
        else:
            derivative = (error - self._prev_error) / dt
        d_term = self.kd * derivative

        candidate_integral = self._integral + error * dt
        unclamped_output = p_term + (self.ki * candidate_integral) + d_term
        if self._should_update_integral(unclamped_output, error):
            self._integral = candidate_integral

        i_term = self.ki * self._integral
        self._prev_error = error
        output = p_term + i_term + d_term
        return self._clamp_output(output)
