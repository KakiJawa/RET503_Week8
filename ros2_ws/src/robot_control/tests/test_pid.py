from __future__ import annotations

import pathlib
import sys
import unittest

CONTROL_DIR = pathlib.Path(__file__).resolve().parents[1]
if str(CONTROL_DIR) not in sys.path:
    sys.path.insert(0, str(CONTROL_DIR))

from pid_controller import PIDController


class TestPIDController(unittest.TestCase):
    def test_proportional_only_output(self) -> None:
        pid = PIDController(kp=2.0, ki=0.0, kd=0.0, setpoint=10.0)
        output = pid.compute(measurement=4.0, dt=0.1)
        self.assertAlmostEqual(output, 12.0)

    def test_integral_and_derivative_terms(self) -> None:
        pid = PIDController(kp=1.0, ki=0.5, kd=0.2, setpoint=5.0)
        first = pid.compute(measurement=3.0, dt=0.5)
        # error = 2.0 -> P=2.0, I=0.5*(2.0*0.5)=0.5, D=0.0
        self.assertAlmostEqual(first, 2.5)

        second = pid.compute(measurement=4.0, dt=0.5)
        # error = 1.0 -> P=1.0, I=0.5*(1.0 + 0.5)=0.75, D=0.2*((1.0 - 2.0)/0.5)=-0.4
        self.assertAlmostEqual(second, 1.35)

    def test_output_limits_clamp(self) -> None:
        pid = PIDController(
            kp=10.0,
            ki=0.0,
            kd=0.0,
            setpoint=5.0,
            output_limits=(-3.0, 3.0),
        )
        self.assertAlmostEqual(pid.compute(measurement=0.0, dt=0.1), 3.0)
        self.assertAlmostEqual(pid.compute(measurement=10.0, dt=0.1), -3.0)

    def test_reset_clears_state(self) -> None:
        pid = PIDController(kp=1.0, ki=1.0, kd=0.5, setpoint=5.0)
        pid.compute(measurement=0.0, dt=1.0)
        pid.reset()
        output = pid.compute(measurement=4.0, dt=1.0)
        # Fresh state: error=1.0 -> P=1.0, I=1.0, D=0.0
        self.assertAlmostEqual(output, 2.0)

    def test_invalid_dt_raises(self) -> None:
        pid = PIDController(kp=1.0, ki=0.0, kd=0.0, setpoint=1.0)
        with self.assertRaises(ValueError):
            pid.compute(measurement=0.0, dt=0.0)
        with self.assertRaises(ValueError):
            pid.compute(measurement=0.0, dt=-0.1)

    def test_anti_windup_prevents_integral_growth_during_saturation(self) -> None:
        pid_aw = PIDController(
            kp=5.0,
            ki=2.0,
            kd=0.0,
            setpoint=10.0,
            output_limits=(-10.0, 10.0),
            anti_windup=True,
        )
        pid_no_aw = PIDController(
            kp=5.0,
            ki=2.0,
            kd=0.0,
            setpoint=10.0,
            output_limits=(-10.0, 10.0),
            anti_windup=False,
        )

        for _ in range(20):
            out_aw = pid_aw.compute(measurement=0.0, dt=0.1)
            out_no_aw = pid_no_aw.compute(measurement=0.0, dt=0.1)
            self.assertAlmostEqual(out_aw, 10.0)
            self.assertAlmostEqual(out_no_aw, 10.0)

        self.assertAlmostEqual(pid_aw.integral, 0.0)
        self.assertAlmostEqual(pid_no_aw.integral, 20.0)

    def test_anti_windup_allows_unwinding_when_error_reverses(self) -> None:
        pid = PIDController(
            kp=0.0,
            ki=2.0,
            kd=0.0,
            setpoint=1.0,
            output_limits=(0.0, 10.0),
            anti_windup=True,
        )
        for _ in range(10):
            pid.compute(measurement=0.0, dt=1.0)
        # Saturates at ki * 5.0 = 10.0; integral stops at 5.0
        self.assertAlmostEqual(pid.integral, 5.0)

        # Reverse error (measurement > setpoint) should immediately unwind integral
        pid.compute(measurement=2.0, dt=1.0)
        self.assertAlmostEqual(pid.integral, 4.0)


if __name__ == "__main__":
    unittest.main()
