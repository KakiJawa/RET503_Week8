from __future__ import annotations

from pid_controller import PIDController


def run_simulation(
    setpoint: float = 1.5,
    steps: int = 30,
    dt: float = 0.1,
) -> list[tuple[float, float, float]]:
    """Simulate a first-order wheel velocity plant controlled by PID."""
    pid = PIDController(
        kp=1.8,
        ki=0.9,
        kd=0.05,
        setpoint=setpoint,
        output_limits=(-5.0, 5.0),
    )

    velocity = 0.0
    tau = 0.8
    history: list[tuple[float, float, float]] = []

    for step in range(steps):
        time_s = round((step + 1) * dt, 2)
        control = pid.compute(velocity, dt)
        velocity += ((-velocity + control) / tau) * dt
        history.append((time_s, velocity, control))

    return history


if __name__ == "__main__":
    results = run_simulation()
    print(f"{'t (s)':>6} | {'vel (m/s)':>10} | {'u (cmd)':>8}")
    print("-" * 32)
    for t_s, vel, cmd in results:
        print(f"{t_s:6.2f} | {vel:10.4f} | {cmd:8.4f}")
