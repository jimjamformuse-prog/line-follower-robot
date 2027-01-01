"""PID line-follower robot simulation.

Models a differential-drive robot following a curved line on the floor:

* the track is a sine curve ``y = A * sin(k * x)`` (the black line),
* an IR sensor bar at the front of the robot measures the lateral offset
  from the line (with the quantisation a real 5-sensor array would give),
* a PID controller converts that error into a steering correction,
* the robot kinematics integrate position and heading each time step.

Everything is standard library, deterministic, and testable — the same
controller code structure you would port to a microcontroller.

Example:
    >>> result = simulate(PIDController(kp=2.2, ki=0.05, kd=0.35))
    >>> result.completed
    True
"""

from __future__ import annotations

import math
from dataclasses import dataclass, field


@dataclass
class PIDController:
    """Discrete PID controller with integral anti-windup clamping."""

    kp: float
    ki: float
    kd: float
    integral_limit: float = 2.0
    _integral: float = field(default=0.0, init=False)
    _previous_error: float | None = field(default=None, init=False)

    def update(self, error: float, dt: float) -> float:
        """Return the control output for the current ``error``."""
        if dt <= 0:
            raise ValueError("dt must be positive")
        self._integral += error * dt
        self._integral = max(
            -self.integral_limit, min(self.integral_limit, self._integral)
        )
        derivative = 0.0
        if self._previous_error is not None:
            derivative = (error - self._previous_error) / dt
        self._previous_error = error
        return (
            self.kp * error
            + self.ki * self._integral
            + self.kd * derivative
        )

    def reset(self) -> None:
        self._integral = 0.0
        self._previous_error = None


@dataclass(frozen=True)
class Track:
    """A sine-curve line on the floor: y = amplitude * sin(wavenumber * x)."""

    amplitude: float = 0.6
    wavenumber: float = 0.55
    length: float = 30.0

    def line_y(self, x: float) -> float:
        return self.amplitude * math.sin(self.wavenumber * x)

    def heading_at(self, x: float) -> float:
        """Direction of the line at position x (radians)."""
        slope = self.amplitude * self.wavenumber * math.cos(self.wavenumber * x)
        return math.atan(slope)


@dataclass
class Robot:
    """Differential-drive robot pose, integrated with simple kinematics."""

    x: float = 0.0
    y: float = 0.35  # start off the line, like a real run
    heading: float = 0.0
    speed: float = 0.55  # m/s

    def step(self, steering: float, dt: float) -> None:
        """Advance one time step; ``steering`` is yaw rate in rad/s."""
        self.heading += steering * dt
        self.x += self.speed * math.cos(self.heading) * dt
        self.y += self.speed * math.sin(self.heading) * dt


def sensor_error(robot: Robot, track: Track, lookahead: float = 0.18) -> float:
    """Lateral offset of the line under the front sensor bar.

    Positive error means the line is to the robot's left, so the robot must
    steer left (positive yaw rate). The value is quantised to 0.02 m steps
    to mimic a discrete IR sensor array.
    """
    sensor_x = robot.x + lookahead * math.cos(robot.heading)
    sensor_y = robot.y + lookahead * math.sin(robot.heading)
    offset = track.line_y(sensor_x) - sensor_y
    # Project the vertical offset onto the robot's lateral axis.
    lateral = offset * math.cos(robot.heading)
    return round(lateral / 0.02) * 0.02


@dataclass
class SimulationResult:
    completed: bool
    steps: int
    time: float
    max_abs_error: float
    rms_error: float
    final_x: float
    errors: list[float] = field(default_factory=list)


def simulate(
    controller: PIDController,
    track: Track | None = None,
    dt: float = 0.02,
    max_time: float = 120.0,
    lost_threshold: float = 0.45,
) -> SimulationResult:
    """Run the robot along the track until the end or until it loses the line."""
    track = track or Track()
    robot = Robot(y=track.line_y(0.0) + 0.35)
    controller.reset()
    errors: list[float] = []
    steps = int(max_time / dt)

    for step in range(steps):
        error = sensor_error(robot, track)
        errors.append(error)
        if abs(error) > lost_threshold:
            return _result(False, step, dt, errors, robot)
        steering = controller.update(error, dt)
        steering = max(-2.5, min(2.5, steering))  # motor saturation
        robot.step(steering, dt)
        if robot.x >= track.length:
            return _result(True, step, dt, errors, robot)

    return _result(False, steps, dt, errors, robot)


def _result(
    completed: bool, steps: int, dt: float, errors: list[float], robot: Robot
) -> SimulationResult:
    rms = math.sqrt(sum(e * e for e in errors) / len(errors)) if errors else 0.0
    return SimulationResult(
        completed=completed,
        steps=steps,
        time=round(steps * dt, 2),
        max_abs_error=max((abs(e) for e in errors), default=0.0),
        rms_error=rms,
        final_x=robot.x,
        errors=errors,
    )


if __name__ == "__main__":
    print("PID line follower — 30 m sine track, start 0.35 m off the line\n")
    print(f"{'gains (kp, ki, kd)':<26}{'done':<7}{'time':<8}{'max err':<10}{'rms err'}")
    for gains in [(1.2, 0.0, 0.0), (2.2, 0.05, 0.35), (3.5, 0.1, 0.6), (6.0, 0.0, 0.0)]:
        result = simulate(PIDController(*gains))
        print(
            f"{str(gains):<26}{str(result.completed):<7}"
            f"{result.time:<8.1f}{result.max_abs_error:<10.3f}{result.rms_error:.3f}"
        )
