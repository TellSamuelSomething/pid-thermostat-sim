"""Discrete PID controller with output clamping and anti-windup."""

from dataclasses import dataclass


@dataclass
class PIDGains:
    kp: float
    ki: float
    kd: float


class PIDController:
    def __init__(
        self,
        gains: PIDGains,
        output_min: float = 0.0,
        output_max: float = 100.0,
    ):
        self.gains = gains
        self.output_min = output_min
        self.output_max = output_max

        self._integral = 0.0
        self._prev_error: float | None = None

    def reset(self) -> None:
        self._integral = 0.0
        self._prev_error = None

    def update(self, setpoint: float, measurement: float, dt: float) -> float:
        """Compute one PID step. dt is the elapsed time in seconds."""
        error = setpoint - measurement

        proportional = self.gains.kp * error

        # Tentative integral term, applied before the clamp check so we can
        # decide whether to freeze it (anti-windup via conditional integration).
        tentative_integral = self._integral + error * dt
        integral = self.gains.ki * tentative_integral

        derivative = 0.0
        if self._prev_error is not None and dt > 0:
            derivative = self.gains.kd * (error - self._prev_error) / dt

        output = proportional + integral + derivative
        clamped_output = max(self.output_min, min(self.output_max, output))

        # Only commit the integral accumulation if doing so didn't push the
        # output past its limits (or if it's pulling the output back in range).
        saturated = clamped_output != output
        pushing_further_out = saturated and (
            (output > self.output_max and error > 0)
            or (output < self.output_min and error < 0)
        )
        if not pushing_further_out:
            self._integral = tentative_integral

        self._prev_error = error
        return clamped_output
