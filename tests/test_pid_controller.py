import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "src"))

from thermostat.pid_controller import PIDController, PIDGains


def test_proportional_only_output():
    pid = PIDController(PIDGains(kp=2.0, ki=0.0, kd=0.0))
    output = pid.update(setpoint=25.0, measurement=20.0, dt=1.0)
    assert output == 10.0  # 2.0 * (25 - 20)


def test_output_is_clamped_to_max():
    pid = PIDController(PIDGains(kp=100.0, ki=0.0, kd=0.0), output_min=0.0, output_max=100.0)
    output = pid.update(setpoint=50.0, measurement=0.0, dt=1.0)
    assert output == 100.0


def test_output_is_clamped_to_min():
    pid = PIDController(PIDGains(kp=100.0, ki=0.0, kd=0.0), output_min=0.0, output_max=100.0)
    output = pid.update(setpoint=0.0, measurement=50.0, dt=1.0)
    assert output == 0.0


def test_integral_accumulates_over_time():
    pid = PIDController(PIDGains(kp=0.0, ki=1.0, kd=0.0))
    pid.update(setpoint=10.0, measurement=9.0, dt=1.0)  # error 1, integral -> 1
    output = pid.update(setpoint=10.0, measurement=9.0, dt=1.0)  # integral -> 2
    assert output == 2.0


def test_integral_freezes_when_saturated_in_same_direction():
    pid = PIDController(PIDGains(kp=0.0, ki=1.0, kd=0.0), output_min=0.0, output_max=5.0)
    for _ in range(10):
        pid.update(setpoint=10.0, measurement=0.0, dt=1.0)
    output = pid.update(setpoint=10.0, measurement=0.0, dt=1.0)
    assert output == 5.0
    assert pid._integral <= 6.0  # didn't wind up far past the clamp


def test_reset_clears_state():
    pid = PIDController(PIDGains(kp=0.0, ki=1.0, kd=0.0))
    pid.update(setpoint=10.0, measurement=9.0, dt=1.0)
    pid.reset()
    assert pid._integral == 0.0
    assert pid._prev_error is None
