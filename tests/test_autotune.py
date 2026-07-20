import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "src"))

from thermostat.autotune import _find_peaks_and_troughs, relay_auto_tune, ziegler_nichols_pid
from thermostat.thermal_plant import ThermalPlant, ThermalPlantParams


def test_find_peaks_and_troughs():
    values = [0, 1, 2, 1, 0, -1, -2, -1, 0, 1, 2, 1, 0]
    peaks, troughs = _find_peaks_and_troughs(values)
    assert peaks == [2, 10]
    assert troughs == [6]


def test_ziegler_nichols_pid_formula():
    gains = ziegler_nichols_pid(ultimate_gain=100.0, ultimate_period_s=20.0)
    assert gains.kp == 60.0  # 0.6 * Ku
    assert gains.ki == 6.0  # kp / (Pu / 2)
    assert gains.kd == 150.0  # kp * (Pu / 8)


def test_relay_auto_tune_produces_positive_gains():
    plant = ThermalPlant(ThermalPlantParams(initial_temp_c=10.0, ambient_temp_c=10.0))
    result = relay_auto_tune(plant, setpoint_c=21.0, duration_s=3600.0)

    assert result.ultimate_gain > 0
    assert result.ultimate_period_s > 0
    assert result.gains.kp > 0
    assert result.gains.ki > 0
    assert result.gains.kd > 0


def test_relay_auto_tune_raises_without_enough_cycles():
    plant = ThermalPlant(ThermalPlantParams(initial_temp_c=10.0, ambient_temp_c=10.0))
    try:
        relay_auto_tune(plant, setpoint_c=21.0, duration_s=5.0)
        assert False, "expected RuntimeError"
    except RuntimeError:
        pass
