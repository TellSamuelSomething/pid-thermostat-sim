"""Relay-feedback (Astrom-Hagglund) PID auto-tuner.

Instead of a PID, the plant is driven with a two-position relay: full heater
output when the room is below setpoint, off when it's above. Because the
room has thermal lag, it can't track the setpoint instantly, so it
overshoots on each switch and settles into a stable, repeating oscillation
(a "limit cycle") around the setpoint.

That oscillation's amplitude and period tell us how hard the plant can be
pushed before it starts ringing - exactly what the classic Ziegler-Nichols
"ultimate gain" method needs, but without the trial-and-error of manually
raising Kp on a real system until it oscillates.
"""

import math
from dataclasses import dataclass

from thermostat.pid_controller import PIDGains
from thermostat.thermal_plant import ThermalPlant


@dataclass
class RelayTuneResult:
    ultimate_gain: float  # Ku
    ultimate_period_s: float  # Pu
    gains: PIDGains
    time_s: list[float]
    temperature_c: list[float]
    relay_output_pct: list[float]


def relay_auto_tune(
    plant: ThermalPlant,
    setpoint_c: float,
    dt_seconds: float = 1.0,
    duration_s: float = 3600.0,
    relay_low_pct: float = 0.0,
    relay_high_pct: float = 100.0,
    hysteresis_c: float = 0.3,
    settle_cycles: int = 4,
) -> RelayTuneResult:
    """Run a relay-feedback experiment on `plant` and derive PID gains from
    the resulting limit cycle. Mutates `plant`'s temperature in place."""
    steps = int(duration_s / dt_seconds)
    output = relay_low_pct

    time_s: list[float] = []
    temperature_c: list[float] = []
    relay_output_pct: list[float] = []

    for i in range(steps):
        t = i * dt_seconds
        error = setpoint_c - plant.temperature_c

        if error > hysteresis_c:
            output = relay_high_pct
        elif error < -hysteresis_c:
            output = relay_low_pct
        # else: inside the hysteresis band, hold the previous output

        temperature = plant.step(output, dt_seconds)

        time_s.append(t)
        temperature_c.append(temperature)
        relay_output_pct.append(output)

    peaks, troughs = _find_peaks_and_troughs(temperature_c)

    if len(peaks) < settle_cycles or len(troughs) < settle_cycles:
        raise RuntimeError(
            "Relay experiment did not produce enough oscillation cycles to "
            "auto-tune. Try a longer duration_s or a smaller hysteresis_c."
        )

    # Only use the most recent cycles, once the limit cycle has settled down
    # from the initial transient into a steady, repeating oscillation.
    peaks = peaks[-settle_cycles:]
    troughs = troughs[-settle_cycles:]

    mean_peak = sum(temperature_c[i] for i in peaks) / len(peaks)
    mean_trough = sum(temperature_c[i] for i in troughs) / len(troughs)
    amplitude = (mean_peak - mean_trough) / 2.0

    peak_times = [time_s[i] for i in peaks]
    period = (peak_times[-1] - peak_times[0]) / (len(peak_times) - 1)

    relay_half_amplitude = (relay_high_pct - relay_low_pct) / 2.0
    ultimate_gain = (4.0 * relay_half_amplitude) / (math.pi * amplitude)

    gains = ziegler_nichols_pid(ultimate_gain, period)

    return RelayTuneResult(
        ultimate_gain=ultimate_gain,
        ultimate_period_s=period,
        gains=gains,
        time_s=time_s,
        temperature_c=temperature_c,
        relay_output_pct=relay_output_pct,
    )


def _find_peaks_and_troughs(values: list[float]) -> tuple[list[int], list[int]]:
    peaks, troughs = [], []
    for i in range(1, len(values) - 1):
        if values[i - 1] < values[i] >= values[i + 1]:
            peaks.append(i)
        elif values[i - 1] > values[i] <= values[i + 1]:
            troughs.append(i)
    return peaks, troughs


def ziegler_nichols_pid(ultimate_gain: float, ultimate_period_s: float) -> PIDGains:
    """Classic Ziegler-Nichols closed-loop tuning rules for a full PID."""
    kp = 0.6 * ultimate_gain
    ti = ultimate_period_s / 2.0
    td = ultimate_period_s / 8.0
    return PIDGains(kp=kp, ki=kp / ti, kd=kp * td)
