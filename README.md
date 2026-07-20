# PID Thermostat

A simulated room thermostat controlled by a PID loop, built as a practice/portfolio
project for closed-loop control. There's no real hardware here — the "plant" is a
first-order thermal model of a room, and the controller drives a simulated heater's
duty cycle (0-100%) to hold a target temperature.

## System model

Room temperature is modeled with a first-order thermal balance:

```
C * dT/dt = -k_loss * (T - T_ambient) + Q_heater
```

- `C` — thermal capacitance of the room (J/°C)
- `k_loss` — heat loss coefficient to the ambient environment (W/°C)
- `Q_heater` — heater power delivered (W), proportional to the controller's 0-100% output
- `T_ambient` — outside/ambient temperature the room leaks heat toward

See [src/thermostat/thermal_plant.py](src/thermostat/thermal_plant.py).

The controller is a standard discrete PID with output clamping (0-100%) and
conditional-integration anti-windup (the integral term stops accumulating once the
output saturates in the direction that's already maxed out). See
[src/thermostat/pid_controller.py](src/thermostat/pid_controller.py).

The simulation in [src/thermostat/simulate.py](src/thermostat/simulate.py) runs the
loop for one hour, holding a 21°C setpoint, and injects a disturbance partway through
(a simulated "door open" that drops the effective ambient temperature for two minutes)
to show disturbance rejection, not just setpoint tracking.

## Running it

```bash
pip install -r requirements.txt
cd src
python -m thermostat.simulate
```

This writes a two-panel plot (room temperature vs. setpoint, and heater duty cycle)
to `plots/thermostat_response.png`.

Run the unit tests with:

```bash
pytest
```

## Auto-tuning

Instead of hand-tuning, [src/thermostat/autotune.py](src/thermostat/autotune.py)
implements relay-feedback (Åström–Hägglund) auto-tuning: the plant is driven with a
two-position relay (full heater / off) instead of a PID. The room's thermal lag turns
that switching into a sustained, repeating oscillation (a "limit cycle"). Measuring
that oscillation's amplitude and period gives the ultimate gain (`Ku`) and ultimate
period (`Pu`), which the classic Ziegler-Nichols closed-loop rules convert into `Kp`,
`Ki`, `Kd` — no manual trial and error required.

```bash
cd src
python -m thermostat.autotune_demo
```

This prints the discovered `Ku`, `Pu`, and resulting gains, and saves two plots:
`plots/autotune_relay_experiment.png` (the relay oscillation used to derive the
tuning) and `plots/autotune_pid_response.png` (the closed loop running with those
auto-tuned gains).

## Manual tuning

Gains are set in `main()` in [src/thermostat/simulate.py](src/thermostat/simulate.py):

```python
gains = PIDGains(kp=40.0, ki=0.6, kd=15.0)
```

Starting points for hand-tuning:
- **Kp** — raise until the room approaches setpoint reasonably fast without excessive
  overshoot.
- **Ki** — raise just enough to kill steady-state error (the gap left once heat loss
  balances a constant heater output); too high causes slow oscillation.
- **Kd** — raise to damp overshoot/oscillation; too high makes the output noisy and
  jumpy, especially since this model has no sensor noise filtering.

## Project structure

```
src/thermostat/
  pid_controller.py     PID control loop (setpoint, measurement) -> output
  thermal_plant.py       Room thermal simulation (heater duty cycle) -> temperature
  simulate.py             Wires the two together, runs the sim, plots results
  autotune.py             Relay-feedback auto-tuner (derives Kp/Ki/Kd automatically)
  autotune_demo.py        Runs the auto-tuner, then the tuned closed loop, plots both
tests/
  test_pid_controller.py
  test_autotune.py
plots/
  thermostat_response.png            (generated)
  autotune_relay_experiment.png      (generated)
  autotune_pid_response.png          (generated)
```

## Ideas for extending this

- Sweep Kp/Ki/Kd and plot overshoot/settling-time/steady-state-error as a tuning
  heatmap.
- Add sensor noise and a simple low-pass filter on the measurement.
- Compare against a bang-bang (on/off) thermostat to show why PID wins.
- Swap in a second plant (e.g. a water tank or DC motor) to reuse the same
  `PIDController` unchanged.
