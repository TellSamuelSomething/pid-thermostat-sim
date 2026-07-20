"""Run a closed-loop thermostat simulation and plot the response.

Usage:
    python -m thermostat.simulate
"""

from dataclasses import dataclass
from pathlib import Path

import matplotlib.pyplot as plt

from thermostat.pid_controller import PIDController, PIDGains
from thermostat.thermal_plant import ThermalPlant, ThermalPlantParams


@dataclass
class SimulationConfig:
    setpoint_c: float = 21.0
    dt_seconds: float = 1.0
    duration_seconds: float = 3600.0
    door_open_at_s: float = 1800.0
    door_open_duration_s: float = 120.0
    door_open_ambient_drop_c: float = 15.0


def run_simulation(
    pid: PIDController,
    plant: ThermalPlant,
    config: SimulationConfig,
) -> dict[str, list[float]]:
    steps = int(config.duration_seconds / config.dt_seconds)
    base_ambient = plant.ambient_temp_c

    log = {"time_s": [], "temperature_c": [], "setpoint_c": [], "heater_pct": []}

    for i in range(steps):
        t = i * config.dt_seconds

        door_open = (
            config.door_open_at_s
            <= t
            < config.door_open_at_s + config.door_open_duration_s
        )
        plant.ambient_temp_c = (
            base_ambient - config.door_open_ambient_drop_c if door_open else base_ambient
        )

        heater_pct = pid.update(config.setpoint_c, plant.temperature_c, config.dt_seconds)
        temperature = plant.step(heater_pct, config.dt_seconds)

        log["time_s"].append(t)
        log["temperature_c"].append(temperature)
        log["setpoint_c"].append(config.setpoint_c)
        log["heater_pct"].append(heater_pct)

    return log


def plot_results(log: dict[str, list[float]], out_path: Path) -> None:
    out_path.parent.mkdir(parents=True, exist_ok=True)
    fig, (ax_temp, ax_heater) = plt.subplots(2, 1, sharex=True, figsize=(10, 6))

    ax_temp.plot(log["time_s"], log["temperature_c"], label="Room temperature")
    ax_temp.plot(log["time_s"], log["setpoint_c"], "--", label="Setpoint")
    ax_temp.set_ylabel("Temperature (°C)")
    ax_temp.set_title("Thermostat PID Response")
    ax_temp.legend()
    ax_temp.grid(True)

    ax_heater.plot(log["time_s"], log["heater_pct"], color="tab:orange")
    ax_heater.set_ylabel("Heater output (%)")
    ax_heater.set_xlabel("Time (s)")
    ax_heater.set_ylim(-5, 105)
    ax_heater.grid(True)

    fig.tight_layout()
    fig.savefig(out_path)
    print(f"Saved plot to {out_path}")


def main() -> None:
    gains = PIDGains(kp=40.0, ki=0.6, kd=15.0)
    pid = PIDController(gains, output_min=0.0, output_max=100.0)

    plant_params = ThermalPlantParams(initial_temp_c=10.0, ambient_temp_c=10.0)
    plant = ThermalPlant(plant_params)

    config = SimulationConfig()
    log = run_simulation(pid, plant, config)

    repo_root = Path(__file__).resolve().parents[2]
    plot_results(log, repo_root / "plots" / "thermostat_response.png")


if __name__ == "__main__":
    main()
