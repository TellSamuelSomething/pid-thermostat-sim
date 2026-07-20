"""Auto-tune the thermostat PID via relay feedback, then run the tuned
controller and plot both stages.

Usage:
    python -m thermostat.autotune_demo
"""

from pathlib import Path

import matplotlib.pyplot as plt

from thermostat.autotune import relay_auto_tune
from thermostat.pid_controller import PIDController
from thermostat.simulate import SimulationConfig, plot_results, run_simulation
from thermostat.thermal_plant import ThermalPlant, ThermalPlantParams


def plot_relay_experiment(result, out_path: Path) -> None:
    out_path.parent.mkdir(parents=True, exist_ok=True)
    fig, (ax_temp, ax_relay) = plt.subplots(2, 1, sharex=True, figsize=(10, 6))

    ax_temp.plot(result.time_s, result.temperature_c, label="Room temperature")
    ax_temp.set_ylabel("Temperature (°C)")
    ax_temp.set_title(
        f"Relay Auto-Tune Experiment  (Ku={result.ultimate_gain:.2f}, "
        f"Pu={result.ultimate_period_s:.0f}s)"
    )
    ax_temp.legend()
    ax_temp.grid(True)

    ax_relay.plot(result.time_s, result.relay_output_pct, color="tab:red")
    ax_relay.set_ylabel("Relay output (%)")
    ax_relay.set_xlabel("Time (s)")
    ax_relay.set_ylim(-5, 105)
    ax_relay.grid(True)

    fig.tight_layout()
    fig.savefig(out_path)
    print(f"Saved plot to {out_path}")


def main() -> None:
    repo_root = Path(__file__).resolve().parents[2]
    plant_params = ThermalPlantParams(initial_temp_c=10.0, ambient_temp_c=10.0)
    setpoint_c = 21.0

    tuning_plant = ThermalPlant(plant_params)
    result = relay_auto_tune(tuning_plant, setpoint_c=setpoint_c)

    print(f"Ultimate gain (Ku):  {result.ultimate_gain:.3f}")
    print(f"Ultimate period (Pu): {result.ultimate_period_s:.1f} s")
    print(
        "Auto-tuned gains: "
        f"kp={result.gains.kp:.3f}, ki={result.gains.ki:.4f}, kd={result.gains.kd:.3f}"
    )

    plot_relay_experiment(result, repo_root / "plots" / "autotune_relay_experiment.png")

    # Run the normal closed loop with the discovered gains, starting from a
    # fresh plant so it's a fair comparison against the hand-tuned response.
    tuned_plant = ThermalPlant(plant_params)
    pid = PIDController(result.gains, output_min=0.0, output_max=100.0)
    config = SimulationConfig(setpoint_c=setpoint_c)
    log = run_simulation(pid, tuned_plant, config)

    plot_results(log, repo_root / "plots" / "autotune_pid_response.png")


if __name__ == "__main__":
    main()
