"""First-order thermal model of a heated room (the 'plant' being controlled).

    C * dT/dt = -k_loss * (T - T_ambient) + Q_heater

C        thermal capacitance of the room (J/°C) - how much energy it takes
         to change the room temperature by one degree.
k_loss   heat loss coefficient (W/°C) - how fast heat leaks to the ambient
         environment. Higher = draftier room / colder outside.
Q_heater heater power actually delivered (W), driven by the controller's
         0-100% output.
"""

from dataclasses import dataclass


@dataclass
class ThermalPlantParams:
    thermal_capacitance: float = 9000.0  # J/°C
    heat_loss_coefficient: float = 25.0  # W/°C
    max_heater_watts: float = 1500.0
    ambient_temp_c: float = 10.0
    initial_temp_c: float = 10.0


class ThermalPlant:
    def __init__(self, params: ThermalPlantParams):
        self.params = params
        self.temperature_c = params.initial_temp_c
        self.ambient_temp_c = params.ambient_temp_c

    def step(self, heater_output_pct: float, dt: float) -> float:
        """Advance the simulation by dt seconds given a heater duty cycle
        (0-100%). Returns the new room temperature."""
        heater_output_pct = max(0.0, min(100.0, heater_output_pct))
        q_heater = (heater_output_pct / 100.0) * self.params.max_heater_watts

        q_loss = self.params.heat_loss_coefficient * (
            self.temperature_c - self.ambient_temp_c
        )

        d_temp = (q_heater - q_loss) / self.params.thermal_capacitance * dt
        self.temperature_c += d_temp
        return self.temperature_c