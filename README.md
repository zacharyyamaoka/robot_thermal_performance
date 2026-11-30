# robot_thermal_performance — thermally limited servoing

Run servo motors above their continuous rating in short bursts, safely, by tracking how hot the windings and the
boards are. Standard-library runtime core; numpy/scipy only as test oracles.

- **v1 — burst budget** (`robot_thermal_performance.burst`): an I²t bucket per drive plus a hard cut on measured board
  temperature. The rule the arm enforces: `docs/V1_RULE.md`.
- **v2 — thermal model + observer** (`robot_thermal_performance.thermal`): a lumped thermal network per drive, losses from
  logged q-axis current, a Kalman filter fusing it with measured board temperature (and resistance, where measured).
- **wires** (`robot_thermal_performance.wire_thermal`): one conductor's temperature under a current profile, I²R with
  copper's resistance rise against its insulation and the free air (Churchill–Chu convection plus radiation, every
  constant cited in `wire_thermal_params.py`), a burst's pass/fail against the insulation rating, and the ampacity
  physics gives for any ambient and bundling. The cable itself is robot_models' `Cable`.

```python
from robot_models.electrical.cable import power_pair
from robot_thermal_performance import wire_thermal
from robot_thermal_performance.wire_thermal_params import WireThermalParams

feed = power_pair("arm feed", awg=18, length=2.0, insulation_thickness=0.4e-3, insulation_temperature_rating=80.0)
wire = WireThermalParams.from_cable(feed)

times = [0.1 * k for k in range(1201)]                      # 120 s
burst = [30.0 if t <= 5.0 else 5.0 for t in times]          # 30 A for 5 s, then 5 A
verdict = wire_thermal.check_profile(wire, times, burst, ambient_c=40.0)
print(verdict.passed, round(verdict.peak_c, 1))             # True 74.4
print(round(wire_thermal.ampacity_a(wire, ambient_c=40.0), 1))  # 14.7 A continuous in 40 °C air
print(round(wire_thermal.time_constant_s(wire, ambient_c=40.0), 1))  # 20.1 s at its 80 °C rating
```

```bash
env -u VIRTUAL_ENV uv run --directory /home/bam/robot_thermal_performance --extra test pytest -q
```
