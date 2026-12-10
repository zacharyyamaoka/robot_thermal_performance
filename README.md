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

## API

Everything this package promises at v0.1, one line each. Each line has one test of the same meaning in
`tests/test_api.py` ([the release gate](docs/explanation/release-gate.md)). Types import from the module named after them
(`robot_thermal_performance.burst_rule.BurstRule`, `.thermal_params.ThermalParams`, ...); `burst` and `observer` re-export theirs.


**Burst budget, v1** (`from robot_thermal_performance import burst`; currents are the phase-current amplitude in A, moteus `q_A`)

- `BurstRule(name=, continuous_current_a=, peak_current_a=, burst_s=5, period_s=60, board_burst_off_c=60, board_burst_on_c=55, phase_resistance_ohm=None, source="")` — one drive's burst budget. `capacity_a2s` = (I_peak² − I_cont²)·burst_s; also `refill_cap_a2_per_s`, `refill_at_rest_s`, `peak_to_continuous`. A rule that makes no sense (peak ≤ continuous, burst ≥ period, re-arm ≥ cut) raises `ValueError`.
- `burst.update(rule, state, t_s, current_a, board_c=None, extra_heat_w=0.0)` → a new `BurstState` (the old one is never edited). A burst at `peak_current_a` from an empty bucket spends the budget in exactly `burst_s`; the current's sign does not matter.
- `burst.verdict(rule, state, rest_current_a=0.0)` → `BurstVerdict`: `current_limit_a` is the peak while budget is left (`reason` `"ok"`) and the continuous current once it is spent (`"budget_spent"`), with `burst_s_left`, `budget_left_pct` and `next_full_burst_in_s`.
- A current at or below `continuous_current_a` never spends budget, however long it is held.
- A spent budget refills at rest in `period_s − burst_s` and never faster; near the continuous current it refills at only I_cont² − I² (`burst.heat_rate_a2_per_s`), so the long-run RMS current stays at or below continuous.
- A measured board temperature at `board_burst_off_c` stops bursts (`reason` `"board_hot"`) until it falls to `board_burst_on_c`; a missing reading keeps the last one.
- `burst.burst_seconds_at(rule, state, current_a)` and `burst.seconds_until_burst(rule, state, burst_s, current_a, rest_current_a=0.0)` forecast any burst, not only a full-strength one (`inf` = never).
- `burst.update` never raises on a repeated or backwards time (it runs in a control loop: no time passes); a non-finite current raises `ValueError`.
- `burst.update_all(rules, states, t_s, current_a, board_c=None)` steps every drive named in `rules`; a drive with no sample keeps its state.
- `burst.flux_brake_heat_w(torque_nm, velocity_rad_s)` and `burst.bus_regen_w(torques_nm, velocities_rad_s)` give regenerated power in W; passed as `extra_heat_w` it counts as the current that would make it, I² = W / (1.5·R), and needs `rule.phase_resistance_ohm`.

**The arm's drive records** (`from robot_thermal_performance.drives import arm`)

- `drives.arm.RULES` — the five-bar arm's seven drives (`J1 J2 C1 W1 W2 W3 CLAW`), each a `BurstRule` with a cited `source`, 5 s per 60 s, peak and continuous current from the cited torque over that drive's own `KT_OUT_NM_PER_A`. Same keys: `PHASE_RESISTANCE_OHM`, `HOLD_CURRENT_A`; `FLUX_BRAKING` is a subset. Type defaults: `drives.jmc_60asm400_ad60.rule`, `drives.gim4305_10.rule`.
- The per-drive table in [docs/V1_RULE.md](docs/V1_RULE.md) is the numbers the code enforces.
- `drives.proposed_margins.PROPOSED` holds margins this package recommends (`rule`, `evidence`, `cost`); they are never applied to `RULES`.

**Thermal model and observer, v2** (`from robot_thermal_performance import thermal, observer`; temperatures in °C)

- `thermal.steady_state(params, current_a, ambient_c)` → `[winding, housing, board, ambient]` in °C (`thermal.NODES`), the point `thermal.step` / `thermal.simulate(params, x0, times, currents)` settle at; `None` past thermal runaway. `thermal.copper_loss_w(params, winding_c, current_a)` in W.
- `thermal.time_to_limit_s(params, x, current_a, horizon_s=3600, resolution_s=0.25)` → `(seconds, "winding" | "board")`, or `(inf, "")` when no limit is reached within the horizon.
- `ThermalParams(...)` — one drive's winding / housing / board network; `.hot(k_sd=1.0)` returns the pessimistic network (each parameter with a prior spread moved to the hot side) and leaves the prior untouched; `winding_time_constant_s`, `housing_time_constant_s`, `board_time_constant_s`.
- `observer.start(params, t_s, board_c, ...)` → `ObserverState`; `observer.update(params, hot, state, t_s, current_a, board_c=, winding_c=, housing_c=)` → a new state; `observer.estimate(params, hot, state, current_a=None)` → `ThermalEstimate`. The board estimate follows the measured board, and `winding_hi_c` (what a protection reads) is never below the estimate + 2 sd.
- `observer.winding_from_resistance(params, resistance_ohm)` → °C; a measured winding temperature passed as `winding_c` pulls the estimate to it and resets the bound to estimate + 2 sd.

**Wires** (`from robot_thermal_performance import wire_thermal`)

- `wire_thermal.check_profile(wire, times, currents, ambient_c, start_c=None)` → `WireHeatVerdict` (`passed`, `peak_c`, `peak_at_s`, `margin_k`, `first_over_at_s`, `time_over_s`); `wire_thermal.simulate(...)` gives the temperature at each time.
- `wire_thermal.ampacity_a(wire, ambient_c)` is the continuous current that settles the conductor exactly at its insulation rating (`wire_thermal.steady_state_c`, `None` when it never settles); it scales with the bundling factor. `wire_thermal.time_constant_s(wire, ambient_c)` in s.
- `WireThermalParams(...)` — one insulated conductor per metre; `WireThermalParams.from_cable(cable)` reads a robot_models `Cable` by attribute, with no import; impossible geometry raises `ValueError`.

**The package**

- Every promised module imports with the standard library alone, and the package declares no runtime dependency.
- Every record type (`BurstRule`, `BurstState`, `BurstVerdict`, `ThermalParams`, `ThermalEstimate`, `ObserverConfig`, `ObserverState`, `WireThermalParams`, `WireHeatVerdict`) is a frozen, keyword-only dataclass.
- `robot_thermal_performance.__version__` is the released version (`0.1.0`, tag `v0.1`).

**Not promised** (here, used by this repo's own tests and report, free to change):

- `fit` (identify a drive's thermal parameters from a log) and `sim` (the E1 protocol and an arm duty cycle): proven on a hidden plant in simulation only; experiment E1 has not run on hardware.
- `drives.jmc_60asm400_ad60_thermal.thermal` and `drives.gim4305_10_thermal.thermal`: the winding and housing values are physics priors, not measurements, and will move when E1 runs.
- The numbers inside `drives.arm` (kt, resistance, hold currents): they follow the hardware. The promise is that the code, its cited sources and `docs/V1_RULE.md` agree.
- `_linalg`, `tools/`, `docs/build_report.py`, and the `msgs` extra (no robot_msgs adapter ships yet).
- A hardware claim. Nothing here has been checked against a measured winding temperature; this repo never opens a device.

## Release gate

Good, for v0.1, is every line of [API](#api) holding: `tests/test_api.py` has one test per line, with public imports
only, no network and no device. The promise → test table, what the gate cannot prove, and the proof that it can fail
are in [docs/explanation/release-gate.md](docs/explanation/release-gate.md). Rerun the whole suite:

```bash
env -u VIRTUAL_ENV uv run --directory /home/bam/robot_thermal_performance --frozen --extra test pytest -q
```
