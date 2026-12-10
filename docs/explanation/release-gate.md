# Release gate

**Good, for v0.1:** every promise in the README's [API](../../README.md#api) holds. `tests/test_api.py` has one test per
promise, named after it, calling the package the way a user does: public imports only, no network, no device, no numpy.
Its oracles are numbers worked by hand in the test, the cited table in `docs/V1_RULE.md`, and a fresh interpreter with
site-packages switched off.

Rerun, from any shell:

```bash
env -u VIRTUAL_ENV uv run --directory /home/bam/robot_thermal_performance --frozen --extra test pytest -q
```

The API gate alone:

```bash
env -u VIRTUAL_ENV uv run --directory /home/bam/robot_thermal_performance --frozen --extra test pytest -q tests/test_api.py
```

## Promise → test

| promise | test (`tests/test_api.py::…`) |
|---|---|
| `BurstRule(name=, continuous_current_a=, peak_current_a=, burst_s=5, period_s=60, board_burst_off_c=60, board_burst_on_c=55, phase_resistance_ohm=None, source="")` — one drive's burst budget. `capacity_a2s` = (I_peak² − I_cont²)·burst_s; also `refill_cap_a2_per_s`, `refill_at_rest_s`, `peak_to_continuous`. A rule that makes no sense (peak ≤ continuous, burst ≥ period, re-arm ≥ cut) raises `ValueError`. | `test_burst_rule_holds_a_full_burst_of_burst_s_and_refuses_a_rule_that_makes_no_sense` |
| `burst.update(rule, state, t_s, current_a, board_c=None, extra_heat_w=0.0)` → a new `BurstState` (the old one is never edited). A burst at `peak_current_a` from an empty bucket spends the budget in exactly `burst_s`; the current's sign does not matter. | `test_update_returns_a_new_state_and_a_full_strength_burst_spends_the_budget_in_burst_s` |
| `burst.verdict(rule, state, rest_current_a=0.0)` → `BurstVerdict`: `current_limit_a` is the peak while budget is left (`reason` `"ok"`) and the continuous current once it is spent (`"budget_spent"`), with `burst_s_left`, `budget_left_pct` and `next_full_burst_in_s`. | `test_verdict_says_clamp_to_peak_while_budget_is_left_and_to_continuous_once_it_is_spent` |
| A current at or below `continuous_current_a` never spends budget, however long it is held. | `test_a_current_at_or_below_continuous_never_spends_budget` |
| A spent budget refills at rest in `period_s − burst_s` and never faster; near the continuous current it refills at only I_cont² − I² (`burst.heat_rate_a2_per_s`), so the long-run RMS current stays at or below continuous. | `test_a_spent_budget_refills_at_rest_in_period_minus_burst_and_never_faster` |
| A measured board temperature at `board_burst_off_c` stops bursts (`reason` `"board_hot"`) until it falls to `board_burst_on_c`; a missing reading keeps the last one. | `test_a_hot_board_stops_bursts_at_board_burst_off_c_and_re_arms_below_board_burst_on_c` |
| `burst.burst_seconds_at(rule, state, current_a)` and `burst.seconds_until_burst(rule, state, burst_s, current_a, rest_current_a=0.0)` forecast any burst, not only a full-strength one (`inf` = never). | `test_burst_seconds_at_and_seconds_until_burst_forecast_a_weaker_burst` |
| `burst.update` never raises on a repeated or backwards time (it runs in a control loop: no time passes); a non-finite current raises `ValueError`. | `test_update_never_raises_on_a_repeated_or_backwards_time_and_refuses_a_non_finite_current` |
| `burst.update_all(rules, states, t_s, current_a, board_c=None)` steps every drive named in `rules`; a drive with no sample keeps its state. | `test_update_all_steps_every_named_drive_and_leaves_a_drive_with_no_sample_alone` |
| `burst.flux_brake_heat_w(torque_nm, velocity_rad_s)` and `burst.bus_regen_w(torques_nm, velocities_rad_s)` give regenerated power in W; passed as `extra_heat_w` it counts as the current that would make it, I² = W / (1.5·R), and needs `rule.phase_resistance_ohm`. | `test_flux_braking_heat_counts_as_current_and_the_bus_bounds_any_one_drive` |
| `drives.arm.RULES` — the five-bar arm's seven drives (`J1 J2 C1 W1 W2 W3 CLAW`), each a `BurstRule` with a cited `source`, 5 s per 60 s, peak and continuous current from the cited torque over that drive's own `KT_OUT_NM_PER_A`. Same keys: `PHASE_RESISTANCE_OHM`, `HOLD_CURRENT_A`; `FLUX_BRAKING` is a subset. Type defaults: `drives.jmc_60asm400_ad60.rule`, `drives.gim4305_10.rule`. | `test_arm_rules_names_the_seven_drives_and_every_rule_cites_its_source` |
| The per-drive table in [docs/V1_RULE.md](docs/V1_RULE.md) is the numbers the code enforces. | `test_the_rule_table_in_docs_v1_rule_md_is_the_numbers_the_code_enforces` |
| `drives.proposed_margins.PROPOSED` holds margins this package recommends (`rule`, `evidence`, `cost`); they are never applied to `RULES`. | `test_proposed_margins_are_never_applied_to_the_shipped_rules` |
| `thermal.steady_state(params, current_a, ambient_c)` → `[winding, housing, board, ambient]` in °C (`thermal.NODES`), the point `thermal.step` / `thermal.simulate(params, x0, times, currents)` settle at; `None` past thermal runaway. `thermal.copper_loss_w(params, winding_c, current_a)` in W. | `test_thermal_steady_state_is_where_a_long_simulation_settles_and_none_past_runaway` |
| `thermal.time_to_limit_s(params, x, current_a, horizon_s=3600, resolution_s=0.25)` → `(seconds, "winding" \| "board")`, or `(inf, "")` when no limit is reached within the horizon. | `test_time_to_limit_s_names_the_limit_reached_first_and_is_inf_when_none_is` |
| `ThermalParams(...)` — one drive's winding / housing / board network; `.hot(k_sd=1.0)` returns the pessimistic network (each parameter with a prior spread moved to the hot side) and leaves the prior untouched; `winding_time_constant_s`, `housing_time_constant_s`, `board_time_constant_s`. | `test_thermal_params_hot_is_the_pessimistic_network_and_leaves_the_prior_untouched` |
| `observer.start(params, t_s, board_c, ...)` → `ObserverState`; `observer.update(params, hot, state, t_s, current_a, board_c=, winding_c=, housing_c=)` → a new state; `observer.estimate(params, hot, state, current_a=None)` → `ThermalEstimate`. The board estimate follows the measured board, and `winding_hi_c` (what a protection reads) is never below the estimate + 2 sd. | `test_the_observer_follows_the_measured_board_and_gives_protection_a_winding_bound_above_its_estimate` |
| `observer.winding_from_resistance(params, resistance_ohm)` → °C; a measured winding temperature passed as `winding_c` pulls the estimate to it and resets the bound to estimate + 2 sd. | `test_a_measured_winding_temperature_pulls_the_estimate_and_its_bound_to_the_measurement` |
| `wire_thermal.check_profile(wire, times, currents, ambient_c, start_c=None)` → `WireHeatVerdict` (`passed`, `peak_c`, `peak_at_s`, `margin_k`, `first_over_at_s`, `time_over_s`); `wire_thermal.simulate(...)` gives the temperature at each time. | `test_check_profile_passes_the_readme_burst_and_fails_one_that_crosses_the_insulation_rating` |
| `wire_thermal.ampacity_a(wire, ambient_c)` is the continuous current that settles the conductor exactly at its insulation rating (`wire_thermal.steady_state_c`, `None` when it never settles); it scales with the bundling factor. `wire_thermal.time_constant_s(wire, ambient_c)` in s. | `test_ampacity_a_is_the_current_that_settles_the_conductor_exactly_at_its_rating` |
| `WireThermalParams(...)` — one insulated conductor per metre; `WireThermalParams.from_cable(cable)` reads a robot_models `Cable` by attribute, with no import; impossible geometry raises `ValueError`. | `test_wire_thermal_params_from_cable_reads_a_cable_by_attribute_with_no_import` |
| Every promised module imports with the standard library alone, and the package declares no runtime dependency. | `test_every_promised_module_imports_with_the_standard_library_alone` |
| Every record type (`BurstRule`, `BurstState`, `BurstVerdict`, `ThermalParams`, `ThermalEstimate`, `ObserverConfig`, `ObserverState`, `WireThermalParams`, `WireHeatVerdict`) is a frozen, keyword-only dataclass. | `test_every_record_type_is_a_frozen_keyword_only_dataclass` |
| `robot_thermal_performance.__version__` is the released version (`0.1.0`, tag `v0.1`). | `test_the_version_is_the_release_this_gate_was_cut_for` |

Full suite: 85 passed, 2 xfailed (2026-12-10, v0.1; 24 of them in `tests/test_api.py`), twice in a row from a fresh
environment (`uv run --isolated`, `VIRTUAL_ENV` cleared), inside the device-free sandbox. The two strict xfails are
findings kept on purpose, not gaps in this gate: the wrist's datasheet rule fails the pessimistic thermal model
(`drives/proposed_margins.py`, Zach's call), and experiment E1 does not pin down two board parameters.

## What the first run of this gate found

- **`docs/V1_RULE.md`'s table had J2 and C1 the wrong way round.** The code moved their kt, resistance and peak current
  with the motors on 2026-11-22 (the CAN 12 / 13 swap); the table still showed 2026-11-20. The code was right; the
  table, the Kv order and the flux-braking sentence are corrected, and the table is now a promise with its own test.
- **`pyproject.toml` named a `ServoState` adapter that does not exist.** The comment now says so, and the `msgs` extra
  is listed as not promised.

## The gate can fail

Each promise broken on purpose in the worktree, `tests/test_api.py` rerun, then restored (2026-12-10):

| break | result |
|---|---|
| `BurstRule.refill_cap_a2_per_s` returns `capacity / burst_s` (a budget that refills in 5 s, not 55 s) | 4 failed, 20 passed: the rule, verdict, refill and forecast promises |
| `import numpy` added to `burst.py` | 1 failed, 23 passed: `test_every_promised_module_imports_with_the_standard_library_alone` |
| `docs/V1_RULE.md` put back to its committed text (J2 24.34 A, C1 22.77 A) | 1 failed, 23 passed: `test_the_rule_table_in_docs_v1_rule_md_is_the_numbers_the_code_enforces` |

Restored: 85 passed, 2 xfailed.

## What this gate cannot prove

- **That the numbers are right for the hardware.** No winding temperature is measured on any drive; the v2 winding
  and housing values are physics priors. `docs/EXPERIMENTS.md` E1 is what would turn them into measurements.
- **That a controller obeys the verdict.** This package answers "may it burst, clamp to what"; enforcing the clamp is
  the caller's.
- **`fit`, `sim`, the `*_thermal` drive records, `tools/` and the report builder.** They are tested elsewhere in the
  suite (`test_hidden_truth.py`, `test_thermal.py`) but not promised: see the README's "Not promised".
- **The README example's import of robot_models.** The gate reads a stand-in cable with the same attributes and gets
  the README's numbers (74.4 °C, 14.7 A, 20.1 s); robot_models is not a dependency of this package.

## Before the tag is pushed

`.github/workflows/publish.yml` publishes to PyPI on any pushed `v*` tag. Pushing `v0.1` is therefore a public package
release, not only a marker in git.
