# S7 on the twin with the E1-calibrated ensemble (2026-12-10)

**S7 of `can16-bench-rotor` is recorded `pass` in the twin acceptance root**, through the ordinary stock path
(robot_skills `run_acceptance_test`, an S7-only partial run, stamp `2026-12-11T06-00-05.609551Z`; that partial run reads
amber as a whole, as every partial run does). Every stock S7 leg and limit is unchanged. Two things change: the winding
upper bound is the E1-calibrated 99-member ensemble instead of the catalog prior's hot model, and the thermistor's model is
the calibrated board prediction. On 21 controls the independent score finds **0 false passes and 0 false fails**. This is
simulation only. It is not a physical qualification of CAN 16, there was no hardware, and no limit was edited.

| leg (stock limit) | nominal | why it now judges |
|---|---|---|
| winding upper bound < 145 °C | 57.99 °C (hidden 47.46 °C) | calibrated ensemble; coverage 32/32 on new plants (fa2415b), anchored by hash |
| board thermistor ≤ 80 °C | 47 °C | unchanged |
| faults and aborts = 0 | 0 | unchanged |
| burst excitation exact | 0 mismatches, 226512.4 A²s | unchanged |
| thermistor within 5 °C of the model | 1.41 °C | the model is the E1-calibrated board prediction, fixed before S7 runs |
| thermistor swing ≥ 0.2 × model swing | 1.094 | unchanged |

Before this, the same S7 read `partial` with the prior, whose board-only bound held on as little as 4.7 % of samples of a
prior-consistent plant.

## How it is built

- `tools/servo_s7_calibrated.py`: the calibration reference (`calibrate`), the gate (`gate S7`) and the controls (`controls`).
  It runs over the stock `servo_m4_can16.check()` through a default-off `estimate` hook (agreed with the S7/S9 owner; with
  it off the path is unchanged, and their tests pass before and after). The hook runs only after `check()`'s own input
  checks; a refused input fails closed.
- `calibration.json`: E1 with its 1.5 s-paused resistance checks on the unit's simulated plant (seed 400, your qualify
  seed), fitted from readings only: 16 A, 17 iterations, board RMS 0.41 °C, R-check RMS 2.67 °C. It carries its own E1
  observations, so the gate re-derives the posterior every time.
- `tools/servo_s7_calibrated_score.py`: the independent judge. It reads only the answers, the hidden truth and the ruler (`BOUND_HOLDS`,
  parsed from tests/test_hidden_truth.py), and it never imports the driver.
- `tools/record_servo_s7_calibrated.py`: the bridge into robot_skills' stock tree (the twin root only).
- `acceptance-run.json`: the receipt. `controls.json` + `score.json`: every case and its verdict
  (`controls-with-truth.json`, 1.3 MB with traces, is regenerable and gitignored).

```bash
env -u VIRTUAL_ENV uv run --directory /home/bam/robot_thermal_performance --frozen --extra test python tools/servo_s7_calibrated.py controls --calibration docs/evidence/servo-s7-calibrated-2026-12-10/calibration.json --out docs/evidence/servo-s7-calibrated-2026-12-10
```

## What it refuses

| input | rule | control → answer |
|---|---|---|
| missing data, ragged or short stream | stock `check()` (unchanged, still first) | covered by tests/test_servo_m4_can16.py and the estimate-path test |
| no calibration | refuse | `no_calibration` → fail |
| wrong identity | deployment, CAN id and drive record must be this unit's | `calibration_other_unit` (CAN 13), `calibration_other_deployment` → fail |
| stale | the prior's sha256 must match the drive record of today | `calibration_stale_prior` → fail |
| wrong units | (s, A, degC) for the calibration and the readings | `calibration_units_kelvin`, `readings_units_milliamp` → fail |
| bad reference | missing field, non-finite value, a fit at its 40-iteration cap, ≠ 99 members, a posterior not reproduced by its own E1, no resistance checks | `calibration_missing_field`, `_nan`, `_not_converged`, `_tampered_posterior`, `_without_checks` → fail |
| unanchored coverage evidence | must be the fa2415b blob, read from git (sha256 `9ea751d2…`), with all 32 runs ≥ BOUND_HOLDS | `coverage_summary_only`, `coverage_tampered` → partial (never pass) |
| hot start | the board must not move more than 2 × 0.6 °C × √(2/30) = 0.31 °C between the first and last 30 s of S7's own 120 s idle window | `hot_start_2s` (−2.27 °C), `hot_start_300s` (−0.73 °C) → fail |

The rest rule comes from the stock noise model (`ObserverConfig.board_sd_c`, the 2-sd convention of `winding_hi`), not
from a number picked here. It refused **0 of 200** rested starts (100 noise seeds × nominal and warm room).

## Controls against the hidden truth (independent score)

| case | answer | hidden peak winding | bound held | verdict |
|---|---|---|---|---|
| nominal | pass | 47.5 °C | 100 % | correct |
| warm_room (30 °C) | pass | 55.9 °C | 100 % | correct |
| low_cap (stock negative) | fail: winding leg | 47.5 °C | 100 % | correct |
| low_current_gain (0.55× sense) | fail: board, faults, excitation, thermistor −40 °C | **84.1 °C** | **73.7 %** | correct |
| dead_thermistor | fail: thermistor −22 °C and flat-line | 47.5 °C | **32.7 %** | correct |
| warm_start_1200s (passes the rest rule) | pass | 47.5 °C | 100 % | correct |
| 15 refusal cases above | fail / partial as listed | — | — | correct |

## Failures recorded, not hidden

- **The ensemble alone does not survive two realistic faults.** Under a low current-sense gain and a dead thermistor, the
  bound sits below the true winding on 26 % and 67 % of samples. S7 still fails both, because the stock
  plausibility legs catch them (the thermistor is 40 °C and 22 °C off its model). The winding leg is only as good as the
  inputs those legs vouch for. Your `archive-qualify/` run found the same; it is preserved here byte for byte.
- **A hot start can break the bound; this plant just doesn't show it.** Your warm-restart negative
  (`archive-observer-restart/`, plant 302: 95.6 % held, 0.24 °C short) is the evidence. On S7's own plant, the bound
  happened to hold even on unchecked 2 s / 300 s / 1200 s hot starts. Its start-up margin (+13 to +16 °C) covered the
  stored heat. So the rest rule is a fail-closed precondition backed by 302, not by this plant. A warm start the rule
  cannot see (a housing still warm while the board is steady) is covered here only by that start-up margin.
- **Coverage is only as good as the prior's spread.** It was shown on plants drawn from it (fa2415b), not on a plant
  outside it.

## Not judged here

- Physical calibration of CAN 16's thermistor and current sense. That belongs to the real-mode run; a twin run neither
  needs it nor claims it.
- S9, which is the S7/S9 owner's lane and was not touched. The time-to-limit start bound (`observer.py`) is another lane's.

## Preserved inputs (copied from /archive/datasets/bam_rig/servo_m2_sim/)

| file | sha256 |
|---|---|
| archive-qualify/qualify.py | 19b8597c… |
| archive-qualify/results.json | 16f7b1be… |
| archive-observer-restart/replay.py | a0373380… |
| archive-observer-restart/302.json | 16b0ab7a… |
| archive-observer-restart/300, 301, 303.json | 208444b5…, 9c78f2e1…, 7c4e9ae3… |
