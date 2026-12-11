# Servo M4 · S9 · can16-bench-rotor · winding leg judged with the E1-calibrated ensemble (2026-12-11)

**S9's winding leg is now judged, because the calibrated bound's coverage was measured on S9's own 30-minute duty.
S9 is still partial, and the gate is still in draft.** Friction wear, sub-turn drift and thermal-to-mechanical coupling stay
unjudged. The current channel is still a proxy derived from torque. Everything here is simulated; no hardware was touched.

## What was asked, and the protocol

The S9 answer's `winding_hi_peak_c` came from the stock prior observer, which reads only the board, and
`winding_bound_coverage` was left unjudged. This lane runs the E1-calibrated 99-member bound that calibrated S7 uses
(`servo_s7_calibrated.winding_hi`, max over members of mean + 2 sd) on the actual S9 firmware-twin duty. The protocol
was fixed in `a1063ab` before the evaluation ran; it is in the docstring of `tools/servo_s9_calibrated.py`.

- **Recorded data was not enough, so S9 was re-run.** The earlier run files keep only the peak winding. Their current is rounded
  to 5 decimals and covers only the sweep, not the ~10 s of home and dwell heat before it. `servo_m4_s9_firmware.run`
  now records the hidden winding at every reading and the exact per-second current the network integrated. The seed-0 re-runs
  reproduce the committed `servo-m4-s9-firmware-home-2026-12-10` readings exactly (5/5 runs), so they are the same duty.
- **Same unit.** The calibration reference is `servo-s7-calibrated-2026-12-10/calibration.json`, read from git at `6a122be`. It was made
  BEFORE any S9 run, from readings only. E1 was re-made on the plant that S9 heats (thermal plant sha256 `f9c4950b…`) with
  the reference's seed (400), and its observations equal the reference's. `reference_problem` is applied unchanged.
- **Ruler:** `BOUND_HOLDS` = 0.99, imported from `tests/test_hidden_truth.py` and scored on every one of the 1800 samples the judge reads.

## Coverage (`s9-coverage.json`, landed at `4c1641b`): PASS

Runs scored: the unit (seed 0) on every S9 case that completes a sweep, plus plants 200-215. Each plant is
calibrated by its own E1 and stepped with the nominal unit's exact current.

| arm | runs meeting ruler | samples held | worst margin | median mean margin | unit peak bound / hidden |
|---|---|---|---|---|---|
| **calibrated (gated)** | **21 / 21** | **37800 / 37800** | **+0.99 °C** (plant 214) | 4.01 °C | **39.25 / 22.49 °C** |
| prior 99-member ensemble (reported) | 21 / 21 | 37800 / 37800 | +2.60 °C | 6.69 °C | 39.34 / 22.49 °C |
| stock prior observer (today's S9 answer, reported) | **13 / 21** | 29634 / 37800 | **−1.04 °C** | 1.92 °C | 36.77 / 22.49 °C |

- **Today's S9 number was not a bound even on this unit.** The stock prior observer held on only 41.6 % of the unit's
  samples (worst −0.80 °C) and missed on plants 202, 211 and 214. It stays unjudged on the prior path.
- **The duty barely heats the winding** (hidden rise ≈ 0.2 °C). The calibrated bound's peak is set by its start-up
  spread (the initial-sd lane, as fa2415b found), not by the duty, so its peak (39.25 °C) is not below the prior observer's.
- Plant 200's fit stops at the 40-iteration cap, as it did in fa2415b. It is scored and flagged; the gate would refuse such a reference
  for its own unit.

## Gate: what is judged now

The winding leg is judged against the 145 °C cap of record **only** if all of these hold:

- the reference passes `reference_problem`
- it is byte-for-byte the reference this record measured (sha256)
- fa2415b's population record passes
- this S9 record, read from git at `4c1641b` and matched by sha256, re-derives PASS from its own runs
- the sweep starts at rest

The rest check is S7's two-sigma rule (0.31 °C) applied over the sweep's first 120 s, after subtracting the calibrated model's predicted change.

## S9 runs, before and after

| run | before (prior path) | after (calibrated) | winding leg | bound held on truth |
|---|---|---|---|---|
| nominal | partial, coverage unjudged | **partial, coverage judged** | pass, 39.25 < 145 | 1800/1800, margin ≥ 1.33 °C |
| camera_absent | fail (home refused) | fail (home refused) | — | — |
| board_fault | fail (code 34) | fail (code 34) | pass | 1800/1800 |
| slipped_reference | fail (lost turn) | fail (lost turn) | pass | 1800/1800 |
| small_slip | partial | partial, coverage judged | pass | 1800/1800 |
| post_home_board_fault | fail (code 34, dwell_after) | fail (code 34, dwell_after) | pass | 1800/1800 |

Unjudged after: `friction_wear`, `sub_turn_drift`, `thermal_mechanical`. The current is still `|torque| / pessimistic kt`.
In the twin the plant is heated by that same proxy, so this coverage is for the twin's channel. It says nothing about the board's real q_A.

## Controls (`controls.json`, `score.json`): 20 / 20 correct, 0 false passes, 0 false covers

| control | expected | answer |
|---|---|---|
| prior_only (today's path) | partial, not covered | partial, coverage unjudged |
| no_calibration / other_unit (CAN 13) / stale_prior / tampered_posterior / without_checks | fail | fail, each with its refusal reason |
| calibration_other_e1 (valid, E1 seed 401) | partial, not covered | partial: "measured with a different calibration reference" |
| calibration_other_plant (valid, plant 201 labelled CAN 16) | partial, not covered | partial: same reason |
| s9_coverage_tampered / summary_only | partial, not covered | partial: "not the graded 4c1641b record" |
| cap_at_hidden_peak (cap 22 °C, hidden 22.49 °C) | fail | **fail** on `winding_hi_peak_c` |
| hot_start_2s / hot_start_300s (after S7) | fail | fail: board moved −1.97 / −0.70 °C vs +0.00 predicted |
| warm_start_1200s | judged on truth | admitted, partial, covered; bound held 1800/1800 (margin ≥ 1.34 °C, hidden peak 24.04 °C) |

The warm start passes the rest check, and its bound still holds on the truth. This record does not claim coverage for non-rest
starts in general.

## Reproduce

```bash
env -u VIRTUAL_ENV /home/bam/driver_moteus/.venv/bin/python /home/bam/robot_thermal_performance/tools/servo_m4_s9_firmware.py run --out /tmp/run-nominal.json
```

```bash
env -u VIRTUAL_ENV uv run --directory /home/bam/robot_thermal_performance --frozen --extra test python tools/servo_s9_calibrated.py controls --runs docs/evidence/servo-s9-calibrated-winding-2026-12-11 --out /tmp/s9-controls
```

## Acceptance receipt (twin)

`tools/record_servo_s9_calibrated.py` records the nominal run's calibrated judgement through robot_skills'
`run_acceptance_test` in twin mode. It is an S9-only partial run under `can16-bench-rotor`, stamp `2026-12-11T09-17-11.113039Z`,
saved as `~/.local/share/robot_acceptance_twin/can16-bench-rotor/2026-12-11T09-17-11.113039Z.json` and copied to
`acceptance-run.json`. S9 is **partial**. Unjudged: `friction_wear`, `sub_turn_drift`, `thermal_mechanical`,
`current_channel_proxy`; the last is now a named leg in every S9 answer, not only a note. The winding leg passed at
39.25 °C, below the 145 °C cap of record, with coverage anchored at `4c1641b`. No real-mode receipt was written and no gate lock was taken.
