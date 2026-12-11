# Do E1's resistance checks narrow the 99-member winding envelope? (2026-12-10)

**Yes. Calibrating the ensemble on an E1 record with resistance checks halves the in-service envelope (median paired
mean-margin ratio 0.48 of the uncalibrated prior's), and the bound still meets `BOUND_HOLDS` on all 32 runs on 16 NEW
plants.** The missing-check control (the same E1, checks withheld) narrows it only to 0.78. With the checks, the bound is narrower than
the control on every run (paired ratio 0.60, range 0.45-1.00). The resistance checks are used at CALIBRATION only;
in service every arm sees the board and current alone. Simulation only: no threshold, lock, deployment or
`observer.py` change. The estimator is the unchanged `winding_bound_ensemble` one; only its 99 members' distribution
differs.

- Tool: `tools/winding_bound_calibrated.py`. Its protocol was committed before the evaluation (`b3a3a97`). Raw:
  `winding-bound-calibrated.json`. Tests: `tests/test_winding_bound_calibrated.py` (ruler identity, protocol constants and
  seed disjointness, prior arm = the unchanged members, posterior/prior member pairing, verdicts, plant 200
  reproduces).

```bash
env -u VIRTUAL_ENV uv run --directory /home/bam/robot_thermal_performance --frozen --extra test python tools/winding_bound_calibrated.py run --out docs/evidence/winding-bound-calibrated-2026-12-10
```

## Observable when

| | calibration (E1 on the bench, rotor at rest) | in service |
|---|---|---|
| board temperature | 1 Hz, whole °C after 0.3 °C noise | the same |
| phase current | logged | logged |
| winding (resistance check) | every 60 s per E1's table; current paused 1.5 s before each; 2.5 °C noise (1 % of R) | **none**: the rotor moves and the duty cannot pause |
| operator rules | heat step-down at a board reading > 55 °C (first 5 min), abort at a board reading ≥ 60 °C or R-winding ≥ 90 °C | none |
| ambient | the calibration day's | drawn independently (another day) |
| hidden truth | never | never |

## Arms (identical in-service estimator: max over 99 members of winding mean + 2 sd, board + current only)

| arm | members drawn from |
|---|---|
| `prior` | the catalog prior's stated spread (the existing 99 members) |
| `calibrated_with_R` | the stock fit's posterior on E1 with its resistance checks; member k = posterior × exp(z_k × posterior sd), the same z_k as prior member k |
| `calibrated_without_R` | the same, the fit given the E1 record without its checks (the missing-check control) |

## Results: 16 new plants (seeds 200-215) × 2 held-out duties

| arm | runs meeting 0.99 | lowest share held | median mean margin | paired mean-margin ratio to prior: median (range) | median max margin | worst max margin |
|---|---|---|---|---|---|---|
| prior | 32/32 | 1.000 | 17.5 °C | — | 24.1 °C | 151.8 °C |
| **calibrated with R** | **32/32** | 1.000 | **8.6 °C** | **0.48 (0.22-0.70)** | 17.3 °C | 45.8 °C |
| without R (control) | 32/32 | 1.000 | 14.1 °C | 0.78 (0.22-1.00) | 22.0 °C | 45.1 °C |

Per duty (median mean margin, median true rise): 12 A heat/cool 21.7 → 9.6 °C with R (16.5 without R) on a 18.9 °C
rise. Burst duty 13.5 → 6.8 °C (11.2) on an 8.6 °C rise. All three arms PASS, so the stop rule did not fire.

## What the numbers do not show, and where the width is left

- **The maximum margin is set at start-up, not by the parameters.** Checked on plant 200 only: the with-R bound's
  maximum (21.2 °C) is at t = 1 s on both duties; after 300 s the maximum is 14.5 / 11.8 °C. That is
  each member's initial winding uncertainty (`ObserverConfig.initial_sd_c` 8 °C, so +16 °C at start). It is why the
  max-margin ratio (0.73) improves less than the mean (0.48). The start-up bound is `observer.py`'s, another lane's;
  it is not changed here.
- **Weak E1 excitation limits the gain.** Where the board forced E1's heat current down (plant 214 at 8 A, 209 at 6 A),
  the with-R and control arms come out almost the same (19.7 vs 20.0 °C mean margin on 214's 12 A run).
- **The pause changes E1.** With the 1.5 s pauses, a dev-plant smoke run (plant 0, not evaluated) kept 16 A and then
  aborted at 524 s, where M2's pause-free record had stepped down to 14 A. No new plant aborted.
- **Over-coverage is unchanged in kind.** 0 misses in every arm: each member's own ±2 sd stacks on the parameter
  spread. 32 runs cannot certify a 1 % tail.
- **The posterior has no correlations.** FitResult keeps marginal sds only, so members are drawn independently per
  parameter. The full covariance might narrow further or under-cover; untested.
- **Not covered:** the R-check's R₀ reference (assumed exact), the vFOC check's own copper heating, plants outside the
  prior's spread, time-to-limit, and firmware derate in service.
