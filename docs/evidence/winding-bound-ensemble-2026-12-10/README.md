# Winding upper bound from a prior ensemble, board only (2026-12-10)

**PASS against the existing ruler on all 32 fresh held-out runs, at a large width cost.** A 99-member ensemble drawn
from the catalog prior's stated spread was run through the stock observer, fed only board readings and logged current.
Its bound (the maximum over members of winding mean + 2 sd) held above the true winding on 100 % of samples in every
run. The stock `winding_hi_c` met the same ruler on only 10 of 32 runs (as low as 19 % held, falling short by up to
10.6 °C). The price: the ensemble's bound sits a median 13.4 °C above the true winding, about as much again as the
winding's own rise (median ratio 0.95 on the 12 A run, 1.10 on the burst run). The worst case is 51.4 °C above, on a 20.8 °C
rise. Simulation only: no threshold, gate or `observer.py` change.

- Tool: `tools/winding_bound_ensemble.py`. Its protocol was committed **before** the evaluation ran (`be9ceb8`):
  K = 99, member seeds 900000+, fresh plants 100-115, the ruler imported, and stop on any miss.
- Raw: `winding-bound.json` (per plant and run: share held, mean/max margin, worst shortfall, true rise, for both
  methods). Tests: `tests/test_winding_bound_ensemble.py` (ruler identity, protocol constants, verdict consistency,
  plant 100 reproduces from scratch).

```bash
env -u VIRTUAL_ENV uv run --directory /home/bam/robot_thermal_performance --frozen --extra test python tools/winding_bound_ensemble.py run --out docs/evidence/winding-bound-ensemble-2026-12-10
```

## The issue it addresses

The Servo M2 CAN 16 thermal-ID evidence found that the observer's one-sided hot model (`hot_k_sd` 1: every parameter 1
prior sd pessimistic) misses plants drawn from that same prior. This experiment took the smallest case: board only, the
catalog prior, no E1 fit. That is CAN 16 in service today and what Servo M4 judges with. The posterior case (after an E1 fit) and the
time-to-limit start bound (`observer.py`, another lane) are not touched.

## Method (fixed before the run)

| piece | what |
|---|---|
| members | 99 parameter sets, each of the 9 parameters log-normal with the prior's own sd |
| why 99 | if the plant is exchangeable with the members, P(plant above every member) = 1/(K+1) = 1 %, the ruler's allowance |
| per member | stock `ob.start` / `ob.update`, unchanged, on board readings (whole °C) and logged current only |
| bound | max over members of (winding mean + 2 sd); no weighting, dropping or scaling |
| plants | 16 fresh draws (seeds 100-115) from tools/servo_m2_can16_thermal_id.draw_plant, RK4 plant, ambient U(18, 28) °C |
| runs | `heat_cool_12a` (12 A 20 min, 25 min off) and `s7_burst_duty` (22.77 A, 5 s per 60 s, 30 min), at 1 Hz |
| ruler | `BOUND_HOLDS` = 0.99 per run, imported from tests/test_hidden_truth.py (scored on every 1 Hz sample) |
| baseline | stock `ob.estimate(PRIOR, PRIOR.hot(1), …).winding_hi_c` on the same samples, `observer.py` at 359445d |

## Results (16 fresh plants)

| | runs meeting the ruler | lowest share held | worst shortfall | median mean margin | median max margin | mean margin / true rise (median) |
|---|---|---|---|---|---|---|
| **ensemble**, 12 A heat/cool | **16/16** | 1.000 | 0 °C | 17.5 °C | 27.2 °C | 0.95 |
| **ensemble**, burst duty | **16/16** | 1.000 | 0 °C | 9.6 °C | 16.9 °C | 1.10 |
| stock `winding_hi_c`, 12 A heat/cool | 5/16 | 0.193 | −10.6 °C | 2.9 °C | 14.5 °C | 0.15 |
| stock `winding_hi_c`, burst duty | 5/16 | 0.227 | −3.4 °C | 2.1 °C | 14.6 °C | 0.21 |

Median true winding rise: 19.9 °C (12 A) and 9.5 °C (burst). Compute: 99 observer updates per tick, ≤ 2.9 ms per
1 Hz sample on this machine under load (the stock observer's budget is 1 ms for one update).

## What it costs and what it does not show

- **Width.** On a 12 A run whose winding rises about 20 °C, the bound reads about 17 °C above the truth on average and
  up to 51 °C at worst (plant 102). A protection reading it trips early. Against the 145 °C class-F limit, that is
  derating paid for not measuring the winding. E1's resistance checks (M2 evidence: held-out winding RMS 0.72 °C) are
  the way to buy it back.
- **Over-coverage.** 0 misses where the 1 % argument allows about 1 in 100. The max of (mean + 2 sd) stacks each member's
  own 2 sd on top of the parameter spread, so it is more conservative than the argument needs. Narrowing it
  (a quantile, fewer members, member weighting by board fit) would be a NEW method. Per the stop rule, none was tried on these
  plants. It needs its own fresh plants.
- **Only plants inside the prior.** Plants and members come from the same distribution: the claim is exactly as good as
  the prior's stated spread. A plant outside it (model-form error, a wrong R₀, an unmodelled heat path) is not covered.
- **32 runs cannot certify a 1 % tail.** 32/32 is consistent with the 1 % allowance; it does not prove a miss rate
  under 1 %.
- **Not covered:** time-to-limit (reads the hot model in `observer.py`), the posterior case after an E1 fit, and firmware
  derate in the held-out runs.
