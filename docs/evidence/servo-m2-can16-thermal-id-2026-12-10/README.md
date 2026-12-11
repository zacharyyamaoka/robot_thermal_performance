# Servo M2 on CAN 16: thermal identification in simulation (2026-12-10)

**The stock fit (`robot_thermal_performance.fit`) on a simulated E1 heating and cooldown record beats the catalog
prior on every one of 8 hidden plants, but only when E1's resistance checks are logged.** With them, the held-out winding
open-loop RMS error falls from a median of 4.62 °C to 0.72 °C on a 12 A heat/cool run (worst plant 7.80 → 1.37 °C).
**From the board thermistor alone (what CAN 16 logs today) the winding branch is not identifiable:** C_w and G_wh stay at
0.96 / 0.98 of their prior spread, and the posterior's held-out winding error is worse than the prior's on 2 of 8 plants
(burst duty: 6 of 8). Simulation only. No gate is judged and no hardware was touched.

- Tool: `tools/servo_m2_can16_thermal_id.py` (run below). Raw per-plant results: `thermal-id.json` (8 plants × 2
  channel sets: posterior, truth, prior, spreads, held-out scores).
- Tests: `tests/test_servo_m2_can16_thermal_id.py`. It checks that the plant integrator agrees with the library below the
  board sensor's 0.3 °C noise, that seed 0 reproduces from scratch, that E1's abort is enforced, and it pins the three
  findings below.

```bash
env -u VIRTUAL_ENV uv run --directory /home/bam/robot_thermal_performance --frozen --extra test python tools/servo_m2_can16_thermal_id.py run --out docs/evidence/servo-m2-can16-thermal-id-2026-12-10
```

## What ran

| piece | what |
|---|---|
| unit | `can16-bench-rotor`'s drive as Servo M4 records it: JMC 60ASM400 + AD60 10:1 on a moteus r4.11 |
| prior | `drives/jmc_60asm400_ad60_thermal.py`, the catalog prior Servo M4 still judges with |
| hidden plants | 8 seeds. Every one of the 9 parameters is drawn log-normally from the prior's OWN stated spread, with ambient U(18, 28) °C. This file's own RK4 at 0.1 s integrates them, never `thermal.simulate`. |
| training record | E1 (docs/EXPERIMENTS.md) at 1 Hz: heat from 16 A, stepped down 2 A while the board **reading** passes 55 °C in the first 5 min; bursts at the rule's 22.77 A; E1's abort (board reading ≥ 60 °C or R-winding ≥ 90 °C) cuts current and keeps logging |
| channels | `board_only`: r4.11 board thermistor (whole °C after 0.3 °C noise) + logged current. `board_plus_resistance`: plus E1's voltage-FOC resistance check every 60 s (2.5 °C noise). CAN 16 has no motor thermistor. |
| held out | `heat_cool_12a`: 20 min at the r4.11's 12 A continuous, then 25 min off. `s7_burst_duty`: 22.77 A for 5 s every 60 s for 30 min. Each is scored open loop from its first board reading, and through the observer fed board readings only. |
| fit | `fit(PRIOR, …, free=all 9)`, MAP Levenberg–Marquardt in log space. `identified` is FitResult's own convention: posterior sd < 0.5 × prior sd. |

E1 per plant: heat current 14, 12, 16, 8, 16, 16, 16 and 6 A. Plant 7's board loss is 10× the prior, so its E1
**aborted at 1625 s**: the board read 62 °C (61.7 °C true) and current was 0 A after that.

## Held-out error, prior → posterior (median over 8 plants; worst in brackets)

| record, metric | prior | board_only fit | board + resistance fit |
|---|---|---|---|
| 12 A heat/cool, winding open-loop RMS | 4.62 (7.80) | 2.77 (9.74), lower on 6/8 | **0.72 (1.37), lower on 8/8** |
| 12 A heat/cool, winding open-loop max | 7.11 (11.58) | 5.07 (11.25), 5/8 | **1.47 (2.22), 8/8** |
| 12 A heat/cool, observer winding RMS | 5.57 (17.59) | 3.04 (9.58), 7/8 | **0.54 (1.28), 8/8** |
| burst duty, winding open-loop RMS | 2.80 (7.50) | 2.05 (8.47), 2/8 | **0.63 (1.45), 7/8** |
| burst duty, observer winding RMS | 3.50 (18.61) | 1.81 (9.22), 4/8 | **0.55 (1.28), 7/8** |
| 12 A heat/cool, board open-loop RMS vs reading | 5.56 (38.73) | 0.43 (0.72), 8/8 | 0.43 (0.68), 8/8 |

All values in °C. Both fits fix the board's own prediction. Only the resistance checks fix the winding.

## Parameters: identified on how many of 8 plants (median posterior/prior sd)

| parameter | board_only | board + resistance |
|---|---|---|
| C_w winding heat capacity | **0/8 (0.96)** | 2/8 (0.52) |
| G_wh winding → housing | **0/8 (0.98)** | 5/8 (0.39) |
| C_h housing heat capacity | 3/8 (0.50) | 8/8 (0.24) |
| G_ha housing → ambient | 1/8 (0.67) | 6/8 (0.32) |
| C_b board heat capacity | 0/8 (0.70) | 0/8 (0.66) |
| G_ba board → ambient | 0/8 (0.79) | 0/8 (0.67) |
| G_bh board → housing | 7/8 (0.34) | 8/8 (0.27) |
| k_b board loss per A² | 8/8 (0.30) | 8/8 (0.28) |
| P_idle board idle draw | **0/8 (0.98)** | 5/8 (0.40) |

**Unidentifiable, stated plainly:**
- **Board only:** the winding's heat capacity and its coupling to the housing are not identified on any plant: they stay at their
  prior. So M2 cannot claim a fitted winding from CAN 16's current channels, and the board-only posterior should not
  replace the prior's winding branch.
- **With resistance checks:** C_w is still at the threshold (median 0.52) and is identified on only 2/8 plants. The winding's
  time constant is the weakest link, even though held-out winding error falls on every plant.
- **On a plant whose board limits E1** (plant 7, 6 A heat, winding only 29 °C), neither winding parameter is identified
  even with resistance checks (0.78 / 0.87).
- The board's own C_b and G_ba are never identified (0.66–0.79). This is the known E1 limit; E1's optional step 3b is the
  documented fix.

## Findings beyond M2

- **The catalog prior's hot bound misses prior-consistent plants.** The observer's `winding_hi_c` on the prior
  (`hot_k_sd` 1) sits below the true winding for 95 % of the burst-duty run on plant 7, and for 54–79 % of the runs on
  plants 5 and 6 (`hi_bound_holds_share` 0.05, 0.21, 0.24; 0.46 and 0.25 on heat/cool). Servo M4's S7/S9 judge the winding
  with this prior's `winding_hi_c`, so a cool nominal run there does not by itself establish thermal safety.
- **A fitted model's hot bound is not guaranteed either.** With resistance checks, plant 2's posterior bound holds on
  only 73 % (heat/cool) and 70 % (burst) of samples: the posterior spread is tighter than its remaining bias. On the other 7
  plants it holds on at least 97 % of samples (plant 5's heat/cool run: 97 %).
- **Plant 7's simulated E1 needed the abort.** The first run had no abort: plant 7's bursts took the board to 68.9 °C, and
  the fit on that record made held-out winding error worse (5.56 → 12.11 °C). With E1's abort enforced it improves
  (5.56 → 1.17 °C). The tool now enforces the abort; the test pins it.

- **One fit stopped at the iteration cap:** plant 2's board-only fit ran the stock fit's full 40 iterations, so its numbers are where the cap left it, not
  a converged fit. Every other fit converged in 11-38 iterations; plant 2's board + resistance fit took 14. (A peer's
  diagnostic on the pre-abort plant 7 record found 160 iterations converge at 57; that record is superseded.)

## Not judged (left so, never guessed)

- **Physical fidelity:** a simulation cannot say whether CAN 16's real network looks like these plants. The plants share
  the 3-node model structure the fit assumes, so model-form error is not tested.
- **Current-sense gain:** this fit trusts the logged current. Servo M2's torque-scale fit (T6, sim2real
  `bench_rotor_m2`) corrects torque, not the current reading.
- **Firmware derate in held-out runs:** on the 12 A held-out run, plant 7's board passes the r4.11's 80 °C fault
  (106 °C true) and plant 3's passes the 60 °C derate (70 °C). The held-out records do not model the firmware's derate or trip; they compare predictions
  of the same current only.
- **CAN 16's motor identity and board mounting:** these are taken from Servo M4's record. G_bh is a wide prior.
- **The resistance check itself:** E1's voltage-FOC R-check is assumed to deliver a 2.5 °C winding reading. It has not
  been run on CAN 16.

## Next runnable step

E1 on CAN 16 with resistance checks, booked by the rig's owner (this repo never touches a rig). Then run
`fit(PRIOR, …, winding=…)` on that log. The board-only route cannot replace the prior's winding branch.
