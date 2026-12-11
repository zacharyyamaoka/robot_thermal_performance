# Servo M4 · S7 / S9 · can16-bench-rotor · thermal twin (2026-12-10)

**S7 = partial (twin), S9 = partial (twin). Neither qualifies the real unit:** every sensor here is simulated, and there is
no physical calibration on record for CAN 16.

| file | what |
|---|---|
| `acceptance-runs.json` | the two robot_skills `run_acceptance_test` results (`only=S7`, `only=S9`; mode `twin`), also saved under `~/.local/share/robot_acceptance_twin/can16-bench-rotor/` at 2026-12-11T05-07-14Z and 05-07-15Z (the firmware-twin S9 receipt is recorded after these, in `../servo-m4-s9-firmware-twin-2026-12-10/`) |
| `controls.json` | each gate, nominal, under every fault and under every benign condition: status and measurements |
| `controls-with-truth.json` | the same rows plus the hidden plant's 1 Hz trace (gitignored, about 0.9 MB; regenerate it with the command below) |
| `score.json` | the independent judge's verdict on every row (`tools/servo_m4_score.py`) |

## Observed (nominal)

- **S7**, the burst rule at its limits (12 A held, with a 22.77 A burst for 5 s every 60 s, for 26 min). The hidden winding peaks at
  47.46 °C. The gate's upper bound peaks at 57.48 °C, against a 145 °C cap. The board thermistor peaks at 47 °C, against 80 °C. The thermistor
  stays within 3.86 °C of the prior model, inside the 5 °C limit.
- **S9**, 30 min of the 10 stock CAN 16 tapes (`servo-roadmap-sim-769YYg`, looped 38.91×). The hidden winding peaks at 22.54 °C and the
  gate's upper bound at 36.78 °C. The thermistor peaks at 25 °C. There are 0 faults and 0 aborts. The drift, friction-wear and fault-channel parts
  are **not judged**.

## Negative controls (score: 0 false pass, 0 false fail; 6 of 7 faults caught, 1 MISS)

| gate | case | answer | hidden peak winding / board °C |
|---|---|---|---|
| S7 | cap below peak (the gate's own control) | fail | 47.5 / 46.0 |
| S7 | thermistor stuck at 25 °C | fail | 47.5 / 46.0 |
| S7 | current sense reads 0.55× | fail, caught only by the thermistor-vs-model check | 84.1 / 80.5 |
| S7 | warm room, 30 °C (benign) | pass | 55.9 / 54.0 |
| S9 | fault code 33 at 15 min (the gate's own control) | fail | 22.5 / 24.2 |
| S9 | 22.77 A d-axis current stuck from 5 min | fail (the firmware trips at 80 °C, code 38) | 81.4 / 80.5 |
| S9 | stuck d-axis current and a dead thermistor | fail (the flat-line check) | 136.6 / 110.6 |
| S9 | thermistor stuck at 25 °C | **partial = MISS** | 22.5 / 24.2 |
| S9 | warm room, 30 °C (benign) | partial | 30.2 / 31.9 |

## Findings

1. **S9 cannot prove the thermistor.** The free-rotor sweep warms the board by about 2 °C, so a dead sensor looks the same as a working one.
   S7's heated burst is the only gate that proves it. This is pinned as a strict xfail in `tests/test_servo_m4_can16.py`.
2. **The winding cap is never the limit that binds on this plant.** The r4.11's 80 °C board trip fires first in every case where the firmware can
   see heat. Even with the trip blinded (a dead thermistor plus 22.77 A stuck for 25 min), the hidden winding reaches 136.6 °C, not 145 °C.
3. **Under-reported current fools the observer.** With the current sense at 0.55×, the gate's winding upper bound (about 54 °C) sits **below** the hidden
   winding (84 °C). Only the thermistor-vs-model check catches this fault. The observer's bound is only as good as the logged current.

## Not judged (left open, never guessed)

- **Whether the winding bound holds for CAN 16 (this is why S7 is partial, since 2026-12-10).** The prior's board-only `winding_hi_c` is not a bound for every
  prior-consistent plant. On S7's own burst duty it held on as little as 4.7 % of samples, with a median of 92.8 % across 8 plants
  (`../servo-m2-can16-thermal-id-2026-12-10/thermal-id.json`, `summary.board_only.held_out.s7_burst_duty`). The winding staying under the cap here is shown
  for `test_hidden_truth`'s plant only.

- **S9 homing drift.** `sim2real cards/servo_gates.STOP_ALLOCATION_MRAD` has no CAN 16 entry, and the tapes contain no homing.
- **Friction growth over the wear-in.** The tapes' plant is fixed.
- **The firmware fault channel.** The MuJoCo tapes have none; S9 counts only tape aborts and the emulated over-temperature trip (code 38).
- **The thermistor's physical calibration, the current-sense gain, the winding resistance and Kv** for CAN 16. None of these is on record. The twin uses
  the most pessimistic Kv recorded for a 60ASM400 (113.834) and reads the tape torque as rotor-side torque.

## Reproduce

```bash
ROBOT_ACCEPTANCE=~/.local/share/robot_acceptance_twin /home/bam/robot_skills/.venv/bin/python /home/bam/robot_thermal_performance/tools/record_servo_m4_acceptance.py --evidence-out /home/bam/robot_thermal_performance/docs/evidence/servo-m4-can16-thermal-2026-12-10
```

## Input validation (peer mutation report, 2026-12-10)

A peer's mutation test fed `check()` a single sample, and it scored S7 as pass. Each gate now fails, and never passes, on any of these:

- a timeline shorter than its 1800 samples at 1 s
- a timeline that is out of order
- time, current and board streams of different lengths
- for S7, any sample where the logged current differs from the stock duty (`s7_request` clipped by the shipped BurstRule, replayed on the same board readings), with a tolerance of 0
- for S7, the board peak above 80 °C, or any fault code or abort

The tests are in `tests/test_servo_m4_can16.py`. They were red before the fix and are green after it.
