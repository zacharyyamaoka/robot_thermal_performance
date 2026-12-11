# Servo M4 · S9 · can16-bench-rotor · the firmware twin on one simulated unit (2026-12-10)

**S9 is still partial.** The firmware's fault stream, its temperature telemetry and the paired home drift are now measured on
one coupled simulated unit. Sub-turn drift has no tolerance on record, and the home doesn't yet run through the firmware.
Everything here is simulated, and the real device was not touched.

## What is coupled, and what is not

| channel | how | coupled? |
|---|---|---|
| firmware ↔ mechanics | `driver_moteus.firmware_twin`, set up from CAN 16's config of record (M1's construction: kp/kd, 10:1), drives the sim2real M2 hidden `Plant` at `01b28f5` through `PlantJoint`. Its physics step is 6 ticks = 200 µs, which equals the plant's own `DT` | yes, one plant object |
| firmware → thermal → firmware | the firmware's torque is divided by the pessimistic output kt to give the current into the hidden thermal network (`tests/test_hidden_truth.py` TRUTH). The board thermistor reading (whole degrees, 1 Hz) is written back into the firmware, so its own 80 °C trip is live | yes |
| fault stream | the firmware's fault code and mode, read every 10 ms command. Codes 32–50 count as faults; limiter codes 96–105 are logged but aren't faults | yes |
| reference | M2's stock `re_reference` home, then S4's ruler (`camera_dwell` at joint 0, approached from below) before and after the sweep, on the same plant with the same record | same unit, but moved by M2's board-PD stand-in, **not** the firmware |
| temperature → friction / encoder | — | **no**: no law is on record and none is invented |

The motions are the five stock ff_fb tapes from `servo-roadmap-sim-769YYg`, each played out and mirrored back, followed by the stock 1 s settle. They repeat for
1800 s of commands at 10 ms. The tape feed-forward isn't used: it was computed for the July plant model.

## Gate rule (`tools/servo_m4_s9_firmware.py judge`, sensors only)

- **Fail:** any firmware hard fault or abort, the winding upper bound at or above 145 °C, the thermistor above 80 °C, a flat-lined thermistor,
  a reference measurement that is missing, non-finite or self-contradictory, or a frame error or paired drift of more than half a rotor turn (18° at
  the output, compared without wrapping).
- **Partial:** none of the above. Sub-turn drift is measured and reported but **not judged**, because CAN 16 has no `STOP_ALLOCATION_MRAD` entry.

## Runs (1800 s each, seed 0, fault at 900 s)

| run | S9 | firmware fault codes | limiter samples | measured drift mrad | hidden drift mrad | hidden peak winding / board °C | peak current A | peak tracking error rad | wall s | score |
|---|---|---|---|---|---|---|---|---|---|---|
| nominal | **partial** | [] | {} | -0.074 | 0.031 | 22.49 / 24.12 | 0.135 | 0.491 | 537.5 | correct_partial |
| board_fault | **fail** | [34] | {} | 0.209 | 0.019 | 22.49 / 24.12 | 0.135 | 0.491 | 421.1 | correct_fail |
| slipped_reference | **fail** | [] | {} | -628.393 | -628.288 | 22.49 / 24.12 | 0.135 | 0.783 | 583.1 | correct_fail |
| small_slip | **partial** | [] | {} | -20.074 | -19.969 | 22.49 / 24.12 | 0.135 | 0.491 | 438.0 | correct_partial |

The independent score (`tools/servo_m4_score.py --firmware-runs`, which reads only each run's hidden truth plus the expected firmware code) is in `score.json`.

The receipt is recorded through robot_skills `run_acceptance_test` (twin mode, `only=S9`, from `run-nominal.json` re-judged at record time):
`acceptance-run.json`, stamp `2026-12-11T05-08-23Z` (recorded after the thermal-only re-record, so it is the newest S9), **S9 = partial**.

## What a cool nominal run does NOT show

- **It doesn't show thermal safety.** On the free rotor with the 0.25 N·m host cap, the firmware's current peaks well under 1 A and the board barely warms. So S9's thermal
  passes are passes of a run that barely heats, not proof of margin. The declared caps (145 °C winding, 80 °C board) were never approached here;
  no cap crossing was measured.
- **The observer's upper bound is not a guarantee.**
  - In this repo's own thermal-only controls, under-reported current (sense gain 0.55×) put the gate's winding bound at about 54 °C while the hidden
    winding was at 84 °C (`../servo-m4-can16-thermal-2026-12-10/`).
  - The CAN 16 thermal-ID owner found that, after fitting, `winding_hi` sat below the hidden winding on up to 0.272 (continuous) and 0.297
    (burst) of samples in one plant (`../servo-m2-can16-thermal-id-2026-12-10/thermal-id.json`, `held_out_observer`).
  - S9 here judges with the unfitted prior's bound, so neither result is contradicted, but it isn't a safety proof either.

## Peer fixes folded in (2026-12-10)

- driver-moteus-71 reported that NaN drift fields judged partial and passed the rotor-turn check. Now a missing or non-finite reference fails closed, the compare
  no longer wraps (a whole output turn fails), and a paired drift that isn't after − before is rejected (`tests/test_servo_m4_s9_judge.py`, which was red before the fix).
  On the peer's own repro (this nominal file with all three drift fields set to NaN) the judge now returns `fail`.
- Moteus limiter code 102 showed up during a slip transient in a 20 s test sweep (none in these 1800 s runs). It is a limiter code, not a fault, so it is logged in `limiter_code_samples` and not counted as one.

## Reproduce

```bash
env -u VIRTUAL_ENV /home/bam/driver_moteus/.venv/bin/python /home/bam/robot_thermal_performance/tools/servo_m4_s9_firmware.py run --out /home/bam/robot_thermal_performance/docs/evidence/servo-m4-s9-firmware-twin-2026-12-10/run-nominal.json
```
