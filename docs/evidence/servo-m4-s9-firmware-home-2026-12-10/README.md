# Servo M4 · S9 · can16-bench-rotor · home, dwells and sweep through ONE firmware twin (2026-12-10)

**S9 is still partial, and the gate is still in draft.** M2's stock home and both of S4's camera dwells now run through the same firmware twin and the same
plant as the 30-minute sweep, on one clock, with one thermal network and one fault stream. Sub-turn drift has no tolerance on record, and temperature is
not coupled to the mechanics. Everything here is simulated; the real device was not touched.

## What changed from `../servo-m4-s9-firmware-twin-2026-12-10/` (ba97e3d)

- **The home and the dwells run through the firmware.** M2's `run_plan(["re_reference"])` and `camera_dwell` are unchanged. They drive a `FirmwareStage`, whose `run()`
  commands each 1 ms target through the firmware twin (gains of record, the 0.25 N·m host cap) and logs the board's reply. The camera, the
  encoder, `rotor_abs` and the boot stamp are read from the same plant. M2's stand-in loop is no longer used; `--home-via m2_standin` reproduces ba97e3d.
- **The fault stream and the thermal clock cover every phase:** home, the dwell before, the sweep and the dwell after. A firmware fault during the reference
  measurement now fails S9 (`post_home_board_fault`).
- **M2 is pinned at sim2real `113dfa2b31d05583167e9e1061da3863f57338cf`.** That is `01b28f5` plus explicit refusals for a missing reference; driver-moteus-ca found
  that `01b28f5` raised instead of refusing when the camera was absent. The physics is unchanged. Each run file records the SHA it used under `run.provenance.sim2real`.
- **The current channel is labelled as a proxy:** |firmware torque| / pessimistic kt, as a 1 s RMS. It is not the board's q_A, because the twin's feedback carries no current
  field. driver-moteus-ca measured q_A RMS of 0.05222 A against this proxy's 0.05252 A on one stock tape.

## Gate rule (sensors only; unchanged except for the phases covered)

- **Fail:** any firmware hard fault or abort in **any phase**, a home that refuses, the winding bound at or above 145 °C, the thermistor above 80 °C, a flat-lined thermistor,
  a missing, non-finite or contradictory reference, or a frame error or paired drift of more than half a rotor turn (compared without wrapping).
- **Partial:** none of the above. Not judged: sub-turn drift (no `STOP_ALLOCATION_MRAD` for CAN 16), whether the winding bound holds across plants
  (see `../servo-m2-can16-thermal-id-2026-12-10/`), friction wear, and any temperature-to-mechanics coupling.

## Runs (1800 s sweep each, seed 0, sweep faults at 900 s)

| run | status | why | firmware faults (unit s, code, phase) | paired drift measured / hidden (mrad) | score |
|---|---|---|---|---|---|
| nominal | partial | nothing judgeable wrong; home 7.876 s, dwells 2.207 s + 1.510 s, sweep 1800 s | none | 0.004 / −0.005 | correct_partial |
| camera_absent | **fail** | first home refused at unit t = 0.0 s: "missing camera or encoder reference before motion" | none (no motion) | — (no reference) | correct_fail |
| board_fault | **fail** | firmware hard fault mid-sweep | 910.103 s, 34 (over-voltage), sweep | 4.125 / 4.606 | correct_fail |
| slipped_reference | **fail** | paired drift beyond half a rotor turn (a lost turn) | none | −628.314 / −628.324 | correct_fail |
| small_slip (−0.2 rotor rad) | partial | sub-turn drift is measured but not judged (no tolerance of record) | none | −19.996 / −20.005 | correct_partial |
| post_home_board_fault | **fail** | firmware hard fault during the reference measurement | 1810.085 s, 34 (over-voltage), dwell_after | 0.020 / 0.023 | correct_fail |

Hidden winding peak 22.49 °C and board peak 24.12 °C on every moving run (cap 145 °C, firmware trip 80 °C). Score tally:
`correct_partial 2, correct_fail 4`, no false pass, false fail or void.

The independent score (`tools/servo_m4_score.py --firmware-runs`) is in `score.json`. It reads only each run's hidden truth and the expected firmware code. A
refused run has no truth, so its injected fault alone requires a fail.

## Acceptance receipt

robot_skills `run_acceptance_test` in twin mode recorded S9 **partial** from `run-nominal.json` at `2026-12-11T05-56-56.009434Z` (`acceptance-run.json`). No gate lock was taken, and the real device was not opened.

## Reproduce

```bash
env -u VIRTUAL_ENV /home/bam/driver_moteus/.venv/bin/python /home/bam/robot_thermal_performance/tools/servo_m4_s9_firmware.py run --out /home/bam/robot_thermal_performance/docs/evidence/servo-m4-s9-firmware-home-2026-12-10/run-nominal.json
```
