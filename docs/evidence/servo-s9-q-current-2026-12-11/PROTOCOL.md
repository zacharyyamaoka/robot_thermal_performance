# S9 · can16-bench-rotor · thermal input from the twin's q_A at command receipt: protocol (fixed before any run)

Written and committed BEFORE the implementation, the runs and the scoring. Nothing below is tuned after a run.
Everything is simulated: no CAN adapter is opened, no hardware is touched, nothing moves.

## Question

S9's thermal channel today is a PROXY: `|firmware torque_nm| / pessimistic output kt` (`servo_m4_can16.KT_OUTPUT_NM_PER_A`),
1 s RMS. driver_moteus now carries the board's q-axis current in `MoteusFeedback.q_current_a`. On the firmware twin
that is `board.status.q_a` at command receipt. When S9's thermal input is that channel instead of the proxy:

1. does the E1-calibrated winding bound (unchanged judge) still hold on the hidden winding, on every S9 run and
   control the calibrated record ran; and
2. how do peak winding bound, hidden peak, minimum margin and the 1 s RMS current compare with the proxy-driven runs
   already committed at `25af9c7` (`docs/evidence/servo-s9-calibrated-winding-2026-12-11/`)?

## Input, fixed here

- **Thermal input = `q_current_a` sampled at command receipt, 100 Hz in the sweep** (every command frame: the home
  and dwells at M2's 1 ms command tick, as today), squared, integrated over each thermal second and square-rooted:
  1 s RMS, exactly the proxy's path with `abs(fb.torque_nm) / kt` replaced by `abs(fb.q_current_a)`.
- That one value both steps the hidden thermal network and is the current reading the judge reads. This is how the
  proxy path works today; only the source changes.
- WHY at receipt and not a tick-integrated RMS: a moteus answers a frame's reads while processing it, so the host
  only ever sees the value current when the reply is formed. Zach measured the difference on the stock CAN 16 sequence
  (46.36 s, 1,390,800 firmware ticks; `/archive/datasets/bam_rig/servo_m2_review/can16-s9-current-8odPCe`, read-only):
  tick RMS 0.0746064 A, 100 Hz at receipt 0.0746272 A, torque proxy 0.0751504 A (+1.464 % in the I² integral; the
  proxy is under the tick truth in 2 of 46 whole seconds).
- **Source label**, written in every run JSON and answer: `current_source: "twin_firmware_q_a (controller state, ideal
  current loop; not ADC)"` (driver_moteus `TWIN_CURRENT_SOURCE`). It is the firmware's commanded/limited q-axis current
  under an ideal current loop. It is not a measured phase-current ADC reading, and nothing here claims a physical-current
  measurement or a real ADC or fault validation. The proxy runs carry `current_source: "torque_proxy …"`.
- **Missing channel → refusal.** With `--current-input q_a`, a reply whose `q_current_a` is `None` raises a named
  refusal (`MissingCurrentChannel`). It never falls back to the torque proxy, and never treats None as 0 A.
- `--current-input` defaults to `proxy`. With the default, the tool must reproduce the committed nominal run's readings
  bit for bit (`run-nominal.json` `run.readings`, current_a and board_c). This is checked before any q_a run is scored.
- `KT_OUTPUT_NM_PER_A` is unchanged.

## Runs (all 1800 s sweeps, seed 0, home through the firmware; the exact set of the calibrated record)

nominal, board_fault, slipped_reference, small_slip, post_home_board_fault, camera_absent, hot_start_2s,
hot_start_300s, warm_start_1200s. The hot starts use the same `start_state` vectors as the committed runs, read from
their `run.truth.start_state`.

## Scoring (the judge is unchanged)

- `tools/servo_s9_calibrated.py controls` runs unchanged on the q_a run directory. That means the same 20 cases, the
  same expected answers, the same `score()`, the same `BOUND_HOLDS` (imported from `tests/test_hidden_truth.py`, never
  restated) and the same cap of record.
- One added control: **missing_current_channel**. A q_a run on a unit whose feedback lacks `q_current_a` must refuse
  with `MissingCurrentChannel` before any sample is judged. Expected: refusal (counted correct only if it refuses).
- Reported per run, q_a vs proxy: calibrated peak winding bound, hidden peak winding, minimum margin (bound − hidden
  over the 1800 judged samples), samples held, sweep 1 s RMS current (mean over the sweep and peak second), status.
- Known and stated now: the coverage record the gate anchors to (`4c1641b`) was measured on the proxy duty. The
  unchanged gate does not check the duty's current source, so on a q_a run it will still say "covered". This lane
  does not change that. Its own bound-vs-hidden check on every q_a run (`score()`'s FALSE_COVER) is the evidence of
  whether the bound holds on q_a-driven heat.

## What does not change

- No threshold, cap, tolerance, ruler or gate is added, tightened or loosened. No gate is locked. All acceptance
  stays provisional. S9 stays **partial**.
- The frozen rulers (`tests/test_hidden_truth.py` `BOUND_HOLDS` and the rest) are not edited.
- `unjudged["current_channel_proxy"]` stays unjudged for physical current. Its text changes to say that a twin q_A
  controller-state channel now exists and was compared, and that no real ADC or fault validation exists. Every other
  unjudged leg (`friction_wear`, `sub_turn_drift`, `thermal_mechanical`, and any physical, law, stop or wear leg) is
  kept exactly.
- No real receipt is written. No new twin receipt is written.

## Stop rule

If the default (proxy) path does not reproduce the committed nominal readings bit for bit, stop: the comparison would
not be like for like. If any q_a run's calibrated bound falls under `BOUND_HOLDS` on its hidden winding, report it as
a FAIL of the bound on q_a duty. Nothing is tuned.
