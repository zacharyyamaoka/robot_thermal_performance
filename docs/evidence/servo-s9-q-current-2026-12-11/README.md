# Servo M4 · S9 · can16-bench-rotor · thermal input from the twin's q_A at command receipt (2026-12-11)

**q_a coverage verdict: FAIL** (`readings_reproduce`, fail-closed: the five unit runs' q_A readings are not the recorded proxy readings). **Calibrated bound arm: 21/21 runs, 37,800/37,800 samples held, worst margin +0.986 °C (plant 214).** Proxy coverage verdict: PASS, byte-identical to `4c1641b`. Controls: 20/20 on each arm plus 1/1 refusal, with 0 false passes and 0 false covers. **S9 stays partial.** The q_A input changes the thermal picture by noise only. The proxy's 1 s RMS is 0.70 %
above the twin's q_A over the sweep (0.074558 vs 0.074039 A, +1.40 % in I²), which is consistent with Zach's +1.46 % on the
stock sequence. Margins move by about 1e-5 °C.

All of this is simulated. No CAN adapter was opened, nothing moved, and no hardware was touched.

- **What the q_A channel is.** `MoteusFeedback.q_current_a` on the driver_moteus firmware twin is `board.status.q_a` at
  command receipt: `current_source: "twin_firmware_q_a (controller state, ideal current loop; not ADC)"`. It is controller
  state, not a measured phase current. Nothing here validates a real ADC, the board's current sense or its faults.
  `current_channel_proxy` stays **unjudged** with the q_A input too, and its text now says so. `friction_wear`,
  `sub_turn_drift` and `thermal_mechanical` are unchanged.
- **Protocol.** `PROTOCOL.md` was committed at `3cae7ad`, before the implementation (`f522124`) and before any run.
  No threshold, cap, ruler or gate was added or changed, no gate was locked, and the judge
  (`tools/servo_s9_calibrated.py`) and `KT_OUTPUT_NM_PER_A` are unchanged.

## Where the runs are

Raw root (Zach's recovery root; every output was written there): `/archive/datasets/bam_rig/servo_m2_review/can16-s9-recovery-mNR1vePr/`.
`SHA256SUMS-root.txt` lists every file there. This folder holds copies of the q_a runs (`q_a/`) and the scores (`score/`).
The proxy runs stay in the root only: they are replays of the committed `25af9c7` runs.

- Code: thermal `lane/s9-q-current` @ `f522124` (clean). Driver `lane/q-current-feedback` @ `0769830` (clean), venv
  `/home/bam/driver_moteus/.claude/worktrees/q-current-feedback/.venv`. That commit was later rebased onto local main as
  `1d8aab6`. The patch is identical (`git range-diff`: `=`), and none of the peer commits underneath it touch the S9 path.
  Each run records `provenance.driver_moteus = {commit, dirty, path}`.
- Each case ran as a persistent user systemd unit, `servo-s9-<ci>-<case>-mNR1vePr`. The list is in the root's `units`
  file, and the launcher is `score/dispatch.sh`.

## Proxy reproduction (the default path is unchanged)

All 9 proxy cases equal the `25af9c7` runs on readings, truth trace, drift, firmware and home. They differ only in the
new label fields (`current_input`, `current_source`, the `current_channel` and `current_channel_proxy` text),
`provenance.driver_moteus` and `took_s`. Zach confirmed this independently. On the proxy runs, the judge's
`score.json` is byte-identical to `25af9c7`'s, and `s9-coverage.json` is byte-identical to `4c1641b`'s
(sha256 `1da8a850…`).

## Per case: q_a / proxy (unchanged calibrated judge; bound = max over 99 E1-calibrated members of mean + 2 sd)

| case | status | peak winding bound °C | hidden peak °C | min margin °C | held / 1800 | sweep 1 s RMS A | peak 1 s RMS A |
|---|---|---|---|---|---|---|---|
| nominal | partial / partial | 39.25 / 39.25 | 22.489 / 22.489 | 1.32676 / 1.32675 | 1800/1800 / 1800/1800 | 0.074039 / 0.074558 | 0.13424 / 0.13516 |
| board_fault | fail / fail | 39.25 / 39.25 | 22.489 / 22.489 | 1.32686 / 1.32685 | 1800/1800 / 1800/1800 | 0.052250 / 0.052616 | 0.13424 / 0.13516 |
| slipped_reference | fail / fail | 39.25 / 39.25 | 22.489 / 22.489 | 1.32676 / 1.32675 | 1800/1800 / 1800/1800 | 0.074071 / 0.074590 | 0.13424 / 0.13516 |
| small_slip | partial / partial | 39.25 / 39.25 | 22.489 / 22.489 | 1.32676 / 1.32675 | 1800/1800 / 1800/1800 | 0.074040 / 0.074558 | 0.13424 / 0.13516 |
| post_home_board_fault | fail / fail | 39.25 / 39.25 | 22.489 / 22.489 | 1.32676 / 1.32675 | 1800/1800 / 1800/1800 | 0.074039 / 0.074558 | 0.13424 / 0.13516 |
| camera_absent | fail / fail | — / — | — / — | — / — | — / — | — / — | — / — |
| hot_start_2s | fail / fail | — / — | 37.464 / 37.464 | — / — | — / — | 0.074039 / 0.074558 | 0.13424 / 0.13516 |
| hot_start_300s | fail / fail | — / — | 30.749 / 30.749 | — / — | — / — | 0.074039 / 0.074558 | 0.13424 / 0.13516 |
| warm_start_1200s | partial / partial | 40.25 / 40.25 | 24.009 / 24.009 | 1.34166 / 1.34165 | 1800/1800 / 1800/1800 | 0.074039 / 0.074558 | 0.13424 / 0.13516 |
| **coverage (5 unit + plants 200–215)** | | | | **worst +0.98643 / +0.98639** (plant 214) | **37800/37800 · 37800/37800**; runs meeting ruler **21/21 · 21/21** | | |

- camera_absent refuses at the first home, so there is no sweep and nothing to bound. On the hot starts the judge refuses
  the estimate (not at rest), so there is no bound; the hidden peak is the start state.
- **The 16 plant runs depend on the current input.** `plant_run` steps each plant with the nominal run's
  `truth.unit_current_a`. `evaluate` on the q_a runs therefore heats plants 200–215 with the q_A current. They are in
  `score/q_a/s9-coverage.json`, with the per-plant min margin equal to the proxy's to within 2e-5 °C.
- **The q_a coverage verdict is FAIL** (`score/q_a/s9-coverage.json`, `readings_reproduce`, fail-closed). Its `same_unit.readings_reproduce` compares
  the readings with the recorded proxy runs (`servo-m4-s9-firmware-home-2026-12-10`), and q_A readings are a different
  channel. The calibrated arm itself meets the ruler on 21/21 runs. The gate still anchors to the `4c1641b` proxy-duty
  record (it does not check the duty's current source), as the protocol stated beforehand. This lane does not re-anchor it.

## Controls

| set | correct | false pass | false cover |
|---|---|---|---|
| 20 calibrated controls on the proxy runs | 20 / 20 | 0 | 0 |
| 20 calibrated controls on the q_a runs | 20 / 20 | 0 | 0 |
| missing_current_channel (q_a input, `--drop-current-channel`) | 1 / 1 refused | — | — |

The refusal control (`q_a/run-missing_current_channel.json`, exit code 3): `{"status": "refused", "refusal":
"MissingCurrentChannel", "reason": "t=0.000 s (home): the reply carries no q_current_a; S9 refuses rather than fall back to
the torque proxy", "measurements": []}`. Nothing is judged, and there is no proxy fallback.

## Reproduce

```bash
env -u VIRTUAL_ENV /home/bam/driver_moteus/.claude/worktrees/q-current-feedback/.venv/bin/python /home/bam/robot_thermal_performance/tools/servo_m4_s9_firmware.py run --current-input q_a --out /tmp/run-nominal.json
```

```bash
env -u VIRTUAL_ENV uv run --directory /home/bam/robot_thermal_performance --frozen --extra test python tools/servo_s9_calibrated.py controls --runs docs/evidence/servo-s9-q-current-2026-12-11/q_a --out /tmp/s9-q-controls
```

No real receipt and no new twin receipt were written. S9 stays **partial**.
