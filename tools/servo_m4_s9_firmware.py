"""Servo M4 gate S9 ("30 min sweep: no faults, under the cap, homing drift within S4") of can16-bench-rotor on ONE
simulated unit: the driver_moteus firmware twin drives the sim2real Servo M2 hidden plant for 30 min of repeated
stock-tape motions, the hidden thermal network heats from the firmware's own torque and feeds its board thermistor
back into the firmware, and the joint frame is measured against the M2 output-tag camera before and after.

    env -u VIRTUAL_ENV /home/bam/driver_moteus/.venv/bin/python \
        /home/bam/robot_thermal_performance/tools/servo_m4_s9_firmware.py run [--fault board_fault] [--out FILE]

WHAT IS COUPLED (one unit, one timeline, no alignment of separate plants):
- firmware <-> mechanics: ``driver_moteus.firmware_twin`` (the moteus mode machine, position loop, limits and fault codes)
  configured as driver_moteus M1 configures CAN 16 (its config of record: kp/kd, 10:1) pushes the M2 ``Plant`` object
  through ``PlantJoint``. ticks_per_step = 6 makes the firmware's physics step 6 x 33.3 us = 200 us = M2's own ``DT``,
  so the plant integrates exactly as it does under M2's harness; neither model is changed.
- firmware <-> thermal: the firmware's torque (output N.m, ratio 0.1 of record) over the pessimistic output kt is the
  phase current into tools/servo_m4_can16.py's hidden thermal network; the board thermistor reading (whole degrees,
  sim.board_reading) is written into the firmware with ``with_environment``, so its OWN over-temperature check runs.
  The fault stream is the firmware's feedback (fault code, mode), sampled every command.
- reference: M2's stock homing (``run_plan(["re_reference"])``) and S4's ruler (``camera_dwell`` at joint 0 approached
  from below) before and after the sweep, on the SAME plant object, with the SAME record. Paired drift = after - before.

WHAT IS NOT COUPLED (so S9 stays partial):
- the home and the camera dwells move the plant through M2's own board-PD stand-in (``Plant.run``), not the firmware;
- temperature does not change friction, backlash or the encoder (no wear law or thermal-mechanical law exists on record,
  and none is invented here);
- sub-turn drift has no tolerance: CAN 16 has no STOP_ALLOCATION_MRAD entry. The only drift judged is GEOMETRY: a frame
  off by more than half a rotor turn (SECTOR_RAD / 2, M2's wrong-turn rule) is a lost reference. Anything smaller is
  measured and reported, never judged.
"""

from __future__ import annotations

import argparse
import importlib.util
import json
import math
import random
import subprocess
import sys
import time
from dataclasses import replace
from pathlib import Path
from typing import Any

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
sys.path.insert(0, str(HERE.parent / "src"))

import servo_m4_can16 as m4  # noqa: E402

from robot_thermal_performance import sim  # noqa: E402
from robot_thermal_performance import thermal as th  # noqa: E402

SIM2REAL = Path("/home/bam/sim2real")
SIM2REAL_COMMIT = "01b28f56f838636c2dba74b27fa6ee7f89d1913b"  # S6/S8 landed (origin/main), per the dispatcher 2026-12-10
M2_PATH = "src/sim2real/hardware/bench_rotor_m2.py"
PIN_CACHE = Path.home() / ".cache" / "robot_thermal_performance" / "pinned"
CMD_DT_S = 0.01  # the stock tapes' control_period_s (manifest.json config.control_period_s)
TICKS_PER_STEP = 6  # 6 x (1 / 30 kHz) = 200 us = bench_rotor_m2.DT
FAULT_AT_S = 900.0  # mid-sweep
FAULTS = {
    "board_fault": "the bus steps to servo.max_voltage + 2 V at t = 900 s (driver_moteus M1's S5 mechanism): the "
                   "firmware's own over-voltage check must fault (code 34)",
    "slipped_reference": "at t = 900 s the board's turn count jumps by one rotor turn (the joint frame of record moves "
                         "36 deg at the output): the reference is lost",
    "small_slip": "at t = 900 s the rotor encoder origin slips 0.2 rotor rad (20 mrad at the output): REAL drift with no "
                  "tolerance of record, so it must be measured and left unjudged (partial), never passed",
}
HARD_FAULT_MODES = (1, 11)  # driver_moteus.acceptance HARD_FAULT_MODES: kFault, kPositionTimeout
HARD_FAULT_CODES = range(32, 51)  # driver_moteus.safety.HARD_FAULT_CODES (fw/error.h v1.0.0 hard faults)
LIMIT_CODES = range(96, 106)  # driver_moteus.safety: a code a mode shows while something limits it; not a fault


def load_m2(commit: str = SIM2REAL_COMMIT):
    """bench_rotor_m2 at ``commit`` (``git show SHA:path`` into a cache; never the working tree, which has diverged)."""
    target = PIN_CACHE / f"bench_rotor_m2_{commit[:12]}.py"
    if not target.exists():
        text = subprocess.run(["git", "-C", str(SIM2REAL), "show", f"{commit}:{M2_PATH}"], check=True,
                              capture_output=True, text=True).stdout
        target.parent.mkdir(parents=True, exist_ok=True)
        target.write_text(text)
    spec = importlib.util.spec_from_file_location(f"bench_rotor_m2_{commit[:12]}", target)
    module = importlib.util.module_from_spec(spec)
    sys.modules[spec.name] = module  # WHY: dataclasses resolve their module by name
    spec.loader.exec_module(module)
    return module


class PlantJoint:
    """The firmware's joint model over the M2 plant: position = the board's encoder (``Plant.raw``, output rad, its own
    noise), velocity = the rotor's at the output, ``step`` = one M2 physics step under the board's mean torque.

    WHY a shallow copy shares the plant: the firmware twin forks its joint with ``copy.copy`` every advance; the plant is
    one physical unit, so (like a shared MuJoCo world, firmware_twin.FirmwareState's docstring) it is stepped forward
    only, one physics step per firmware step."""

    def __init__(self, plant: Any, m2: Any) -> None:
        self.plant, self.m2 = plant, m2

    @property
    def position_rad(self) -> float:
        return self.plant.raw()

    @property
    def velocity_rad_s(self) -> float:
        return self.plant._wm * self.m2.RATIO / self.plant.ratio_config  # noqa: SLF001 - the board's encoder rate

    def step(self, torque_nm: float, dt_s: float) -> None:
        if abs(dt_s - self.m2.DT) > 1e-12:
            raise ValueError(f"physics step {dt_s} s != the M2 plant's {self.m2.DT} s")
        self.plant._step(torque_nm)  # noqa: SLF001


def tape_motions(tapes: Path = m4.TAPES) -> list[tuple[str, list[float], list[float]]]:
    """The five ff_fb stock tapes' (q_target, qd_target), each played forward then mirrored back to its start, so the
    loop repeats in place. WHY no tape feed-forward: tau_ff was computed for the July plant model; the firmware's own PD
    (gains of record) carries the motion."""
    out = []
    for name in ("gentle_step", "fast_step", "out_and_back", "zigzag", "chirp"):
        tape = m4.read_tape(tapes / f"{name}__sim__ff_fb.npz")
        q, qd = tape["q_target"], tape["qd_target"]
        out.append((f"{name}:out", q, qd))
        out.append((f"{name}:back", q[::-1], [-v for v in qd[::-1]]))
    return out


def run(fault: str | None = None, *, seed: int = 0, sweep_s: float = m4.SWEEP_S, fault_at_s: float = FAULT_AT_S,
        tapes: Path = m4.TAPES) -> dict:
    """One unit: home, measure, sweep on the firmware for ``sweep_s``, measure again. Returns readings, truth, evidence."""
    if fault is not None and fault not in FAULTS:
        raise ValueError(f"unknown fault {fault!r}; known: {sorted(FAULTS)}")
    from driver_moteus.acceptance import CAN16_BENCH_ROTOR as REC
    from driver_moteus.config import MoteusConfig, MoteusPidConfig
    from driver_moteus.firmware_twin import initial_state, step, with_environment
    from driver_moteus.types import MoteusCommand

    m2 = load_m2()
    truth_m = m2.draw_truth(seed)
    plant = m2.Plant(truth_m, seed)
    took = time.perf_counter()

    # ---- home (M2's stock procedure) and the BEFORE measurement (S4's ruler)
    record, did = m2.run_plan(plant, ["re_reference"], None)
    if record is None:
        return {"status": "fail", "reason": f"first home refused: {did}", "fault": fault, "seed": seed}
    enc0, cam0 = m2.camera_dwell(plant, 0.0, record.zero, approach=+1.0)
    truth0 = plant._qo - (plant.raw() - record.zero)  # noqa: SLF001 - hidden, for the scorer

    # ---- the firmware twin on this plant, configured from the record (driver_moteus M1's construction)
    rec = REC.config_of_record
    gains = MoteusPidConfig(kp=rec["servo.pid_position.kp"], ki=rec["servo.pid_position.ki"],
                            kd=rec["servo.pid_position.kd"], ilimit=rec["servo.pid_position.ilimit"],
                            iratelimit=rec["servo.pid_position.iratelimit"])
    config = MoteusConfig(rotor_to_output_ratio=rec["motor_position.rotor_to_output_ratio"], pid=gains)
    fw = initial_state(config, model=PlantJoint(plant, m2), ticks_per_step=TICKS_PER_STEP)
    max_voltage = float(fw.board.conf_get("servo.max_voltage"))
    fault_temp = float(fw.board.conf_get("servo.fault_temperature"))
    if abs(fw.physics_dt_s - m2.DT) > 1e-12:
        raise RuntimeError(f"firmware physics step {fw.physics_dt_s} != plant DT {m2.DT}")

    # ---- thermal: the hidden network from rest at its ambient, the board thermistor into the firmware
    tp, amb = m4.TRUTH, m4.TRUE_AMBIENT_C
    rise0 = th.steady_state(tp, 0.0, 0.0)
    x = [rise0[0] + amb, rise0[1] + amb, rise0[2] + amb, amb]
    rng = random.Random(seed + 7)
    fw = with_environment(fw, temperature_c=sim.board_reading(x[th.B], rng))

    motions = tape_motions(tapes)
    n_cmd = int(round(sweep_s / CMD_DT_S))
    per_s = int(round(m4.DT_S / CMD_DT_S))
    rest = int(round(m4.REST_BETWEEN_TAPES_S / CMD_DT_S))
    seq: list[tuple[float, float]] = []
    for _, q, qd in motions:
        seq += list(zip(q, qd)) + [(q[-1], 0.0)] * rest
    t_s, cur, board, faults, aborts, limits = [], [], [], [], [], {}
    modes_seen: dict[int, int] = {}
    i2_acc, last_fault, last_mode, peak_err = 0.0, 0, None, 0.0
    truth_w, truth_b = [], []
    for k in range(n_cmd):
        t = k * CMD_DT_S
        if fault and abs(t - fault_at_s) < 1e-9:
            if fault == "board_fault":
                fw = with_environment(fw, bus_voltage_v=max_voltage + 2.0)
            elif fault == "slipped_reference":
                plant._boot_turns -= m2.TAU  # noqa: SLF001 - the turn counter glitches by one rotor turn
            elif fault == "small_slip":
                plant._boot_turns -= 0.2  # noqa: SLF001 - the magnet slips 0.2 rotor rad
        q, qd = seq[k % len(seq)]
        cmd = MoteusCommand(position_rad=record.zero + q, velocity_rad_s=qd,
                            maximum_torque_nm=REC.host_max_torque_nm)
        fw, fb = step(fw, cmd, CMD_DT_S)
        peak_err = max(peak_err, abs((fb.position_rad - record.zero) - q)) if fb.mode == 10 else peak_err
        i = abs(fb.torque_nm) / m4.KT_OUTPUT_NM_PER_A
        i2_acc += i * i
        modes_seen[int(fb.mode)] = modes_seen.get(int(fb.mode), 0) + 1
        if fb.fault in HARD_FAULT_CODES and fb.fault != last_fault:
            faults.append((round(t, 3), int(fb.fault)))
        elif fb.fault in LIMIT_CODES:
            limits[int(fb.fault)] = limits.get(int(fb.fault), 0) + 1
        elif fb.fault and fb.fault != last_fault:
            faults.append((round(t, 3), int(fb.fault)))  # WHY fail closed: a code in neither table is counted as a fault
        if fb.mode in HARD_FAULT_MODES and fb.mode != last_mode:
            aborts.append(f"t={t:.2f} s mode {int(fb.mode)}")
        last_fault, last_mode = fb.fault, fb.mode
        if (k + 1) % per_s == 0:  # one thermal second: the RMS of the firmware's own torque
            i_rms = math.sqrt(i2_acc / per_s)
            i2_acc = 0.0
            t_s.append(float(len(t_s)) * m4.DT_S)
            cur.append(i_rms)
            board.append(float(fb.temperature_c))
            truth_w.append(x[th.W])
            truth_b.append(x[th.B])
            x = th.step(tp, x, i_rms, m4.DT_S)
            fw = with_environment(fw, temperature_c=sim.board_reading(x[th.B], rng))
    fw_end = fw

    # ---- the AFTER measurement, same plant, same record (the board stopped: M2's stand-in moves it, as before)
    enc1, cam1 = m2.camera_dwell(plant, 0.0, record.zero, approach=+1.0)
    truth1 = plant._qo - (plant.raw() - record.zero)  # noqa: SLF001
    readings = m4.Readings(tuple(t_s), tuple(cur), tuple(board), tuple(faults), tuple(aborts))
    return {
        "fault": fault, "seed": seed, "sweep_s": sweep_s, "readings": readings,
        "drift": {"before_frame_error_rad": cam0 - enc0, "after_frame_error_rad": cam1 - enc1,
                  "paired_drift_rad": (cam1 - enc1) - (cam0 - enc0)},
        "truth": {"output_minus_joint_before_rad": truth0, "output_minus_joint_after_rad": truth1,
                  "drift_rad": truth1 - truth0, "peak_winding_c": max(truth_w), "peak_board_c": max(truth_b),
                  "plant": {k: float(v) for k, v in vars(truth_m).items()}},
        "firmware": {"max_voltage_v": max_voltage, "fault_temperature_c": fault_temp, "modes_seen": modes_seen,
                     "limiter_code_samples": limits,
                     "peak_tracking_error_rad_in_position_mode": peak_err, "final_mode": int(fw_end.board.mode),
                     "physics_dt_s": fw_end.physics_dt_s},
        "home": {k: v for k, v in did.items() if k != "plan"},
        "took_s": round(time.perf_counter() - took, 1),
        "provenance": {"sim2real": f"{SIM2REAL_COMMIT} {M2_PATH}",
                       "driver_moteus": subprocess.run(["git", "-C", "/home/bam/driver_moteus", "rev-parse", "HEAD"],
                                                       capture_output=True, text=True).stdout.strip(),
                       "tapes": str(tapes)},
    }


SECTOR_RAD = 2 * math.pi / 10  # one rotor turn at the output: deployment.json gearbox 10:1 (M2's SECTOR_RAD)


def reference_problem(drift: dict | None) -> tuple[str | None, float, float, float]:
    """(why the before/after reference cannot be judged, before, after, paired). Fail closed: a missing or non-finite
    value, or a paired drift that is not after - before (it must be exactly that difference, as run() computes it)."""
    if not isinstance(drift, dict):
        return "no reference measurement", math.nan, math.nan, math.nan
    try:
        before, after, paired = (float(drift[k]) for k in ("before_frame_error_rad", "after_frame_error_rad",
                                                            "paired_drift_rad"))
    except (KeyError, TypeError, ValueError) as error:
        return f"reference measurement missing: {error}", math.nan, math.nan, math.nan
    if not all(math.isfinite(v) for v in (before, after, paired)):
        return "reference measurement not finite", before, after, paired
    if abs(paired - (after - before)) > 1e-12:
        return f"paired drift {paired!r} contradicts after - before = {after - before!r}", before, after, paired
    return None, before, after, paired


def judge(r: dict) -> dict:
    """S9 from what the unit's channels read (never the truth block)."""
    if r.get("status") == "fail" or "readings" not in r:
        return {"status": "fail", "measurements": [], "evidence": {"reason": r.get("reason")}}
    thermal = m4.check("S9", r["readings"], duration_s=r["sweep_s"])
    ms = list(thermal["measurements"])
    problem, before, after, drift = reference_problem(r.get("drift"))
    if problem:
        ms.append(m4._measure("reference_measurement_valid", problem, "", None, None, "fail"))
        ms.append(m4._measure("after_frame_error_off_by_a_rotor_turn", None, "", None, None, "fail"))
        wrong_turn = True
    else:
        # WHY no wrap (peer report 2026-12-10): remainder(x, 2 pi) would let a frame off by a whole OUTPUT turn read 0;
        # the camera dwell's angle is unwrapped, so the frame error is compared as it is measured
        wrong_turn = abs(after) > SECTOR_RAD / 2 or abs(drift) > SECTOR_RAD / 2
        ms.append(m4._measure("reference_measurement_valid", True, "", None, None, "pass"))
        ms.append(m4._measure("paired_home_drift_mrad", round(drift * 1e3, 3), "mrad", None, None, "unjudged"))
        ms.append(m4._measure("after_frame_error_off_by_a_rotor_turn", wrong_turn, "", None, None,
                              "fail" if wrong_turn else "pass"))
    unjudged = dict(thermal["evidence"]["unjudged"])
    unjudged.pop("fault_channel", None)  # the firmware's own fault stream is read now
    unjudged.pop("homing_drift", None)
    unjudged["sub_turn_drift"] = ("measured (paired_home_drift_mrad) but not judged: CAN 16 has no STOP_ALLOCATION_MRAD "
                                  "entry, so only a lost rotor turn (> SECTOR_RAD / 2, M2's geometry) is a fail")
    unjudged["home_through_firmware"] = ("the home and the camera dwells use M2's board-PD stand-in on the same plant, "
                                         "not the firmware twin")
    unjudged["thermal_mechanical"] = "temperature does not change friction or the encoder: no law of record"
    status = "fail" if thermal["status"] == "fail" or wrong_turn else "partial"
    return {"status": status, "measurements": ms,
            "evidence": {**thermal["evidence"], "unjudged": unjudged, "firmware": r["firmware"], "home": r["home"],
                         "drift": r.get("drift"), "provenance": r["provenance"],
                         "coupled": ["firmware twin <-> M2 plant (one Plant object, physics step 200 us)",
                                     "firmware torque -> hidden thermal network -> board thermistor -> firmware",
                                     "firmware fault stream (fault code + mode every 10 ms command)"]}}


def _plain(v: Any) -> Any:
    if isinstance(v, m4.Readings):
        return {"t_s": list(v.t_s), "current_a": [round(c, 5) for c in v.current_a], "board_c": list(v.board_c),
                "fault_codes": [list(f) for f in v.fault_codes], "tape_aborts": list(v.tape_aborts)}
    if isinstance(v, dict):
        return {str(k): _plain(x) for k, x in v.items()}
    if isinstance(v, (list, tuple)):
        return [_plain(x) for x in v]
    return v


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    sub = ap.add_subparsers(dest="cmd", required=True)
    p = sub.add_parser("run")
    p.add_argument("--fault", choices=sorted(FAULTS))
    p.add_argument("--seed", type=int, default=0)
    p.add_argument("--sweep-s", type=float, default=m4.SWEEP_S)
    p.add_argument("--fault-at-s", type=float, default=FAULT_AT_S)
    p.add_argument("--out", type=Path)
    rj = sub.add_parser("rejudge", help="re-judge saved runs from their own channels (the run block), in place")
    rj.add_argument("files", type=Path, nargs="+")
    a = ap.parse_args(argv)
    if a.cmd == "rejudge":
        for path in a.files:
            row = json.loads(path.read_text())
            saved = dict(row["run"])
            rd = saved.get("readings") or {}
            saved["readings"] = m4.Readings(tuple(rd.get("t_s", ())), tuple(rd.get("current_a", ())),
                                            tuple(rd.get("board_c", ())), tuple(tuple(f) for f in rd.get("fault_codes", ())),
                                            tuple(rd.get("tape_aborts", ())))
            row["answer"] = judge(saved)
            path.write_text(json.dumps(row, default=str) + "\n")
            print(path.name, row["answer"]["status"])
        return 0
    r = run(a.fault, seed=a.seed, sweep_s=a.sweep_s, fault_at_s=a.fault_at_s)
    answer = judge(r)
    row = {"gate": "S9", "fault": a.fault, "seed": a.seed, "answer": answer, "run": _plain(r)}
    if a.out:
        a.out.parent.mkdir(parents=True, exist_ok=True)
        a.out.write_text(json.dumps(row, default=str) + "\n")
    print(json.dumps({"fault": a.fault, "status": answer["status"], "took_s": r.get("took_s"),
                      "measurements": {mm["name"]: [mm["value"], mm["outcome"]] for mm in answer["measurements"]},
                      "truth": {k: v for k, v in r.get("truth", {}).items() if k != "plant"}}, default=str))
    return 0


if __name__ == "__main__":
    sys.exit(main())
