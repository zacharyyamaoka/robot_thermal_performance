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
# WHY 113dfa2 (2026-12-10, driver-moteus-ca): 01b28f5 + "Refuse a simulated rotor home with a missing reference reading".
# At 01b28f5 a lost camera at the first reference raised (NaN -> int) instead of refusing; physics unchanged.
SIM2REAL_COMMIT = "113dfa2b31d05583167e9e1061da3863f57338cf"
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
    "camera_absent": "the output-tag camera returns no frame (NaN) from t = 0: M2's home must REFUSE explicitly at the "
                     "first reference, so S9 fails without a reference",
    "post_home_board_fault": "the sweep is clean; the bus steps over servo.max_voltage as the AFTER dwell starts: the "
                             "firmware faults (34) during the reference measurement itself, which only a home through "
                             "the firmware can see",
}
HARD_FAULT_MODES = (1, 11)  # driver_moteus.acceptance HARD_FAULT_MODES: kFault, kPositionTimeout
HARD_FAULT_CODES = range(32, 51)  # driver_moteus.safety.HARD_FAULT_CODES (fw/error.h v1.0.0 hard faults)
LIMIT_CODES = range(96, 106)  # driver_moteus.safety: a code a mode shows while something limits it; not a fault
# The unit's thermal current input (docs/evidence/servo-s9-q-current-2026-12-11/PROTOCOL.md, fixed before any run):
# "proxy" (default, so every committed run reproduces bit for bit) = |firmware torque| / pessimistic output kt;
# "q_a" = MoteusFeedback.q_current_a at command receipt. Either way: 1 s RMS, one value steps the hidden network AND is
# the current reading the judge sees.
CURRENT_INPUTS = ("proxy", "q_a")
PROXY_CURRENT_SOURCE = "torque_proxy (|firmware torque_nm| / pessimistic output kt; not a current reading)"


class MissingCurrentChannel(RuntimeError):
    """The q_a input was asked for and a reply carries no q_current_a. WHY a refusal (Zach, 2026-12-11): a missing
    channel must never fall back to the torque proxy, nor be read as 0 A."""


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


class Unit:
    """ONE simulated CAN 16: the firmware twin's state, the M2 plant it pushes, the hidden thermal network its torque
    heats, and the fault stream it reports, all on the firmware's own clock (``t_s``), whatever phase is running."""

    def __init__(self, m2: Any, plant: Any, seed: int, start_state: list[float] | None = None,
                 current_input: str = "proxy", drop_current_channel: bool = False) -> None:
        from driver_moteus.acceptance import CAN16_BENCH_ROTOR as REC
        from driver_moteus.config import MoteusConfig, MoteusPidConfig
        from driver_moteus.firmware_twin import initial_state, step, with_environment
        from driver_moteus.types import MoteusCommand

        if current_input not in CURRENT_INPUTS:
            raise ValueError(f"current_input {current_input!r}; known: {CURRENT_INPUTS}")
        self.current_input = current_input
        if drop_current_channel:  # the missing-channel control: a board/driver whose replies lack q_current_a
            def step_without_current(state, command, dt_s, _step=step):
                state, fb = _step(state, command, dt_s)
                return state, replace(fb, q_current_a=None)
            step = step_without_current
        self._step, self._env, self._cmd = step, with_environment, MoteusCommand
        self.m2, self.plant, self.rec = m2, plant, REC
        rec = REC.config_of_record
        gains = MoteusPidConfig(kp=rec["servo.pid_position.kp"], ki=rec["servo.pid_position.ki"],
                                kd=rec["servo.pid_position.kd"], ilimit=rec["servo.pid_position.ilimit"],
                                iratelimit=rec["servo.pid_position.iratelimit"])
        config = MoteusConfig(rotor_to_output_ratio=rec["motor_position.rotor_to_output_ratio"], pid=gains)
        self.fw = initial_state(config, model=PlantJoint(plant, m2), ticks_per_step=TICKS_PER_STEP)
        if abs(self.fw.physics_dt_s - m2.DT) > 1e-12:
            raise RuntimeError(f"firmware physics step {self.fw.physics_dt_s} != plant DT {m2.DT}")
        self.max_voltage = float(self.fw.board.conf_get("servo.max_voltage"))
        self.fault_temp = float(self.fw.board.conf_get("servo.fault_temperature"))
        tp, amb = m4.TRUTH, m4.TRUE_AMBIENT_C
        rise0 = th.steady_state(tp, 0.0, 0.0)
        self.x = [rise0[0] + amb, rise0[1] + amb, rise0[2] + amb, amb]
        if start_state is not None:  # a hot start (winding, housing, board in degC; controls only), same ambient
            self.x = [float(start_state[0]), float(start_state[1]), float(start_state[2]), amb]
        self.rng = random.Random(seed + 7)
        self.fw = with_environment(self.fw, temperature_c=sim.board_reading(self.x[th.B], self.rng))
        self.t_s, self.phase = 0.0, "start"
        self._i2s, self._next_tick = 0.0, m4.DT_S
        self.samples: list[dict] = []  # one per thermal second: phase, current, board telemetry, hidden truth
        self.faults: list[tuple[float, int]] = []
        self.fault_phases: list[str] = []
        self.aborts: list[str] = []
        self.limits: dict[int, int] = {}
        self.modes: dict[int, int] = {}
        self.phase_seconds: dict[str, float] = {}
        self._last_fault, self._last_mode = 0, None

    def command(self, position_rad: float, velocity_rad_s: float, dt_s: float):
        """One command frame to the board, then ``dt_s`` of the unit's life. Returns the board's reply."""
        cmd = self._cmd(position_rad=position_rad, velocity_rad_s=velocity_rad_s,
                        maximum_torque_nm=self.rec.host_max_torque_nm)
        self.fw, fb = self._step(self.fw, cmd, dt_s)
        if self.current_input == "q_a":
            # WHY the reply's value, not a tick RMS: the host sees only what the board reports at receipt
            q_a = getattr(fb, "q_current_a", None)
            if q_a is None:
                raise MissingCurrentChannel(f"t={self.t_s:.3f} s ({self.phase}): the reply carries no q_current_a; "
                                            "S9 refuses rather than fall back to the torque proxy")
            i = abs(q_a)
        else:
            i = abs(fb.torque_nm) / m4.KT_OUTPUT_NM_PER_A
        self._i2s += i * i * dt_s
        self.t_s += dt_s
        self.phase_seconds[self.phase] = self.phase_seconds.get(self.phase, 0.0) + dt_s
        self.modes[int(fb.mode)] = self.modes.get(int(fb.mode), 0) + 1
        t = round(self.t_s, 4)
        if fb.fault in HARD_FAULT_CODES and fb.fault != self._last_fault:
            self.faults.append((t, int(fb.fault)))
            self.fault_phases.append(self.phase)
        elif fb.fault in LIMIT_CODES:
            self.limits[int(fb.fault)] = self.limits.get(int(fb.fault), 0) + 1
        elif fb.fault and fb.fault != self._last_fault:
            self.faults.append((t, int(fb.fault)))  # WHY fail closed: a code in neither table is a fault
            self.fault_phases.append(self.phase)
        if fb.mode in HARD_FAULT_MODES and fb.mode != self._last_mode:
            self.aborts.append(f"t={self.t_s:.2f} s mode {int(fb.mode)} ({self.phase})")
        self._last_fault, self._last_mode = fb.fault, fb.mode
        while self.t_s >= self._next_tick - 1e-9:  # one thermal second on the unit's clock
            i_rms = math.sqrt(self._i2s / m4.DT_S)
            self._i2s = 0.0
            self.samples.append({"phase": self.phase, "current_a": i_rms, "board_c": float(fb.temperature_c),
                                 "truth_winding_c": self.x[th.W], "truth_board_c": self.x[th.B]})
            self.x = th.step(m4.TRUTH, self.x, i_rms, m4.DT_S)
            self.fw = self._env(self.fw, temperature_c=sim.board_reading(self.x[th.B], self.rng))
            self._next_tick += m4.DT_S
        return fb

    def overvolt(self) -> None:
        self.fw = self._env(self.fw, bus_voltage_v=self.max_voltage + 2.0)


class FirmwareStage:
    """What M2's stock ``run_plan`` / ``camera_dwell`` see as a plant, with the BOARD being the firmware twin: ``run``
    commands each target through ``Unit.command`` at M2's 1 ms tick and logs the board's reply; the sensors the
    procedure reads directly (``raw``, ``camera``, ``rotor_abs``, ``boot_stamp``) are the same plant's.

    WHY M2's own ``move`` / ``hold`` (bound below, not copied): the procedure stays byte-for-byte M2's; only the loop
    closing the motion changes, from M2's stand-in PD to the firmware (gains of record, the host's 0.25 N.m cap).
    ``kp`` / ``kd`` / ``ff`` / ``limp`` of M2's stand-in are therefore not used and refused if set."""

    def __init__(self, unit: Unit) -> None:
        import types

        self.unit, self.plant, self.m2 = unit, unit.plant, unit.m2
        self.move = types.MethodType(self.m2.Plant.move, self)
        self.hold = types.MethodType(self.m2.Plant.hold, self)

    @property
    def t(self) -> float:
        return self.plant.t

    def raw(self) -> float:
        return self.plant.raw()

    def camera(self) -> float:
        return self.plant.camera()

    def rotor_abs(self) -> float:
        return self.plant.rotor_abs()

    def boot_stamp(self) -> int:
        return self.plant.boot_stamp()

    def run(self, targets, *, zero: float = 0.0, ff=None, kp=None, kd=None, limp: bool = False) -> dict:
        import numpy as np

        if ff is not None or limp or kp is not None or kd is not None:
            raise ValueError("FirmwareStage: the firmware's gains of record close the loop; no stand-in options")
        m2, dt = self.m2, self.m2.CONTROL_DT
        n = len(targets)
        qd_target = np.gradient(targets, dt) if n > 1 else np.zeros(n)
        log = {k: np.empty(n) for k in ("t", "q", "qd", "q_target", "tau", "mode")}
        cam_t, cam = [], []
        next_frame = self.plant.t
        for i in range(n):
            fb = self.unit.command(zero + float(targets[i]), float(qd_target[i]), dt)
            log["t"][i], log["q"][i], log["qd"][i] = self.plant.t, fb.position_rad - zero, fb.velocity_rad_s
            log["q_target"][i], log["tau"][i], log["mode"][i] = targets[i], fb.torque_nm, fb.mode
            while self.plant.t >= next_frame:
                cam_t.append(self.plant.t)
                cam.append(self.plant.camera())
                next_frame += m2.CAMERA_DT
        log["cam_t"], log["cam"] = np.asarray(cam_t), np.asarray(cam)
        return log


def thermal_plant_sha256(p=None) -> str:
    """Fingerprint of the hidden thermal network the unit heats (servo_m4_can16.TRUTH + its ambient): what a
    calibration reference must have been made from (tools/servo_s9_calibrated.py checks it against the E1 it stores)."""
    import hashlib

    p = m4.TRUTH if p is None else p
    body = json.dumps({**p.as_dict(), "prior_log_sd": dict(p.prior_log_sd), "ambient_c": m4.TRUE_AMBIENT_C},
                      sort_keys=True, default=str)
    return hashlib.sha256(body.encode()).hexdigest()


def current_source(current_input: str) -> str:
    """The label every run and answer carries: what the thermal current IS (never a measured ADC current on the twin)."""
    if current_input == "q_a":
        from driver_moteus.types import TWIN_CURRENT_SOURCE

        return TWIN_CURRENT_SOURCE
    return PROXY_CURRENT_SOURCE


def driver_provenance() -> dict:
    """The driver_moteus actually imported (its checkout's HEAD and whether it is clean), not a fixed path's HEAD."""
    import driver_moteus

    src = Path(driver_moteus.__file__).resolve().parent

    def git(*args: str) -> str:
        return subprocess.run(["git", "-C", str(src), *args], capture_output=True, text=True).stdout.strip()
    return {"commit": git("rev-parse", "HEAD"), "dirty": bool(git("status", "--porcelain", "--", ".")),
            "path": str(src)}


def run(fault: str | None = None, *, seed: int = 0, sweep_s: float = m4.SWEEP_S, fault_at_s: float = FAULT_AT_S,
        tapes: Path = m4.TAPES, home_via: str = "firmware", start_state: list[float] | None = None,
        current_input: str = "proxy", drop_current_channel: bool = False) -> dict:
    """One unit: home, measure, sweep for ``sweep_s``, measure again.

    ``home_via="firmware"`` (default since 2026-12-10, dispatcher): the home and both camera dwells run through the
    same firmware and plant as the sweep. ``"m2_standin"``: ba97e3d's path (M2's own PD moves the plant for them).
    ``start_state`` (default None: the unit at rest at power-on): a hot [winding, housing, board] start, controls only.
    ``current_input`` ("proxy" default, or "q_a": the board's q_current_a at receipt; CURRENT_INPUTS) is the unit's
    thermal current; with "q_a" a reply without the channel raises MissingCurrentChannel. ``drop_current_channel`` is the
    control that strips it from every reply.

    The truth block keeps the hidden per-second trace (WHY, 2026-12-11: BOUND_HOLDS is scored per sample, and a 1 Hz
    replay of the rounded logged current is not what the plant integrated): ``winding_c`` / ``board_c`` aligned with
    the readings, and ``unit_current_a`` the exact per-second RMS current the network was stepped with, every phase."""
    if fault is not None and fault not in FAULTS:
        raise ValueError(f"unknown fault {fault!r}; known: {sorted(FAULTS)}")
    if home_via not in ("firmware", "m2_standin"):
        raise ValueError(f"home_via {home_via!r}")
    if fault == "post_home_board_fault" and home_via != "firmware":
        raise ValueError("post_home_board_fault needs the post dwell to run through the firmware")
    m2 = load_m2()
    truth_m = m2.draw_truth(seed)
    plant = m2.Plant(truth_m, seed)
    took = time.perf_counter()
    if fault == "camera_absent":
        plant.camera = lambda: math.nan  # the tag camera is unplugged: every frame missing
    unit = Unit(m2, plant, seed, start_state, current_input, drop_current_channel)
    stage = FirmwareStage(unit) if home_via == "firmware" else plant

    # ---- home (M2's stock procedure) and the BEFORE measurement (S4's ruler)
    unit.phase = "home"
    record, did = m2.run_plan(stage, ["re_reference"], None)
    if record is None:
        return {"status": "fail", "reason": f"first home refused: {did}", "fault": fault, "seed": seed,
                "home_via": home_via, "refused_at_unit_s": round(unit.t_s, 4), "home": did,
                "current_input": current_input, "current_source": current_source(current_input),
                "provenance": {"sim2real": f"{SIM2REAL_COMMIT} {M2_PATH}", "driver_moteus": driver_provenance()}}
    unit.phase = "dwell_before"
    enc0, cam0 = m2.camera_dwell(stage, 0.0, record.zero, approach=+1.0)
    truth0 = plant._qo - (plant.raw() - record.zero)  # noqa: SLF001 - hidden, for the scorer

    # ---- the sweep: the stock tapes, out and mirrored back, at the tapes' 10 ms
    motions = tape_motions(tapes)
    n_cmd = int(round(sweep_s / CMD_DT_S))
    rest = int(round(m4.REST_BETWEEN_TAPES_S / CMD_DT_S))
    seq: list[tuple[float, float]] = []
    for _, q, qd in motions:
        seq += list(zip(q, qd)) + [(q[-1], 0.0)] * rest
    unit.phase = "sweep"
    first_sample = len(unit.samples)
    peak_err = 0.0
    for k in range(n_cmd):
        t = k * CMD_DT_S
        if fault and abs(t - fault_at_s) < 1e-9:
            if fault == "board_fault":
                unit.overvolt()
            elif fault == "slipped_reference":
                plant._boot_turns -= m2.TAU  # noqa: SLF001 - the turn counter glitches by one rotor turn
            elif fault == "small_slip":
                plant._boot_turns -= 0.2  # noqa: SLF001 - the magnet slips 0.2 rotor rad
        q, qd = seq[k % len(seq)]
        fb = unit.command(record.zero + q, qd, CMD_DT_S)
        if fb.mode == 10:
            peak_err = max(peak_err, abs((fb.position_rad - record.zero) - q))
    sweep = unit.samples[first_sample:first_sample + int(round(sweep_s / m4.DT_S))]

    # ---- the AFTER measurement, same plant, same record, through the same board
    if fault == "post_home_board_fault":
        unit.overvolt()
    unit.phase = "dwell_after"
    enc1, cam1 = m2.camera_dwell(stage, 0.0, record.zero, approach=+1.0)
    truth1 = plant._qo - (plant.raw() - record.zero)  # noqa: SLF001
    # WHY every phase's faults in the gate's stream: S9 says "no faults" over the run, home and dwells included
    readings = m4.Readings(tuple(float(k) * m4.DT_S for k in range(len(sweep))),
                           tuple(smp["current_a"] for smp in sweep), tuple(smp["board_c"] for smp in sweep),
                           tuple(unit.faults), tuple(unit.aborts))
    return {
        "fault": fault, "seed": seed, "sweep_s": sweep_s, "home_via": home_via, "readings": readings,
        "current_input": current_input, "current_source": current_source(current_input),
        "drift": {"before_frame_error_rad": cam0 - enc0, "after_frame_error_rad": cam1 - enc1,
                  "paired_drift_rad": (cam1 - enc1) - (cam0 - enc0)},
        "truth": {"output_minus_joint_before_rad": truth0, "output_minus_joint_after_rad": truth1,
                  "drift_rad": truth1 - truth0,
                  "peak_winding_c": max(smp["truth_winding_c"] for smp in unit.samples),
                  "peak_board_c": max(smp["truth_board_c"] for smp in unit.samples),
                  "plant": {k: float(v) for k, v in vars(truth_m).items()},
                  "thermal_plant_sha256": thermal_plant_sha256(), "ambient_c": m4.TRUE_AMBIENT_C,
                  "start_state": list(start_state) if start_state is not None else "rest",
                  "sweep_first_sample": first_sample,
                  "winding_c": [smp["truth_winding_c"] for smp in sweep],
                  "board_c": [smp["truth_board_c"] for smp in sweep],
                  "unit_current_a": [smp["current_a"] for smp in unit.samples],
                  "unit_phase": [smp["phase"] for smp in unit.samples]},
        "firmware": {"max_voltage_v": unit.max_voltage, "fault_temperature_c": unit.fault_temp,
                     "modes_seen": unit.modes, "limiter_code_samples": unit.limits,
                     "fault_phases": unit.fault_phases, "phase_seconds": {k: round(v, 3) for k, v in
                                                                          unit.phase_seconds.items()},
                     "peak_tracking_error_rad_in_position_mode": peak_err, "final_mode": int(unit.fw.board.mode),
                     "physics_dt_s": unit.fw.physics_dt_s, "unit_seconds": round(unit.t_s, 3)},
        "home": {k: v for k, v in did.items() if k != "plan"},
        "took_s": round(time.perf_counter() - took, 1),
        "provenance": {"sim2real": f"{SIM2REAL_COMMIT} {M2_PATH}",
                       "driver_moteus": driver_provenance(),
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


def judge(r: dict, estimate=None, winding_cap_c: float = m4.WINDING_CAP_C) -> dict:
    """S9 from what the unit's channels read (never the truth block).

    ``estimate`` / ``winding_cap_c`` pass straight to servo_m4_can16.check (defaults: the prior's observer and the cap
    of record, today's path). tools/servo_s9_calibrated.py hands the E1-calibrated estimate; the cap is changed only by
    its cap control."""
    if r.get("status") == "fail" or "readings" not in r:
        return {"status": "fail", "measurements": [m4._measure("reference_measurement_valid", r.get("reason"), "", None,
                                                               None, "fail")],
                "evidence": {"reason": r.get("reason"), "refused_at_unit_s": r.get("refused_at_unit_s"),
                             "home": r.get("home"), "provenance": r.get("provenance")}}
    thermal = m4.check("S9", r["readings"], winding_cap_c, duration_s=r["sweep_s"], estimate=estimate)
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
    # WHY .get: a refused estimate (servo_s9_calibrated) returns check()'s early fail, whose evidence is only a reason
    unjudged = dict(thermal["evidence"].get("unjudged") or {})
    unjudged.pop("fault_channel", None)  # the firmware's own fault stream is read now
    unjudged.pop("homing_drift", None)
    unjudged["sub_turn_drift"] = ("measured (paired_home_drift_mrad) but not judged: CAN 16 has no STOP_ALLOCATION_MRAD "
                                  "entry, so only a lost rotor turn (> SECTOR_RAD / 2, M2's geometry) is a fail")
    if r.get("home_via", "m2_standin") != "firmware":
        unjudged["home_through_firmware"] = ("the home and the camera dwells use M2's board-PD stand-in on the same "
                                             "plant, not the firmware twin")
    unjudged["thermal_mechanical"] = "temperature does not change friction or the encoder: no law of record"
    # WHY an unjudged leg, not only a note (Zach via the S9 coordinator, 2026-12-11): the receipt must say the current
    # channel is not the board's own measurement, so nothing downstream reads the thermal legs as judged on q_A.
    # WHY it stays unjudged with the q_a input too (Zach, 2026-12-11): the twin's q_A is controller state under an
    # ideal current loop, not a measured phase current; no real ADC or fault validation exists.
    current_input = r.get("current_input", "proxy")
    if current_input == "q_a":
        unjudged["current_channel_proxy"] = (
            "the current is the twin's q_A at command receipt (MoteusFeedback.q_current_a = board.status.q_a, 1 s RMS): "
            "firmware controller state under an ideal current loop, compared against the torque proxy "
            "(docs/evidence/servo-s9-q-current-2026-12-11); it is not a measured phase current: no real ADC or fault "
            "validation of the board's current exists")
        channel = ("twin q_A at command receipt (MoteusFeedback.q_current_a = board.status.q_a), 1 s RMS: controller "
                   "state under an ideal current loop, NOT a measured ADC phase current")
    else:
        unjudged["current_channel_proxy"] = (
            "the current is |firmware torque| / pessimistic output kt (1 s RMS), not the board's q_A; a twin q_A "
            "controller-state channel (MoteusFeedback.q_current_a, ideal current loop, not ADC) now exists and was "
            "compared (docs/evidence/servo-s9-q-current-2026-12-11), but no real ADC or fault validation exists")
        channel = ("torque-derived PROXY: |firmware torque_nm| / pessimistic output kt "
                   f"{m4.KT_OUTPUT_NM_PER_A:.4f} N.m/A, 1 s RMS; not the board's q_A "
                   "(driver-moteus-ca measured q_A RMS 0.05222 A vs this proxy 0.05252 A on one stock tape)")
    status = "fail" if thermal["status"] == "fail" or wrong_turn else "partial"
    return {"status": status, "measurements": ms,
            "evidence": {**thermal["evidence"], "unjudged": unjudged, "firmware": r["firmware"], "home": r["home"],
                         "drift": r.get("drift"), "provenance": r["provenance"],
                         "home_via": r.get("home_via", "m2_standin"),
                         "current_channel": channel, "current_input": current_input,
                         "current_source": r.get("current_source", PROXY_CURRENT_SOURCE),
                         "coupled": ["firmware twin <-> M2 plant (one Plant object, physics step 200 us)",
                                     ("firmware q_A at receipt" if current_input == "q_a" else "firmware torque")
                                     + " -> hidden thermal network -> board thermistor -> firmware",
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
    p.add_argument("--home-via", choices=("firmware", "m2_standin"), default="firmware")
    p.add_argument("--start-state", type=Path, help="JSON [winding, housing, board] degC: a hot start (controls)")
    p.add_argument("--current-input", choices=CURRENT_INPUTS, default="proxy",
                   help="the unit's thermal current: the torque proxy (default) or the board's q_current_a at receipt")
    p.add_argument("--drop-current-channel", action="store_true",
                   help="control: strip q_current_a from every reply (with --current-input q_a it must refuse)")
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
    start = json.loads(a.start_state.read_text()) if a.start_state else None
    try:
        r = run(a.fault, seed=a.seed, sweep_s=a.sweep_s, fault_at_s=a.fault_at_s, home_via=a.home_via,
                start_state=start, current_input=a.current_input, drop_current_channel=a.drop_current_channel)
    except MissingCurrentChannel as refusal:
        row = {"gate": "S9", "fault": a.fault, "seed": a.seed, "current_input": a.current_input,
               "answer": {"status": "refused", "refusal": "MissingCurrentChannel", "reason": str(refusal),
                          "measurements": []}}
        if a.out:
            a.out.parent.mkdir(parents=True, exist_ok=True)
            a.out.write_text(json.dumps(row, default=str) + "\n")
        print(json.dumps(row))
        return 3
    answer = judge(r)
    row = {"gate": "S9", "fault": a.fault, "seed": a.seed, "answer": answer, "run": _plain(r)}
    if a.out:
        a.out.parent.mkdir(parents=True, exist_ok=True)
        a.out.write_text(json.dumps(row, default=str) + "\n")
    print(json.dumps({"fault": a.fault, "status": answer["status"], "took_s": r.get("took_s"),
                      "measurements": {mm["name"]: [mm["value"], mm["outcome"]] for mm in answer["measurements"]},
                      "truth": {k: v for k, v in r.get("truth", {}).items()
                                if k != "plant" and not isinstance(v, list)}}, default=str))
    return 0


if __name__ == "__main__":
    sys.exit(main())
