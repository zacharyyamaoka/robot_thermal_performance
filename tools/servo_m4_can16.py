"""Servo M4 on the thermal twin: gates S7 (unloaded thermal burst) and S9 (30 min wear-in sweep) of
``can16-bench-rotor``, simulated against a HIDDEN plant and judged only from the sensors the unit really has.

    python tools/servo_m4_can16.py gate S7 [--fault cap_below_peak]   # one gate, one JSON line (robot_skills answer)
    python tools/servo_m4_can16.py controls --out DIR                 # every gate nominal + under each fault, with
                                                                      # the hidden truth beside each answer

It is a robot_skills acceptance driver in the same duck-typed shape as driver_moteus.acceptance (``run_gate`` returns
{"status", "evidence", "measurements", "duration_s"}); ``tools/record_servo_m4_acceptance.py`` is the bridge into
robot_skills' ServoAcceptance tree. Standard library only (the tapes' .npz is read with zipfile), so any python can
run it. The independent judge is ``tools/servo_m4_score.py``: it never imports this file.

WHAT IS SIMULATED, AND WHAT IS NOT (2026-12-10). Everything here is simulation; nothing is a physical calibration:
- The plant is the hidden truth of tests/test_hidden_truth.py (the JMC 60ASM400 + AD60 10:1 + moteus r4.11 network,
  every parameter 15-60 % off the prior, ambient 22.3 °C). The gate never sees it: it sees only the simulated
  sensors and judges with the PRIOR (drives/jmc_60asm400_ad60_thermal.py), as the rig would before E1 fits it.
- Simulated sensors: the r4.11's board thermistor (sim.board_reading: whole degrees after 0.3 °C noise, 1 Hz) and
  the logged phase current. The bench has NO winding sensor (no motor thermistor on the 60ASM400-5-1024c and no
  resistance check in S7/S9), so the winding is only ever the observer's upper bound, winding_hi_c.
- The S9 duty is the stock CAN 16 MuJoCo tapes (TAPES), looped for 30 min. They log output torque only; current is
  torque over a kt this unit has no record of (KT_NM_PER_A says which one and why). They carry no firmware fault
  channel: the fault leg counts tape aborts and the r4.11 firmware's own over-temperature trip, emulated here on the
  hidden board temperature exactly as driver_moteus.board does (> servo.fault_temperature, code 38).
- Unjudged (left so, never guessed): S9's homing-drift leg (CAN 16 has no STOP_ALLOCATION_MRAD entry and the tapes
  have no homing), the thermistor's physical calibration, the unit's Kv, and any friction growth over a wear-in
  (the tapes' plant is fixed). An unjudged leg makes the gate partial, never pass.

WHY fail closed (Zach: "a gate's first test is every input missing must not pass"): a missing tape, a non-finite
reading or a missing cap is fail / not_run, never pass.
"""

from __future__ import annotations

import argparse
import ast
import json
import math
import random
import struct
import sys
import time
import zipfile
from collections.abc import Callable, Mapping
from dataclasses import asdict, dataclass, field, replace
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "src"))

from robot_thermal_performance import burst  # noqa: E402
from robot_thermal_performance import observer as ob  # noqa: E402
from robot_thermal_performance import sim  # noqa: E402
from robot_thermal_performance import thermal as th  # noqa: E402
from robot_thermal_performance.burst_state import BurstState  # noqa: E402
from robot_thermal_performance.drives.jmc_60asm400_ad60 import rule as RULE  # noqa: E402
from robot_thermal_performance.drives.jmc_60asm400_ad60_thermal import thermal as PRIOR  # noqa: E402

DEPLOYMENT = "can16-bench-rotor"
GATES = ("S7", "S9")
TAPES = Path("/home/bam/bam_ws/src/core/mdp/agent/actor/trajectory_generation/traj_integration_tests/out/"
             "servo-roadmap-sim-769YYg")
TAPE_NAMES = tuple(f"{t}__sim__{m}" for t in ("gentle_step", "fast_step", "out_and_back", "zigzag", "chirp")
                   for m in ("ff", "ff_fb"))

# ---- the hidden plant (never read by a gate check) ------------------------------------------------------------
# WHY these multipliers: they ARE tests/test_hidden_truth.py's TRUTH (the stock thermal-ID hidden truth);
# tests/test_servo_m4_can16.py asserts the two stay equal, so a change there cannot silently fork this plant.
TRUTH = replace(
    PRIOR,
    name="hidden truth",
    winding_heat_capacity_j_per_k=PRIOR.winding_heat_capacity_j_per_k * 1.35,
    housing_heat_capacity_j_per_k=PRIOR.housing_heat_capacity_j_per_k * 0.75,
    board_heat_capacity_j_per_k=PRIOR.board_heat_capacity_j_per_k * 1.2,
    winding_to_housing_w_per_k=PRIOR.winding_to_housing_w_per_k * 0.7,
    housing_to_ambient_w_per_k=PRIOR.housing_to_ambient_w_per_k * 1.3,
    board_to_ambient_w_per_k=PRIOR.board_to_ambient_w_per_k * 0.85,
    board_to_housing_w_per_k=0.15,
    board_loss_w_per_a2=PRIOR.board_loss_w_per_a2 * 1.4,
    board_idle_w=PRIOR.board_idle_w * 0.8,
)
TRUE_AMBIENT_C = 22.3  # tests/test_hidden_truth.py AMBIENT

# ---- caps and record values, each with its source ---------------------------------------------------------------
WINDING_CAP_C = PRIOR.winding_limit_c  # SOURCE: IEC 60034-1 class F average winding, 145 °C (the drive record)
# SOURCE: robot_skills gates.py S7 target "thermistor within 5 degC of the model"
THERMISTOR_TOL_C = 5.0
# SOURCE: the r4.11's servo.fault_temperature, 80 °C (jmc_60asm400_ad60.py: "fault_temperature − temperature_margin =
# 80 − 20"); driver_moteus.board faults OVER_TEMPERATURE (38) when the board exceeds it
FIRMWARE_FAULT_TEMPERATURE_C = 80.0
OVER_TEMPERATURE = 38  # driver_moteus.firmware.OVER_TEMPERATURE (fw/error.h kOverTemperature)
# WHY this kt: the unit's Kv is not on record (driver_moteus.acceptance twin_only "motor.Kv"). drives/arm.py records
# three 60ASM400s at Kv 104.607 / 111.824 / 113.834; the highest Kv gives the lowest kt and so the MOST current per
# N·m, the pessimistic choice (WARM_UP: a false pass is worse than a false fail). And the tapes' torque is read as
# ROTOR torque (kt = 8.270 / Kv, no 10:1), ten times the current of the record's reading (rotor_to_output_ratio 0.1
# makes moteus report output torque): the pessimistic reading again; both are in the evidence.
KV_PESSIMISTIC = 113.834
KT_ROTOR_NM_PER_A = 8.270 / KV_PESSIMISTIC
KT_OUTPUT_NM_PER_A = 10.0 * KT_ROTOR_NM_PER_A
DT_S = 1.0  # the sensor and observer rate; heat is I², so the 1 s mean of I² is exact for the copper loss
SWEEP_S = 30 * 60.0  # SOURCE: robot_skills gates.py S9 "30 min sweep" (budget 30 * M_)
REST_BETWEEN_TAPES_S = 1.0  # the tapes' own settle_record_s (manifest.json config.settle_record_s)

# ---- the faults: each a PHYSICAL change to the simulated unit or its record, never a status flip ---------------
FAULTS = {
    "S7": {
        "cap_below_peak": "the winding cap of record lowered below the burst's peak (robot_skills gates.py S7's "
                          "own negative control)",
        "stuck_thermistor": "the board thermistor reads 25 °C whatever the board does (an open/shorted NTC)",
        "current_sense_low": "the board's current sense reads 0.55x the true phase current: the drive puts 1.8x "
                             "the heat in that it logs (a gain fault; the burst rule meters the logged current)",
    },
    "S9": {
        "fault_code": "one hard fault code (33 kMotorDriverFault) mid-sweep at t = 900 s (robot_skills gates.py "
                      "S9's own negative control)",
        "stuck_d_current": "from t = 300 s the board holds 22.77 A of d-axis current (a stuck flux-brake / field "
                           "command): logged, no torque, the rotor stays put, the copper cooks",
        "stuck_thermistor": "the board thermistor reads 25 °C whatever the board does",
        "stuck_d_current_dead_thermistor": "both at once from t = 300 s: 22.77 A of d-axis current held AND the "
                                           "thermistor stuck at 25 °C, so the firmware's own 80 °C trip never fires "
                                           "(the one way this plant's winding passes its cap)",
    },
}
# WHY conditions that must PASS sit beside the faults: a fixture that fails everything would pass every negative
# control. Each of these changes the plant for real; the hidden truth stays under every cap, so the right answer is
# not fail (the scorer checks the gate gave it).
BENIGN = {
    "S7": {"warm_room": "ambient 30 °C instead of 22.3 °C (a warm afternoon)"},
    "S9": {"warm_room": "ambient 30 °C instead of 22.3 °C"},
}


@dataclass(frozen=True)
class Readings:
    """What the gate sees: the simulated sensors, 1 Hz. Never the plant."""

    t_s: tuple[float, ...]
    current_a: tuple[float, ...]  # logged phase-current magnitude
    board_c: tuple[float, ...]  # board thermistor, whole degrees
    fault_codes: tuple[tuple[float, int], ...]  # (t, code) the board reported
    tape_aborts: tuple[str, ...] = ()


@dataclass(frozen=True)
class Truth:
    """The hidden plant's own trace, 1 Hz, kept beside the answer for the independent judge only."""

    t_s: tuple[float, ...]
    true_current_a: tuple[float, ...]
    winding_c: tuple[float, ...]
    housing_c: tuple[float, ...]
    board_c: tuple[float, ...]
    ambient_c: float
    params: Mapping[str, float] = field(default_factory=dict)


# ---- tapes (stdlib .npz reader) ---------------------------------------------------------------------------------
def _read_npy(raw: bytes) -> list[float]:
    if raw[:6] != b"\x93NUMPY":
        raise ValueError("not an .npy array")
    major = raw[6]
    hlen = struct.unpack("<H", raw[8:10])[0] if major == 1 else struct.unpack("<I", raw[8:12])[0]
    start = 10 if major == 1 else 12
    header = ast.literal_eval(raw[start:start + hlen].decode("latin1"))
    if header["descr"] != "<f8" or header["fortran_order"]:
        raise ValueError(f"unsupported .npy dtype {header['descr']}")
    n = math.prod(header["shape"])
    body = raw[start + hlen:]
    return list(struct.unpack(f"<{n}d", body[: 8 * n]))


def read_tape(path: Path) -> dict[str, list[float]]:
    with zipfile.ZipFile(path) as z:
        return {name[:-4]: _read_npy(z.read(name)) for name in z.namelist() if name.endswith(".npy")}


def tape_duty(tapes: Path = TAPES, kt_nm_per_a: float = KT_ROTOR_NM_PER_A,
              total_s: float = SWEEP_S) -> tuple[list[float], list[str], dict]:
    """1 Hz RMS phase current of the stock tapes played back to back (each followed by its settle rest) until
    `total_s`. Returns (rms current per second, aborted tape names, tape stats)."""
    i2_samples: list[tuple[float, float]] = []  # (dt, I²) segments in play order, one loop
    aborts: list[str] = []
    stats = {}
    for name in TAPE_NAMES:
        npz, meta = tapes / f"{name}.npz", tapes / f"{name}.json"
        if not npz.exists() or not meta.exists():
            raise FileNotFoundError(f"stock tape missing: {npz}")
        tape, info = read_tape(npz), json.loads(meta.read_text())
        if info.get("aborted"):
            aborts.append(f"{name}: {info.get('abort_reason')}")
        t, tau = tape["t"], tape["tau_meas"]
        if len(t) < 2 or any(not math.isfinite(v) for v in tau):
            raise ValueError(f"{name}: empty or non-finite tape")
        for k in range(1, len(t)):
            i = abs(tau[k - 1]) / kt_nm_per_a
            i2_samples.append((t[k] - t[k - 1], i * i))
        i2_samples.append((REST_BETWEEN_TAPES_S, 0.0))
        stats[name] = {"duration_s": round(t[-1] - t[0], 3), "peak_torque_nm": round(max(abs(v) for v in tau), 4)}
    loop_s = sum(dt for dt, _ in i2_samples)
    # integrate I² into 1 s bins over the whole sweep
    bins = [0.0] * int(round(total_s / DT_S))
    t0, k = 0.0, 0
    while t0 < total_s:
        dt, i2 = i2_samples[k % len(i2_samples)]
        a, b = t0, min(t0 + dt, total_s)
        while a < b:
            j = int(a // DT_S)
            edge = min(b, (j + 1) * DT_S)
            if j < len(bins):
                bins[j] += i2 * (edge - a)
            a = edge
        t0 += dt
        k += 1
    stats["_loop_s"] = round(loop_s, 3)
    stats["_loops_in_sweep"] = round(total_s / loop_s, 2)
    return [math.sqrt(v / DT_S) for v in bins], aborts, stats


# ---- duty profiles ------------------------------------------------------------------------------------------------
def s7_request(t: float) -> float:
    """S7's nominal burst on the free rotor at standstill (d-axis current: heat, no torque): 2 min idle, 26 min of the
    shipped BurstRule at its own limits (hold I_cont, ask a full I_peak burst at the top of every minute), 2 min cool.
    The rule's state machine decides what is actually allowed; this is only the ask."""
    if t < 120.0 or t >= 28 * 60.0:
        return 0.0
    return RULE.peak_current_a if (t - 120.0) % RULE.period_s < RULE.burst_s else RULE.continuous_current_a


# ---- the simulation ----------------------------------------------------------------------------------------------
def simulate(gate: str, fault: str | None = None, condition: str | None = None, seed: int = 7,
             tapes: Path = TAPES, start_state: list[float] | None = None) -> tuple[Readings, Truth, dict]:
    """Run the hidden plant through gate's duty and return (what the sensors read, the hidden truth, run notes).

    `start_state` ([winding, housing, board] °C) starts the plant there instead of at rest (a hot-start control,
    tools/servo_s7_calibrated.py); None, the default, is the rest start every stock run uses."""
    if gate not in GATES:
        raise ValueError(f"no thermal simulation for gate {gate}")
    if fault is not None and fault not in FAULTS[gate]:
        raise ValueError(f"{gate}: unknown fault {fault!r}; its faults: {', '.join(FAULTS[gate])}")
    if condition is not None and condition not in BENIGN[gate]:
        raise ValueError(f"{gate}: unknown condition {condition!r}")
    ambient = 30.0 if condition == "warm_room" else TRUE_AMBIENT_C
    plant = TRUTH
    n = int(round(SWEEP_S / DT_S))
    notes: dict = {"duty": None}
    if gate == "S9":
        duty, aborts, stats = tape_duty(tapes)
        notes.update(duty=f"stock CAN 16 tapes {tapes.name}, looped {stats['_loops_in_sweep']}x", tapes=stats)
        request = lambda t: duty[min(int(t // DT_S), n - 1)]  # noqa: E731
    else:
        aborts = []
        notes["duty"] = "BurstRule duty at its limits on the free rotor at standstill (d-axis, no torque)"
        request = s7_request
    rise0 = th.steady_state(plant, 0.0, 0.0)
    x = [rise0[0] + ambient, rise0[1] + ambient, rise0[2] + ambient, ambient]
    if start_state is not None:
        x = [float(start_state[0]), float(start_state[1]), float(start_state[2]), ambient]
    rng = random.Random(seed)
    state = BurstState()
    t_list, logged, true_i, board_r, codes = [], [], [], [], []
    tw, thh, tb = [], [], []
    faulted = False
    for k in range(n):
        t = k * DT_S
        dead = fault in ("stuck_thermistor", "stuck_d_current_dead_thermistor")
        board_reading = 25.0 if dead else sim.board_reading(x[th.B], rng)
        # the board's own logic: the burst rule (S7) meters the LOGGED current; the firmware trips on its thermistor
        ask = request(t)
        if gate == "S7":
            v = burst.verdict(RULE, state)
            ask = min(ask, v.current_limit_a)
        if gate == "S9" and fault in ("stuck_d_current", "stuck_d_current_dead_thermistor") and t >= 300.0:
            ask = math.hypot(ask, RULE.peak_current_a)
        # the firmware trips on what its thermistor READS, so a dead thermistor never trips it
        if not faulted and board_reading > FIRMWARE_FAULT_TEMPERATURE_C:
            faulted = True
            codes.append((t, OVER_TEMPERATURE))
        if gate == "S9" and fault == "fault_code" and t == 900.0:
            codes.append((t, 33))
        log_i = 0.0 if faulted else ask
        real_i = log_i / 0.55 if fault == "current_sense_low" else log_i
        if gate == "S7":
            state = burst.update(RULE, state, t, log_i, board_reading)
        t_list.append(t)
        logged.append(log_i)
        true_i.append(real_i)
        board_r.append(board_reading)
        tw.append(x[th.W])
        thh.append(x[th.H])
        tb.append(x[th.B])
        x = th.step(plant, x, real_i, DT_S)
    readings = Readings(tuple(t_list), tuple(logged), tuple(board_r), tuple(codes), tuple(aborts))
    truth = Truth(tuple(t_list), tuple(true_i), tuple(tw), tuple(thh), tuple(tb), ambient,
                  {k: v for k, v in plant.as_dict().items() if isinstance(v, float)})
    return readings, truth, notes


# ---- the gate checks: sensors in, verdict out (the plant is not an argument) -------------------------------------
def _measure(name, value, unit, low, high, outcome):
    return {"name": name, "value": value, "unit": unit, "low": low, "high": high, "outcome": outcome}


def observe(r: Readings, prior=PRIOR) -> tuple[list[float], list[float]]:
    """The observer's winding upper bound and the prior model's open-loop board prediction, per sample."""
    hot = prior.hot(ob.DEFAULT.hot_k_sd)
    s = ob.start(prior, r.t_s[0], r.board_c[0], r.current_a[0])
    hi, model_board = [], []
    amb = s.mean_c[th.A]
    x_model = list(s.mean_c)
    for k, t in enumerate(r.t_s):
        if k:
            s = ob.update(prior, hot, s, t, r.current_a[k - 1], board_c=r.board_c[k])
            x_model = th.step(prior, x_model, r.current_a[k - 1], t - r.t_s[k - 1])
            x_model[th.A] = amb
        hi.append(ob.estimate(prior, hot, s).winding_hi_c)
        model_board.append(x_model[th.B])
    return hi, model_board


def timeline_problem(r: Readings, duration_s: float = SWEEP_S) -> str | None:
    """Why the stream cannot be judged, or None. WHY (peer mutation, 2026-12-10: a one-sample stream scored S7 pass):
    every gate's duty is SWEEP_S long at DT_S (its stock length), so anything shorter, out of order or ragged is
    not that duty and fails."""
    n = int(round(duration_s / DT_S))
    lengths = {len(r.t_s), len(r.current_a), len(r.board_c)}
    if len(lengths) != 1:
        return f"sensor streams differ in length: time {len(r.t_s)}, current {len(r.current_a)}, board {len(r.board_c)}"
    if len(r.t_s) != n:
        return f"incomplete timeline: {len(r.t_s)} samples, the duty is {n} at {DT_S:g} s"
    if any(abs(r.t_s[k] - k * DT_S) > 1e-9 for k in range(n)):
        return f"timeline not monotonic at {DT_S:g} s from 0"
    return None


def s7_expected_current(r: Readings) -> list[float]:
    """The current S7's stock duty should have delivered: s7_request clipped by the shipped BurstRule, replayed on
    the same board readings the board saw. Deterministic, so it must match the log exactly (no tolerance invented)."""
    state, out = BurstState(), []
    for t, board_c in zip(r.t_s, r.board_c):
        ask = min(s7_request(t), burst.verdict(RULE, state).current_limit_a)
        state = burst.update(RULE, state, t, ask, board_c)
        out.append(ask)
    return out


def check(gate: str, r: Readings, winding_cap_c: float | None = WINDING_CAP_C, duration_s: float = SWEEP_S,
          estimate=None) -> dict:
    """Judge one gate from what the sensors read. Returns the robot_skills answer minus duration.

    `estimate` (default None: the prior's observe(), today's path) is a callable(Readings) -> dict(hi, model_board,
    problem, unjudged, evidence) that supplies the winding upper bound and the thermistor's model instead
    (tools/servo_s7_calibrated.py). It runs only AFTER this function's own input checks, every other leg stays, a
    `problem` fails closed, and its `unjudged` / `evidence` replace the prior-specific notes below. WHY a hook, not a
    fork (2026-12-10, agreed with the S7/S9 owner): one check() for every S7/S9 judge."""
    ms: list[dict] = []
    unjudged: dict[str, str] = {}
    if not r.t_s or any(not math.isfinite(v) for v in r.t_s + r.board_c + r.current_a):
        return {"status": "fail", "evidence": {"reason": "missing or non-finite readings"}, "measurements": []}
    bad = timeline_problem(r, duration_s)
    if bad:
        return {"status": "fail", "evidence": {"reason": bad}, "measurements": []}
    if winding_cap_c is None or not math.isfinite(winding_cap_c):
        return {"status": "fail", "evidence": {"reason": "no winding cap of record"}, "measurements": []}
    est = None
    if estimate is None:
        hi, model_board = observe(r)
    else:
        est = estimate(r)
        if est.get("problem"):
            return {"status": "fail", "evidence": {"reason": est["problem"]}, "measurements": []}
        hi, model_board = est["hi"], est["model_board"]
        if len(hi) != len(r.t_s) or len(model_board) != len(r.t_s):
            return {"status": "fail", "evidence": {"reason": "the estimate does not cover every sample"},
                    "measurements": []}
    peak_hi = max(hi)
    ms.append(_measure("winding_hi_peak_c", round(peak_hi, 2), "degC", None, winding_cap_c,
                       "pass" if peak_hi < winding_cap_c else "fail"))
    peak_board = max(r.board_c)
    ms.append(_measure("board_thermistor_peak_c", peak_board, "degC", None, FIRMWARE_FAULT_TEMPERATURE_C,
                       "pass" if peak_board <= FIRMWARE_FAULT_TEMPERATURE_C else "fail"))
    n_faults = len(r.fault_codes) + len(r.tape_aborts)
    ms.append(_measure("fault_codes_and_aborts", n_faults, "", 0, 0, "pass" if n_faults == 0 else "fail"))
    legs = [peak_hi < winding_cap_c, peak_board <= FIRMWARE_FAULT_TEMPERATURE_C, n_faults == 0]
    if gate == "S7":
        expected = s7_expected_current(r)
        mismatch = sum(abs(a - b) > 1e-9 for a, b in zip(r.current_a, expected))
        ms.append(_measure("burst_excitation_mismatch_samples", mismatch, "", 0, 0, "pass" if mismatch == 0 else "fail"))
        ms.append(_measure("burst_excitation_delivered_a2s", round(sum(i * i for i in r.current_a) * DT_S, 1), "A2s",
                           round(sum(i * i for i in expected) * DT_S, 1), None, "pass" if mismatch == 0 else "fail"))
        legs.append(mismatch == 0)
        dev = max(abs(b - m) for b, m in zip(r.board_c, model_board))
        # WHY a flat-line check beside the deviation: a thermistor that never moves while the model says the board
        # heated by more than the tolerance is not plausible, even if the model happens to sit near its value
        model_swing = max(model_board) - min(model_board)
        swing = max(r.board_c) - min(r.board_c)
        flat = model_swing > THERMISTOR_TOL_C and swing < 0.2 * model_swing
        ms.append(_measure("thermistor_minus_model_max_c", round(dev, 2), "degC", None, THERMISTOR_TOL_C,
                           "pass" if dev <= THERMISTOR_TOL_C else "fail"))
        ms.append(_measure("thermistor_swing_over_model_swing", round(swing / model_swing, 3) if model_swing else None,
                           "", 0.2, None, "fail" if flat else "pass"))
        legs += [dev <= THERMISTOR_TOL_C, not flat]
        if est is None:
            unjudged["thermistor_calibration"] = ("the thermistor is SIMULATED (sim.board_reading); no physical "
                                                  "calibration of CAN 16's board sensor is on record")
    else:
        # the same flat-line plausibility as S7: a sweep that logs heat while the thermistor never moves
        hot_model = max(model_board) - min(model_board)
        flat = hot_model > THERMISTOR_TOL_C and (max(r.board_c) - min(r.board_c)) < 0.2 * hot_model
        ms.append(_measure("thermistor_flatlined", flat, "", None, None, "fail" if flat else "pass"))
        legs.append(not flat)
        unjudged["homing_drift"] = ("CAN 16 has no STOP_ALLOCATION_MRAD entry (sim2real cards/servo_gates) and the "
                                    "tapes contain no homing: drift <= S4 is not judged")
        unjudged["friction_wear"] = "the tapes' plant is fixed; friction growth over a wear-in is not modelled"
        unjudged["fault_channel"] = ("MuJoCo tapes carry no firmware fault channel: only tape aborts and the "
                                     "emulated over-temperature trip (code 38) are counted")
    # WHY (2026-12-10, CAN 16 thermal-ID evidence, robot_thermal_performance fa8bee6
    # docs/evidence/servo-m2-can16-thermal-id-2026-12-10/thermal-id.json summary.board_only.held_out.s7_burst_duty):
    # the prior's board-only winding_hi_c held on as little as 4.7 % of samples of a prior-consistent plant on this very
    # burst duty. The winding leg below the cap is therefore shown for test_hidden_truth's plant only, never for the unit.
    if est is not None:
        unjudged.update(est.get("unjudged") or {})
    else:
        unjudged["winding_bound_coverage"] = (
        "the prior's winding upper bound (board-only observer) is not a bound for every prior-consistent plant: on the "
        "S7 burst duty it held on as little as 4.7 % of samples (prior_min 0.0470; median 0.928) of 8 plants; this run's "
        "winding leg holds for the one hidden plant here, not for CAN 16")
    if not all(legs):
        status = "fail"
    elif unjudged:
        status = "partial"
    else:
        status = "pass"
    evidence = {"winding_cap_c": winding_cap_c, "unjudged": unjudged,
                "fault_codes": [list(c) for c in r.fault_codes], "tape_aborts": list(r.tape_aborts)}
    if est is not None:
        evidence.update(est.get("evidence") or {})
    return {"status": status, "measurements": ms, "evidence": evidence}


# ---- the driver ----------------------------------------------------------------------------------------------------
SCOPE = {
    "S7": ("twin thermal simulation: hidden plant (test_hidden_truth TRUTH), judged from a simulated board "
           "thermistor and logged current with the UNFITTED prior; a pass is not a physical qualification"),
    "S9": ("twin thermal replay of the stock CAN 16 MuJoCo tapes for 30 min; homing drift, friction wear and "
           "the firmware fault channel are not judged here"),
}


@dataclass
class ServoM4Thermal:
    """robot_skills acceptance driver (duck-typed) for S7 and S9 of can16-bench-rotor on the thermal twin."""

    faults: Mapping[str, str] = field(default_factory=dict)  # gate -> fault name
    conditions: Mapping[str, str] = field(default_factory=dict)  # gate -> benign condition name
    tapes: Path = TAPES
    acceptance_mode: str = "twin"

    def run_gate(self, gate_id: str, keep_truth: bool = False) -> dict:
        gate = gate_id.split(".")[-1]
        t0 = time.monotonic()
        if gate not in GATES:
            return {"status": "not_run", "evidence": {"reason": f"{gate}: not a thermal gate"}, "measurements": [],
                    "duration_s": 0.0}
        fault, cond = self.faults.get(gate), self.conditions.get(gate)
        try:
            readings, truth, notes = simulate(gate, fault, cond, tapes=self.tapes)
        except (FileNotFoundError, ValueError) as e:
            return {"status": "not_run", "evidence": {"reason": str(e)}, "measurements": [],
                    "duration_s": round(time.monotonic() - t0, 3)}
        cap = WINDING_CAP_C
        if fault == "cap_below_peak":
            hi, _ = observe(readings)
            cap = math.floor(max(hi)) - 5.0
        answer = check(gate, readings, cap)
        answer["evidence"].update({
            "backend": "robot_thermal_performance tools/servo_m4_can16.py (stdlib lumped thermal twin)",
            "record": DEPLOYMENT, "scope": SCOPE[gate], "duty": notes["duty"],
            "injected": [f"{fault}: {FAULTS[gate][fault]}"] if fault else [],
            "condition": f"{cond}: {BENIGN[gate][cond]}" if cond else None,
            "sim_vs_physical": {
                "simulated_sensors": ["board thermistor (whole degC + 0.3 degC noise, 1 Hz)", "logged phase current"],
                "physical_calibration": "none: no CAN 16 thermistor, current-sense or resistance calibration on record",
                "winding_sensor": "none on this unit; winding is the observer's upper bound only",
            },
            "kt_nm_per_a": {"used_rotor_side": round(KT_ROTOR_NM_PER_A, 5),
                            "record_reading_output_side": round(KT_OUTPUT_NM_PER_A, 4),
                            "why": "Kv not on record: highest recorded 60ASM400 Kv 113.834 and rotor-side torque, "
                                   "both pessimistic"},
        })
        if gate == "S9" and "tapes" in notes:
            answer["evidence"]["tapes"] = notes["tapes"]
        if keep_truth:
            answer["truth"] = {
                "peak_winding_c": round(max(truth.winding_c), 3), "peak_board_c": round(max(truth.board_c), 3),
                "ambient_c": truth.ambient_c,
                "trace": {"t_s": truth.t_s, "true_current_a": [round(v, 4) for v in truth.true_current_a],
                          "winding_c": [round(v, 4) for v in truth.winding_c],
                          "board_c": [round(v, 4) for v in truth.board_c]},
                "params": dict(truth.params),
                "readings": {"current_a": [round(v, 4) for v in readings.current_a], "board_c": list(readings.board_c)},
            }
        answer["duration_s"] = round(time.monotonic() - t0, 3)
        return answer

    def unit(self) -> dict:
        return {"firmware": None, "config_hash": None, "station": f"bench:{DEPLOYMENT} (thermal twin)", "serial": None}


def controls() -> list[dict]:
    """Every gate nominal, under each fault, and under each benign condition, each with its hidden truth."""
    rows = []
    for gate in GATES:
        cases = [(None, None)] + [(f, None) for f in FAULTS[gate]] + [(None, c) for c in BENIGN[gate]]
        for fault, cond in cases:
            d = ServoM4Thermal(faults={gate: fault} if fault else {}, conditions={gate: cond} if cond else {})
            ans = d.run_gate(gate, keep_truth=True)
            rows.append({"gate": gate, "fault": fault, "condition": cond, "answer": ans})
    return rows


def main(argv: list[str] | None = None) -> int:
    p = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    sub = p.add_subparsers(dest="cmd", required=True)
    g = sub.add_parser("gate")
    g.add_argument("gate", choices=GATES)
    g.add_argument("--fault")
    c = sub.add_parser("controls")
    c.add_argument("--out", type=Path, required=True)
    a = p.parse_args(argv)
    if a.cmd == "gate":
        ans = ServoM4Thermal(faults={a.gate: a.fault} if a.fault else {}).run_gate(a.gate)
        print(json.dumps(ans, default=str))
        return 0
    rows = controls()
    a.out.mkdir(parents=True, exist_ok=True)
    full = a.out / "controls-with-truth.json"
    full.write_text(json.dumps(rows, default=str) + "\n")
    brief = [{"gate": r["gate"], "fault": r["fault"], "condition": r["condition"], "status": r["answer"]["status"],
              "measurements": r["answer"]["measurements"], "truth_peak_winding_c": r["answer"]["truth"]["peak_winding_c"],
              "truth_peak_board_c": r["answer"]["truth"]["peak_board_c"]} for r in rows]
    (a.out / "controls.json").write_text(json.dumps(brief, indent=1, default=str) + "\n")
    for b in brief:
        print(json.dumps({k: b[k] for k in ("gate", "fault", "condition", "status", "truth_peak_winding_c",
                                            "truth_peak_board_c")}))
    return 0


if __name__ == "__main__":
    sys.exit(main())
