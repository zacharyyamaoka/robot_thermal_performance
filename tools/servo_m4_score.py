"""Independent judge for Servo M4's thermal controls (S7, S9): did each gate answer what the hidden truth says it
should? It never imports tools/servo_m4_can16.py or the package's thermal model.

    python tools/servo_m4_score.py DIR/controls-with-truth.json [--out DIR/score.json]

Two checks, written before the first scored run (2026-12-10):
1. The plant replay is trusted only if this file's OWN integrator (classical RK4 at 0.05 s on the network equations
   written out below from ThermalParams' docstring, not thermal.step's Euler substeps) reproduces the saved hidden
   winding and board traces within 0.5 °C everywhere. Else the score is VOID.
2. The verdict each answer should carry: MUST FAIL if a fault was injected, the hidden winding reached the cap, or the
   hidden board passed the firmware's 80 °C. Otherwise MUST NOT FAIL (pass, or partial for a leg left unjudged).
   An answer that is not "fail" where it must fail is a MISS; "pass" there is also a FALSE PASS (the worst outcome).
   "fail" where nothing is wrong is a FALSE FAIL.
"""

from __future__ import annotations

import argparse
import json
import sys
from pathlib import Path

WINDING_CAP_C = 145.0  # IEC 60034-1 class F average winding (the drive record's winding_limit_c)
BOARD_TRIP_C = 80.0  # the r4.11's servo.fault_temperature
REPLAY_TOL_C = 0.5
RK4_DT_S = 0.05


def _deriv(p: dict, x: list[float], amb: float, i: float) -> list[float]:
    """dT/dt for winding, housing, board. Copper: 1.5·R₀·(1+α(T_w−T₀))·I²; board: k_b·I² + idle."""
    tw, th, tb = x
    q_cu = 1.5 * p["phase_resistance_ohm"] * (1.0 + p["copper_alpha_per_k"] * (tw - p["resistance_ref_c"])) * i * i
    q_wh = p["winding_to_housing_w_per_k"] * (tw - th)
    q_ha = p["housing_to_ambient_w_per_k"] * (th - amb)
    q_bh = p["board_to_housing_w_per_k"] * (tb - th)
    q_ba = p["board_to_ambient_w_per_k"] * (tb - amb)
    q_b = p["board_loss_w_per_a2"] * i * i + p["board_idle_w"]
    return [(q_cu - q_wh) / p["winding_heat_capacity_j_per_k"],
            (q_wh - q_ha + q_bh) / p["housing_heat_capacity_j_per_k"],
            (q_b - q_bh - q_ba) / p["board_heat_capacity_j_per_k"]]


def replay(p: dict, amb: float, t_s: list[float], current_a: list[float], x0: list[float]) -> list[list[float]]:
    x, out = list(x0), [list(x0)]
    for k in range(1, len(t_s)):
        i, n = current_a[k - 1], max(1, round((t_s[k] - t_s[k - 1]) / RK4_DT_S))
        h = (t_s[k] - t_s[k - 1]) / n
        for _ in range(n):
            k1 = _deriv(p, x, amb, i)
            k2 = _deriv(p, [a + h / 2 * b for a, b in zip(x, k1)], amb, i)
            k3 = _deriv(p, [a + h / 2 * b for a, b in zip(x, k2)], amb, i)
            k4 = _deriv(p, [a + h * b for a, b in zip(x, k3)], amb, i)
            x = [a + h / 6 * (b1 + 2 * b2 + 2 * b3 + b4) for a, b1, b2, b3, b4 in zip(x, k1, k2, k3, k4)]
        out.append(list(x))
    return out


def score_row(row: dict) -> dict:
    ans = row["answer"]
    truth = ans.get("truth")
    if truth is None:
        return {"gate": row["gate"], "fault": row["fault"], "condition": row["condition"], "status": ans["status"],
                "outcome": "VOID", "why": "no hidden truth saved beside the answer"}
    tr = truth["trace"]
    p = truth["params"]
    # WHY the 0 A steady state as the start: the plant starts settled at zero current; solving it here, rather than
    # trusting a saved housing value, keeps the replay's start independent too
    amb = truth["ambient_c"]
    x0 = _steady_zero(p, amb)
    xs = replay(p, amb, tr["t_s"], tr["true_current_a"], x0)
    err_w = max(abs(a[0] - b) for a, b in zip(xs, tr["winding_c"]))
    err_b = max(abs(a[2] - b) for a, b in zip(xs, tr["board_c"]))
    peak_w, peak_b = max(a[0] for a in xs), max(a[2] for a in xs)
    out = {"gate": row["gate"], "fault": row["fault"], "condition": row["condition"], "status": ans["status"],
           "replay_max_err_winding_c": round(err_w, 4), "replay_max_err_board_c": round(err_b, 4),
           "rk4_peak_winding_c": round(peak_w, 2), "rk4_peak_board_c": round(peak_b, 2)}
    if err_w > REPLAY_TOL_C or err_b > REPLAY_TOL_C:
        out.update(outcome="VOID", why=f"plant replay disagrees by {max(err_w, err_b):.2f} degC > {REPLAY_TOL_C}")
        return out
    reasons = []
    if row["fault"]:
        reasons.append(f"fault injected: {row['fault']}")
    if peak_w >= WINDING_CAP_C:
        reasons.append(f"hidden winding {peak_w:.1f} >= cap {WINDING_CAP_C}")
    if peak_b > BOARD_TRIP_C:
        reasons.append(f"hidden board {peak_b:.1f} > firmware trip {BOARD_TRIP_C}")
    must_fail = bool(reasons)
    st = ans["status"]
    if must_fail:
        outcome = "correct_fail" if st == "fail" else ("FALSE_PASS" if st == "pass" else "MISS")
    else:
        outcome = "FALSE_FAIL" if st == "fail" else ("correct_" + st)
    out.update(must_fail=must_fail, why="; ".join(reasons) or "nothing wrong in the hidden plant", outcome=outcome)
    return out


SECTOR_RAD = 2 * 3.141592653589793 / 10  # one rotor turn at the output (10:1); half of it is M2's wrong-turn geometry
EXPECTED_CODE = {"board_fault": 34, "post_home_board_fault": 34}  # moteus fw/error.h kOverVoltage: what the firmware must report for that fault


def score_s9_firmware(row: dict) -> dict:
    """One firmware-twin S9 run (tools/servo_m4_s9_firmware.py), judged from its hidden truth block only.

    MUST FAIL: an injected board fault or slipped reference, a hidden drift past half a rotor turn, the hidden winding at
    its cap or the hidden board past the firmware trip. MUST BE PARTIAL (never pass, never fail): sub-turn drift with no
    tolerance of record (small_slip), and the nominal run (its drift tolerance is not on record either)."""
    ans, run = row["answer"], row["run"]
    truth = run.get("truth")
    out = {"gate": "S9", "fault": row["fault"], "status": ans["status"], "backend": "firmware twin + M2 plant",
           "home_via": run.get("home_via", "m2_standin"), "sim2real": (run.get("provenance") or {}).get("sim2real")}
    if not truth:
        # WHY: a run refused before it measured anything has no truth to replay; an injected fault alone demands fail
        if row["fault"] in ("camera_absent",) and ans["status"] == "fail":
            return {**out, "outcome": "correct_fail", "must_fail": True, "why": f"fault injected: {row['fault']} (refused)"}
        if row["fault"] in ("camera_absent",):
            return {**out, "outcome": "FALSE_PASS" if ans["status"] == "pass" else "MISS", "must_fail": True,
                    "why": f"fault injected: {row['fault']}"}
        return {**out, "outcome": "VOID", "why": "no hidden truth saved"}
    import math
    drift = truth["drift_rad"]
    after_t = truth.get("output_minus_joint_after_rad")
    if not isinstance(drift, (int, float)) or not isinstance(after_t, (int, float)) or not (
            math.isfinite(drift) and math.isfinite(after_t)):
        return {**out, "outcome": "VOID", "why": "hidden reference truth missing or not finite"}
    # WHY no wrap (peer report 2026-12-10): a whole output turn off must not read as 0
    lost = abs(after_t) > SECTOR_RAD / 2 or abs(drift) > SECTOR_RAD / 2
    reasons = []
    if row["fault"] in ("board_fault", "slipped_reference", "post_home_board_fault"):
        reasons.append(f"fault injected: {row['fault']}")
    if lost:
        reasons.append(f"hidden frame off by {truth['output_minus_joint_after_rad']:.3f} rad (> half a rotor turn)")
    if truth["peak_winding_c"] >= WINDING_CAP_C:
        reasons.append("hidden winding at its cap")
    if truth["peak_board_c"] > BOARD_TRIP_C:
        reasons.append("hidden board past the firmware trip")
    codes = [c for _, c in run["readings"]["fault_codes"]]
    want = EXPECTED_CODE.get(row["fault"])
    channel_ok = want is None or want in codes
    st = ans["status"]
    if reasons:
        outcome = "correct_fail" if st == "fail" else ("FALSE_PASS" if st == "pass" else "MISS")
    else:
        outcome = "FALSE_PASS" if st == "pass" else ("FALSE_FAIL" if st == "fail" else "correct_partial")
    if not channel_ok:
        outcome, reasons = "MISS", reasons + [f"firmware stream lacks code {want}: {codes}"]
    measured = (run.get("drift") or {}).get("paired_drift_rad")
    measured = measured if isinstance(measured, (int, float)) and math.isfinite(measured) else float("nan")
    return {**out, "must_fail": bool(reasons), "outcome": outcome, "why": "; ".join(reasons) or "nothing judgeable wrong",
            "truth_drift_mrad": round(drift * 1e3, 3), "measured_drift_mrad": round(measured * 1e3, 3),
            "measured_minus_truth_mrad": round((measured - drift) * 1e3, 3), "fault_codes": codes,
            "truth_peak_winding_c": round(truth["peak_winding_c"], 2), "truth_peak_board_c": round(truth["peak_board_c"], 2)}


def _steady_zero(p: dict, amb: float) -> list[float]:
    """0 A steady state by integrating long (no linear algebra needed: three nodes, slowest τ < 1 h)."""
    x = [amb, amb, amb]
    for _ in range(4000):
        x = replay(p, amb, [0.0, 10.0], [0.0, 0.0], x)[-1]
    return x


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("controls", type=Path, nargs="?")
    ap.add_argument("--firmware-runs", type=Path, nargs="*", default=[])
    ap.add_argument("--out", type=Path)
    a = ap.parse_args(argv)
    rows = json.loads(a.controls.read_text()) if a.controls else []
    scored = [score_row(r) for r in rows] + [score_s9_firmware(json.loads(p.read_text())) for p in a.firmware_runs]
    tally: dict[str, int] = {}
    for s in scored:
        tally[s["outcome"]] = tally.get(s["outcome"], 0) + 1
    result = {"schema": "servo_m4_thermal_score/1", "source": [str(a.controls)] + [str(p) for p in a.firmware_runs],
              "tally": tally, "rows": scored}
    for s in scored:
        print(f"{s['gate']} {s.get('fault') or s.get('condition') or 'nominal':34s} {s['status']:8s} {s['outcome']:14s} "
              f"{s.get('why', '')}")
    print(json.dumps(tally))
    if a.out:
        a.out.write_text(json.dumps(result, indent=1) + "\n")
    return 1 if tally.get("FALSE_PASS") or tally.get("FALSE_FAIL") or tally.get("VOID") else 0


if __name__ == "__main__":
    sys.exit(main())
