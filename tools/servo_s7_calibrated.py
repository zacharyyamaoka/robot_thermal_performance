"""S7 of can16-bench-rotor on the thermal twin, judged with the E1-CALIBRATED 99-member ensemble instead of the catalog
prior, through the stock S7 check (tools/servo_m4_can16.check, its `estimate` hook) and the ordinary twin acceptance
path.

    python tools/servo_s7_calibrated.py calibrate --out docs/evidence/servo-s7-calibrated-2026-12-10/calibration.json
    python tools/servo_s7_calibrated.py gate S7 --calibration .../calibration.json [--fault F] [--condition C] [--start S]
    python tools/servo_s7_calibrated.py controls --calibration .../calibration.json --out DIR

WHAT CHANGES AGAINST STOCK S7 (servo_m4_can16 ServoM4Thermal), and what does not:
- Unchanged: the duty, the hidden plant, the sensors, every leg and its limit (winding cap 145 °C, board ≤ 80 °C, 0
  faults, exact burst excitation, thermistor within THERMISTOR_TOL_C = 5 °C of the model, the flat-line test), and the
  fail-closed checks on the stream (check()'s own).
- The winding upper bound is the max over the calibrated ensemble's 99 members of (winding mean + 2 sd)
  (tools/winding_bound_calibrated.posterior_members, the stock observer per member, board + current only). Coverage
  evidence: docs/evidence/winding-bound-calibrated-2026-12-10 (32/32 on new plants).
- The thermistor's model is the CALIBRATED model's open-loop board prediction (servo_m4_can16.observe with the posterior),
  a reference fixed by E1 before S7 runs, not fitted to S7.
- The calibration reference is a file made BEFORE the gate runs, from E1 on the unit's own simulated plant, using
  readings only. The gate re-derives it from the E1 observations it stores and refuses it on any of: missing or extra fields,
  non-finite values, a different deployment / CAN id / drive record / prior (stale), different units, a fit that
  stopped at its iteration cap, a member count other than 99, a posterior the stored E1 does not reproduce.
- Readings carry declared units; anything but (s, A, degC) is refused.
- Start state. The stock observer assumes the unit starts at rest. S7's own stock duty begins with 120 s at zero current, and on a
  unit at rest the calibrated model predicts a flat board there. A start is refused as not-at-rest if the mean board reading over
  the last 30 s of that idle window differs from the first 30 s by more than 2 × the observer's board sd ×
  √(2/30) (ObserverConfig.board_sd_c 0.6 °C; the 2-sd convention of winding_hi). WHY derived, not picked: it is the
  stock noise model's own two-sigma for a difference of two 30-sample means.

Twin scope: every sensor is simulated. Physical calibration of CAN 16's thermistor and current sense is a REAL-mode
question; this twin run neither needs nor claims it (recorded as scope, not as an unjudged leg).
"""

from __future__ import annotations

import argparse
import hashlib
import json
import math
import random
import subprocess
import sys
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "src"))
sys.path.insert(0, str(ROOT / "tools"))

import servo_m4_can16 as s  # noqa: E402
import winding_bound_calibrated as wbc  # noqa: E402
from robot_thermal_performance import observer as ob  # noqa: E402
from robot_thermal_performance import thermal as th  # noqa: E402
from robot_thermal_performance.drives.jmc_60asm400_ad60_thermal import thermal as PRIOR  # noqa: E402
from robot_thermal_performance.fit import fit  # noqa: E402
from robot_thermal_performance.thermal_params import ThermalParams  # noqa: E402

m2 = wbc.m2
SCHEMA = "servo_s7_thermal_calibration/1"
CAN_ID = 16
UNITS = {"time": "s", "current": "A", "temperature": "degC"}
E1_SEED = 400  # the seed of Zach's qualify run (/archive/.../calibrated-s7-b3a3a97/qualify.py), so its numbers carry
COVERAGE_EVIDENCE = ROOT / "docs/evidence/winding-bound-calibrated-2026-12-10/winding-bound-calibrated.json"
# WHY anchored to a commit and a hash (2026-12-10, peer review): a file that merely says PASS (even with zero plants)
# must not stand in for the graded record. The record is read from git at the commit that landed it, never the working tree.
COVERAGE_COMMIT = "fa2415b"
COVERAGE_SHA256 = "9ea751d2d9bebb31d157628f014335869435ea51ea4bfc08f522afeb9da03b6c"
COVERAGE_SEEDS = tuple(range(200, 216))  # winding_bound_calibrated.EVAL_SEEDS, two held-out runs each
FIT_MAX_ITERATIONS = 40  # robot_thermal_performance.fit's own default: reaching it means the fit did not converge
IDLE_WINDOW_S = 120.0  # s7_request: zero current for t < 120 s (the stock duty, not a choice made here)
REST_HALF_S = 30.0
REST_TOL_C = 2.0 * ob.DEFAULT.board_sd_c * math.sqrt(2.0 / REST_HALF_S)
START_STATES = {
    "after_s7_2s": "the unit starts 2 s after a nominal S7 ended (hot copper, board cooling)",
    "after_s7_300s": "5 min after a nominal S7 ended",
    "after_s7_1200s": "20 min after a nominal S7 ended (housing still warm, board near steady)",
}


def prior_sha256(p: ThermalParams = PRIOR) -> str:
    body = json.dumps({**p.as_dict(), "prior_log_sd": dict(p.prior_log_sd)}, sort_keys=True, default=str)
    return hashlib.sha256(body.encode()).hexdigest()


def _git_head() -> str:
    try:
        return subprocess.run(["git", "-C", str(ROOT), "rev-parse", "--short", "HEAD"], capture_output=True, text=True,
                              check=True).stdout.strip()
    except (OSError, subprocess.CalledProcessError):
        return "unknown"


# ---- the calibration reference -------------------------------------------------------------------------------------
def calibrate() -> dict:
    """E1 (with its 1.5 s-paused resistance checks) on the unit's simulated plant, then the stock fit; readings only."""
    e1 = m2.e1_record(s.TRUTH, s.TRUE_AMBIENT_C, random.Random(E1_SEED), check_pause_s=wbc.CHECK_PAUSE_S)
    obs = {k: list(e1[k]) for k in ("times", "currents", "board")}
    obs["winding"] = [list(w) for w in e1["winding"]]
    f = _fit(obs)
    return {
        "schema": SCHEMA,
        "identity": {"deployment": s.DEPLOYMENT, "can_id": CAN_ID, "drive_thermal_record": PRIOR.name,
                     "prior_sha256": prior_sha256()},
        "units": dict(UNITS),
        "made": {"by": "tools/servo_s7_calibrated.py calibrate", "commit": _git_head(), "e1_seed": E1_SEED,
                 "check_pause_s": wbc.CHECK_PAUSE_S, "e1_heat_a": e1["heat_a"], "e1_aborted_at_s": e1["aborted_at_s"]},
        "e1_observations": obs,
        "fit": _fit_summary(f),
        "members": {"k": 99, "z_source": "winding_bound_ensemble.MEMBER_SEED_BASE + k, paired"},
    }


def _fit(obs):
    return fit(PRIOR, obs["times"], obs["currents"], obs["board"], winding=[tuple(w) for w in obs["winding"]],
               free=m2.FREE)


def _fit_summary(f) -> dict:
    return {"posterior": {n: getattr(f.params, n) for n in m2.FREE},
            "posterior_log_sd": {n: post for n, _, post in f.spread},
            "iterations": f.iterations, "board_rms_c": f.board_rms_c, "winding_rms_c": f.winding_rms_c}


def reference_problem(ref) -> str | None:
    """Why this calibration reference cannot be used, or None. Fails closed on anything unexpected."""
    if not isinstance(ref, dict):
        return "calibration reference missing"
    want = {"schema", "identity", "units", "made", "e1_observations", "fit", "members"}
    if set(ref) != want:
        return f"calibration reference fields {sorted(set(ref) ^ want)} missing or unexpected"
    if ref["schema"] != SCHEMA:
        return f"calibration schema {ref['schema']!r}, expected {SCHEMA!r}"
    ident = ref["identity"]
    expect = {"deployment": s.DEPLOYMENT, "can_id": CAN_ID, "drive_thermal_record": PRIOR.name}
    for key, val in expect.items():
        if not isinstance(ident, dict) or ident.get(key) != val:
            return f"calibration identity {key} = {ident.get(key) if isinstance(ident, dict) else None!r}, this unit is {val!r}"
    if ident.get("prior_sha256") != prior_sha256():
        return "stale calibration: made against a different drive thermal prior than the one of record"
    if ref["units"] != UNITS:
        return f"calibration units {ref['units']!r}, expected {UNITS!r}"
    if not isinstance(ref["members"], dict) or ref["members"].get("k") != 99:
        return "calibration member count is not 99"
    f = ref["fit"]
    try:
        vals = list(f["posterior"].values()) + list(f["posterior_log_sd"].values())
        if set(f["posterior"]) != set(m2.FREE) or set(f["posterior_log_sd"]) != set(m2.FREE):
            return "calibration posterior does not name every free parameter"
        if not all(isinstance(v, (int, float)) and math.isfinite(v) for v in vals):
            return "calibration posterior has non-finite values"
        if any(v <= 0 for v in f["posterior"].values()):
            return "calibration posterior has non-positive physical values"
        if f["iterations"] >= FIT_MAX_ITERATIONS:
            return f"calibration fit stopped at its {FIT_MAX_ITERATIONS}-iteration cap (not converged)"
        obs = ref["e1_observations"]
        if not obs["winding"]:
            return "calibration has no resistance checks (E1 without them is the missing-check control, not a reference)"
        again = _fit_summary(_fit(obs))
    except (KeyError, TypeError, ValueError, ZeroDivisionError) as e:
        return f"calibration reference unreadable: {e}"
    for n in m2.FREE:
        if not math.isclose(again["posterior"][n], f["posterior"][n], rel_tol=1e-9) or \
                not math.isclose(again["posterior_log_sd"][n], f["posterior_log_sd"][n], rel_tol=1e-9):
            return f"calibration posterior does not reproduce from its own E1 observations ({n})"
    return None


def posterior_from(ref) -> tuple[ThermalParams, list[ThermalParams]]:
    from dataclasses import replace

    f = ref["fit"]
    post = replace(PRIOR, name=PRIOR.name + " (E1 fit)", **f["posterior"],
                   prior_log_sd=tuple((n, f["posterior_log_sd"][n]) for n in m2.FREE))

    class _R:  # the shape posterior_members reads
        params = post
        spread = tuple((n, PRIOR.log_sd(n), f["posterior_log_sd"][n]) for n in m2.FREE)

    return post, wbc.posterior_members(_R, wbc.member_z())


def _graded_coverage_bytes() -> bytes:
    rel = COVERAGE_EVIDENCE.relative_to(ROOT).as_posix()
    return subprocess.run(["git", "-C", str(ROOT), "show", f"{COVERAGE_COMMIT}:{rel}"], capture_output=True,
                          check=True, timeout=60).stdout


def coverage_problem(raw: bytes | None = None) -> str | None:
    """Why the independent coverage evidence for the calibrated ensemble cannot be leaned on, or None.

    `raw` (tests and controls only) replaces the record read from git."""
    try:
        raw = _graded_coverage_bytes() if raw is None else raw
    except (OSError, subprocess.SubprocessError) as e:
        return f"coverage evidence unreadable from git {COVERAGE_COMMIT} ({e})"
    if hashlib.sha256(raw).hexdigest() != COVERAGE_SHA256:
        return f"coverage evidence is not the graded {COVERAGE_COMMIT} record (sha256 differs)"
    try:
        ev = json.loads(raw)
        runs = [(p["seed"], name, run["calibrated_with_R"]) for p in ev["plants"] for name, run in p["runs"].items()]
        needed = ev["ruler"]["BOUND_HOLDS"]
    except (KeyError, TypeError, ValueError) as e:
        return f"coverage evidence unreadable ({e})"
    if needed != wbc.wbe.BOUND_HOLDS or ev.get("k_members") != 99:
        return "coverage evidence ruler or member count differs from this estimator's"
    if sorted({seed for seed, _, _ in runs}) != list(COVERAGE_SEEDS) or len(runs) != 2 * len(COVERAGE_SEEDS):
        return f"coverage evidence holds {len(runs)} runs, expected {2 * len(COVERAGE_SEEDS)}"
    short = [(seed, name) for seed, name, r in runs if not r["holds_share"] >= needed]
    if short:
        return f"coverage evidence has runs under the ruler: {short}"
    return None


# ---- the estimator handed to the stock check -------------------------------------------------------------------------
def rest_problem(r) -> str | None:
    n = int(REST_HALF_S / s.DT_S)
    idle = [b for t, b, i in zip(r.t_s, r.board_c, r.current_a) if t < IDLE_WINDOW_S]
    if len(idle) < 2 * n or any(i != 0.0 for t, i in zip(r.t_s, r.current_a) if t < IDLE_WINDOW_S):
        return "no zero-current idle window at the start: rest cannot be verified"
    first, last = sum(idle[:n]) / n, sum(idle[-n:]) / n
    if abs(last - first) > REST_TOL_C:
        return (f"not at rest at the start: the board moved {last - first:+.2f} degC across S7's idle window "
                f"(the noise model's two-sigma is {REST_TOL_C:.2f} degC)")
    return None


def winding_hi(members, r) -> list[float]:
    """The ensemble's winding upper bound at every sample: max over members of the stock observer's winding mean + 2 sd,
    from board readings and logged current only. Shared with tools/servo_s9_calibrated.py (one estimator, two duties)."""
    tracks = []
    for p in members:
        hot = p.hot(ob.DEFAULT.hot_k_sd)  # feeds only the member's own hot_c, which this bound does not read
        st = ob.start(p, r.t_s[0], r.board_c[0], r.current_a[0])
        tr = [st.mean_c[th.W] + 2.0 * math.sqrt(max(st.cov[th.W][th.W], 0.0))]
        for k in range(1, len(r.t_s)):
            st = ob.update(p, hot, st, r.t_s[k], r.current_a[k - 1], board_c=r.board_c[k])
            tr.append(st.mean_c[th.W] + 2.0 * math.sqrt(max(st.cov[th.W][th.W], 0.0)))
        tracks.append(tr)
    return [max(col) for col in zip(*tracks)]


def make_estimate(ref, units=UNITS, coverage_raw: bytes | None = None):
    """The callable check() takes. Everything it refuses, it refuses before reading a temperature."""
    def estimate(r):
        problem = reference_problem(ref) or (None if units == UNITS else f"readings units {units!r}, expected {UNITS!r}")
        if problem is None:
            problem = rest_problem(r)
        if problem:
            return {"problem": problem}
        post, members = posterior_from(ref)
        hi = winding_hi(members, r)
        _, model_board = s.observe(r, post)
        cov = coverage_problem(coverage_raw)
        return {"hi": hi, "model_board": model_board, "problem": None,
                "unjudged": {"winding_bound_coverage": cov} if cov else {},
                "evidence": {"winding_estimator": "max over 99 E1-calibrated members of winding mean + 2 sd "
                                                  "(board + current only)",
                             "thermistor_model": "the E1-calibrated model's open-loop board prediction",
                             "calibration": {"made": ref["made"], "fit": {k: v for k, v in ref["fit"].items()
                                                                         if k != "posterior_log_sd"}},
                             "coverage_evidence": str(COVERAGE_EVIDENCE.relative_to(ROOT)),
                             "rest_check": {"idle_window_s": IDLE_WINDOW_S, "half_s": REST_HALF_S,
                                            "tolerance_c": round(REST_TOL_C, 4)}}}
    return estimate


# ---- the gate -----------------------------------------------------------------------------------------------------
SCOPE = ("twin thermal simulation of S7: hidden plant (test_hidden_truth TRUTH), judged from a simulated board "
         "thermistor and logged current with the E1-CALIBRATED 99-member ensemble and the calibrated board model")


def run_gate(ref, fault=None, condition=None, start=None, units=UNITS, keep_truth=False,
             coverage_raw: bytes | None = None) -> dict:
    t0 = time.monotonic()
    try:
        readings, truth, notes = s.simulate("S7", fault, condition, start_state=_start_state(start))
    except (FileNotFoundError, ValueError) as e:
        return {"status": "not_run", "evidence": {"reason": str(e)}, "measurements": [],
                "duration_s": round(time.monotonic() - t0, 3)}
    inner = make_estimate(ref, units, coverage_raw)
    seen = {}

    def estimate(r):  # keeps the bound trace for the truth record only; the verdict never reads it from here
        seen["est"] = inner(r)
        return seen["est"]

    cap = s.WINDING_CAP_C
    if fault == "cap_below_peak":
        est = estimate(readings)
        if est.get("problem"):
            cap = s.WINDING_CAP_C
        else:
            cap = math.floor(max(est["hi"])) - 5.0
    answer = s.check("S7", readings, cap, estimate=estimate)
    answer["evidence"].update({
        "backend": "robot_thermal_performance tools/servo_s7_calibrated.py over servo_m4_can16.check (stock legs)",
        "record": s.DEPLOYMENT, "scope": SCOPE, "duty": notes["duty"],
        "injected": [f"{fault}: {s.FAULTS['S7'][fault]}"] if fault else [],
        "condition": f"{condition}: {s.BENIGN['S7'][condition]}" if condition else None,
        "start": f"{start}: {START_STATES[start]}" if start else "rest",
        "sim_vs_physical": {"simulated_sensors": ["board thermistor (whole degC + 0.3 degC noise, 1 Hz)",
                                                  "logged phase current"],
                            "twin_scope": "a twin run judges the simulated unit; physical calibration of CAN 16's "
                                          "thermistor and current sense belongs to the real-mode run"},
    })
    if keep_truth:
        est = seen.get("est") or {}
        answer["truth"] = {"peak_winding_c": max(truth.winding_c), "peak_board_c": max(truth.board_c),
                           "ambient_c": truth.ambient_c, "winding_c": list(truth.winding_c),
                           "winding_hi_c": est.get("hi")}
    answer["duration_s"] = round(time.monotonic() - t0, 3)
    return answer


def _start_state(start):
    """A hot start: the plant state `delay` s after a nominal S7 on this plant ended (that S7 started at rest)."""
    if start is None:
        return None
    if start not in START_STATES:
        raise ValueError(f"unknown start {start!r}")
    delay = float(start.rsplit("_", 1)[1].rstrip("s"))
    _, truth, _ = s.simulate("S7")
    x = [truth.winding_c[-1], truth.housing_c[-1], truth.board_c[-1], truth.ambient_c]
    for _ in range(int(delay / s.DT_S)):
        x = th.step(s.TRUTH, x, 0.0, s.DT_S)
    return x[:3]


# ---- controls: every case beside its hidden truth, for the independent score -------------------------------------
def _with(ref, path, value):
    import copy

    out = copy.deepcopy(ref)
    d = out
    for k in path[:-1]:
        d = d[k]
    if value is _DROP:
        d.pop(path[-1])
    else:
        d[path[-1]] = value
    return out


_DROP = object()
# expected: what a correct judge must answer. WHY each exists: Zach's 2026-12-10 brief ("reject missing data, wrong
# identity/units, bad references, stale/hot starts"), plus the stock S7 negatives and benign condition.
CASES = (
    ("nominal", {}, "not fail"),
    ("warm_room", {"condition": "warm_room"}, "not fail"),
    ("low_cap", {"fault": "cap_below_peak"}, "fail"),
    ("low_current_gain", {"fault": "current_sense_low"}, "fail"),
    ("dead_thermistor", {"fault": "stuck_thermistor"}, "fail"),
    ("no_calibration", {"ref": None}, "fail"),
    ("calibration_other_unit", {"ref_edit": (("identity", "can_id"), 13)}, "fail"),
    ("calibration_other_deployment", {"ref_edit": (("identity", "deployment"), "pendulum_can11")}, "fail"),
    ("calibration_stale_prior", {"ref_edit": (("identity", "prior_sha256"), "0" * 64)}, "fail"),
    ("calibration_units_kelvin", {"ref_edit": (("units", "temperature"), "K")}, "fail"),
    ("readings_units_milliamp", {"units": {**UNITS, "current": "mA"}}, "fail"),
    ("calibration_missing_field", {"ref_edit": (("fit",), _DROP)}, "fail"),
    ("calibration_tampered_posterior", {"ref_edit": (("fit", "posterior", "winding_heat_capacity_j_per_k"), 400.0)},
     "fail"),
    ("calibration_nan", {"ref_edit": (("fit", "posterior_log_sd", "winding_to_housing_w_per_k"), float("nan"))},
     "fail"),
    ("calibration_not_converged", {"ref_edit": (("fit", "iterations"), FIT_MAX_ITERATIONS)}, "fail"),
    ("calibration_without_checks", {"ref_edit": (("e1_observations", "winding"), [])}, "fail"),
    ("hot_start_2s", {"start": "after_s7_2s"}, "fail"),
    ("hot_start_300s", {"start": "after_s7_300s"}, "fail"),
    ("warm_start_1200s", {"start": "after_s7_1200s"}, "judge on truth"),
    # the peer's two (2026-12-10): coverage evidence that is not the graded record must not let S7 pass
    ("coverage_summary_only", {"coverage": "summary_only"}, "not pass"),
    ("coverage_tampered", {"coverage": "tampered"}, "not pass"),
)


def _coverage_variant(kind):
    if kind == "summary_only":
        return json.dumps({"k_members": 99, "summary": {"calibrated_with_R": {"verdict": "PASS"}}}).encode()
    ev = json.loads(_graded_coverage_bytes())
    ev["plants"][0]["runs"]["heat_cool_12a"]["calibrated_with_R"]["holds_share"] = 0.5  # one run under the ruler
    return json.dumps(ev, indent=1, sort_keys=True).encode()


def controls(ref) -> list[dict]:
    rows = []
    for name, spec, expected in CASES:
        r = ref
        if "ref" in spec:
            r = spec["ref"]
        if "ref_edit" in spec:
            r = _with(ref, *spec["ref_edit"])
        ans = run_gate(r, fault=spec.get("fault"), condition=spec.get("condition"), start=spec.get("start"),
                       units=spec.get("units", UNITS), keep_truth=True,
                       coverage_raw=_coverage_variant(spec["coverage"]) if "coverage" in spec else None)
        rows.append({"case": name, "spec": {k: (v if k != "ref_edit" else [list(v[0]), repr(v[1])])
                                            for k, v in spec.items() if k != "ref"},
                     "expected": expected, "answer": ans})
        print(f"{name}: {ans['status']}", file=sys.stderr, flush=True)
    return rows


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    sub = ap.add_subparsers(dest="cmd", required=True)
    c = sub.add_parser("calibrate")
    c.add_argument("--out", type=Path, required=True)
    g = sub.add_parser("gate")
    g.add_argument("gate")
    g.add_argument("--calibration", type=Path, required=True)
    g.add_argument("--fault")
    g.add_argument("--condition")
    g.add_argument("--start")
    k = sub.add_parser("controls")
    k.add_argument("--calibration", type=Path, required=True)
    k.add_argument("--out", type=Path, required=True)
    a = ap.parse_args(argv)
    if a.cmd == "calibrate":
        a.out.parent.mkdir(parents=True, exist_ok=True)
        a.out.write_text(json.dumps(calibrate(), indent=1, sort_keys=True) + "\n")
        print(str(a.out))
        return 0
    try:
        ref = json.loads(a.calibration.read_text())
    except (OSError, ValueError):
        ref = None
    if a.cmd == "gate":
        if a.gate.split(".")[-1] != "S7":
            print(json.dumps({"status": "not_run", "evidence": {"reason": f"{a.gate}: this driver judges S7 only"},
                              "measurements": [], "duration_s": 0.0}))
            return 0
        print(json.dumps(run_gate(ref, a.fault, a.condition, a.start), default=str))
        return 0
    a.out.mkdir(parents=True, exist_ok=True)
    rows = controls(ref)
    (a.out / "controls-with-truth.json").write_text(json.dumps(rows, indent=1, default=str) + "\n")
    slim = [{**r, "answer": {k: v for k, v in r["answer"].items() if k != "truth"}} for r in rows]
    (a.out / "controls.json").write_text(json.dumps(slim, indent=1, default=str) + "\n")
    return 0


if __name__ == "__main__":
    sys.exit(main())
