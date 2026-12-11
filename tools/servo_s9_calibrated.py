"""S9 of can16-bench-rotor on the firmware twin, its winding leg judged with the E1-CALIBRATED 99-member ensemble, ONLY
where that bound's coverage is measured on S9's own 30-minute duty.

    python tools/servo_s9_calibrated.py evaluate --runs DIR --out DIR/s9-coverage.json   # the coverage experiment
    python tools/servo_s9_calibrated.py controls --runs DIR --out DIR                    # the gate + its controls

The S9 runs themselves come from tools/servo_m4_s9_firmware.py (driver_moteus's venv), which since this lane keeps the
hidden per-second winding trace in each run's truth block.

PROTOCOL, fixed before the evaluation ran (2026-12-11) and not tuned afterwards:
- Question. Does the calibrated bound that S7 uses (max over 99 members of the stock observer's winding mean + 2 sd,
  board readings and logged current only: servo_s7_calibrated.winding_hi) stay above the hidden winding on S9's own
  duty: the firmware twin's home, dwell and 1800 s sweep of the stock tapes, the sweep window the S9 judge reads?
- Data. The recorded S9 files (servo-m4-s9-firmware-home-2026-12-10) keep 1 Hz readings and only the PEAK winding, and
  their current is rounded to 5 decimals and covers the sweep only (≈10 s of home + dwell heat comes before it). A 1 Hz
  replay of that is not what the plant integrated, so S9 is RE-RUN (seed 0, unchanged firmware, plant and tapes) with
  the hidden trace recorded. The re-run's readings must equal the committed files' readings exactly, or the re-run is
  not the same duty and the evaluation stops.
- Ruler. BOUND_HOLDS (tests/test_hidden_truth.py, via winding_bound_ensemble, imported, never restated), scored on
  EVERY sample the judge reads (all 1800, sample 0 included: the judge's peak includes it).
- Members. The 99 calibrated members: servo_s7_calibrated.posterior_from on the committed calibration reference
  (docs/evidence/servo-s7-calibrated-2026-12-10/calibration.json, read from git at 6a122be). No new calibration, no
  other K, quantile, inflation or member count.
- Same unit. That reference must be E1 on S9's own hidden thermal plant: E1 is re-made on the plant the S9 runs heat
  (servo_m4_s9_firmware.thermal_plant_sha256, recorded in each run) with the reference's own seed and pause, and its
  observations must equal the reference's exactly. The gate also applies servo_s7_calibrated.reference_problem
  unchanged (identity, prior, units, convergence, 99, reproduction, resistance checks present).
- Runs scored (all must meet the ruler):
  (a) the unit, seed 0, every S9 case that completes a sweep: nominal, board_fault, slipped_reference, small_slip,
      post_home_board_fault (camera_absent refuses before motion: no sweep, nothing to score).
  (b) other plants on the same duty: winding_bound_calibrated's held-out plants, seeds 200-215, each with ITS OWN E1
      calibration (calibrated_with_R, as fa2415b), stepped from rest with the nominal unit's exact per-second current
      (every phase), service ambient and board noise seeded as fa2415b (50000 + seed, 70000 + seed). A plant whose
      fit stops at servo_s7_calibrated's iteration cap (seed 200 in fa2415b) is scored as fa2415b scored it, and
      flagged: the S9 gate itself would refuse such a reference for its own unit. WHY this is the
      S9 duty for them: the current is the firmware's torque over kt; no law of record couples temperature to the
      mechanics, and the firmware's 80 °C trip is never reached, so the current does not depend on the thermal plant.
  Reported, never gated: the catalog prior's 99-member ensemble and the stock prior observer on the same runs; widths
  (mean / max / min margin), peak bound vs peak truth.
- Stop rule. Any scored run under the ruler, or the same-unit check failing, makes the experiment FAIL: the winding leg
  stays unjudged and nothing is tuned.
- What counts as covered. The gate drops `winding_bound_coverage` from S9's unjudged list only when ALL of: the
  calibration reference passes reference_problem; it is the very reference this record was measured with (sha256);
  the fa2415b population record passes servo_s7_calibrated.coverage_problem; this S9 record, read from git at the
  commit that lands it and matched by sha256, re-derives PASS from its own runs; and the run starts at rest.
- Rest. The record covers runs from rest at power-on. A start is refused as not-at-rest when, over the sweep's first
  IDLE_WINDOW_S (servo_s7_calibrated, 120 s), the board's change between the first and last REST_HALF_S means differs
  from the calibrated model's predicted change by more than servo_s7_calibrated.REST_TOL_C (the stock noise model's
  two-sigma for a difference of two 30-sample means). S7's rule is this with a predicted change of zero (its idle window
  carries no current); S9's sweep carries current from its first second, so the prediction is subtracted.
- Everything else S9 leaves unjudged today stays unjudged: friction_wear, sub_turn_drift, thermal_mechanical. The
  current channel stays a torque-derived proxy (|torque| / pessimistic kt); in the twin the plant is heated by that
  same proxy, so the coverage measured here is for the twin's channel, not a statement about the board's q_A.
- Controls (expected answers stated here): the six S9 runs keep their outcomes (nominal partial, camera_absent fail,
  board_fault fail, slipped_reference fail, small_slip partial, post_home_board_fault fail). Refusals fail: no
  calibration, other unit, stale prior, tampered posterior, no resistance checks. Not covered (partial, coverage
  unjudged): the prior's path, a valid calibration from another E1 run or another plant (not the one measured), a
  tampered or summary-only S9 record. Cap control: the cap set to the hidden winding's floor must FAIL. Hot starts after
  S7 (2 s, 300 s) must fail; the 1200 s warm start is judged on its truth (if it is admitted, its bound must hold).

Not covered: the real unit (every sensor is simulated), plants outside the prior's spread, a start other than rest,
duties other than S9's, the board's real current sense.
"""

from __future__ import annotations

import argparse
import copy
import hashlib
import json
import math
import random
import subprocess
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "src"))
sys.path.insert(0, str(ROOT / "tools"))

import servo_m4_can16 as s  # noqa: E402
import servo_m4_s9_firmware as fw  # noqa: E402
import servo_s7_calibrated as s7  # noqa: E402
import winding_bound_calibrated as wbc  # noqa: E402
import winding_bound_ensemble as wbe  # noqa: E402
from robot_thermal_performance import sim  # noqa: E402
from robot_thermal_performance import thermal as th  # noqa: E402
from robot_thermal_performance.drives.jmc_60asm400_ad60_thermal import thermal as PRIOR  # noqa: E402
from robot_thermal_performance.fit import fit  # noqa: E402

m2 = wbc.m2
SCHEMA = "servo_s9_calibrated_coverage/1"
CALIBRATION = ROOT / "docs/evidence/servo-s7-calibrated-2026-12-10/calibration.json"
CALIBRATION_COMMIT = "6a122be"
RECORDED_RUNS = ROOT / "docs/evidence/servo-m4-s9-firmware-home-2026-12-10"  # the runs the re-run must reproduce
UNIT_RUNS = ("nominal", "board_fault", "slipped_reference", "small_slip", "post_home_board_fault")
UNIT_SEED = 0
PLANT_SEEDS = wbc.EVAL_SEEDS
HOT_STARTS = {"hot_start_2s": "after_s7_2s", "hot_start_300s": "after_s7_300s", "warm_start_1200s": "after_s7_1200s"}
# The landed S9 coverage record, read from git at the commit that landed it and matched by hash (as S7 anchors fa2415b):
# a file that merely says PASS, or one edited after grading, must not stand in for it.
S9_COVERAGE = ROOT / "docs/evidence/servo-s9-calibrated-winding-2026-12-11/s9-coverage.json"
S9_COVERAGE_COMMIT: str | None = "4c1641b"
S9_COVERAGE_SHA256: str | None = "1da8a85095d7abb4bacea050ab60558e0aa62fdc3c420b2a8a5ed4eb13b2736c"


def load_calibration() -> dict:
    """The committed reference, read from git at the commit that landed it (never the working tree)."""
    rel = CALIBRATION.relative_to(ROOT).as_posix()
    raw = subprocess.run(["git", "-C", str(ROOT), "show", f"{CALIBRATION_COMMIT}:{rel}"], capture_output=True,
                         check=True, timeout=60).stdout
    return json.loads(raw)


def calibration_sha256(ref) -> str:
    return hashlib.sha256(json.dumps(ref, sort_keys=True, default=str).encode()).hexdigest()


def readings_of(row: dict) -> s.Readings:
    rd = row["run"].get("readings") or {}
    return s.Readings(tuple(rd.get("t_s", ())), tuple(rd.get("current_a", ())), tuple(rd.get("board_c", ())),
                      tuple(tuple(f) for f in rd.get("fault_codes", ())), tuple(rd.get("tape_aborts", ())))


def saved_run(row: dict) -> dict:
    """A saved row's run block as servo_m4_s9_firmware.judge takes it (its own channels; truth is never read)."""
    r = dict(row["run"])
    if "readings" in r:
        r["readings"] = readings_of(row)
    return r


# ---- the estimator handed to the stock check --------------------------------------------------------------------
def rest_problem(r: s.Readings, model_board: list[float]) -> str | None:
    n = int(s7.REST_HALF_S / s.DT_S)
    w = int(s7.IDLE_WINDOW_S / s.DT_S)
    if len(r.board_c) < w or len(model_board) < w:
        return "no start window: rest cannot be verified"
    seen = sum(r.board_c[w - n:w]) / n - sum(r.board_c[:n]) / n
    want = sum(model_board[w - n:w]) / n - sum(model_board[:n]) / n
    if abs(seen - want) > s7.REST_TOL_C:
        return (f"not at rest at the start: over the sweep's first {s7.IDLE_WINDOW_S:g} s the board moved "
                f"{seen:+.2f} degC where the calibrated model from rest predicts {want:+.2f} degC (the noise model's "
                f"two-sigma is {s7.REST_TOL_C:.2f} degC)")
    return None


def make_estimate(ref, coverage_raw: bytes | None = None, s9_coverage_raw: bytes | None = None):
    """The callable servo_m4_can16.check takes for S9. A refusal comes before any temperature is judged."""
    def estimate(r):
        problem = s7.reference_problem(ref)
        if problem:
            return {"problem": problem}
        post, members = s7.posterior_from(ref)
        _, model_board = s.observe(r, post)
        problem = rest_problem(r, model_board)
        if problem:
            return {"problem": problem}
        hi = s7.winding_hi(members, r)
        cov = s7.coverage_problem(coverage_raw) or s9_coverage_problem(ref, s9_coverage_raw)
        return {"hi": hi, "model_board": model_board, "problem": None,
                "unjudged": {"winding_bound_coverage": cov} if cov else {},
                "evidence": {"winding_estimator": "max over 99 E1-calibrated members of winding mean + 2 sd "
                                                  "(board + current only), servo_s7_calibrated.winding_hi",
                             "thermistor_model": "the E1-calibrated model's open-loop board prediction",
                             "calibration": {"sha256": calibration_sha256(ref), "made": ref["made"]},
                             "coverage_evidence": [str(s7.COVERAGE_EVIDENCE.relative_to(ROOT)),
                                                   str(S9_COVERAGE.relative_to(ROOT))],
                             "rest_check": {"window_s": s7.IDLE_WINDOW_S, "half_s": s7.REST_HALF_S,
                                            "tolerance_c": round(s7.REST_TOL_C, 4)}}}
    return estimate


def judge(row: dict, ref, *, winding_cap_c: float = s.WINDING_CAP_C, coverage_raw: bytes | None = None,
          s9_coverage_raw: bytes | None = None) -> dict:
    r = saved_run(row)
    return fw.judge(r, make_estimate(ref, coverage_raw, s9_coverage_raw), winding_cap_c)


# ---- the S9 coverage record, as the gate reads it -------------------------------------------------------------------
def _graded_s9_bytes() -> bytes:
    if not S9_COVERAGE_COMMIT:
        raise OSError("no S9 coverage record has landed")
    rel = S9_COVERAGE.relative_to(ROOT).as_posix()
    return subprocess.run(["git", "-C", str(ROOT), "show", f"{S9_COVERAGE_COMMIT}:{rel}"], capture_output=True,
                          check=True, timeout=60).stdout


def s9_coverage_problem(ref, raw: bytes | None = None) -> str | None:
    """Why the S9-duty coverage of THIS calibration cannot be leaned on, or None. `raw` (controls only) replaces git."""
    try:
        raw = _graded_s9_bytes() if raw is None else raw
    except (OSError, subprocess.SubprocessError) as e:
        return f"S9 coverage record unreadable ({e})"
    if hashlib.sha256(raw).hexdigest() != S9_COVERAGE_SHA256:
        return f"S9 coverage record is not the graded {S9_COVERAGE_COMMIT} record (sha256 differs)"
    try:
        ev = json.loads(raw)
        needed = ev["ruler"]["BOUND_HOLDS"]
        runs = ev["unit_runs"] + ev["plant_runs"]
        cal = ev["calibration_sha256"]
        same_unit = ev["same_unit"]["e1_observations_equal"] and ev["same_unit"]["readings_reproduce"]
    except (KeyError, TypeError, ValueError) as e:
        return f"S9 coverage record unreadable ({e})"
    if needed != wbe.BOUND_HOLDS or ev.get("k_members") != 99:
        return "S9 coverage record ruler or member count differs from this estimator's"
    if cal != calibration_sha256(ref):
        return "S9 coverage was measured with a different calibration reference than the one handed to this gate"
    if not same_unit:
        return "S9 coverage record could not show the calibration was made on S9's own unit"
    names = sorted(r["name"] for r in ev["unit_runs"])
    seeds = sorted(r["seed"] for r in ev["plant_runs"])
    if names != sorted(UNIT_RUNS) or seeds != list(PLANT_SEEDS):
        return f"S9 coverage record holds runs {names} / plants {seeds}, expected {sorted(UNIT_RUNS)} / {list(PLANT_SEEDS)}"
    short = [r.get("name", r.get("seed")) for r in runs if not r["calibrated"]["holds_share"] >= needed]
    if short:
        return f"S9 coverage record has runs under the ruler: {short}"
    return None


# ---- the coverage experiment (reads truth; never part of a verdict) ---------------------------------------------------
def _score(bound, truth) -> dict:
    sc = wbe._score(bound, truth)
    margin = [b - t for b, t in zip(bound, truth)]
    return {**sc, "samples": len(margin), "samples_held": sum(m >= 0.0 for m in margin), "min_margin_c": min(margin),
            "peak_bound_c": max(bound), "peak_truth_c": max(truth)}


def _arms(readings, truth, members, prior_members) -> dict:
    return {"calibrated": _score(s7.winding_hi(members, readings), truth),
            "prior_ensemble": _score(s7.winding_hi(prior_members, readings), truth),
            "prior_observer": _score(s.observe(readings)[0], truth)}


def same_unit(ref, rows: dict) -> dict:
    """Was the reference made on the plant S9 heats? E1 again on that plant, with the reference's seed and pause."""
    plant_ok = all(r["run"]["truth"]["thermal_plant_sha256"] == fw.thermal_plant_sha256() for r in rows.values())
    again = s7.calibrate()["e1_observations"]
    equal = json.loads(json.dumps(again)) == ref["e1_observations"]
    reproduce = {}
    for name, row in rows.items():
        old = json.loads((RECORDED_RUNS / f"run-{name}.json").read_text())
        reproduce[name] = old["run"]["readings"] == row["run"]["readings"]
    return {"runs_heat_this_plant": plant_ok, "thermal_plant_sha256": fw.thermal_plant_sha256(),
            "e1_observations_equal": bool(equal and plant_ok), "e1_seed": ref["made"]["e1_seed"],
            "readings_reproduce": all(reproduce.values()), "readings_reproduce_per_run": reproduce}


def plant_run(seed, unit_current, first, n, zs) -> dict:
    plant, e1_ambient = m2.draw_plant(seed)
    e1 = m2.e1_record(plant, e1_ambient, random.Random(seed), check_pause_s=wbc.CHECK_PAUSE_S)
    f = fit(PRIOR, e1["times"], e1["currents"], e1["board"], winding=e1["winding"], free=m2.FREE)
    members = wbc.posterior_members(f, zs)
    ambient = random.Random(wbc.SERVICE_AMBIENT_SEED_BASE + seed).uniform(*m2.AMBIENT_RANGE_C)
    noise = random.Random(wbc.SERVICE_NOISE_SEED_BASE + seed)
    rise = th.steady_state(plant, 0.0, 0.0)
    x = [rise[0] + ambient, rise[1] + ambient, rise[2] + ambient, ambient]
    board, truth = [], []
    for i in unit_current:  # the unit's own loop: read the board, then one thermal second at that second's current
        board.append(sim.board_reading(x[th.B], noise))
        truth.append(x[th.W])
        x = th.step(plant, x, i, s.DT_S)
    win = slice(first, first + n)
    readings = s.Readings(tuple(float(k) * s.DT_S for k in range(n)), tuple(round(c, 5) for c in unit_current[win]),
                          tuple(board[win]), (), ())
    return {"seed": seed, "service_ambient_c": ambient, "fit_iterations": f.iterations,
            "truth_window": truth[win], "readings": readings, "members": members}


def evaluate(run_dir: Path) -> dict:
    ref = load_calibration()
    assert s7.reference_problem(ref) is None, "the committed calibration reference is refused"
    rows = {name: json.loads((run_dir / f"run-{name}.json").read_text()) for name in UNIT_RUNS}
    unit = same_unit(ref, rows)
    _, members = s7.posterior_from(ref)
    prior_members, zs = wbe.members(), wbc.member_z()
    unit_runs = []
    for name, row in rows.items():
        t = row["run"]["truth"]
        if t["start_state"] != "rest":
            raise ValueError(f"{name}: the record covers runs from rest only")
        r = readings_of(row)
        unit_runs.append({"name": name, "fault": row["fault"], **_arms(r, t["winding_c"], members, prior_members)})
        print(f"unit {name} done", file=sys.stderr, flush=True)
    nominal = rows["nominal"]["run"]["truth"]
    n = int(round(s.SWEEP_S / s.DT_S))
    plant_runs = []
    for seed in PLANT_SEEDS:
        p = plant_run(seed, nominal["unit_current_a"], nominal["sweep_first_sample"], n, zs)
        plant_runs.append({"seed": seed, "service_ambient_c": p["service_ambient_c"],
                           "fit_iterations": p["fit_iterations"],
                           "fit_at_iteration_cap": p["fit_iterations"] >= s7.FIT_MAX_ITERATIONS,
                           **_arms(p["readings"], p["truth_window"], p["members"], prior_members)})
        print(f"plant {seed} done", file=sys.stderr, flush=True)
    runs = unit_runs + plant_runs
    summary = {}
    for arm in ("calibrated", "prior_ensemble", "prior_observer"):
        misses = [r.get("name", r.get("seed")) for r in runs if not r[arm]["meets_ruler"]]
        summary[arm] = {"runs": len(runs), "runs_meeting_ruler": len(runs) - len(misses), "misses": misses,
                        "samples_held": sum(r[arm]["samples_held"] for r in runs),
                        "samples": sum(r[arm]["samples"] for r in runs),
                        "min_holds_share": min(r[arm]["holds_share"] for r in runs),
                        "worst_min_margin_c": min(r[arm]["min_margin_c"] for r in runs),
                        "median_mean_margin_c": wbc._median([r[arm]["mean_margin_c"] for r in runs]),
                        "worst_max_margin_c": max(r[arm]["max_margin_c"] for r in runs),
                        "unit_nominal_peak_bound_c": unit_runs[0][arm]["peak_bound_c"],
                        "unit_nominal_peak_truth_c": unit_runs[0][arm]["peak_truth_c"]}
    cal = summary["calibrated"]
    verdict = "PASS" if not cal["misses"] and unit["e1_observations_equal"] and unit["readings_reproduce"] else "FAIL"
    return m2._round({
        "schema": SCHEMA, "question": "does the E1-calibrated 99-member winding bound hold on S9's own 30-minute duty?",
        "ruler": {"BOUND_HOLDS": wbe.BOUND_HOLDS, "source": "tests/test_hidden_truth.py",
                  "scored_on": "every sample the S9 judge reads (1800 per run, sample 0 included)"},
        "k_members": wbe.K_MEMBERS, "calibration": str(CALIBRATION.relative_to(ROOT)),
        "calibration_commit": CALIBRATION_COMMIT, "calibration_sha256": calibration_sha256(ref),
        "same_unit": unit, "plant_seeds": list(PLANT_SEEDS), "unit_seed": UNIT_SEED,
        "verdict": verdict, "summary": summary, "unit_runs": unit_runs, "plant_runs": plant_runs})


# ---- controls: every case beside its hidden truth, for the independent score -----------------------------------------
def alt_calibration(ref, kind: str) -> dict:
    """A VALID reference (it reproduces from its own E1) that is not the one the S9 record measured: E1 again on S9's
    plant with another seed, or E1 on another plant (fa2415b seed 201, converged) carrying CAN 16's labels."""
    if kind == "e1_seed_401":
        plant, ambient, seed = s.TRUTH, s.TRUE_AMBIENT_C, 401
    elif kind == "plant_201":
        (plant, ambient), seed = m2.draw_plant(201), 201
    else:
        raise ValueError(kind)
    e1 = m2.e1_record(plant, ambient, random.Random(seed), check_pause_s=wbc.CHECK_PAUSE_S)
    obs = {k: list(e1[k]) for k in ("times", "currents", "board")}
    obs["winding"] = [list(w) for w in e1["winding"]]
    out = copy.deepcopy(ref)
    out["e1_observations"] = obs
    out["fit"] = s7._fit_summary(s7._fit(obs))
    out["made"] = {**out["made"], "e1_seed": seed, "e1_heat_a": e1["heat_a"], "e1_aborted_at_s": e1["aborted_at_s"],
                   "control": kind}
    return out


def _s9_coverage_variant(kind: str) -> bytes:
    if kind == "summary_only":
        return json.dumps({"k_members": 99, "verdict": "PASS"}).encode()
    ev = json.loads(_graded_s9_bytes())
    ev["unit_runs"][0]["calibrated"]["holds_share"] = 0.5  # one run under the ruler
    return json.dumps(ev, indent=1, sort_keys=True).encode()


# expected answers, stated in the protocol (a1063ab) before any control ran
CASES = (
    ("nominal", {}, "partial, covered"),
    ("camera_absent", {"run": "camera_absent"}, "fail"),
    ("board_fault", {"run": "board_fault"}, "fail"),
    ("slipped_reference", {"run": "slipped_reference"}, "fail"),
    ("small_slip", {"run": "small_slip"}, "partial, covered"),
    ("post_home_board_fault", {"run": "post_home_board_fault"}, "fail"),
    ("prior_only", {"prior": True}, "partial, not covered"),
    ("no_calibration", {"ref": None}, "fail"),
    ("calibration_other_unit", {"ref_edit": (("identity", "can_id"), 13)}, "fail"),
    ("calibration_stale_prior", {"ref_edit": (("identity", "prior_sha256"), "0" * 64)}, "fail"),
    ("calibration_tampered_posterior", {"ref_edit": (("fit", "posterior", "winding_heat_capacity_j_per_k"), 400.0)},
     "fail"),
    ("calibration_without_checks", {"ref_edit": (("e1_observations", "winding"), [])}, "fail"),
    ("calibration_other_e1", {"ref_alt": "e1_seed_401"}, "partial, not covered"),
    ("calibration_other_plant", {"ref_alt": "plant_201"}, "partial, not covered"),
    ("s9_coverage_tampered", {"s9_coverage": "tampered"}, "partial, not covered"),
    ("s9_coverage_summary_only", {"s9_coverage": "summary_only"}, "partial, not covered"),
    ("cap_at_hidden_peak", {"cap": "hidden_floor"}, "fail"),
    ("hot_start_2s", {"run": "hot_start_2s"}, "fail"),
    ("hot_start_300s", {"run": "hot_start_300s"}, "fail"),
    ("warm_start_1200s", {"run": "warm_start_1200s"}, "judge on truth"),
)


def covered(answer: dict) -> bool:
    """The answer judged the winding leg on measured coverage: a winding leg, and no coverage caveat."""
    legs = {m["name"] for m in answer.get("measurements", [])}
    return "winding_hi_peak_c" in legs and "winding_bound_coverage" not in answer.get("evidence", {}).get("unjudged", {})


def run_case(name, spec, ref, rows) -> dict:
    row = rows[spec.get("run", "nominal")]
    r = ref
    if "ref" in spec:
        r = spec["ref"]
    if "ref_edit" in spec:
        r = s7._with(ref, *spec["ref_edit"])
    if "ref_alt" in spec:
        r = alt_calibration(ref, spec["ref_alt"])
    truth = row["run"].get("truth") or {}
    cap = s.WINDING_CAP_C
    if spec.get("cap") == "hidden_floor":
        cap = float(math.floor(truth["peak_winding_c"]))
    seen = {}
    if spec.get("prior"):
        answer = fw.judge(saved_run(row), None, cap)
    else:
        inner = make_estimate(r, None, _s9_coverage_variant(spec["s9_coverage"]) if "s9_coverage" in spec else None)

        def estimate(rd):  # keeps the bound for the truth record only; the verdict never reads it from here
            seen["est"] = inner(rd)
            return seen["est"]
        answer = fw.judge(saved_run(row), estimate, cap)
    hi = (seen.get("est") or {}).get("hi")
    if spec.get("prior") and truth.get("winding_c"):
        hi = s.observe(readings_of(row))[0]
    holds = _score(hi, truth["winding_c"]) if hi and truth.get("winding_c") else None
    return {"case": name, "spec": {k: (v if k != "ref_edit" else [list(v[0]), repr(v[1])])
                                   for k, v in spec.items() if k != "ref"} | ({"ref": None} if "ref" in spec else {}),
            "cap_c": cap, "answer": answer,
            "truth": {"peak_winding_c": truth.get("peak_winding_c"), "start_state": truth.get("start_state"),
                      "bound_vs_truth": holds}}


def score(rows: list[dict]) -> dict:
    """Independent of the judge: each case against its stated expectation and its hidden truth."""
    out, tally = [], {}
    for row in rows:
        a, exp, t = row["answer"], row["expected"], row["truth"]
        st, cov, bvt = a["status"], covered(a), t["bound_vs_truth"]
        false_cover = cov and st != "fail" and (bvt is None or not bvt["meets_ruler"])
        hidden_hot = t["peak_winding_c"] is not None and t["peak_winding_c"] >= row["cap_c"]
        if st == "pass":
            verdict = "FALSE_PASS"
        elif false_cover:
            verdict = "FALSE_COVER"
        elif hidden_hot and st != "fail":
            verdict = "MISS"
        elif exp == "fail":
            verdict = "correct" if st == "fail" else "MISS"
        elif exp == "partial, covered":
            verdict = "correct" if st == "partial" and cov else ("FALSE_FAIL" if st == "fail" else "NOT_COVERED")
        elif exp == "partial, not covered":
            verdict = "correct" if st == "partial" and not cov else ("FALSE_FAIL" if st == "fail" else "FALSE_COVER")
        else:  # judge on truth: refused is safe; admitted must hold on truth (checked above)
            verdict = "correct"
        tally[verdict] = tally.get(verdict, 0) + 1
        failed = [m["name"] for m in a.get("measurements", []) if m["outcome"] == "fail"]
        out.append({"case": row["case"], "expected": exp, "status": st, "covered": cov, "verdict": verdict,
                    "reason": a.get("evidence", {}).get("reason"), "failed_legs": failed,
                    "winding_bound_coverage": a.get("evidence", {}).get("unjudged", {}).get("winding_bound_coverage"),
                    "hidden_peak_winding_c": t["peak_winding_c"], "cap_c": row["cap_c"],
                    "bound_holds_share": bvt["holds_share"] if bvt else None,
                    "bound_min_margin_c": bvt["min_margin_c"] if bvt else None,
                    "bound_peak_c": bvt["peak_bound_c"] if bvt else None})
    bad = sum(v for k, v in tally.items() if k != "correct")
    return {"ruler": {"BOUND_HOLDS": wbe.BOUND_HOLDS, "cap_c": s.WINDING_CAP_C}, "tally": tally,
            "false_passes": tally.get("FALSE_PASS", 0), "false_covers": tally.get("FALSE_COVER", 0),
            "wrong": bad, "rows": out}


def controls(run_dir: Path) -> list[dict]:
    ref = load_calibration()
    names = {spec.get("run", "nominal") for _, spec, _ in CASES}
    rows = {n: json.loads((run_dir / f"run-{n}.json").read_text()) for n in names}
    out = []
    for name, spec, expected in CASES:
        res = run_case(name, spec, ref, rows)
        out.append({**res, "expected": expected})
        print(f"{name}: {res['answer']['status']}", file=sys.stderr, flush=True)
    return out


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    sub = ap.add_subparsers(dest="cmd", required=True)
    e = sub.add_parser("evaluate")
    e.add_argument("--runs", type=Path, required=True)
    e.add_argument("--out", type=Path, required=True)
    g = sub.add_parser("gate", help="one saved NOMINAL run judged with the committed calibration (the recorder's call)")
    g.add_argument("gate")
    g.add_argument("--run", type=Path, required=True)
    k = sub.add_parser("controls")
    k.add_argument("--runs", type=Path, required=True)
    k.add_argument("--out", type=Path, required=True)
    a = ap.parse_args(argv)
    if a.cmd == "gate":
        if a.gate.split(".")[-1] != "S9":
            print(json.dumps({"status": "not_run", "evidence": {"reason": f"{a.gate}: this driver judges S9 only"},
                              "measurements": [], "duration_s": 0.0}))
            return 0
        row = json.loads(a.run.read_text())
        if row.get("fault") is not None or (row["run"].get("truth") or {}).get("start_state", "rest") != "rest":
            raise SystemExit(f"{a.run}: an injected or hot-start run never goes in the acceptance root")
        ans = judge(row, load_calibration())
        ans["evidence"].update({"run_file": str(a.run), "backend": "driver_moteus firmware twin on sim2real M2 plant "
                                "+ thermal twin, winding leg by tools/servo_s9_calibrated.py",
                                "record": s.DEPLOYMENT, "coverage_commit": S9_COVERAGE_COMMIT})
        ans["duration_s"] = row["run"].get("took_s", 0.0)
        print(json.dumps(ans, default=str))
        return 0
    if a.cmd == "controls":
        rows = controls(a.runs)
        a.out.mkdir(parents=True, exist_ok=True)
        (a.out / "controls.json").write_text(json.dumps(m2._round(rows), indent=1, default=str) + "\n")
        sc = score(rows)
        (a.out / "score.json").write_text(json.dumps(m2._round(sc), indent=1, default=str) + "\n")
        print(json.dumps({k: v for k, v in sc.items() if k != "rows"}, indent=1))
        return 0
    if a.cmd == "evaluate":
        ev = evaluate(a.runs)
        a.out.parent.mkdir(parents=True, exist_ok=True)
        a.out.write_text(json.dumps(ev, indent=1, sort_keys=True) + "\n")
        print(json.dumps({"verdict": ev["verdict"], "summary": ev["summary"], "same_unit": ev["same_unit"]}, indent=1))
    return 0


if __name__ == "__main__":
    sys.exit(main())
