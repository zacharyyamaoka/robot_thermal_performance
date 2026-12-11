"""S9 with the E1-calibrated ensemble (tools/servo_s9_calibrated.py): the winding leg is judged only where its coverage
on S9's own duty is measured, read from the landed record; everything else S9 leaves unjudged stays unjudged; the
calibration reference and the coverage record fail closed; the committed controls and score say what the README says.
Pure: reads the committed runs, no firmware venv needed."""

from __future__ import annotations

import hashlib
import json
import sys
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[1]
EVIDENCE = ROOT / "docs/evidence/servo-s9-calibrated-winding-2026-12-11"
sys.path.insert(0, str(ROOT / "tools"))

import servo_m4_s9_firmware as fw  # noqa: E402
import servo_s9_calibrated as c  # noqa: E402
import winding_bound_ensemble as wbe  # noqa: E402

STILL_UNJUDGED = {"friction_wear", "sub_turn_drift", "thermal_mechanical", "current_channel_proxy"}


@pytest.fixture(scope="module")
def ref():
    return c.load_calibration()


@pytest.fixture(scope="module")
def run():
    return lambda name: json.loads((EVIDENCE / f"run-{name}.json").read_text())


def test_the_landed_s9_record_covers_this_calibration(ref):
    assert c.S9_COVERAGE_COMMIT and c.s9_coverage_problem(ref) is None
    ev = json.loads(c._graded_s9_bytes())
    assert ev["verdict"] == "PASS" and ev["ruler"]["BOUND_HOLDS"] == wbe.BOUND_HOLDS and ev["k_members"] == 99
    assert ev["same_unit"]["e1_observations_equal"] and ev["same_unit"]["readings_reproduce"]
    cal = ev["summary"]["calibrated"]
    assert cal["misses"] == [] and cal["runs"] == len(c.UNIT_RUNS) + len(c.PLANT_SEEDS)
    assert cal["samples_held"] == cal["samples"] == 1800 * cal["runs"]


def test_the_committed_record_is_the_landed_one():
    assert hashlib.sha256((EVIDENCE / "s9-coverage.json").read_bytes()).hexdigest() == c.S9_COVERAGE_SHA256


@pytest.mark.parametrize("kind", ["summary_only", "tampered"])
def test_an_unanchored_s9_record_is_refused(ref, kind, monkeypatch):
    raw = c._s9_coverage_variant(kind)
    assert c.s9_coverage_problem(ref, raw)
    monkeypatch.setattr(c, "S9_COVERAGE_SHA256", hashlib.sha256(raw).hexdigest())  # the run checks, behind the hash
    assert c.s9_coverage_problem(ref, raw)


def test_another_valid_calibration_is_not_covered(ref):
    other = c.alt_calibration(ref, "e1_seed_401")
    assert c.s7.reference_problem(other) is None  # valid on its own ...
    assert "different calibration" in c.s9_coverage_problem(other)  # ... but not the one S9's coverage measured


def test_the_nominal_run_judges_the_winding_leg_and_leaves_the_rest_unjudged(ref, run):
    ans = c.judge(run("nominal"), ref)
    assert ans["status"] == "partial" and c.covered(ans)
    assert set(ans["evidence"]["unjudged"]) == STILL_UNJUDGED
    leg = next(m for m in ans["measurements"] if m["name"] == "winding_hi_peak_c")
    assert leg["outcome"] == "pass" and leg["high"] == c.s.WINDING_CAP_C


def test_the_prior_path_is_unchanged(run):
    ans = fw.judge(c.saved_run(run("nominal")))
    assert ans["status"] == "partial" and "winding_bound_coverage" in ans["evidence"]["unjudged"]


def test_rest_is_checked_on_the_sweep(ref, run):
    post, _ = c.s7.posterior_from(ref)
    for name, at_rest in (("nominal", True), ("hot_start_2s", False), ("hot_start_300s", False)):
        r = c.readings_of(run(name))
        assert (c.rest_problem(r, c.s.observe(r, post)[1]) is None) == at_rest, name


def test_the_committed_controls_and_score_agree():
    rows = json.loads((EVIDENCE / "controls.json").read_text())
    sc = json.loads((EVIDENCE / "score.json").read_text())
    assert [r["case"] for r in rows] == [k[0] for k in c.CASES]
    assert sc["false_passes"] == 0 and sc["false_covers"] == 0 and sc["wrong"] == 0
    status = {r["case"]: r["answer"]["status"] for r in rows}
    # the S9 fault controls keep the outcomes of servo-m4-s9-firmware-home-2026-12-10
    assert {k: status[k] for k in ("nominal", "camera_absent", "board_fault", "slipped_reference", "small_slip",
                                   "post_home_board_fault")} == {
        "nominal": "partial", "camera_absent": "fail", "board_fault": "fail", "slipped_reference": "fail",
        "small_slip": "partial", "post_home_board_fault": "fail"}
    assert status["cap_at_hidden_peak"] == "fail"
    for r in rows:
        if r["expected"] == "fail":
            assert r["answer"]["status"] == "fail", r["case"]
        if r["expected"] == "partial, not covered":
            assert r["answer"]["status"] == "partial" and not c.covered(r["answer"]), r["case"]


RECEIPT_STAMP = "2026-12-11T09-17-11.113039Z"


def test_the_recorded_twin_receipt_is_partial_with_the_winding_leg_judged():
    """robot_skills' stock acceptance path (tools/record_servo_s9_calibrated.py): twin mode, can16-bench-rotor, S9
    partial, the still-unjudged legs named, and no coverage caveat on the winding leg."""
    rec = json.loads((EVIDENCE / "acceptance-run.json").read_text())
    assert rec["mode"] == "twin" and rec["deployment"] == "can16-bench-rotor" and rec["stamp"] == RECEIPT_STAMP
    assert rec["only"] == ["S9"] and rec["counts"]["pass"] == 0
    s9 = next(g for g in rec["gates"] if g["id"] == "S9")
    assert s9["status"] == "partial" and set(s9["evidence"]["unjudged"]) == STILL_UNJUDGED
    assert next(m for m in s9["measurements"] if m["name"] == "winding_hi_peak_c")["outcome"] == "pass"
    assert s9["evidence"]["coverage_commit"] == c.S9_COVERAGE_COMMIT
    live = Path.home() / ".local/share/robot_acceptance_twin/can16-bench-rotor" / f"{RECEIPT_STAMP}.json"
    if live.exists():  # the twin root is machine-local; where it exists, it must be the committed receipt
        assert json.loads(live.read_text()) == rec
