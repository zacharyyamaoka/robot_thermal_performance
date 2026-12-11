"""S7 with the E1-calibrated ensemble (tools/servo_s7_calibrated.py) over the stock check: the hook leaves every stock leg
and input check in force, the calibration reference fails closed, a hot start is refused, and the committed controls and
independent score say what the evidence README says."""

from __future__ import annotations

import copy
import dataclasses
import json
import sys
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[1]
EVIDENCE = ROOT / "docs/evidence/servo-s7-calibrated-2026-12-10"
sys.path.insert(0, str(ROOT / "tools"))

import servo_m4_can16 as m4  # noqa: E402
import servo_s7_calibrated as s7  # noqa: E402


@pytest.fixture(scope="module")
def ref():
    return json.loads((EVIDENCE / "calibration.json").read_text())


@pytest.fixture(scope="module")
def nominal():
    return m4.simulate("S7")[0]


def test_the_committed_calibration_is_valid_and_converged(ref):
    assert s7.reference_problem(ref) is None
    assert ref["fit"]["iterations"] < s7.FIT_MAX_ITERATIONS and ref["e1_observations"]["winding"]


@pytest.mark.parametrize("path,value", [
    (("identity", "can_id"), 13), (("identity", "prior_sha256"), "0" * 64), (("units", "temperature"), "K"),
    (("members", "k"), 98), (("fit", "iterations"), 40), (("fit", "posterior", "board_idle_w"), -1.0),
    (("e1_observations", "winding"), []),
])
def test_a_bad_calibration_reference_is_refused(ref, path, value):
    bad = copy.deepcopy(ref)
    d = bad
    for k in path[:-1]:
        d = d[k]
    d[path[-1]] = value
    assert s7.reference_problem(bad)


def test_the_estimate_path_keeps_the_stock_input_checks(ref, nominal):
    """A supplied estimate never skips check()'s own validation (the S7/S9 owner's condition)."""
    est = s7.make_estimate(ref)
    short = dataclasses.replace(nominal, t_s=nominal.t_s[:10], current_a=nominal.current_a[:10],
                                board_c=nominal.board_c[:10])
    assert m4.check("S7", short, estimate=est)["evidence"]["reason"].startswith("incomplete timeline")
    assert m4.check("S7", nominal, None, estimate=est)["evidence"]["reason"] == "no winding cap of record"


def test_rest_is_verified_from_the_idle_window(nominal):
    assert s7.rest_problem(nominal) is None
    hot = m4.simulate("S7", start_state=s7._start_state("after_s7_2s"))[0]
    assert "not at rest" in s7.rest_problem(hot)


def test_the_nominal_gate_passes_on_unchanged_stock_legs(ref):
    ans = s7.run_gate(ref)
    assert ans["status"] == "pass" and ans["evidence"]["unjudged"] == {}
    names = {m["name"]: m for m in ans["measurements"]}
    assert names["winding_hi_peak_c"]["high"] == m4.WINDING_CAP_C
    assert names["thermistor_minus_model_max_c"]["high"] == m4.THERMISTOR_TOL_C


def test_the_committed_controls_and_score_agree():
    rows = json.loads((EVIDENCE / "controls.json").read_text())
    score = json.loads((EVIDENCE / "score.json").read_text())
    assert [r["case"] for r in rows] == [c[0] for c in s7.CASES]
    assert score["false_passes"] == 0 and score["false_fails"] == 0
    for r in rows:
        if r["expected"] == "fail":
            assert r["answer"]["status"] == "fail", r["case"]
        if r["expected"] == "not fail":
            assert r["answer"]["status"] != "fail", r["case"]


def test_coverage_evidence_is_the_graded_record_read_from_git():
    """Peer review 2026-12-10: a record that only SAYS PASS (no plants, no samples) or has tampered numbers is refused."""
    assert s7.coverage_problem() is None
    assert s7.coverage_problem(s7._coverage_variant("summary_only"))
    assert s7.coverage_problem(s7._coverage_variant("tampered"))


def test_the_run_checks_hold_on_their_own_behind_the_hash(monkeypatch):
    """With the hash check out of the way, the per-run validation still refuses both bad records."""
    import hashlib

    for kind in ("summary_only", "tampered"):
        raw = s7._coverage_variant(kind)
        monkeypatch.setattr(s7, "COVERAGE_SHA256", hashlib.sha256(raw).hexdigest())
        assert s7.coverage_problem(raw), kind


def test_unanchored_coverage_never_promotes(ref):
    for kind in ("summary_only", "tampered"):
        ans = s7.run_gate(ref, coverage_raw=s7._coverage_variant(kind))
        assert ans["status"] == "partial" and "winding_bound_coverage" in ans["evidence"]["unjudged"], kind
