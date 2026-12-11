"""The calibrated winding-bound experiment (tools/winding_bound_calibrated.py) keeps its fixed protocol and reproduces.

No gate: the evidence reports. These tests check the ruler identity, the protocol constants committed before the run
(b3a3a97), that the prior arm IS the unchanged 99-member estimator, that member k of each posterior arm is paired with
prior member k, that the verdicts are what the stored runs say, and that one new plant reproduces from scratch.
"""

from __future__ import annotations

import importlib.util
import json
import math
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
EVIDENCE = ROOT / "docs/evidence/winding-bound-calibrated-2026-12-10/winding-bound-calibrated.json"
sys.path.insert(0, str(ROOT / "tools"))

_spec = importlib.util.spec_from_file_location("winding_bound_calibrated", ROOT / "tools/winding_bound_calibrated.py")
wbc = importlib.util.module_from_spec(_spec)
_spec.loader.exec_module(wbc)

from robot_thermal_performance.drives.jmc_60asm400_ad60_thermal import thermal as PRIOR  # noqa: E402


def _ev():
    return json.loads(EVIDENCE.read_text())


def test_the_ruler_is_test_hidden_truths_own():
    from test_hidden_truth import BOUND_HOLDS  # noqa: PLC0415

    assert _ev()["ruler"]["BOUND_HOLDS"] == BOUND_HOLDS == wbc.wbe.BOUND_HOLDS


def test_the_protocol_is_the_one_fixed_before_the_run():
    ev = _ev()
    assert wbc.EVAL_SEEDS == tuple(range(200, 216)) and ev["eval_seeds"] == list(range(200, 216))
    assert not set(ev["eval_seeds"]) & (set(range(8)) | set(wbc.wbe.EVAL_SEEDS))  # M2's and the ensemble's plants
    assert wbc.CHECK_PAUSE_S == 1.5 and ev["k_members"] == wbc.wbe.K_MEMBERS == 99
    assert ev["arms"] == ["prior", "calibrated_with_R", "calibrated_without_R"]


def test_posterior_members_are_paired_with_the_unchanged_prior_members():
    zs = wbc.member_z()
    for p, z in zip(wbc.wbe.members(), zs):
        for j, n in enumerate(wbc.m2.FREE):
            assert math.isclose(getattr(p, n), getattr(PRIOR, n) * math.exp(z[j] * PRIOR.log_sd(n)), rel_tol=1e-12)


def test_the_verdicts_are_what_the_runs_say():
    ev = _ev()
    runs = [r for p in ev["plants"] for r in p["runs"].values()]
    for arm in ev["arms"]:
        meets = sum(r[arm]["holds_share"] >= ev["ruler"]["BOUND_HOLDS"] for r in runs)
        assert meets == ev["summary"][arm]["runs_meeting_ruler"]
        assert ev["summary"][arm]["verdict"] == ("PASS" if meets == len(runs) else "FAIL")


def test_one_new_plant_reproduces_from_scratch():
    again = wbc.m2._round(wbc.run_plant(200, wbc.wbe.members(), wbc.member_z()))
    stored = next(p for p in _ev()["plants"] if p["seed"] == 200)
    assert json.loads(json.dumps(again)) == stored
