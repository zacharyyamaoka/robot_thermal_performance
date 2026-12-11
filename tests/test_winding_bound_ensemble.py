"""The winding-bound ensemble experiment (tools/winding_bound_ensemble.py) stays reproducible and keeps its fixed protocol.

No gate here: the evidence reports. These tests check that the ruler is the repo's own (imported, not restated), that the
protocol constants are the ones committed before the evaluation ran, that one fresh plant reproduces from scratch, and
that the reported verdict and counts are what the stored runs say.
"""

from __future__ import annotations

import importlib.util
import json
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
EVIDENCE = ROOT / "docs/evidence/winding-bound-ensemble-2026-12-10/winding-bound.json"
sys.path.insert(0, str(ROOT / "tools"))

_spec = importlib.util.spec_from_file_location("winding_bound_ensemble", ROOT / "tools/winding_bound_ensemble.py")
wbe = importlib.util.module_from_spec(_spec)
_spec.loader.exec_module(wbe)


def _ev():
    return json.loads(EVIDENCE.read_text())


def test_the_ruler_is_test_hidden_truths_own():
    from test_hidden_truth import BOUND_HOLDS  # noqa: PLC0415

    assert wbe.BOUND_HOLDS == BOUND_HOLDS
    assert _ev()["ruler"]["BOUND_HOLDS"] == BOUND_HOLDS


def test_the_protocol_is_the_one_fixed_before_the_run():
    """Commit be9ceb8 fixed K = 99, member seeds 900000+, fresh plants 100-115; the evaluation seeds never overlap the M2
    evidence's plants 0-7."""
    ev = _ev()
    assert (wbe.K_MEMBERS, wbe.MEMBER_SEED_BASE, wbe.EVAL_SEEDS) == (99, 900_000, tuple(range(100, 116)))
    assert ev["k_members"] == 99 and ev["eval_seeds"] == list(range(100, 116))
    assert not set(ev["eval_seeds"]) & set(range(8))


def test_the_verdict_is_what_the_runs_say():
    ev = _ev()
    runs = [(p["seed"], n, r) for p in ev["plants"] for n, r in p["runs"].items()]
    for method in ("ensemble", "baseline"):
        meets = sum(r[method]["holds_share"] >= ev["ruler"]["BOUND_HOLDS"] for _, _, r in runs)
        assert meets == ev["summary"][method]["runs_meeting_ruler"]
    assert ev["verdict"] == ("PASS" if ev["summary"]["ensemble"]["runs_meeting_ruler"] == len(runs) else "FAIL")


def test_one_fresh_plant_reproduces_from_scratch():
    again = wbe.m2._round(wbe.run_plant(100, wbe.members()))
    stored = next(p for p in _ev()["plants"] if p["seed"] == 100)
    for run in again["runs"].values():
        run.pop("ensemble_seconds_per_sample")  # wall time, not a result
    for run in stored["runs"].values():
        run.pop("ensemble_seconds_per_sample")
    assert json.loads(json.dumps(again)) == stored
