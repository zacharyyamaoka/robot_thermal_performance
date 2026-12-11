"""The S9 firmware judge fails closed on its reference channel (peer report driver-moteus-71, 2026-12-10: NaN drift
fields scored partial and passed the rotor-turn check). Pure: no firmware venv needed."""

from __future__ import annotations

import math
import sys
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "tools"))
import servo_m4_can16 as m4  # noqa: E402
import servo_m4_s9_firmware as s9  # noqa: E402

N = 20


def _run(before=0.001, after=0.0012, paired=None):
    readings = m4.Readings(tuple(float(k) for k in range(N)), (0.05,) * N, (25.0,) * N, ())
    drift = {"before_frame_error_rad": before, "after_frame_error_rad": after,
             "paired_drift_rad": (after - before) if paired is None else paired}
    return {"sweep_s": float(N), "readings": readings, "drift": drift, "firmware": {}, "home": {}, "provenance": {}}


def test_a_valid_small_drift_is_partial():
    assert s9.judge(_run())["status"] == "partial"


@pytest.mark.parametrize("field", ["before_frame_error_rad", "after_frame_error_rad", "paired_drift_rad"])
@pytest.mark.parametrize("bad", [math.nan, math.inf, None])
def test_non_finite_or_missing_reference_fails(field, bad):
    r = _run()
    r["drift"][field] = bad
    ans = s9.judge(r)
    assert ans["status"] == "fail"
    assert next(m for m in ans["measurements"] if m["name"] == "after_frame_error_off_by_a_rotor_turn")["outcome"] != "pass"


def test_all_three_nan_fails():
    r = _run()
    r["drift"] = {k: math.nan for k in r["drift"]}
    assert s9.judge(r)["status"] == "fail"


def test_absent_drift_block_fails():
    r = _run()
    del r["drift"]
    assert s9.judge(r)["status"] == "fail"


@pytest.mark.parametrize("after", [2 * math.pi, -2 * math.pi, 2 * math.pi / 10, 4 * math.pi + 0.001])
def test_whole_turn_frame_errors_fail(after):
    assert s9.judge(_run(before=0.0, after=after))["status"] == "fail"


def test_paired_drift_contradicting_the_measurements_fails():
    assert s9.judge(_run(before=0.0, after=0.7, paired=0.0))["status"] == "fail"


def test_scorer_voids_non_finite_truth_and_fails_a_whole_turn():
    import servo_m4_score as score

    row = {"fault": None, "answer": {"status": "partial"},
           "run": {"truth": {"drift_rad": math.nan, "output_minus_joint_after_rad": 0.0, "peak_winding_c": 22.0,
                             "peak_board_c": 24.0}, "readings": {"fault_codes": []}, "drift": {}}}
    assert score.score_s9_firmware(row)["outcome"] == "VOID"
    row["run"]["truth"].update(drift_rad=2 * math.pi, output_minus_joint_after_rad=2 * math.pi)
    assert score.score_s9_firmware(row)["outcome"] == "MISS"  # the hidden frame is a whole turn off: partial is a miss


def test_s9_lists_winding_bound_coverage_as_unjudged():
    assert "winding_bound_coverage" in s9.judge(_run())["evidence"]["unjudged"]


# ---- the current channel (docs/evidence/servo-s9-q-current-2026-12-11/PROTOCOL.md) ----------------------------------
KEPT_UNJUDGED = {"friction_wear", "sub_turn_drift", "thermal_mechanical", "current_channel_proxy"}


@pytest.mark.parametrize("current_input", [None, "proxy", "q_a"])
def test_current_channel_stays_unjudged_and_never_claims_an_adc(current_input):
    r = _run()
    if current_input:
        r["current_input"] = current_input
    ans = s9.judge(r)
    unjudged = ans["evidence"]["unjudged"]
    assert ans["status"] == "partial"
    assert KEPT_UNJUDGED <= set(unjudged)
    text = unjudged["current_channel_proxy"]
    assert "no real ADC or fault validation" in text and "controller-state" in text.replace(" state", "-state")
    assert ans["evidence"]["current_input"] == (current_input or "proxy")


def test_q_a_answer_names_the_twin_source():
    r = _run()
    r["current_input"], r["current_source"] = "q_a", "twin_firmware_q_a (controller state, ideal current loop; not ADC)"
    ev = s9.judge(r)["evidence"]
    assert ev["current_source"].endswith("not ADC)")
    assert "NOT a measured ADC" in ev["current_channel"]
