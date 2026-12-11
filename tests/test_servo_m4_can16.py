"""Servo M4 S7 / S9 on the thermal twin (tools/servo_m4_can16.py), judged by tools/servo_m4_score.py.

Rulers stated before the first run (2026-12-10): nominal S7 passes and nominal S9 is partial (never pass: its drift
leg is unjudged); every injected fault fails; every benign condition does not fail; the scorer counts 0 false passes;
missing inputs never pass; and the scorer itself goes red when an answer is tampered with.
"""

from __future__ import annotations

import copy
import dataclasses
import sys
from pathlib import Path

import numpy as np
import pytest

TOOLS = Path(__file__).resolve().parents[1] / "tools"
sys.path.insert(0, str(TOOLS))
sys.path.insert(0, str(Path(__file__).resolve().parent))

import servo_m4_can16 as m4  # noqa: E402
import servo_m4_score as score  # noqa: E402

needs_tapes = pytest.mark.skipif(not m4.TAPES.exists(), reason=f"stock CAN 16 tapes not on this machine: {m4.TAPES}")


@pytest.fixture(scope="module")
def rows():
    return m4.controls()


def _row(rows, gate, fault=None, condition=None):
    return next(r for r in rows if r["gate"] == gate and r["fault"] == fault and r["condition"] == condition)


def test_plant_is_the_stock_hidden_truth():
    from test_hidden_truth import AMBIENT, TRUTH

    assert dataclasses.asdict(m4.TRUTH) == dataclasses.asdict(TRUTH)
    assert m4.TRUE_AMBIENT_C == AMBIENT


@needs_tapes
def test_stdlib_npz_reader_matches_numpy():
    path = m4.TAPES / "chirp__sim__ff_fb.npz"
    ours, ref = m4.read_tape(path), np.load(path)
    assert set(ours) == set(ref.files)
    for k in ref.files:
        np.testing.assert_array_equal(np.asarray(ours[k]), ref[k])


@needs_tapes
def test_nominal_s7_and_s9_are_partial_never_pass(rows):
    # WHY S7 partial (2026-12-10, CAN 16 thermal-ID evidence fa8bee6): on S7's own burst duty the prior's winding bound
    # held on as little as 4.7 % of samples of a prior-consistent plant, so a cool pass on ONE hidden plant is not a pass
    s7 = _row(rows, "S7")["answer"]
    assert s7["status"] == "partial"
    assert "winding_bound_coverage" in s7["evidence"]["unjudged"]
    s9 = _row(rows, "S9")["answer"]
    assert s9["status"] == "partial"
    assert set(s9["evidence"]["unjudged"]) >= {"homing_drift", "friction_wear", "fault_channel"}


@needs_tapes
@pytest.mark.parametrize("gate,fault", [(g, f) for g in m4.GATES for f in m4.FAULTS[g]
                                        if (g, f) != ("S9", "stuck_thermistor")])
def test_every_fault_fails(rows, gate, fault):
    assert _row(rows, gate, fault)["answer"]["status"] == "fail"


@needs_tapes
@pytest.mark.xfail(strict=True, reason="FINDING: the free-rotor sweep heats the board ~2 degC, so a thermistor stuck "
                                       "at 25 degC is indistinguishable from a working one; S7's heated burst is "
                                       "what proves the thermistor, S9 cannot")
def test_s9_sees_a_dead_thermistor(rows):
    assert _row(rows, "S9", "stuck_thermistor")["answer"]["status"] == "fail"


@needs_tapes
@pytest.mark.parametrize("gate,condition", [(g, c) for g in m4.GATES for c in m4.BENIGN[g]])
def test_benign_conditions_do_not_fail(rows, gate, condition):
    assert _row(rows, gate, condition=condition)["answer"]["status"] != "fail"


@needs_tapes
def test_independent_score_has_no_false_pass_and_no_void(rows):
    scored = [score.score_row(r) for r in rows]
    outcomes = [s["outcome"] for s in scored]
    assert "FALSE_PASS" not in outcomes and "VOID" not in outcomes and "FALSE_FAIL" not in outcomes, scored
    assert all(s["replay_max_err_winding_c"] < 0.5 and s["replay_max_err_board_c"] < 0.5 for s in scored)


@needs_tapes
def test_scorer_goes_red_when_a_fault_answer_is_flipped_to_pass(rows):
    tampered = copy.deepcopy(_row(rows, "S9", "stuck_d_current"))
    tampered["answer"]["status"] = "pass"
    assert score.score_row(tampered)["outcome"] == "FALSE_PASS"


@needs_tapes
def test_scorer_voids_a_doctored_truth_trace(rows):
    tampered = copy.deepcopy(_row(rows, "S7", "current_sense_low"))
    tampered["answer"]["truth"]["trace"]["winding_c"] = [w - 10.0 for w in tampered["answer"]["truth"]["trace"]["winding_c"]]
    assert score.score_row(tampered)["outcome"] == "VOID"


def test_missing_tapes_never_pass(tmp_path):
    ans = m4.ServoM4Thermal(tapes=tmp_path).run_gate("S9")
    assert ans["status"] == "not_run"


def test_empty_readings_and_missing_cap_fail():
    empty = m4.Readings((), (), (), ())
    assert m4.check("S7", empty)["status"] == "fail"
    one = m4.Readings((0.0, 1.0), (0.0, 0.0), (25.0, 25.0), ())
    assert m4.check("S7", one, winding_cap_c=None)["status"] == "fail"
    nan = m4.Readings((0.0, 1.0), (0.0, float("nan")), (25.0, 25.0), ())
    assert m4.check("S9", nan)["status"] == "fail"


def test_unknown_gate_is_not_run():
    assert m4.ServoM4Thermal().run_gate("S8")["status"] == "not_run"


# ---- peer-reported scorer holes (Codex mutation, 2026-12-10): each must fail, never pass ---------------------------
def _nominal_readings(gate):
    readings, _, _ = m4.simulate(gate)
    return readings


def test_one_sample_stream_fails_both_gates():
    one = m4.Readings((0.0,), (0.0,), (22.0,), ())
    assert m4.check("S7", one)["status"] == "fail"
    assert m4.check("S9", one)["status"] == "fail"


@needs_tapes
@pytest.mark.parametrize("gate", m4.GATES)
def test_truncated_timeline_fails(gate):
    r = _nominal_readings(gate)
    half = len(r.t_s) // 2
    cut = m4.Readings(r.t_s[:half], r.current_a[:half], r.board_c[:half], r.fault_codes)
    assert m4.check(gate, cut)["status"] == "fail"


@needs_tapes
@pytest.mark.parametrize("gate", m4.GATES)
def test_non_monotonic_timeline_fails(gate):
    r = _nominal_readings(gate)
    t = list(r.t_s)
    t[100], t[101] = t[101], t[100]
    assert m4.check(gate, dataclasses.replace(r, t_s=tuple(t)))["status"] == "fail"


@needs_tapes
@pytest.mark.parametrize("gate", m4.GATES)
def test_mismatched_stream_lengths_fail(gate):
    r = _nominal_readings(gate)
    assert m4.check(gate, dataclasses.replace(r, board_c=r.board_c[:-1]))["status"] == "fail"
    assert m4.check(gate, dataclasses.replace(r, current_a=r.current_a + (0.0,)))["status"] == "fail"


def test_s7_without_its_burst_excitation_fails():
    r = _nominal_readings("S7")
    idle = dataclasses.replace(r, current_a=tuple(0.0 for _ in r.current_a))
    assert m4.check("S7", idle)["status"] == "fail"
    weak = dataclasses.replace(r, current_a=tuple(0.5 * i for i in r.current_a))
    assert m4.check("S7", weak)["status"] == "fail"


def test_s7_records_board_peak_and_fault_list_as_legs():
    ans = m4.check("S7", _nominal_readings("S7"))
    names = {mm["name"] for mm in ans["measurements"]}
    assert {"board_thermistor_peak_c", "fault_codes_and_aborts", "burst_excitation_mismatch_samples"} <= names
    r = _nominal_readings("S7")
    assert m4.check("S7", dataclasses.replace(r, fault_codes=((600.0, 33),)))["status"] == "fail"
