"""S9 on the firmware twin + M2 plant (tools/servo_m4_s9_firmware.py), short sweeps (20 s, fault at 10 s).

Rulers stated before the first run (2026-12-10): nominal is partial, never pass (sub-turn drift has no tolerance of
record); a mid-sweep board fault fails AND shows the firmware's own code 34 in its stream; a slipped reference fails
on geometry; a sub-turn slip is partial (measured, unjudged, never passed); the independent scorer counts no false pass.
The full 30 min runs are the evidence in docs/evidence/servo-m4-s9-firmware-twin-2026-12-10/.
"""

from __future__ import annotations

import copy
import json
import os
import subprocess
import sys
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "tools"))
import servo_m4_score as score  # noqa: E402

PY = Path("/home/bam/driver_moteus/.venv/bin/python")
TOOL = ROOT / "tools" / "servo_m4_s9_firmware.py"
pytestmark = pytest.mark.skipif(not PY.exists() or not Path("/home/bam/sim2real/.git").exists(),
                                reason="needs driver_moteus's venv and the sim2real repo (pinned M2 plant)")


def _run(tmp: Path, fault: str | None) -> dict:
    out = tmp / f"{fault or 'nominal'}.json"
    env = {k: v for k, v in os.environ.items() if k != "VIRTUAL_ENV"}
    cmd = [str(PY), str(TOOL), "run", "--sweep-s", "20", "--fault-at-s", "10", "--out", str(out)]
    if fault:
        cmd += ["--fault", fault]
    subprocess.run(cmd, check=True, capture_output=True, text=True, env=env, timeout=600)
    return json.loads(out.read_text())


@pytest.fixture(scope="module")
def runs(tmp_path_factory):
    tmp = tmp_path_factory.mktemp("s9fw")
    return {f: _run(tmp, f) for f in (None, "board_fault", "slipped_reference", "small_slip")}


def test_nominal_is_partial_never_pass(runs):
    row = runs[None]
    assert row["answer"]["status"] == "partial"
    assert row["run"]["firmware"]["physics_dt_s"] == pytest.approx(2e-4)
    assert row["run"]["readings"]["fault_codes"] == []


def test_board_fault_fails_with_the_firmwares_own_code(runs):
    row = runs["board_fault"]
    assert row["answer"]["status"] == "fail"
    assert 34 in [c for _, c in row["run"]["readings"]["fault_codes"]]


def test_slipped_reference_fails_on_geometry(runs):
    a = runs["slipped_reference"]["answer"]
    assert a["status"] == "fail"
    leg = next(m for m in a["measurements"] if m["name"] == "after_frame_error_off_by_a_rotor_turn")
    assert leg["outcome"] == "fail"


def test_small_slip_is_measured_but_left_unjudged(runs):
    row = runs["small_slip"]
    assert row["answer"]["status"] == "partial"
    truth, measured = row["run"]["truth"]["drift_rad"], row["run"]["drift"]["paired_drift_rad"]
    # a TEST ruler for the measuring chain, not a gate tolerance: the camera pair must see most of the injected slip
    assert abs(measured - truth) < abs(truth) / 2, (measured, truth)


def test_independent_score_has_no_false_pass_or_fail(runs):
    outcomes = {f: score.score_s9_firmware(r)["outcome"] for f, r in runs.items()}
    assert outcomes == {None: "correct_partial", "board_fault": "correct_fail", "slipped_reference": "correct_fail",
                        "small_slip": "correct_partial"}, outcomes


def test_scorer_goes_red_on_flipped_answers(runs):
    passed = copy.deepcopy(runs["small_slip"])
    passed["answer"]["status"] = "pass"
    assert score.score_s9_firmware(passed)["outcome"] == "FALSE_PASS"
    hidden = copy.deepcopy(runs["board_fault"])
    hidden["run"]["readings"]["fault_codes"] = []
    assert score.score_s9_firmware(hidden)["outcome"] == "MISS"
