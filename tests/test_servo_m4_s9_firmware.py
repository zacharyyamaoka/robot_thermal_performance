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
    return {f: _run(tmp, f) for f in (None, "board_fault", "slipped_reference", "small_slip", "post_home_board_fault",
                                  "camera_absent")}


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
                        "small_slip": "correct_partial", "post_home_board_fault": "correct_fail",
                        "camera_absent": "correct_fail"}, outcomes


def test_lost_camera_at_the_first_reference_is_an_explicit_refusal(runs):
    row = runs["camera_absent"]
    assert row["answer"]["status"] == "fail"
    assert row["run"]["home"]["refused"] == "missing camera or encoder reference before motion"
    assert row["run"]["refused_at_unit_s"] == 0.0  # refused at t = 0, before any motion
    assert row["run"]["provenance"]["sim2real"].startswith("113dfa2b31d05583167e9e1061da3863f57338cf")


def test_home_and_dwells_run_through_the_firmware(runs):
    fw = runs[None]["run"]["firmware"]
    assert runs[None]["run"]["home_via"] == "firmware"
    # the home and both dwells spent firmware time (they were commanded through the board, not M2's stand-in)
    assert all(fw["phase_seconds"].get(p, 0) > 1.0 for p in ("home", "dwell_before", "dwell_after")), fw["phase_seconds"]
    assert "home_through_firmware" not in runs[None]["answer"]["evidence"]["unjudged"]


def test_a_fault_during_the_after_dwell_fails_and_is_attributed_to_it(runs):
    row = runs["post_home_board_fault"]
    assert row["answer"]["status"] == "fail"
    assert row["run"]["firmware"]["fault_phases"] == ["dwell_after"]
    assert 34 in [c for _, c in row["run"]["readings"]["fault_codes"]]


def test_firmware_stage_refuses_standin_options():
    import servo_m4_s9_firmware as s9

    class _Unit:
        plant, m2 = object(), type("M2", (), {"Plant": type("P", (), {"move": lambda *a, **k: None,
                                                                         "hold": lambda *a, **k: None})})

    stage = s9.FirmwareStage(_Unit())
    with pytest.raises(ValueError):
        stage.run([0.0], kp=5.0)


def test_scorer_goes_red_on_flipped_answers(runs):
    passed = copy.deepcopy(runs["small_slip"])
    passed["answer"]["status"] = "pass"
    assert score.score_s9_firmware(passed)["outcome"] == "FALSE_PASS"
    hidden = copy.deepcopy(runs["board_fault"])
    hidden["run"]["readings"]["fault_codes"] = []
    assert score.score_s9_firmware(hidden)["outcome"] == "MISS"


def test_truth_keeps_the_hidden_trace_aligned_with_the_readings(runs):
    """BOUND_HOLDS is scored per sample (tools/servo_s9_calibrated.py): the truth block carries the winding at every
    reading, and the exact current the network was stepped with in every phase."""
    run = runs[None]["run"]
    t, n = run["truth"], len(run["readings"]["t_s"])
    assert len(t["winding_c"]) == len(t["board_c"]) == n
    assert max(t["unit_current_a"][t["sweep_first_sample"]:t["sweep_first_sample"] + n]) > 0.0
    assert t["start_state"] == "rest" and len(t["thermal_plant_sha256"]) == 64
    assert [round(i, 5) for i in t["unit_current_a"][t["sweep_first_sample"]:][:n]] == run["readings"]["current_a"]


# ---- the q_A thermal input (docs/evidence/servo-s9-q-current-2026-12-11/PROTOCOL.md) ---------------------------------
# WHY its own interpreter: q_current_a needs a driver_moteus that carries it; S9_DRIVER_PY points at one (a lane's venv)
# when /home/bam/driver_moteus's checkout does not, and the q_a tests skip, never fake, when none does.
Q_PY = Path(os.environ.get("S9_DRIVER_PY", str(PY)))


def _has_q_current(py: Path) -> bool:
    if not py.exists():
        return False
    probe = "import dataclasses, driver_moteus.types as t; print('q_current_a' in {f.name for f in dataclasses.fields(t.MoteusFeedback)})"
    env = {k: v for k, v in os.environ.items() if k != "VIRTUAL_ENV"}
    return subprocess.run([str(py), "-c", probe], capture_output=True, text=True, env=env).stdout.strip() == "True"


needs_q = pytest.mark.skipif(not _has_q_current(Q_PY), reason="no driver_moteus with MoteusFeedback.q_current_a")


def _run_q(tmp: Path, *extra: str) -> subprocess.CompletedProcess:
    env = {k: v for k, v in os.environ.items() if k != "VIRTUAL_ENV"}
    return subprocess.run([str(Q_PY), str(TOOL), "run", "--sweep-s", "20", "--current-input", "q_a", *extra],
                          capture_output=True, text=True, env=env, timeout=600)


@needs_q
def test_q_a_input_heats_from_the_reply_and_names_its_source(tmp_path):
    out = tmp_path / "q.json"
    assert _run_q(tmp_path, "--out", str(out)).returncode == 0
    row = json.loads(out.read_text())
    run, ev = row["run"], row["answer"]["evidence"]
    assert row["answer"]["status"] == "partial"
    assert run["current_input"] == "q_a" and run["current_source"].endswith("not ADC)")
    assert ev["current_source"] == run["current_source"]
    assert {"friction_wear", "sub_turn_drift", "thermal_mechanical", "current_channel_proxy"} <= set(ev["unjudged"])
    n = len(run["readings"]["t_s"])
    assert max(run["readings"]["current_a"]) > 0.0
    assert [round(i, 5) for i in run["truth"]["unit_current_a"][run["truth"]["sweep_first_sample"]:][:n]] == \
        run["readings"]["current_a"]


@needs_q
def test_q_a_input_refuses_a_missing_channel(tmp_path):
    out = tmp_path / "refused.json"
    done = _run_q(tmp_path, "--drop-current-channel", "--out", str(out))
    assert done.returncode == 3
    row = json.loads(out.read_text())
    assert row["answer"]["status"] == "refused" and row["answer"]["refusal"] == "MissingCurrentChannel"
    assert row["answer"]["measurements"] == [] and "run" not in row  # nothing judged, no proxy fallback
