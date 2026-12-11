"""Servo M2 CAN 16 thermal identification evidence (tools/servo_m2_can16_thermal_id.py) stays honest and current.

No pass/fail gate lives here: the evidence reports, it does not judge. These tests keep the evidence reproducible, keep
the hidden plant's integrator independent of the fit's and agreeing with it, and pin the findings the evidence reports
so a change that silently flips one shows up.
"""

from __future__ import annotations

import importlib.util
import json
import math
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[1]
EVIDENCE = ROOT / "docs/evidence/servo-m2-can16-thermal-id-2026-12-10/thermal-id.json"

_spec = importlib.util.spec_from_file_location("servo_m2_can16_thermal_id", ROOT / "tools/servo_m2_can16_thermal_id.py")
m2 = importlib.util.module_from_spec(_spec)
_spec.loader.exec_module(m2)

from robot_thermal_performance import sim  # noqa: E402
from robot_thermal_performance import thermal as th  # noqa: E402
from robot_thermal_performance.drives.jmc_60asm400_ad60_thermal import thermal as PRIOR  # noqa: E402

WINDING_BRANCH = ("winding_heat_capacity_j_per_k", "winding_to_housing_w_per_k")


@pytest.fixture(scope="module")
def ev():
    return json.loads(EVIDENCE.read_text())


def test_the_plant_integrator_agrees_with_the_library_below_the_board_sensor_noise():
    """The plant's RK4 is written apart from thermal.simulate; on E1 the two must differ by less than the board
    sensor's own 0.3 °C noise, or the fit would be fitting an integrator artefact."""
    current_fn, duration, _ = sim.e1_current(heat_a=m2.E1_HEAT_START_A, burst_a=m2.BURST_A)
    times, currents, xs = m2.plant_run(PRIOR, 22.0, current_fn, duration)
    # the library holds the later sample's current over each interval; the plant holds the earlier one
    lib = th.simulate(PRIOR, xs[0], times, [0.0] + currents[:-1])
    worst = max(abs(a[n] - b[n]) for a, b in zip(xs, lib) for n in (th.W, th.H, th.B))
    assert worst < m2.BOARD_NOISE_SD_C, worst


def test_the_plant_is_hidden_and_drawn_independently_of_the_prior_it_is_fitted_from():
    p0, a0 = m2.draw_plant(0)
    p1, _ = m2.draw_plant(1)
    assert p0 != p1 and all(getattr(p0, n) != getattr(PRIOR, n) for n in m2.FREE)
    assert m2.AMBIENT_RANGE_C[0] <= a0 <= m2.AMBIENT_RANGE_C[1]


def test_the_committed_evidence_reproduces(ev):
    """Seed 0 re-run from scratch equals the committed record (6 significant digits)."""
    again = m2._round(m2.run_seed(0))
    assert json.loads(json.dumps(again)) == ev["runs"][0]


def test_simulated_e1_follows_its_own_abort(ev):
    """E1 stops current at the first board reading ≥ 60 °C (docs/EXPERIMENTS.md); a record that ran on past it is one no
    real E1 hands over (the first run's seed 7 did)."""
    for r in ev["runs"]:
        e1 = r["e1"]
        if e1["aborted_at_s"] is None:
            assert e1["board_max_reading_c"] < m2.E1_ABORT_BOARD_C, e1
        else:
            assert e1["current_after_abort_max_a"] == 0.0, e1


# ---- the findings the evidence reports, pinned (no thresholds: FitResult's own `identified` and plain comparisons) ----
def _param(ev, channel, name):
    return [r["fits"][channel]["params"][name] for r in ev["runs"]]


def test_finding_the_board_alone_cannot_identify_the_winding_branch(ev):
    """CAN 16 logs only the board and the current today: the winding's heat capacity and its coupling to the housing stay
    at their prior on every plant, so M2 cannot claim a fitted winding from today's channels."""
    for name in WINDING_BRANCH:
        assert not any(p["identified"] for p in _param(ev, "board_only", name)), name


def test_finding_resistance_checks_identify_the_housing_and_cut_held_out_winding_error(ev):
    assert all(p["identified"] for p in _param(ev, "board_plus_resistance", "housing_heat_capacity_j_per_k"))
    for r in ev["runs"]:
        prior = r["held_out"]["heat_cool_12a"]["prior"]["open_loop"]["winding_vs_truth"]["rms_c"]
        post = r["fits"]["board_plus_resistance"]["held_out"]["heat_cool_12a"]["open_loop"]["winding_vs_truth"]["rms_c"]
        assert post < prior, (r["seed"], prior, post)


def test_finding_the_catalog_priors_hot_bound_misses_some_prior_consistent_plants(ev):
    """The finding Servo M4 needs: the observer's winding_hi_c on the catalog prior (hot_k_sd 1) sits below the true
    winding for part of a held-out run on some plants drawn from that same prior."""
    shares = [r["held_out"][h]["prior"]["observer_board_only"]["hi_bound_holds_share"]
              for r in ev["runs"] for h in r["held_out"]]
    assert min(shares) < 1.0, shares
