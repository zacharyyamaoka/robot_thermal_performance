"""The API gate: one test per promise in README `## API`, named after it, each calling the package the way a user
does (public imports only). No network, no device, no numpy: the oracles here are numbers worked by hand in the
test, the cited table in docs/V1_RULE.md, and a fresh interpreter with site-packages switched off.

The promise -> test table is docs/explanation/release-gate.md. The physics is proven elsewhere in this suite
(test_burst, test_thermal, test_hidden_truth, test_wire_thermal); this file pins what a caller may lean on.
"""

from __future__ import annotations

import dataclasses
import math
import re
import subprocess
import sys
import tomllib
from pathlib import Path
from types import SimpleNamespace

import pytest

import robot_thermal_performance
from robot_thermal_performance import burst, observer, thermal, wire_thermal
from robot_thermal_performance.burst import BurstRule, BurstState, BurstVerdict
from robot_thermal_performance.drives import arm, gim4305_10, jmc_60asm400_ad60, proposed_margins
from robot_thermal_performance.observer import ObserverConfig, ObserverState
from robot_thermal_performance.thermal_estimate import ThermalEstimate
from robot_thermal_performance.thermal_params import ThermalParams
from robot_thermal_performance.wire_heat_verdict import WireHeatVerdict
from robot_thermal_performance.wire_thermal_params import WireThermalParams

ROOT = Path(__file__).resolve().parents[1]

# A round-number drive, so every expected value below is hand arithmetic:
# capacity = (20² − 10²)·5 = 1500 A²·s; refill cap = 1500/55 = 27.27 A²/s; at rest the copper sheds 10² = 100 A²/s,
# so the rule's 55 s binds.
RULE = BurstRule(name="demo", continuous_current_a=10.0, peak_current_a=20.0, phase_resistance_ohm=0.1)

# A small made-up drive for the v2 model. Hand-worked steady state at 2 A in a 25 °C room, with α = 0 so it is linear:
# copper 1.5·0.5·2² = 3 W, board 0.05·2² + 0.2 = 0.4 W, board not on the housing (G_bh = 0):
# housing 25 + 3/0.2 = 40 °C, winding 40 + 3/0.5 = 46 °C, board 25 + 0.4/0.1 = 29 °C.
DRIVE = ThermalParams(
    name="demo drive", winding_heat_capacity_j_per_k=10.0, housing_heat_capacity_j_per_k=100.0,
    board_heat_capacity_j_per_k=10.0, winding_to_housing_w_per_k=0.5, housing_to_ambient_w_per_k=0.2,
    board_to_ambient_w_per_k=0.1, board_to_housing_w_per_k=0.0, board_loss_w_per_a2=0.05, board_idle_w=0.2,
    phase_resistance_ohm=0.5, copper_alpha_per_k=0.0, winding_limit_c=100.0, board_limit_c=60.0,
    prior_log_sd=(("winding_to_housing_w_per_k", 0.3), ("housing_to_ambient_w_per_k", 0.3),
                  ("winding_heat_capacity_j_per_k", 0.3)),
)

# 18 AWG copper with 0.4 mm of 80 °C PVC, by hand from NBS Handbook 100: d = 127 µm·92^(18/39), A = π·d²/4,
# R'₂₀ = 1/(58e6·A), C' = 8890·385·A (the same wire as README's example and tests/test_wire_thermal.py).
D18 = 127e-6 * 92 ** (18 / 39)
A18 = math.pi * D18**2 / 4
WIRE = WireThermalParams(name="18 AWG, 0.4 mm PVC, 80 °C", resistance_per_m_ohm=1.0 / (58e6 * A18),
                         heat_capacity_j_per_k_per_m=8890.0 * 385.0 * A18, conductor_diameter_m=D18,
                         insulated_diameter_m=D18 + 0.8e-3, insulation_resistivity_k_m_per_w=5.0,
                         insulation_limit_c=80.0)


def run_burst(rule: BurstRule, current_a: float, seconds: float, state: BurstState | None = None, dt: float = 0.01,
              board_c: float | None = None) -> BurstState:
    """Feed `seconds` of a constant current, a sample every `dt`."""
    state = state or BurstState()
    t0 = state.t_s or 0.0
    for k in range(round(seconds / dt) + 1):
        state = burst.update(rule, state, t0 + k * dt, current_a, board_c)
    return state


# ── v1: the burst budget ─────────────────────────────────────────────────────────────────────────────────────────

def test_burst_rule_holds_a_full_burst_of_burst_s_and_refuses_a_rule_that_makes_no_sense():
    assert RULE.capacity_a2s == pytest.approx(1500.0)
    assert RULE.refill_cap_a2_per_s == pytest.approx(1500.0 / 55.0)
    assert RULE.peak_to_continuous == pytest.approx(2.0)
    assert RULE.refill_at_rest_s == pytest.approx(55.0)
    assert (RULE.burst_s, RULE.period_s, RULE.board_burst_off_c, RULE.board_burst_on_c) == (5.0, 60.0, 60.0, 55.0)
    for bad in (dict(peak_current_a=10.0), dict(continuous_current_a=0.0), dict(burst_s=60.0),
                dict(board_burst_on_c=60.0), dict(continuous_current_a=math.nan)):
        with pytest.raises(ValueError):
            dataclasses.replace(RULE, **bad)


def test_update_returns_a_new_state_and_a_full_strength_burst_spends_the_budget_in_burst_s():
    empty = BurstState()
    after = burst.update(RULE, empty, 0.0, 20.0)
    assert after is not empty and empty == BurstState()  # the old state is untouched
    with pytest.raises(dataclasses.FrozenInstanceError):
        after.heat_a2s = 0.0
    almost = run_burst(RULE, 20.0, 4.9)
    assert burst.verdict(RULE, almost).may_burst
    spent = run_burst(RULE, 20.0, 5.0)
    assert spent.heat_a2s == pytest.approx(RULE.capacity_a2s, rel=1e-6)
    assert not burst.verdict(RULE, spent).may_burst
    # the sign of the current does not matter: I² heats either way
    assert run_burst(RULE, -20.0, 5.0).heat_a2s == pytest.approx(spent.heat_a2s)


def test_verdict_says_clamp_to_peak_while_budget_is_left_and_to_continuous_once_it_is_spent():
    fresh = burst.verdict(RULE, BurstState())
    assert isinstance(fresh, BurstVerdict)
    assert (fresh.name, fresh.may_burst, fresh.reason, fresh.current_limit_a) == ("demo", True, "ok", 20.0)
    assert fresh.burst_s_left == pytest.approx(5.0) and fresh.budget_left_pct == pytest.approx(100.0)
    assert fresh.next_full_burst_in_s == 0.0
    spent = burst.verdict(RULE, run_burst(RULE, 20.0, 5.0))
    assert (spent.may_burst, spent.reason, spent.current_limit_a) == (False, "budget_spent", 10.0)
    assert spent.burst_s_left == pytest.approx(0.0, abs=1e-6) and spent.budget_left_pct == pytest.approx(0.0, abs=1e-4)
    assert spent.next_full_burst_in_s == pytest.approx(55.0, rel=1e-6)


def test_a_current_at_or_below_continuous_never_spends_budget():
    held = run_burst(RULE, 10.0, 600.0, dt=0.5)
    assert held.heat_a2s == 0.0
    assert burst.verdict(RULE, held).may_burst
    assert burst.burst_seconds_at(RULE, held, 10.0) == math.inf


def test_a_spent_budget_refills_at_rest_in_period_minus_burst_and_never_faster():
    spent = run_burst(RULE, 20.0, 5.0)
    resting = run_burst(RULE, 0.0, 54.0, state=spent)
    assert not burst.verdict(RULE, resting).may_burst or resting.heat_a2s > 0.0
    assert burst.verdict(RULE, resting).next_full_burst_in_s == pytest.approx(1.0, abs=0.05)
    rested = run_burst(RULE, 0.0, 55.1, state=spent)
    assert rested.heat_a2s == 0.0
    # WHY this second rule: near the continuous current the copper sheds heat slowly, I_cont² − I², so resting at
    # 9.9 A refills at 10² − 9.9² = 1.99 A²/s, far below the 27.27 A²/s cap: the long-run RMS stays ≤ continuous.
    assert burst.heat_rate_a2_per_s(RULE, 9.9) == pytest.approx(-(100.0 - 9.9**2))
    assert burst.heat_rate_a2_per_s(RULE, 0.0) == pytest.approx(-1500.0 / 55.0)
    assert burst.heat_rate_a2_per_s(RULE, 15.0) == pytest.approx(15.0**2 - 100.0)


def test_a_hot_board_stops_bursts_at_board_burst_off_c_and_re_arms_below_board_burst_on_c():
    state = burst.update(RULE, BurstState(), 0.0, 0.0, board_c=59.9)
    assert burst.verdict(RULE, state).may_burst
    state = burst.update(RULE, state, 1.0, 0.0, board_c=60.0)
    hot = burst.verdict(RULE, state)
    assert (hot.may_burst, hot.reason, hot.current_limit_a, hot.board_c) == (False, "board_hot", 10.0, 60.0)
    state = burst.update(RULE, state, 2.0, 0.0, board_c=57.0)  # between on and off: still latched
    assert burst.verdict(RULE, state).reason == "board_hot"
    state = burst.update(RULE, state, 3.0, 0.0)  # no reading: the last one is kept
    assert state.board_c == 57.0 and state.board_hot
    state = burst.update(RULE, state, 4.0, 0.0, board_c=55.0)
    assert burst.verdict(RULE, state).may_burst


def test_burst_seconds_at_and_seconds_until_burst_forecast_a_weaker_burst():
    half = run_burst(RULE, 20.0, 2.5)  # half the budget gone: 750 A²·s left
    assert burst.burst_seconds_at(RULE, half, 20.0) == pytest.approx(2.5, rel=1e-6)
    assert burst.burst_seconds_at(RULE, half, 15.0) == pytest.approx(750.0 / 125.0, rel=1e-6)  # weaker lasts longer
    assert burst.seconds_until_burst(RULE, half, 2.5, 20.0) == 0.0  # fits now
    # a full 5 s burst needs the whole 1500: wait for 750 at 27.27 A²/s = 27.5 s
    assert burst.seconds_until_burst(RULE, half, 5.0, 20.0) == pytest.approx(27.5, rel=1e-6)
    assert burst.seconds_until_burst(RULE, half, 6.0, 20.0) == math.inf  # more than a full budget: never
    assert burst.seconds_until_burst(RULE, half, 5.0, 20.0, rest_current_a=10.0) == math.inf  # no rest, no refill


def test_update_never_raises_on_a_repeated_or_backwards_time_and_refuses_a_non_finite_current():
    state = run_burst(RULE, 20.0, 1.0)
    again = burst.update(RULE, state, state.t_s, 20.0)
    back = burst.update(RULE, state, state.t_s - 5.0, 20.0)
    assert again.heat_a2s == back.heat_a2s == state.heat_a2s  # no time passes
    assert back.t_s == state.t_s
    with pytest.raises(ValueError):
        burst.update(RULE, state, state.t_s + 0.01, math.nan)


def test_update_all_steps_every_named_drive_and_leaves_a_drive_with_no_sample_alone():
    rules = {"a": RULE, "b": dataclasses.replace(RULE, name="b")}
    states = burst.update_all(rules, {}, 0.0, {"a": 20.0, "b": 20.0}, {"a": 30.0})
    states = burst.update_all(rules, states, 1.0, {"a": 20.0})
    assert set(states) == {"a", "b"}
    assert states["a"].heat_a2s == pytest.approx(300.0) and states["a"].board_c == 30.0
    assert states["b"].t_s == 0.0 and states["b"].heat_a2s == 0.0


def test_flux_braking_heat_counts_as_current_and_the_bus_bounds_any_one_drive():
    assert burst.flux_brake_heat_w(-2.0, 3.0) == 6.0  # braking: torque against the motion
    assert burst.flux_brake_heat_w(2.0, 3.0) == 0.0  # driving: nothing regenerated
    assert burst.bus_regen_w([-2.0, 1.0, -1.0], [3.0, 3.0, 2.0]) == 8.0
    # 15 W in a 0.1 Ω phase is I² = 15/(1.5·0.1) = 100 A²: at 10 A that reads as √200 A, so 100 A²/s of heat
    state = burst.update(RULE, BurstState(), 0.0, 10.0, extra_heat_w=15.0)
    state = burst.update(RULE, state, 1.0, 10.0, extra_heat_w=15.0)
    assert state.heat_a2s == pytest.approx(100.0)
    with pytest.raises(ValueError):
        burst.update(dataclasses.replace(RULE, phase_resistance_ohm=None), BurstState(), 0.0, 10.0, extra_heat_w=15.0)


# ── the arm's drive records ──────────────────────────────────────────────────────────────────────────────────────

def test_arm_rules_names_the_seven_drives_and_every_rule_cites_its_source():
    names = {"J1", "J2", "C1", "W1", "W2", "W3", "CLAW"}
    assert set(arm.RULES) == names
    assert set(arm.KT_OUT_NM_PER_A) == set(arm.PHASE_RESISTANCE_OHM) == set(arm.HOLD_CURRENT_A) == names
    assert arm.FLUX_BRAKING <= names
    for name, rule in arm.RULES.items():
        assert isinstance(rule, BurstRule) and rule.name == name
        assert rule.source, f"{name}: a cap with no cited source"
        assert (rule.burst_s, rule.period_s) == (5.0, 60.0)  # Zach, 2026-11-20
        assert rule.phase_resistance_ohm == arm.PHASE_RESISTANCE_OHM[name]
    for name in ("J1", "J2", "C1"):  # the gearbox's 18 N·m over this drive's own torque constant
        assert arm.RULES[name].peak_current_a * arm.KT_OUT_NM_PER_A[name] == pytest.approx(arm.GEARBOX_MAX_NM)
    for name in ("W1", "W2", "W3", "CLAW"):  # SteadyWin's nominal and stall torque over this drive's own kt
        assert arm.RULES[name].continuous_current_a * arm.KT_OUT_NM_PER_A[name] == pytest.approx(arm.GIM_NOMINAL_NM)
        assert arm.RULES[name].peak_current_a * arm.KT_OUT_NM_PER_A[name] == pytest.approx(arm.GIM_STALL_NM)
    assert isinstance(jmc_60asm400_ad60.rule, BurstRule) and isinstance(gim4305_10.rule, BurstRule)


def test_the_rule_table_in_docs_v1_rule_md_is_the_numbers_the_code_enforces():
    text = (ROOT / "docs" / "V1_RULE.md").read_text(encoding="utf-8")
    rows = re.findall(r"^\| (\w+) \(CAN \d+\) \| ([\d.]+) \| ([\d.]+) \| ([\d,]+) \| (\d+) \|$", text, re.MULTILINE)
    assert {r[0] for r in rows} == set(arm.RULES), "docs/V1_RULE.md's table and arm.RULES name different drives"
    for name, cont, peak, capacity, refill in rows:
        rule = arm.RULES[name]
        assert rule.continuous_current_a == pytest.approx(float(cont), abs=0.006), name
        assert rule.peak_current_a == pytest.approx(float(peak), abs=0.006), name
        assert rule.capacity_a2s == pytest.approx(float(capacity.replace(",", "")), abs=0.6), name
        assert rule.refill_at_rest_s == pytest.approx(float(refill), abs=0.5), name


def test_proposed_margins_are_never_applied_to_the_shipped_rules():
    proposal = proposed_margins.PROPOSED["gim4305-10"]
    assert set(proposal) == {"rule", "evidence", "cost"} and proposal["evidence"] and proposal["cost"]
    assert proposal["rule"].continuous_current_a < gim4305_10.rule.continuous_current_a
    for name in ("W1", "W2", "W3", "CLAW"):
        assert arm.RULES[name].continuous_current_a > proposal["rule"].continuous_current_a
        assert arm.RULES[name].peak_current_a > proposal["rule"].peak_current_a


# ── v2: the thermal model and observer ───────────────────────────────────────────────────────────────────────────

def test_thermal_steady_state_is_where_a_long_simulation_settles_and_none_past_runaway():
    assert thermal.NODES == ("winding", "housing", "board", "ambient")
    steady = thermal.steady_state(DRIVE, 2.0, 25.0)
    assert steady == pytest.approx([46.0, 40.0, 29.0, 25.0])  # by hand, above
    assert thermal.copper_loss_w(DRIVE, 46.0, 2.0) == pytest.approx(3.0)
    times = [0.0, 3000.0, 6000.0]  # 12 housing time constants
    states = thermal.simulate(DRIVE, [25.0, 25.0, 25.0, 25.0], times, [2.0, 2.0, 2.0])
    assert len(states) == 3 and states[-1] == pytest.approx(steady, abs=0.01)
    assert thermal.step(DRIVE, steady, 2.0, 10.0) == pytest.approx(steady, abs=1e-9)  # a fixed point
    # copper's resistance rise can run away: with α·1.5·R·I² ≥ G_wh the winding never settles
    runaway = dataclasses.replace(DRIVE, copper_alpha_per_k=0.00393)
    assert thermal.steady_state(runaway, 20.0, 25.0) is None


def test_time_to_limit_s_names_the_limit_reached_first_and_is_inf_when_none_is():
    cold = [25.0, 25.0, 25.0, 25.0]
    assert thermal.time_to_limit_s(DRIVE, cold, 2.0) == (math.inf, "")  # settles at 46 / 29 °C, limits 100 / 60
    # 6 A: copper 27 W, the winding heads for 25 + 27/0.2 + 27/0.5 = 214 °C and crosses 100 °C first
    seconds, which = thermal.time_to_limit_s(DRIVE, cold, 6.0)
    assert which == "winding" and 0.0 < seconds < 3600.0
    before = thermal.step(DRIVE, cold, 6.0, seconds - 1.0)
    after = thermal.step(DRIVE, cold, 6.0, seconds + 1.0)
    assert before[0] < DRIVE.winding_limit_c <= after[0]
    assert thermal.time_to_limit_s(DRIVE, [120.0, 25.0, 25.0, 25.0], 0.0) == (0.0, "winding")
    assert thermal.time_to_limit_s(DRIVE, [25.0, 25.0, 61.0, 25.0], 0.0) == (0.0, "board")


def test_thermal_params_hot_is_the_pessimistic_network_and_leaves_the_prior_untouched():
    hot = DRIVE.hot()
    assert isinstance(hot, ThermalParams) and hot.name == "demo drive (hot bound)"
    assert DRIVE.winding_to_housing_w_per_k == 0.5  # frozen: the prior is not edited
    assert hot.winding_to_housing_w_per_k == pytest.approx(0.5 * math.exp(-0.3))
    assert hot.winding_heat_capacity_j_per_k < DRIVE.winding_heat_capacity_j_per_k
    assert hot.board_to_ambient_w_per_k == DRIVE.board_to_ambient_w_per_k  # no prior spread given: not moved
    assert thermal.steady_state(hot, 2.0, 25.0)[0] > thermal.steady_state(DRIVE, 2.0, 25.0)[0]
    assert DRIVE.winding_time_constant_s == pytest.approx(20.0) and DRIVE.housing_time_constant_s == pytest.approx(500.0)
    assert DRIVE.board_time_constant_s == pytest.approx(100.0)
    with pytest.raises(ValueError):
        dataclasses.replace(DRIVE, winding_heat_capacity_j_per_k=0.0)


def test_the_observer_follows_the_measured_board_and_gives_protection_a_winding_bound_above_its_estimate():
    hot = DRIVE.hot(observer.DEFAULT.hot_k_sd)
    state = observer.start(DRIVE, 0.0, board_c=25.2)  # at rest the board idles 0.2/0.1 = 2 K over the room
    assert isinstance(state, ObserverState) and state.mean_c[3] == pytest.approx(23.2)
    truth = [23.2, 23.2, 25.2, 23.2]
    for k in range(1, 601):  # 10 min at 2 A, the board read every second off the true model
        truth = thermal.step(DRIVE, truth, 2.0, 1.0)
        state = observer.update(DRIVE, hot, state, float(k), 2.0, board_c=truth[2])
    assert state.updates == 600 and state.t_s == 600.0
    est = observer.estimate(DRIVE, hot, state)
    assert isinstance(est, ThermalEstimate)
    assert est.board_c == pytest.approx(truth[2], abs=0.3)  # the measured node is followed
    assert est.winding_c == pytest.approx(truth[0], abs=3.0 * est.winding_sd_c + 0.5)  # the truth is inside the spread
    assert est.winding_hi_c >= est.winding_c + 2.0 * est.winding_sd_c - 1e-9  # protection reads the upper bound
    assert est.winding_hi_c > truth[0]
    assert est.copper_loss_w == pytest.approx(3.0)
    assert (est.time_to_limit_s, est.limit) == (math.inf, "")
    pushed = observer.estimate(DRIVE, hot, state, current_a=6.0)  # "what if it holds 6 A from here"
    assert pushed.limit == "winding" and 0.0 < pushed.time_to_limit_s < 3600.0


def test_forecast_starts_at_the_reported_winding_upper_bound():
    hot = DRIVE.hot()
    # A startup with an uncertain winding can reach its limit while the board is still cool.
    config = dataclasses.replace(observer.DEFAULT, initial_sd_c=(40.0, 2.0, 1.0, 1.0))
    state = observer.start(DRIVE, 0.0, board_c=25.2, config=config)
    estimate = observer.estimate(DRIVE, hot, state)
    assert state.hot_c[0] < DRIVE.winding_limit_c <= estimate.winding_hi_c
    assert (estimate.time_to_limit_s, estimate.limit) == (0.0, "winding")


def test_a_measured_winding_temperature_pulls_the_estimate_and_its_bound_to_the_measurement():
    hot = DRIVE.hot()
    real = dataclasses.replace(DRIVE, copper_alpha_per_k=0.00393)  # DRIVE's α = 0 carries no temperature in R
    assert observer.winding_from_resistance(real, 0.5) == pytest.approx(25.0)
    assert observer.winding_from_resistance(real, 0.5 * (1 + 0.00393 * 40.0)) == pytest.approx(65.0)  # +1 % R ≈ +2.5 K
    # The winding really is at 60 °C (a burst the filter did not see) and cools toward the housing; the filter starts
    # believing 23.2 °C and is handed a resistance-derived winding temperature each second.
    state = observer.start(DRIVE, 0.0, board_c=25.2)
    blind = observer.estimate(DRIVE, hot, observer.update(DRIVE, hot, state, 1.0, 0.0, board_c=25.2))
    truth = [60.0, 23.2, 25.2, 23.2]
    seen_state = state
    for k in range(1, 6):
        truth = thermal.step(DRIVE, truth, 0.0, 1.0)
        seen_state = observer.update(DRIVE, hot, seen_state, float(k), 0.0, board_c=truth[2], winding_c=truth[0])
    seen = observer.estimate(DRIVE, hot, seen_state)
    assert blind.winding_c == pytest.approx(23.2, abs=0.5)  # without the measurement it cannot know
    assert seen.winding_c == pytest.approx(truth[0], abs=2.5) and seen.winding_sd_c < blind.winding_sd_c
    assert seen.winding_hi_c == pytest.approx(seen.winding_c + 2.0 * seen.winding_sd_c, abs=1e-6)
    assert seen.winding_hi_c > truth[0]
    assert isinstance(observer.DEFAULT, ObserverConfig)


# ── wires ────────────────────────────────────────────────────────────────────────────────────────────────────────

def test_check_profile_passes_the_readme_burst_and_fails_one_that_crosses_the_insulation_rating():
    times = [0.1 * k for k in range(1201)]  # 120 s
    verdict = wire_thermal.check_profile(WIRE, times, [30.0 if t <= 5.0 else 5.0 for t in times], ambient_c=40.0)
    assert isinstance(verdict, WireHeatVerdict) and verdict.passed
    assert round(verdict.peak_c, 1) == 74.4 and verdict.peak_at_s == pytest.approx(5.0)  # README's numbers
    assert verdict.margin_k == pytest.approx(80.0 - verdict.peak_c) and verdict.limit_c == 80.0
    assert verdict.first_over_at_s is None and verdict.time_over_s == 0
    longer = wire_thermal.check_profile(WIRE, times, [30.0 if t <= 10.0 else 5.0 for t in times], ambient_c=40.0)
    assert not longer.passed and longer.margin_k < 0.0 and longer.peak_at_s == pytest.approx(10.0)
    assert 5.0 < longer.first_over_at_s < 10.0 and longer.time_over_s > 0.0
    # by hand: almost no heat leaves in 0.5 s, so the rise is I²·R'(40 °C)/C' = 7.217 K/s × 0.5 s, less a little
    rise = wire_thermal.simulate(WIRE, [0.0, 0.5], [0.0, 30.0], ambient_c=40.0)[-1] - 40.0
    assert 0.98 * 7.217 * 0.5 < rise < 7.217 * 0.5 * 1.001


def test_ampacity_a_is_the_current_that_settles_the_conductor_exactly_at_its_rating():
    amps = wire_thermal.ampacity_a(WIRE, ambient_c=40.0)
    assert round(amps, 1) == 14.7  # README's number
    assert wire_thermal.steady_state_c(WIRE, amps, 40.0) == pytest.approx(80.0, abs=1e-6)
    assert wire_thermal.ampacity_a(WIRE, 25.0) > amps  # a cooler room carries more
    assert wire_thermal.ampacity_a(WIRE, 80.0) == 0.0  # none left at the rating
    bundled = dataclasses.replace(WIRE, bundling_factor=0.8)
    assert wire_thermal.ampacity_a(bundled, 40.0) == pytest.approx(0.8 * amps)
    assert wire_thermal.steady_state_c(WIRE, 200.0, 40.0) is None  # 200 A in 18 AWG never settles: it burns
    assert round(wire_thermal.time_constant_s(WIRE, ambient_c=40.0), 1) == 20.1  # README's number


def test_wire_thermal_params_from_cable_reads_a_cable_by_attribute_with_no_import():
    cable = SimpleNamespace(
        name="arm feed", kind="power_pair", heat_capacity_per_metre=WIRE.heat_capacity_j_per_k_per_m,
        conductor_diameter=D18, insulated_diameter=D18 + 0.8e-3, insulation_resistivity=5.0,
        insulation_temperature_rating=80.0, surface_emissivity=0.9, temperature_coefficient=0.00393,
        resistance_per_metre=lambda at_c: WIRE.resistance_per_m_ohm * (1 + 0.00393 * (at_c - 20.0)),
        bundling_factor=lambda: 0.8,
    )
    wire = WireThermalParams.from_cable(cable)
    assert wire == dataclasses.replace(WIRE, name="arm feed", bundling_factor=0.8,
                                       source="robot_models Cable 'arm feed' (power_pair)")
    assert wire.as_dict()["insulation_limit_c"] == 80.0
    for bad in (dict(insulated_diameter_m=D18 / 2), dict(bundling_factor=0.0), dict(emissivity=1.5),
                dict(resistance_per_m_ohm=0.0)):
        with pytest.raises(ValueError):
            dataclasses.replace(WIRE, **bad)


# ── the package ──────────────────────────────────────────────────────────────────────────────────────────────────

PROMISED_MODULES = [
    "robot_thermal_performance", "robot_thermal_performance.burst", "robot_thermal_performance.burst_rule",
    "robot_thermal_performance.burst_state", "robot_thermal_performance.burst_verdict",
    "robot_thermal_performance.thermal", "robot_thermal_performance.thermal_params",
    "robot_thermal_performance.thermal_estimate", "robot_thermal_performance.observer",
    "robot_thermal_performance.observer_config", "robot_thermal_performance.observer_state",
    "robot_thermal_performance.wire_thermal", "robot_thermal_performance.wire_thermal_params",
    "robot_thermal_performance.wire_heat_verdict", "robot_thermal_performance.drives.arm",
    "robot_thermal_performance.drives.gim4305_10", "robot_thermal_performance.drives.jmc_60asm400_ad60",
    "robot_thermal_performance.drives.proposed_margins",
]


def test_every_promised_module_imports_with_the_standard_library_alone():
    code = (
        "import sys; sys.path.insert(0, %r)\n"
        "import importlib\n"
        "before = set(sys.modules)\n"
        "for name in %r:\n"
        "    importlib.import_module(name)\n"
        "extra = {m.split('.')[0] for m in set(sys.modules) - before} - {'robot_thermal_performance'}\n"
        "foreign = sorted(m for m in extra if m not in sys.stdlib_module_names)\n"
        "print('foreign:', foreign)\n"
    ) % (str(ROOT / "src"), PROMISED_MODULES)
    # -I -S: an isolated interpreter with site-packages off, so anything beyond the standard library cannot import
    out = subprocess.run([sys.executable, "-I", "-S", "-c", code], capture_output=True, text=True, timeout=60)
    assert out.returncode == 0, out.stderr
    assert out.stdout.strip() == "foreign: []"
    declared = tomllib.loads((ROOT / "pyproject.toml").read_text(encoding="utf-8"))["project"]["dependencies"]
    assert declared == []


def test_every_record_type_is_a_frozen_keyword_only_dataclass():
    for record in (BurstRule, BurstState, BurstVerdict, ThermalParams, ThermalEstimate, ObserverConfig, ObserverState,
                   WireThermalParams, WireHeatVerdict):
        assert dataclasses.is_dataclass(record), record
        params = record.__dataclass_params__
        assert params.frozen and params.kw_only, record
    with pytest.raises(TypeError):
        BurstRule("demo", 10.0, 20.0)  # positional: refused, so a swapped continuous / peak cannot slip in


def test_the_version_is_the_release_this_gate_was_cut_for():
    project = tomllib.loads((ROOT / "pyproject.toml").read_text(encoding="utf-8"))["project"]
    assert robot_thermal_performance.__version__ == project["version"] == "0.1.0"
    assert project["name"] == "robot-thermal-performance"
