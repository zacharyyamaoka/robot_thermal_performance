"""Wire heating (wire_thermal): hand-worked oracles, an independent integrator, and the cited ampacity table."""

from __future__ import annotations

import math
from types import SimpleNamespace

import pytest

from robot_thermal_performance import wire_thermal as wt
from robot_thermal_performance.wire_thermal_params import WireThermalParams

# 18 AWG annealed copper, by hand from NBS Handbook 100 (1966): d = 127 µm·92^(18/39) = 1.02362 mm,
# A = π·d²/4 = 0.822930 mm², R'₂₀ = 1/(58e6·A) = 0.0209510 Ω/m (Table 11: 21.0 Ω/km), C' = 8890·385·A = 2.81658 J/(K·m).
D18 = 1.02362e-3
A18 = math.pi * D18**2 / 4
R18 = 1.0 / (58e6 * A18)
C18 = 8890.0 * 385.0 * A18
PVC_80C = WireThermalParams(name="18 AWG, 0.4 mm PVC, 80 °C", resistance_per_m_ohm=R18, heat_capacity_j_per_k_per_m=C18,
                            conductor_diameter_m=D18, insulated_diameter_m=D18 + 0.8e-3,
                            insulation_resistivity_k_m_per_w=5.0, insulation_limit_c=80.0)


def test_the_hand_numbers():
    assert A18 == pytest.approx(0.82293e-6, rel=1e-4)
    assert R18 == pytest.approx(0.021, rel=5e-3)  # NBS Handbook 100 Table 11: 21.0 Ω/km at 20 °C
    assert C18 == pytest.approx(2.8166, rel=1e-4)


def test_a_short_burst_heats_at_the_adiabatic_rate():
    """Over 0.5 s at 30 A from 40 °C almost no heat leaves: ΔT ≈ I²·R'(40 °C)/C'·t, by hand 7.217 K/s × 0.5 s."""
    slope = 30.0**2 * R18 * (1 + 0.00393 * 20.0) / C18
    assert slope == pytest.approx(7.217, rel=1e-3)
    rise = wt.simulate(PVC_80C, [0.0, 0.5], [0.0, 30.0], ambient_c=40.0)[-1] - 40.0
    assert slope * 0.5 * 0.98 < rise < slope * 0.5  # below adiabatic (a little leaves), within 2 % of it


def test_the_integrator_matches_an_independent_ode_solver():
    solve_ivp = pytest.importorskip("scipy.integrate").solve_ivp
    times = [0.25 * k for k in range(241)]  # 60 s
    currents = [25.0 if t <= 8.0 else 4.0 for t in times]
    ours = wt.simulate(PVC_80C, times, currents, ambient_c=30.0)

    def rhs(t, y):
        return [wt.heating_rate_k_per_s(PVC_80C, y[0], 25.0 if t < 8.0 else 4.0, 30.0)]

    ref = solve_ivp(rhs, (0.0, 60.0), [30.0], t_eval=times, rtol=1e-9, atol=1e-9, max_step=0.05)
    for a, b in zip(ours, ref.y[0]):
        assert a == pytest.approx(b, abs=0.05)


def test_steady_state_balances_heat_and_a_long_run_settles_there():
    steady = wt.steady_state_c(PVC_80C, 12.0, ambient_c=25.0)
    heat = 12.0**2 * wt.resistance_per_m(PVC_80C, steady)
    assert heat == pytest.approx(wt.conductance_w_per_k_per_m(PVC_80C, steady, 25.0) * (steady - 25.0), rel=1e-9)
    tau = wt.time_constant_s(PVC_80C, 25.0, steady)
    times = [0.0, 12 * tau]
    assert wt.simulate(PVC_80C, times, [0.0, 12.0], 25.0)[-1] == pytest.approx(steady, abs=0.01)
    assert wt.steady_state_c(PVC_80C, 200.0, 25.0) is None  # 200 A in 18 AWG: no steady state, it burns


def test_ampacity_holds_the_conductor_at_its_rating_and_falls_with_ambient_and_bundling():
    at_25 = wt.ampacity_a(PVC_80C, 25.0)
    assert wt.steady_state_c(PVC_80C, at_25, 25.0) == pytest.approx(80.0, abs=1e-6)
    assert wt.ampacity_a(PVC_80C, 50.0) < at_25
    assert wt.ampacity_a(PVC_80C, 80.0) == 0.0
    bundled = WireThermalParams(**{**PVC_80C.as_dict(), "bundling_factor": 0.8})
    assert wt.ampacity_a(bundled, 25.0) == pytest.approx(0.8 * at_25, rel=1e-12)  # G' × f² ⇒ ampacity × f


# PowerStream's "Maximum amps for chassis wiring" (https://www.powerstream.com/Wire_Size.htm; Splice's table, robot_models
# gauge.POWERSTREAM_ROWS): (awg, chassis A). The page calls it conservative for one wire in free air.
CHASSIS = ((10, 55.0), (12, 41.0), (14, 32.0), (16, 22.0), (18, 16.0), (20, 11.0), (22, 7.0), (24, 3.5), (26, 2.2),
           (28, 1.4))


@pytest.mark.parametrize("awg, amps", CHASSIS)
def test_the_physics_agrees_with_the_cited_chassis_table(awg, amps):
    """At the table's current in 25 °C air, a 0.4 mm PVC wire settles 5-80 K up: under a common 105 °C rating, as a
    conservative table should, and not so far under that the physics or the table is off by a gauge."""
    d = 0.127e-3 * 92 ** ((36 - awg) / 39)
    area = math.pi * d * d / 4
    p = WireThermalParams(name=f"{awg} AWG", resistance_per_m_ohm=1 / (58e6 * area),
                          heat_capacity_j_per_k_per_m=8890 * 385 * area, conductor_diameter_m=d,
                          insulated_diameter_m=d + 0.8e-3, insulation_resistivity_k_m_per_w=5.0,
                          insulation_limit_c=105.0)
    rise = wt.steady_state_c(p, amps, 25.0) - 25.0
    assert 5.0 < rise < 80.0, rise


def test_churchill_chu_by_hand():
    # Ra = 1, Pr = 0.7: (0.559/0.7)^(9/16) = 0.88101, 1.88101^(8/27) = 1.20578, Nu = (0.60 + 0.387/1.20578)² = 0.84816
    assert wt.nusselt(1.0, 0.7) == pytest.approx(0.84816, rel=1e-4)
    assert wt.air_properties(325.0) == pytest.approx((0.02815, 18.405e-6, 26.2e-6, 0.7035))


def test_a_burst_passes_or_fails_against_the_insulation_rating():
    """30 A in an 18 AWG pair, 80 °C PVC, 40 °C cabinet: a 5 s burst then 5 A passes; a 10 s burst fails."""
    times = [0.1 * k for k in range(1201)]  # 120 s
    short = wt.check_profile(PVC_80C, times, [30.0 if t <= 5.0 else 5.0 for t in times], ambient_c=40.0)
    long = wt.check_profile(PVC_80C, times, [30.0 if t <= 10.0 else 5.0 for t in times], ambient_c=40.0)
    assert short.passed and short.first_over_at_s is None and short.time_over_s == 0.0
    assert 60.0 < short.peak_c < 80.0 and short.peak_at_s == pytest.approx(5.0, abs=0.11)
    assert short.margin_k == pytest.approx(80.0 - short.peak_c)
    assert not long.passed and 5.0 < long.first_over_at_s < 7.0 and long.time_over_s > 0.0
    assert long.margin_k < 0.0
    assert wt.ampacity_a(PVC_80C, 40.0) < 30.0  # so 30 A can only ever be a burst


def test_params_read_a_cable_by_attribute():
    cable = SimpleNamespace(name="feed", kind="power_pair", resistance_per_metre=lambda temperature: R18,
                            heat_capacity_per_metre=C18, conductor_diameter=D18, insulated_diameter=D18 + 0.8e-3,
                            insulation_resistivity=5.0, insulation_temperature_rating=80.0, surface_emissivity=0.9,
                            bundling_factor=lambda: 1.0, temperature_coefficient=0.00393)
    p = WireThermalParams.from_cable(cable)
    assert {k: v for k, v in p.as_dict().items() if k not in ("name", "source")} == {
        k: v for k, v in PVC_80C.as_dict().items() if k not in ("name", "source")}
