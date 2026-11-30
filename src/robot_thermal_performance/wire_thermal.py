"""Wire heating over time (see WireThermalParams for the equations): the conductor's temperature under a current
profile, its steady state, its time constant, the ampacity physics gives for any ambient, and a pass/fail of a burst
against the insulation rating. Standard library only.

    from robot_thermal_performance.wire_thermal import check_profile, simulate
    temps = simulate(params, times, currents, ambient_c=40.0)       # °C at each time
    verdict = check_profile(params, times, currents, ambient_c=40.0)  # WireHeatVerdict
"""

from __future__ import annotations

import math
from collections.abc import Sequence

from robot_thermal_performance.wire_heat_verdict import WireHeatVerdict
from robot_thermal_performance.wire_thermal_params import WireThermalParams

STEFAN_BOLTZMANN = 5.670374419e-8  # W/(m²·K⁴), CODATA 2018 (exact in the 2019 SI)
GRAVITY = 9.80665  # m/s², standard gravity
KELVIN = 273.15
# Air at atmospheric pressure, Bergman, Lavine, Incropera, DeWitt (2011) Table A.4:
# (T K, thermal conductivity W/(m·K), kinematic viscosity m²/s, thermal diffusivity m²/s, Prandtl number).
AIR = (
    (300.0, 0.0263, 15.89e-6, 22.5e-6, 0.707),
    (350.0, 0.0300, 20.92e-6, 29.9e-6, 0.700),
    (400.0, 0.0338, 26.41e-6, 38.3e-6, 0.690),
    (450.0, 0.0373, 32.39e-6, 47.2e-6, 0.686),
)


def air_properties(film_k: float) -> tuple[float, float, float, float]:
    """(k, ν, α, Pr) of air at `film_k` kelvin, linear between Table A.4's rows (held at its end rows outside)."""
    if film_k <= AIR[0][0]:
        return AIR[0][1:]
    for low, high in zip(AIR, AIR[1:]):
        if film_k <= high[0]:
            w = (film_k - low[0]) / (high[0] - low[0])
            return tuple(a + w * (b - a) for a, b in zip(low[1:], high[1:]))  # type: ignore[return-value]
    return AIR[-1][1:]


def convection_coefficient(diameter_m: float, surface_c: float, ambient_c: float) -> float:
    """W/(m²·K): Churchill & Chu (1975) natural convection from a horizontal cylinder, any Rayleigh number.

    Nu = {0.60 + 0.387·Ra^(1/6) / [1 + (0.559/Pr)^(9/16)]^(8/27)}², Ra = g·β·ΔT·D³/(ν·α), β = 1/T_film.
    """
    film_k = (surface_c + ambient_c) / 2.0 + KELVIN
    k, nu, alpha, pr = air_properties(film_k)
    rise = max(surface_c - ambient_c, 1e-6)  # WHY a floor: at zero rise Ra = 0 and Nu → 0.36, the conduction limit
    rayleigh = GRAVITY * rise * diameter_m**3 / (film_k * nu * alpha)
    return nusselt(rayleigh, pr) * k / diameter_m


def nusselt(rayleigh: float, prandtl: float) -> float:
    """Churchill & Chu (1975) eq. for a horizontal cylinder: {0.60 + 0.387·Ra^(1/6)/[1 + (0.559/Pr)^(9/16)]^(8/27)}²."""
    return (0.60 + 0.387 * rayleigh ** (1.0 / 6.0) / (1.0 + (0.559 / prandtl) ** (9.0 / 16.0)) ** (8.0 / 27.0)) ** 2


def radiation_coefficient(emissivity: float, surface_c: float, ambient_c: float) -> float:
    """W/(m²·K): ε·σ·(T_s + T_a)(T_s² + T_a²), exchange with large surroundings at the ambient temperature."""
    ts, ta = surface_c + KELVIN, ambient_c + KELVIN
    return emissivity * STEFAN_BOLTZMANN * (ts + ta) * (ts * ts + ta * ta)


def insulation_resistance_k_m_per_w(p: WireThermalParams) -> float:
    """K·m/W across the insulation shell: ρ_T·ln(D/d)/(2π)."""
    return p.insulation_resistivity_k_m_per_w * math.log(p.insulated_diameter_m / p.conductor_diameter_m) / (2 * math.pi)


def resistance_per_m(p: WireThermalParams, conductor_c: float) -> float:
    return p.resistance_per_m_ohm * (1.0 + p.copper_alpha_per_k * (conductor_c - p.resistance_ref_c))


def conductance_w_per_k_per_m(p: WireThermalParams, conductor_c: float, ambient_c: float) -> float:
    """G' in W/(K·m) with the conductor at `conductor_c`: insulation and surface in series, times f².

    The surface temperature sets h and depends on the heat flow, so it is found by fixed-point iteration (h moves
    only as the fourth root of the rise: a few passes settle it to well under 0.1 %).
    """
    r_ins = insulation_resistance_k_m_per_w(p)
    d = p.insulated_diameter_m
    surface_c = conductor_c
    g = 0.0
    for _ in range(8):
        h = convection_coefficient(d, surface_c, ambient_c) + radiation_coefficient(p.emissivity, surface_c, ambient_c)
        g = 1.0 / (r_ins + 1.0 / (math.pi * d * h))
        surface_c = conductor_c - g * (conductor_c - ambient_c) * r_ins
    return g * p.bundling_factor**2


def heating_rate_k_per_s(p: WireThermalParams, conductor_c: float, current_a: float, ambient_c: float) -> float:
    """dT/dt of the conductor."""
    heat = current_a * current_a * resistance_per_m(p, conductor_c)
    cooling = conductance_w_per_k_per_m(p, conductor_c, ambient_c) * (conductor_c - ambient_c)
    return (heat - cooling) / p.heat_capacity_j_per_k_per_m


def time_constant_s(p: WireThermalParams, ambient_c: float, conductor_c: float | None = None) -> float:
    """τ = C'/G' in s, with G' taken at `conductor_c` (default: the insulation limit, where pass/fail is decided)."""
    at = p.insulation_limit_c if conductor_c is None else conductor_c
    return p.heat_capacity_j_per_k_per_m / conductance_w_per_k_per_m(p, at, ambient_c)


def step(p: WireThermalParams, conductor_c: float, current_a: float, dt: float, ambient_c: float) -> float:
    """The conductor's temperature after `dt` s at a constant current: classical RK4 in substeps of at most a tenth
    of the time constant (and 1 s)."""
    if dt <= 0:
        return conductor_c
    tau = p.heat_capacity_j_per_k_per_m / conductance_w_per_k_per_m(p, max(conductor_c, ambient_c + 1.0), ambient_c)
    n = max(1, math.ceil(dt / min(1.0, 0.1 * tau)))
    h = dt / n
    t = conductor_c
    for _ in range(n):
        k1 = heating_rate_k_per_s(p, t, current_a, ambient_c)
        k2 = heating_rate_k_per_s(p, t + h * k1 / 2, current_a, ambient_c)
        k3 = heating_rate_k_per_s(p, t + h * k2 / 2, current_a, ambient_c)
        k4 = heating_rate_k_per_s(p, t + h * k3, current_a, ambient_c)
        t += h * (k1 + 2 * k2 + 2 * k3 + k4) / 6
    return t


def simulate(p: WireThermalParams, times: Sequence[float], currents: Sequence[float], ambient_c: float,
             start_c: float | None = None) -> list[float]:
    """The conductor temperature (°C) at each time; the current between two times is the later sample's (zero-order
    hold, as thermal.simulate). Starts at the ambient unless `start_c` says otherwise."""
    t = ambient_c if start_c is None else start_c
    out = [t]
    for k in range(1, len(times)):
        t = step(p, t, currents[k], times[k] - times[k - 1], ambient_c)
        out.append(t)
    return out


def steady_state_c(p: WireThermalParams, current_a: float, ambient_c: float, ceiling_k: float = 1000.0) -> float | None:
    """Where the conductor settles at a constant current; None when heat beats cooling up to `ceiling_k` above the
    ambient (no steady state below it: the conductor would burn first)."""
    def net(t: float) -> float:
        return current_a**2 * resistance_per_m(p, t) - conductance_w_per_k_per_m(p, t, ambient_c) * (t - ambient_c)

    low, high = ambient_c, ambient_c + ceiling_k
    if net(high) > 0:
        return None
    for _ in range(80):
        mid = (low + high) / 2
        low, high = (mid, high) if net(mid) > 0 else (low, mid)
    return (low + high) / 2


def ampacity_a(p: WireThermalParams, ambient_c: float) -> float:
    """A: the continuous current that holds the conductor exactly at its insulation limit in this ambient,
    I = √(G'(T_lim)·(T_lim − T_a)/R'(T_lim)). 0 when the ambient is already at the limit."""
    limit = p.insulation_limit_c
    if ambient_c >= limit:
        return 0.0
    return math.sqrt(conductance_w_per_k_per_m(p, limit, ambient_c) * (limit - ambient_c) / resistance_per_m(p, limit))


def check_profile(p: WireThermalParams, times: Sequence[float], currents: Sequence[float], ambient_c: float,
                  start_c: float | None = None) -> WireHeatVerdict:
    """Run the profile and judge it against the insulation rating."""
    temps = simulate(p, times, currents, ambient_c, start_c)
    peak_index = max(range(len(temps)), key=temps.__getitem__)
    limit = p.insulation_limit_c
    over = [k for k, t in enumerate(temps) if t >= limit]
    time_over = sum(times[k] - times[k - 1] for k in range(1, len(times)) if temps[k] >= limit)
    return WireHeatVerdict(
        name=p.name,
        passed=not over,
        peak_c=temps[peak_index],
        peak_at_s=times[peak_index],
        limit_c=limit,
        margin_k=limit - temps[peak_index],
        first_over_at_s=times[over[0]] if over else None,
        time_over_s=time_over,
        ambient_c=ambient_c,
    )
