"""WireThermalParams: one insulated conductor's heating, per metre, against the free air around it.

    C'·dT/dt = I²·R'(T) − G'(T)·(T − T_a)                      the conductor node, per metre of wire
    R'(T)    = R'₂₀·(1 + α·(T − 20 °C))                          copper's resistance rise (NBS Handbook 100)
    C'       = ρ·c_p·A                                           the copper alone (insulation left out: heats faster)
    1/G'     = (R'_ins + 1/(π·D·(h_c + h_r)))/f²                 insulation in series with the surface
    R'_ins   = ρ_T·ln(D/d)/(2π)                                  a cylindrical shell (IEC 60287-2-1 Table 1's ρ_T)
    h_c      = Churchill–Chu natural convection on a horizontal cylinder of diameter D
    h_r      = ε·σ·(T_s + T_a)(T_s² + T_a²)                      linearised radiation to the surroundings
    f        = the bundling derate (NFPA 70 Table 310.15(C)(1)): ampacity ∝ √G', so a factor f on ampacity is f²
               on the conductance

First order in the conductor's temperature: τ = C'/G' is its time constant, and G' itself grows with the rise
(convection and radiation strengthen), so τ is quoted at a temperature (`wire_thermal.time_constant_s`).
"""

from __future__ import annotations

from dataclasses import dataclass, fields
from typing import Any


@dataclass(frozen=True, kw_only=True)
class WireThermalParams:
    name: str
    resistance_per_m_ohm: float  # R'₂₀: one conductor's Ω/m at resistance_ref_c
    heat_capacity_j_per_k_per_m: float  # C'
    conductor_diameter_m: float  # d
    insulated_diameter_m: float  # D
    insulation_resistivity_k_m_per_w: float  # ρ_T
    insulation_limit_c: float  # °C: the insulation's continuous rating, from the wire's datasheet
    emissivity: float = 0.9  # ε of the surface (robot_models' Cable cites why 0.9)
    bundling_factor: float = 1.0  # f
    resistance_ref_c: float = 20.0
    copper_alpha_per_k: float = 0.00393  # α of annealed copper at 20 °C (NBS Handbook 100)
    source: str = ""

    def __post_init__(self) -> None:
        for name in ("resistance_per_m_ohm", "heat_capacity_j_per_k_per_m", "conductor_diameter_m",
                     "insulation_resistivity_k_m_per_w"):
            if not getattr(self, name) > 0:
                raise ValueError(f"{self.name}: {name} must be > 0")
        if not self.insulated_diameter_m >= self.conductor_diameter_m:
            raise ValueError(f"{self.name}: the insulated diameter is smaller than the conductor's")
        if not 0.0 < self.emissivity <= 1.0:
            raise ValueError(f"{self.name}: emissivity is in (0, 1]")
        if not 0.0 < self.bundling_factor <= 1.0:
            raise ValueError(f"{self.name}: bundling_factor is in (0, 1]")

    @classmethod
    def from_cable(cls, cable: Any) -> WireThermalParams:
        """From a robot_models `Cable` (read by attribute, so this module imports nothing): one of its conductors,
        with the cable's own bundling derate."""
        return cls(
            name=cable.name,
            resistance_per_m_ohm=cable.resistance_per_metre(20.0),
            heat_capacity_j_per_k_per_m=cable.heat_capacity_per_metre,
            conductor_diameter_m=cable.conductor_diameter,
            insulated_diameter_m=cable.insulated_diameter,
            insulation_resistivity_k_m_per_w=cable.insulation_resistivity,
            insulation_limit_c=cable.insulation_temperature_rating,
            emissivity=cable.surface_emissivity,
            bundling_factor=cable.bundling_factor(),
            copper_alpha_per_k=cable.temperature_coefficient,
            source=f"robot_models Cable {cable.name!r} ({cable.kind})",
        )

    def as_dict(self) -> dict[str, float | str]:
        return {f.name: getattr(self, f.name) for f in fields(self)}
