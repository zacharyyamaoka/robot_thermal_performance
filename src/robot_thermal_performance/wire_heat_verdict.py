"""WireHeatVerdict: did a current profile keep a conductor under its insulation rating, and by how much."""

from __future__ import annotations

from dataclasses import dataclass


@dataclass(frozen=True, kw_only=True)
class WireHeatVerdict:
    name: str
    passed: bool  # True: the conductor stayed below insulation_limit_c the whole profile
    peak_c: float  # °C: the hottest the conductor got
    peak_at_s: float  # s: when
    limit_c: float  # °C: the insulation's rating
    margin_k: float  # K: limit − peak (negative: over)
    first_over_at_s: float | None  # s: when it first reached the limit; None when it never did
    time_over_s: float  # s: how long it spent at or above the limit
    ambient_c: float  # °C
