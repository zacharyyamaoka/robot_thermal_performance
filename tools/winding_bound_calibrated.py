"""Experiment: do E1's resistance checks (calibration only) narrow the 99-member winding envelope in service, while
it still meets BOUND_HOLDS on NEW plants?

    python tools/winding_bound_calibrated.py run --out docs/evidence/winding-bound-calibrated-2026-12-10

WHAT IS OBSERVABLE WHEN (the split this experiment keeps):
- CALIBRATION, E1 on the bench (docs/EXPERIMENTS.md), rotor at rest. The board reading is whole °C at 1 Hz after
  0.3 °C noise, plus the logged current. A voltage-FOC resistance check runs every 60 s per E1's table, with the
  current PAUSED 1.5 s before each (E1: "pause the d current ~1.5 s"). Each check reads the winding with 2.5 °C noise
  (1 % of R, EXPERIMENTS.md). E1's step-down (board reading > 55 °C in the first 5 min of heat) and abort (board reading
  ≥ 60 °C or R-winding ≥ 90 °C) act on readings only.
- IN SERVICE: the board reading and the logged current, nothing else. No resistance check (the rotor moves and the duty
  cannot pause) and no truth.

PROTOCOL, fixed before the evaluation ran (2026-12-10) and not tuned afterwards:
- Arms. All three run the UNCHANGED estimator of tools/winding_bound_ensemble.py in service: max over 99 members of
  (member observer's winding mean + 2 sd), on board readings and current only. Only the member distribution differs.
  ``prior``: the catalog prior's members (winding_bound_ensemble.members()), with no calibration.
  ``calibrated_with_R``: the stock fit (robot_thermal_performance.fit, all 9 free) on the E1 record WITH its
  resistance checks. Member k is the posterior times exp(z_k × posterior log sd), with z_k the SAME standard-normal
  draws as prior member k (paired), and marginal posterior sds (FitResult keeps no covariance).
  ``calibrated_without_R``, the missing-check control: the same E1 record and fit with the checks withheld.
- New plants: seeds 200-215 of servo_m2_can16_thermal_id.draw_plant. These were never used before (0-7 were M2's,
  100-115 the ensemble experiment's). Each plant's service ambient is drawn independently of its E1 ambient
  (U(18, 28) °C, seed 50000 + plant).
- Held-out in-service duties: servo_m2_can16_thermal_id.held_out_profiles(), fixed functions of time
  (heat_cool_12a, s7_burst_duty). The duties never read the plant, so no hidden truth leaks into them.
- Ruler: BOUND_HOLDS imported from tests/test_hidden_truth.py, scored on every 1 Hz sample.
- Width: each arm's mean and max margin (bound − true winding) per run, and its ratio to the prior arm's on the same
  run (paired).
- Stop rule: an arm that misses the ruler on any run FAILS. That is reported and never tuned (no other K, quantile,
  inflation or covariance tried on these plants).

Not covered: the R₀ reference (the R-check's °C assumes the record's R₀ is exact), the vFOC check's own copper heating,
plants outside the prior's spread, time-to-limit (observer.py is another lane's), and firmware derate in service.
"""

from __future__ import annotations

import argparse
import json
import math
import random
import sys
from dataclasses import replace
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "src"))
sys.path.insert(0, str(ROOT / "tools"))

import servo_m2_can16_thermal_id as m2  # noqa: E402
import winding_bound_ensemble as wbe  # noqa: E402
from robot_thermal_performance import thermal as th  # noqa: E402
from robot_thermal_performance.drives.jmc_60asm400_ad60_thermal import thermal as PRIOR  # noqa: E402
from robot_thermal_performance.fit import fit  # noqa: E402

EVAL_SEEDS = tuple(range(200, 216))
SERVICE_AMBIENT_SEED_BASE = 50_000
SERVICE_NOISE_SEED_BASE = 70_000
CHECK_PAUSE_S = 1.5  # SOURCE: docs/EXPERIMENTS.md E1 "pause the d current ~1.5 s for each"
ARMS = ("prior", "calibrated_with_R", "calibrated_without_R")


def member_z(k: int = wbe.K_MEMBERS) -> list[list[float]]:
    """The standard-normal draws behind winding_bound_ensemble.members(): member i, parameter j (m2.FREE order).
    random.gauss(0, sd) is sd × the same z, so these reproduce those members exactly when scaled by the prior's sds."""
    out = []
    for i in range(k):
        rng = random.Random(wbe.MEMBER_SEED_BASE + i)
        out.append([rng.gauss(0.0, 1.0) for _ in m2.FREE])
    return out


def posterior_members(result, zs):
    sds = {n: post for n, _, post in result.spread}
    return [replace(result.params, name=f"posterior member {i}",
                    **{n: getattr(result.params, n) * math.exp(z[j] * sds[n]) for j, n in enumerate(m2.FREE)})
            for i, z in enumerate(zs)]


def run_plant(seed, prior_members, zs):
    plant, e1_ambient = m2.draw_plant(seed)
    e1 = m2.e1_record(plant, e1_ambient, random.Random(seed), check_pause_s=CHECK_PAUSE_S)
    fits = {
        "calibrated_with_R": fit(PRIOR, e1["times"], e1["currents"], e1["board"], winding=e1["winding"], free=m2.FREE),
        "calibrated_without_R": fit(PRIOR, e1["times"], e1["currents"], e1["board"], winding=(), free=m2.FREE),
    }
    ensembles = {"prior": prior_members, **{a: posterior_members(f, zs) for a, f in fits.items()}}
    service_ambient = random.Random(SERVICE_AMBIENT_SEED_BASE + seed).uniform(*m2.AMBIENT_RANGE_C)
    noise = random.Random(SERVICE_NOISE_SEED_BASE + seed)
    out = dict(seed=seed, e1_ambient_true_c=e1_ambient, service_ambient_true_c=service_ambient,
               e1=dict(heat_a=e1["heat_a"], aborted_at_s=e1["aborted_at_s"], resistance_checks=len(e1["winding"]),
                       board_max_reading_c=max(e1["board"]), winding_max_true_c=e1["winding_max_true_c"]),
               fits={a: dict(iterations=f.iterations, board_rms_c=f.board_rms_c, winding_rms_c=f.winding_rms_c,
                             spread={n: dict(prior_log_sd=pr, posterior_log_sd=po,
                                             posterior_log_error=math.log(getattr(f.params, n) / getattr(plant, n)))
                                     for n, pr, po in f.spread})
                     for a, f in fits.items()},
               runs={})
    for name, (fn, dur) in m2.held_out_profiles().items():
        times, currents, xs = m2.plant_run(plant, service_ambient, fn, dur)
        rec = m2.log(times, currents, xs, random.Random(noise.random()))  # board + current only, no checks
        truth = [x[th.W] for x in rec["truth"][1:]]
        run = dict(samples=len(truth), true_rise_c=max(truth) - rec["truth"][0][th.W])
        for arm, members in ensembles.items():
            tracks = [wbe._filter_track(p, rec) for p in members]
            run[arm] = wbe._score([max(col) for col in zip(*tracks)], truth)
        for arm in ARMS[1:]:
            run[arm]["mean_margin_ratio_to_prior"] = run[arm]["mean_margin_c"] / run["prior"]["mean_margin_c"]
            run[arm]["max_margin_ratio_to_prior"] = run[arm]["max_margin_c"] / run["prior"]["max_margin_c"]
        out["runs"][name] = run
    return out


def _median(v):
    v = sorted(v)
    n = len(v)
    return v[n // 2] if n % 2 else 0.5 * (v[n // 2 - 1] + v[n // 2])


def evidence(seeds=EVAL_SEEDS, cache=None):
    prior_members, zs = wbe.members(), member_z()
    assert all(math.isclose(getattr(p, n), getattr(PRIOR, n) * math.exp(z[j] * PRIOR.log_sd(n)), rel_tol=1e-12)
               for p, z in zip(prior_members, zs) for j, n in enumerate(m2.FREE)), "pairing broken"
    plants = []
    for s in seeds:
        f = cache / f"plant-{s}.json" if cache else None
        if f and f.exists():
            plants.append(json.loads(f.read_text()))
        else:
            r = m2._round(run_plant(s, prior_members, zs))
            if f:
                f.parent.mkdir(parents=True, exist_ok=True)
                f.write_text(json.dumps(r, sort_keys=True))
            plants.append(r)
        print(f"plant {s} done", file=sys.stderr, flush=True)
    rows = [(p["seed"], n, r) for p in plants for n, r in p["runs"].items()]
    summary = {}
    for arm in ARMS:
        misses = [(s, n, r[arm]["holds_share"]) for s, n, r in rows if not r[arm]["meets_ruler"]]
        entry = dict(runs=len(rows), runs_meeting_ruler=len(rows) - len(misses), misses=misses,
                     verdict="PASS" if not misses else "FAIL",
                     min_holds_share=min(r[arm]["holds_share"] for _, _, r in rows),
                     worst_shortfall_c=min(r[arm]["worst_shortfall_c"] for _, _, r in rows),
                     median_mean_margin_c=_median([r[arm]["mean_margin_c"] for _, _, r in rows]),
                     median_max_margin_c=_median([r[arm]["max_margin_c"] for _, _, r in rows]),
                     worst_max_margin_c=max(r[arm]["max_margin_c"] for _, _, r in rows))
        if arm != "prior":
            ratios = [r[arm]["mean_margin_ratio_to_prior"] for _, _, r in rows]
            entry.update(median_mean_margin_ratio_to_prior=_median(ratios), worst_mean_margin_ratio_to_prior=max(ratios),
                         best_mean_margin_ratio_to_prior=min(ratios),
                         median_max_margin_ratio_to_prior=_median([r[arm]["max_margin_ratio_to_prior"]
                                                                   for _, _, r in rows]))
        summary[arm] = entry
    return m2._round(dict(
        experiment="does E1's resistance check (calibration only) narrow the 99-member in-service winding envelope?",
        observable=dict(calibration="board 1 Hz whole °C, logged current, R-check every 60 s (1.5 s pause, 2.5 °C)",
                        in_service="board 1 Hz whole °C, logged current; no R-check, no truth"),
        ruler=dict(BOUND_HOLDS=wbe.BOUND_HOLDS, source="tests/test_hidden_truth.py"),
        k_members=wbe.K_MEMBERS, eval_seeds=list(seeds), arms=list(ARMS), summary=summary, plants=plants))


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    sub = ap.add_subparsers(dest="cmd", required=True)
    r = sub.add_parser("run")
    r.add_argument("--out", type=Path, required=True)
    r.add_argument("--seeds", default=",".join(map(str, EVAL_SEEDS)))
    r.add_argument("--cache", type=Path, default=None, help="per-plant results to resume from (scratch)")
    a = ap.parse_args(argv)
    ev = evidence(tuple(int(s) for s in a.seeds.split(",")), cache=a.cache)
    a.out.mkdir(parents=True, exist_ok=True)
    (a.out / "winding-bound-calibrated.json").write_text(json.dumps(ev, indent=1, sort_keys=True) + "\n")
    print(json.dumps(ev["summary"], indent=1, sort_keys=True))


if __name__ == "__main__":
    main()
