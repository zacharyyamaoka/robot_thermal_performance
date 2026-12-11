"""Experiment: does a parameter-uncertainty ENSEMBLE give a winding upper bound that holds where the observer's one-sided
hot model does not? Board-only, catalog prior: CAN 16 today, before any E1 fit.

    python tools/winding_bound_ensemble.py run --out docs/evidence/winding-bound-ensemble-2026-12-10

THE ISSUE (docs/evidence/servo-m2-can16-thermal-id-2026-12-10): on plants drawn from the catalog prior's own spread,
`observer.estimate(...).winding_hi_c` (the hot model, every parameter 1 prior sd pessimistic) sat below the true winding
for up to 95 % of a held-out run. The repo's ruler, tests/test_hidden_truth.py BOUND_HOLDS, asks for ≥ 99 %.

THE METHOD, fixed before any evaluation run (2026-12-10) and not tuned afterwards:
- Draw K = 99 parameter sets from the prior's stated log-normal spread (draw seeds 900000 + k, disjoint from every plant
  seed). WHY 99: if the plant comes from the same distribution as the members and the winding's rise orders the plants,
  the chance that the plant lies above all K members is 1 / (K + 1) = 1 %, the ruler's own allowance. K is set by the
  ruler, not by the data.
- Each member runs the stock observer (`ob.start` / `ob.update`, unchanged) on what the deployment observes: the board
  reading (whole °C) and the logged current. No winding measurement in service.
- The bound at each sample is max over members of (member's winding mean + 2 × member's winding sd). No member is
  weighted, dropped or scaled.
- Informed only by deployment-observable signals and the prior's stated parameter uncertainty; never by the truth.

THE EVALUATION:
- 16 FRESH plants, seeds 100-115 of tools/servo_m2_can16_thermal_id.draw_plant. Seeds 0-7 were the M2 evidence's
  plants; here they are used for nothing but a timing smoke run.
- Both held-out duties of that tool: `heat_cool_12a` and `s7_burst_duty`, at 1 Hz. The share is scored on every 1 Hz
  sample (test_hidden_truth scores every 5 s).
- The ruler: BOUND_HOLDS = 0.99 per run, imported from tests/test_hidden_truth.py, never restated.
- The baseline on the same plants and samples is the stock `winding_hi_c` with the prior's own hot model.
- The width cost is (bound − true winding): mean and max per run, for the ensemble and for the baseline, beside the
  run's true winding rise.

STOP RULE: if the ensemble misses the ruler on any fresh run, the method FAILS. That is reported, never tuned
(no other K, quantile, margin or member weighting is tried on these plants).

Not covered: plants outside the prior's spread (model-form error, a wrong R₀), time-to-limit (observer.py is another
lane's), the posterior case (after an E1 fit), and firmware derate during the held-out runs.
"""

from __future__ import annotations

import argparse
import importlib.util
import json
import math
import random
import sys
import time
from dataclasses import replace
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "src"))
sys.path.insert(0, str(ROOT / "tools"))

import servo_m2_can16_thermal_id as m2  # noqa: E402
from robot_thermal_performance import observer as ob  # noqa: E402
from robot_thermal_performance import thermal as th  # noqa: E402
from robot_thermal_performance.drives.jmc_60asm400_ad60_thermal import thermal as PRIOR  # noqa: E402


def _ruler() -> float:
    spec = importlib.util.spec_from_file_location("test_hidden_truth", ROOT / "tests/test_hidden_truth.py")
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod.BOUND_HOLDS


BOUND_HOLDS = _ruler()
K_MEMBERS = 99
MEMBER_SEED_BASE = 900_000
EVAL_SEEDS = tuple(range(100, 116))


def members(k: int = K_MEMBERS) -> list:
    out = []
    for i in range(k):
        rng = random.Random(MEMBER_SEED_BASE + i)
        changes = {n: getattr(PRIOR, n) * math.exp(rng.gauss(0.0, PRIOR.log_sd(n))) for n in m2.FREE}
        out.append(replace(PRIOR, name=f"member {i}", **changes))
    return out


def _filter_track(p, rec):
    """The member's filter winding mean + 2 sd at every sample after the first (board readings only)."""
    hot = p.hot(ob.DEFAULT.hot_k_sd)  # only feeds the member's own hot_c, which the ensemble bound does not read
    s = ob.start(p, rec["times"][0], rec["board"][0], rec["currents"][0])
    out = []
    for k in range(1, len(rec["times"])):
        s = ob.update(p, hot, s, rec["times"][k], rec["currents"][k], board_c=rec["board"][k])
        out.append(s.mean_c[th.W] + 2.0 * math.sqrt(max(s.cov[th.W][th.W], 0.0)))
    return out


def _baseline_track(rec):
    hot = PRIOR.hot(ob.DEFAULT.hot_k_sd)
    s = ob.start(PRIOR, rec["times"][0], rec["board"][0], rec["currents"][0])
    out = []
    for k in range(1, len(rec["times"])):
        s = ob.update(PRIOR, hot, s, rec["times"][k], rec["currents"][k], board_c=rec["board"][k])
        out.append(ob.estimate(PRIOR, hot, s).winding_hi_c)
    return out


def _score(bound, truth):
    margin = [b - t for b, t in zip(bound, truth)]
    holds = sum(m >= 0.0 for m in margin) / len(margin)
    return dict(holds_share=holds, meets_ruler=holds >= BOUND_HOLDS, mean_margin_c=sum(margin) / len(margin),
                max_margin_c=max(margin), worst_shortfall_c=min(0.0, min(margin)))


def run_plant(seed, ensemble):
    plant, ambient = m2.draw_plant(seed)
    rng = random.Random(seed)
    out = dict(seed=seed, ambient_true_c=ambient, runs={})
    for name, (fn, dur) in m2.held_out_profiles().items():
        times, currents, xs = m2.plant_run(plant, ambient, fn, dur)
        rec = m2.log(times, currents, xs, random.Random(rng.random()))
        truth = [x[th.W] for x in rec["truth"][1:]]
        t0 = time.perf_counter()
        tracks = [_filter_track(p, rec) for p in ensemble]
        ens = [max(col) for col in zip(*tracks)]
        ens_s = time.perf_counter() - t0
        base = _baseline_track(rec)
        out["runs"][name] = dict(
            samples=len(truth), winding_true_start_c=rec["truth"][0][th.W], winding_true_max_c=max(truth),
            true_rise_c=max(truth) - rec["truth"][0][th.W],
            ensemble=_score(ens, truth), baseline=_score(base, truth),
            ensemble_seconds_per_sample=ens_s / len(truth),
        )
    return out


def evidence(seeds=EVAL_SEEDS, cache=None):
    ensemble = members()
    plants = []
    for s in seeds:
        f = cache / f"plant-{s}.json" if cache else None
        if f and f.exists():
            plants.append(json.loads(f.read_text()))
        else:
            r = m2._round(run_plant(s, ensemble))
            if f:
                f.parent.mkdir(parents=True, exist_ok=True)
                f.write_text(json.dumps(r, sort_keys=True))
            plants.append(r)
        print(f"plant {s} done", file=sys.stderr, flush=True)
    rows = [(p["seed"], n, r) for p in plants for n, r in p["runs"].items()]
    summary = {}
    for method in ("ensemble", "baseline"):
        misses = [(s, n, r[method]["holds_share"]) for s, n, r in rows if not r[method]["meets_ruler"]]
        margins = sorted(r[method]["mean_margin_c"] for _, _, r in rows)
        summary[method] = dict(runs=len(rows), runs_meeting_ruler=len(rows) - len(misses), misses=misses,
                               min_holds_share=min(r[method]["holds_share"] for _, _, r in rows),
                               median_mean_margin_c=margins[len(margins) // 2] if len(margins) % 2 else
                               0.5 * (margins[len(margins) // 2 - 1] + margins[len(margins) // 2]),
                               worst_max_margin_c=max(r[method]["max_margin_c"] for _, _, r in rows),
                               worst_shortfall_c=min(r[method]["worst_shortfall_c"] for _, _, r in rows))
    verdict = "PASS" if not summary["ensemble"]["misses"] else "FAIL"
    return m2._round(dict(
        experiment="winding upper bound from a 99-member prior ensemble, board-only, catalog prior",
        ruler=dict(BOUND_HOLDS=BOUND_HOLDS, source="tests/test_hidden_truth.py"),
        k_members=K_MEMBERS, member_seeds=f"{MEMBER_SEED_BASE}..{MEMBER_SEED_BASE + K_MEMBERS - 1}",
        eval_seeds=list(seeds), verdict=verdict, summary=summary, plants=plants))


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
    (a.out / "winding-bound.json").write_text(json.dumps(ev, indent=1, sort_keys=True) + "\n")
    print(json.dumps(dict(verdict=ev["verdict"], summary=ev["summary"]), indent=1, sort_keys=True))


if __name__ == "__main__":
    main()
