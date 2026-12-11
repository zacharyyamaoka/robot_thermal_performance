"""Servo M2 ("Calibrated") on CAN 16, the thermal half: identify the drive's thermal network from simulated heating and
cooldown records with the stock fit (robot_thermal_performance.fit), and report what it learns over the catalog prior.

    python tools/servo_m2_can16_thermal_id.py run --out docs/evidence/servo-m2-can16-thermal-id-2026-12-10

WHAT THIS IS (2026-12-10). Simulation evidence only; nothing here is a physical calibration and no gate is judged:
- The unit is ``can16-bench-rotor``'s drive as Servo M4 records it (tools/servo_m4_can16.py): a JMC 60ASM400 + AD60 10:1
  on a moteus r4.11, prior ``drives/jmc_60asm400_ad60_thermal.py`` (the catalog prior Servo M4 still judges with).
- The plants are HIDDEN and independent of the fit: each seed draws every free parameter log-normally from the prior's own
  stated spread (a prior-consistent plant, not test_hidden_truth's hand-picked TRUTH) and an ambient in 18-28 °C. They are
  integrated by THIS file's own RK4 of the ThermalParams equations at 0.1 s, not by thermal.simulate (Euler) that the fit
  uses, so an integrator error in the library cannot be shared by plant and fit.
- Training records: E1's heating and cooldown protocol (docs/EXPERIMENTS.md, sim.e1_current) at 1 Hz. The heat current
  starts at E1's 0.8 x 20 A and drops by 2 A whenever the BOARD READING passes 55 °C in the first 5 min of heat (E1's own
  operator rule, applied to what an operator sees, never to the hidden truth). Bursts at the rule's 22.77 A peak.
- Two channel sets, both available on CAN 16 without a hardware change:
  ``board_only``: the r4.11 board thermistor (whole degrees after 0.3 °C noise, sim.board_reading) and the logged phase
  current; this is what CAN 16 logs today. ``board_plus_resistance``: plus E1's voltage-FOC resistance checks, a
  winding temperature every 60 s with 2.5 °C noise (1 % of R). CAN 16 has no motor thermistor.
- Held-out records the fit never sees: ``heat_cool_12a`` (20 min at 12 A, the r4.11's uncooled continuous, then 25 min
  cooling) and ``s7_burst_duty`` (22.77 A for 5 s every 60 s for 30 min, the BurstRule's own limits). Each is predicted by
  the prior and by the posterior two ways: open loop from the record's first board reading, and through the observer fed
  board readings only (CAN 16 in service has no winding sensor). Errors are against the hidden truth.
- Reported, never gated: no tolerance here is invented. ``identified`` is FitResult's own convention (posterior log sd
  under half the prior's). The torque constant is not touched: Servo M2's sim2real lane fits the board's torque scale (T6);
  this fit reads the logged CURRENT, so a current-sense gain error is a separate, unmodelled risk.

WHY a separate file from the Servo M4 tools: M4 is an active peer lane (tools/servo_m4_*); this one never imports it.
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

from robot_thermal_performance import observer as ob  # noqa: E402
from robot_thermal_performance import sim  # noqa: E402
from robot_thermal_performance import thermal as th  # noqa: E402
from robot_thermal_performance.drives.jmc_60asm400_ad60 import rule as RULE  # noqa: E402
from robot_thermal_performance.drives.jmc_60asm400_ad60_thermal import thermal as PRIOR  # noqa: E402
from robot_thermal_performance.fit import fit, predict_board_and_winding  # noqa: E402
from robot_thermal_performance.thermal_params import POSITIVE  # noqa: E402

DEPLOYMENT = "can16-bench-rotor"
SEEDS = (0, 1, 2, 3, 4, 5, 6, 7)
FREE = POSITIVE  # every parameter the prior gives a spread
PLANT_DT_S = 0.1
SAMPLE_S = 1.0  # the log rate the fit and the observer see
AMBIENT_RANGE_C = (18.0, 28.0)  # a bench room; the fit is told nothing about it (ambient prior = first board reading)
# SOURCE: docs/EXPERIMENTS.md E1 "start the heat step at 0.8 x the continuous current" (JMC 60ASM400 20 A amplitude)
E1_HEAT_START_A = 0.8 * 20.0
E1_HEAT_STEP_DOWN_A = 2.0  # E1: "lower it if the board passes 55 °C in the first 5 min"
E1_BOARD_LOWER_C = 55.0  # SOURCE: the same E1 sentence
E1_ABORT_BOARD_C = 60.0  # SOURCE: docs/EXPERIMENTS.md E1 abort "board ≥ 60 °C (where moteus starts its own derate)"
E1_ABORT_WINDING_C = 90.0  # SOURCE: the same list, "winding by resistance ≥ 90 °C"
BURST_A = RULE.peak_current_a  # SOURCE: drives/jmc_60asm400_ad60.py (AD60 18 N.m over kt)
CONTINUOUS_A = RULE.continuous_current_a  # SOURCE: the r4.11's 12 A uncooled continuous (the same record)
BOARD_NOISE_SD_C = 0.3  # sim.board_reading's default: the r4.11 reports whole degrees
WINDING_NOISE_SD_C = 2.5  # docs/EXPERIMENTS.md: 1 % of resistance is 2.5 °C
CHANNELS = ("board_only", "board_plus_resistance")


# ---- the hidden plant: its own RK4 of the ThermalParams equations ---------------------------------------------
def _deriv(p, x, i_a):
    tw, th_, tb, ta = x
    p_cu = 1.5 * p.phase_resistance_ohm * (1.0 + p.copper_alpha_per_k * (tw - p.resistance_ref_c)) * i_a * i_a
    p_b = p.board_loss_w_per_a2 * i_a * i_a + p.board_idle_w
    q_wh = p.winding_to_housing_w_per_k * (tw - th_)
    q_bh = p.board_to_housing_w_per_k * (tb - th_)
    return (
        (p_cu - q_wh) / p.winding_heat_capacity_j_per_k,
        (q_wh - p.housing_to_ambient_w_per_k * (th_ - ta) + q_bh) / p.housing_heat_capacity_j_per_k,
        (p_b - p.board_to_ambient_w_per_k * (tb - ta) - q_bh) / p.board_heat_capacity_j_per_k,
        0.0,
    )


def _rk4(p, x, i_a, h):
    k1 = _deriv(p, x, i_a)
    k2 = _deriv(p, [a + 0.5 * h * b for a, b in zip(x, k1)], i_a)
    k3 = _deriv(p, [a + 0.5 * h * b for a, b in zip(x, k2)], i_a)
    k4 = _deriv(p, [a + h * b for a, b in zip(x, k3)], i_a)
    return [a + h / 6.0 * (b1 + 2 * b2 + 2 * b3 + b4) for a, b1, b2, b3, b4 in zip(x, k1, k2, k3, k4)]


def plant_run(p, ambient_c, current_fn, duration_s):
    """(times, currents, states) at PLANT_DT_S from rest at zero current. Rest is found by integrating 6 h at zero
    current from ambient (no library steady-state solve)."""
    x = [ambient_c] * 4
    for _ in range(int(6 * 3600 / 10.0)):
        x = _rk4(p, x, 0.0, 10.0)
    n = int(round(duration_s / PLANT_DT_S))
    times = [k * PLANT_DT_S for k in range(n + 1)]
    currents = [current_fn(t) for t in times]
    xs = [x]
    for k in range(1, n + 1):
        # the current over (t[k-1], t[k]] is the one commanded at t[k-1] (what the drive actually held)
        x = _rk4(p, x, currents[k - 1], PLANT_DT_S)
        xs.append(x)
    return times, currents, xs


def draw_plant(seed):
    """Every FREE parameter log-normally from the prior's own spread, ambient uniform: hidden from the fit."""
    rng = random.Random(10_000 + seed)
    changes = {n: getattr(PRIOR, n) * math.exp(rng.gauss(0.0, PRIOR.log_sd(n))) for n in FREE}
    return replace(PRIOR, name=f"hidden plant seed {seed}", **changes), rng.uniform(*AMBIENT_RANGE_C)


# ---- what the rig logs -------------------------------------------------------------------------------------
def log(times, currents, xs, rng, checks=()):
    """1 Hz log: the RMS current over each second ending at the sample (heat is I²), the board reading, and a
    resistance-derived winding temperature at each check time."""
    step = int(round(SAMPLE_S / PLANT_DT_S))
    ft = times[::step]
    fi = [abs(currents[0])] + [math.sqrt(sum(c * c for c in currents[k - step:k]) / step)
                               for k in range(step, len(currents), step)]
    fi = fi[: len(ft)]
    fb = [sim.board_reading(x[th.B], rng, BOARD_NOISE_SD_C) for x in xs[::step]]
    wind = [(t, xs[round(t / PLANT_DT_S)][th.W] + rng.gauss(0.0, WINDING_NOISE_SD_C)) for t in checks]
    return dict(times=ft, currents=fi, board=fb, winding=wind, truth=xs[::step])


def _abort_time(rec):
    """The first sample at which E1's abort fires on what the operator sees: a board reading at or over 60 °C, or a
    resistance-derived winding reading at or over 90 °C (docs/EXPERIMENTS.md, "Abort (stop current, log why)")."""
    hits = [t for t, b in zip(rec["times"], rec["board"]) if b >= E1_ABORT_BOARD_C]
    hits += [t for t, w in rec["winding"] if w >= E1_ABORT_WINDING_C]
    return min(hits) if hits else None


def e1_record(p, ambient_c, rng, check_pause_s=0.0):
    """E1 on the hidden plant: the heat current lowered on the board READING per E1's operator rule, and E1's abort
    (current off from the first reading over a limit, the log and resistance checks carrying on through the cooling).
    `check_pause_s` > 0 pauses the current for that long before each resistance check, as E1 does ("pause the d
    current ~1.5 s for each"); 0 (the default) keeps the M2 evidence's record unchanged.

    WHY the abort (2026-12-10): a first run without it let seed 7 (board loss 10x the prior) burst its board to 68.9 °C,
    a record no real E1 would hand over."""
    heat_a = E1_HEAT_START_A
    while True:
        current_fn, duration, checks = sim.e1_current(heat_a=heat_a, burst_a=BURST_A)
        if check_pause_s > 0:
            unpaused = current_fn

            def current_fn(t, unpaused=unpaused, checks=tuple(checks)):
                return 0.0 if any(c - check_pause_s <= t < c for c in checks) else unpaused(t)

        times, currents, xs = plant_run(p, ambient_c, current_fn, duration)
        sub_seed = rng.random()
        rec = log(times, currents, xs, random.Random(sub_seed), checks)
        early = [b for t, b in zip(rec["times"], rec["board"]) if 120.0 <= t < 420.0]
        if max(early) <= E1_BOARD_LOWER_C or heat_a <= E1_HEAT_STEP_DOWN_A:
            abort_s = _abort_time(rec)
            if abort_s is not None:
                planned = current_fn

                def current_fn(t, planned=planned, abort_s=abort_s):
                    return 0.0 if t >= abort_s else planned(t)

                times, currents, xs = plant_run(p, ambient_c, current_fn, duration)
                # the same noise draws, so every reading up to the abort is the one that triggered it
                rec = log(times, currents, xs, random.Random(sub_seed), checks)
            rec.update(heat_a=heat_a, aborted_at_s=abort_s,
                       current_after_abort_max_a=(max(c for t, c in zip(times, currents) if t > abort_s)
                                                  if abort_s is not None else None),
                       board_max_true_c=max(x[th.B] for x in xs), winding_max_true_c=max(x[th.W] for x in xs))
            return rec
        heat_a -= E1_HEAT_STEP_DOWN_A


def held_out_profiles():
    def heat_cool(t):
        return CONTINUOUS_A if 60.0 <= t < 60.0 + 1200.0 else 0.0

    def s7(t):
        return BURST_A if t >= 30.0 and (t - 30.0) % RULE.period_s < RULE.burst_s else 0.0

    return {"heat_cool_12a": (heat_cool, 60.0 + 1200.0 + 1500.0), "s7_burst_duty": (s7, 30.0 + 1800.0)}


# ---- scoring a parameter set on a held-out record --------------------------------------------------------------
def _stats(errs):
    return dict(rms_c=math.sqrt(sum(e * e for e in errs) / len(errs)), max_abs_c=max(abs(e) for e in errs))


def score_held_out(params, rec):
    truth = rec["truth"]
    # open loop: ambient from the first board reading minus this model's own idle rise (observable only)
    rise = th.steady_state(params, rec["currents"][0], 0.0)
    amb = rec["board"][0] - rise[th.B]
    xs = predict_board_and_winding(params, amb, rec["times"], rec["currents"])
    open_loop = dict(
        winding_vs_truth=_stats([x[th.W] - t[th.W] for x, t in zip(xs, truth)]),
        board_vs_reading=_stats([x[th.B] - b for x, b in zip(xs, rec["board"])]),
        peak_winding_error_c=max(x[th.W] for x in xs) - max(t[th.W] for t in truth),
    )
    hot = params.hot(ob.DEFAULT.hot_k_sd)
    s = ob.start(params, rec["times"][0], rec["board"][0], rec["currents"][0])
    errs, hi_ok, hi_margin = [], 0, []
    for k in range(1, len(rec["times"])):
        s = ob.update(params, hot, s, rec["times"][k], rec["currents"][k], board_c=rec["board"][k])
        e = ob.estimate(params, hot, s)
        tw = truth[k][th.W]
        errs.append(e.winding_c - tw)
        hi_ok += e.winding_hi_c >= tw
        hi_margin.append(e.winding_hi_c - tw)
    observer = dict(winding_vs_truth=_stats(errs), hi_bound_holds_share=hi_ok / len(errs),
                    hi_bound_mean_margin_c=sum(hi_margin) / len(hi_margin))
    return dict(open_loop=open_loop, observer_board_only=observer)


# ---- one plant ------------------------------------------------------------------------------------------------
def run_seed(seed):
    plant, ambient = draw_plant(seed)
    rng = random.Random(seed)
    e1 = e1_record(plant, ambient, rng)
    held = {}
    for name, (fn, dur) in held_out_profiles().items():
        times, currents, xs = plant_run(plant, ambient, fn, dur)
        held[name] = log(times, currents, xs, random.Random(rng.random()))
    out = dict(seed=seed, ambient_true_c=ambient,
               e1=dict(heat_a=e1["heat_a"], burst_a=BURST_A, aborted_at_s=e1["aborted_at_s"],
                       current_after_abort_max_a=e1["current_after_abort_max_a"], duration_s=e1["times"][-1],
                       resistance_checks=len(e1["winding"]), board_max_true_c=e1["board_max_true_c"],
                       winding_max_true_c=e1["winding_max_true_c"],
                       board_max_reading_c=max(e1["board"])),
               held_out={}, fits={})
    for name, rec in held.items():
        out["held_out"][name] = dict(duration_s=rec["times"][-1],
                                     winding_max_true_c=max(x[th.W] for x in rec["truth"]),
                                     board_max_true_c=max(x[th.B] for x in rec["truth"]),
                                     prior=score_held_out(PRIOR, rec))
    for ch in CHANNELS:
        wind = e1["winding"] if ch == "board_plus_resistance" else ()
        f = fit(PRIOR, e1["times"], e1["currents"], e1["board"], winding=wind, free=FREE)
        ident = f.identified()
        params = {}
        for n, prior_sd, post_sd in f.spread:
            pv, tv, fv = getattr(PRIOR, n), getattr(plant, n), getattr(f.params, n)
            params[n] = dict(prior=pv, truth=tv, posterior=fv,
                             prior_log_error=math.log(pv / tv), posterior_log_error=math.log(fv / tv),
                             prior_log_sd=prior_sd, posterior_log_sd=post_sd, sd_ratio=post_sd / prior_sd,
                             identified=ident[n],
                             truth_within_2_posterior_sd=abs(math.log(fv / tv)) <= 2 * post_sd)
        derived = {}
        for d in ("winding_time_constant_s", "housing_time_constant_s", "board_time_constant_s"):
            derived[d] = dict(prior=getattr(PRIOR, d), truth=getattr(plant, d), posterior=getattr(f.params, d))
        out["fits"][ch] = dict(
            iterations=f.iterations, board_rms_c=f.board_rms_c, winding_rms_c=f.winding_rms_c,
            ambient_fit_c=f.ambient_c, params=params, derived=derived,
            held_out={name: score_held_out(f.params, rec) for name, rec in held.items()},
            posterior=f.params.as_dict() | {"prior_log_sd": dict(f.params.prior_log_sd)},
        )
    return out


def summarize(runs):
    """Per channel: how many seeds each parameter was identified on and how much closer the posterior sits, and the
    held-out prior → posterior errors (medians and worst over seeds)."""
    def med(v):
        v = sorted(v)
        return v[len(v) // 2] if len(v) % 2 else 0.5 * (v[len(v) // 2 - 1] + v[len(v) // 2])

    out = {}
    for ch in CHANNELS:
        per = {}
        for n in FREE:
            rows = [r["fits"][ch]["params"][n] for r in runs]
            per[n] = dict(identified_seeds=sum(r["identified"] for r in rows), seeds=len(rows),
                          median_sd_ratio=med([r["sd_ratio"] for r in rows]),
                          median_abs_log_error_prior=med([abs(r["prior_log_error"]) for r in rows]),
                          median_abs_log_error_posterior=med([abs(r["posterior_log_error"]) for r in rows]),
                          truth_within_2_posterior_sd_seeds=sum(r["truth_within_2_posterior_sd"] for r in rows))
        held = {}
        for name in runs[0]["held_out"]:
            entry = {}
            for path in (("open_loop", "winding_vs_truth", "rms_c"), ("open_loop", "winding_vs_truth", "max_abs_c"),
                         ("open_loop", "board_vs_reading", "rms_c"),
                         ("observer_board_only", "winding_vs_truth", "rms_c"),
                         ("observer_board_only", "winding_vs_truth", "max_abs_c"),
                         ("observer_board_only", "hi_bound_holds_share"),
                         ("observer_board_only", "hi_bound_mean_margin_c")):
                def get(d):
                    for k in path:
                        d = d[k]
                    return d
                pri = [get(r["held_out"][name]["prior"]) for r in runs]
                post = [get(r["fits"][ch]["held_out"][name]) for r in runs]
                key = ".".join(path)
                entry[key] = dict(prior_median=med(pri), posterior_median=med(post), prior_worst=max(pri),
                                  posterior_worst=max(post), prior_min=min(pri), posterior_min=min(post),
                                  posterior_lower_seeds=sum(b < a for a, b in zip(pri, post)))
            held[name] = entry
        out[ch] = dict(params=per, held_out=held)
    return out


def _round(o, sig=6):
    if isinstance(o, float):
        return o if not math.isfinite(o) or o == 0 else float(f"{o:.{sig}g}")
    if isinstance(o, dict):
        return {k: _round(v, sig) for k, v in o.items()}
    if isinstance(o, (list, tuple)):
        return [_round(v, sig) for v in o]
    return o


def evidence(seeds=SEEDS, cache=None):
    """`cache`: a directory of finished seeds (seed-N.json), so a stopped run resumes instead of starting over."""
    runs = []
    for s in seeds:
        f = cache / f"seed-{s}.json" if cache else None
        if f and f.exists():
            runs.append(json.loads(f.read_text()))
        else:
            r = _round(run_seed(s))
            if f:
                f.parent.mkdir(parents=True, exist_ok=True)
                f.write_text(json.dumps(r, sort_keys=True))
            runs.append(r)
        print(f"seed {s} done", file=sys.stderr, flush=True)
    return _round(dict(
        deployment=DEPLOYMENT, milestone="Servo M2 (Calibrated): thermal identification, SIMULATION ONLY",
        prior=PRIOR.name, prior_file="src/robot_thermal_performance/drives/jmc_60asm400_ad60_thermal.py",
        method="robot_thermal_performance.fit.fit (MAP Levenberg-Marquardt, log-space priors), free = " + ", ".join(FREE),
        plant="independent per seed: log-normal draw from the prior's own sd, ambient U(18, 28) °C, RK4 at 0.1 s",
        channels=dict(board_only="r4.11 board thermistor, whole °C after 0.3 °C noise, 1 Hz; logged phase current",
                      board_plus_resistance="+ E1 resistance checks: winding °C every 60 s, 2.5 °C noise"),
        held_out_observer="ob.update with board readings only (CAN 16 has no winding sensor in service)",
        not_judged=["physical fidelity: a simulation cannot say whether CAN 16's real network looks like this plant",
                    "model-form error: the plant shares the 3-node structure the fit assumes",
                    "current-sense gain (torque scale is Servo M2's T6 in sim2real; this fit trusts the logged current)",
                    "whether CAN 16's r4.11 is mounted like the arm's (board_to_housing is a wide prior)"],
        seeds=list(seeds), summary=summarize(runs), runs=runs))


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    sub = ap.add_subparsers(dest="cmd", required=True)
    r = sub.add_parser("run")
    r.add_argument("--out", type=Path, required=True)
    r.add_argument("--seeds", default=",".join(map(str, SEEDS)))
    r.add_argument("--cache", type=Path, default=None, help="per-seed results to resume from (scratch, not evidence)")
    a = ap.parse_args(argv)
    seeds = tuple(int(s) for s in a.seeds.split(","))
    ev = evidence(seeds, cache=a.cache)
    a.out.mkdir(parents=True, exist_ok=True)
    (a.out / "thermal-id.json").write_text(json.dumps(ev, indent=1, sort_keys=True) + "\n")
    print(json.dumps(ev["summary"], indent=1, sort_keys=True))


if __name__ == "__main__":
    main()
