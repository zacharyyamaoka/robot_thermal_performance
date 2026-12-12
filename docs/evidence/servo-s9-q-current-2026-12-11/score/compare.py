"""S9 q_A vs proxy: reproduction diff, per-run table, controls tallies. Reads only files under the root + git."""
import json, math, subprocess, sys
from pathlib import Path

R = Path("/archive/datasets/bam_rig/servo_m2_review/can16-s9-recovery-mNR1vePr")
T = Path("/home/bam/bam_ws/src/core/robot_thermal_performance/.claude/worktrees/s9-q-current")
EV = "docs/evidence/servo-s9-calibrated-winding-2026-12-11"
CASES = ["nominal", "board_fault", "slipped_reference", "small_slip", "post_home_board_fault", "camera_absent",
         "hot_start_2s", "hot_start_300s", "warm_start_1200s"]


def committed(name):
    return json.loads(subprocess.run(["git", "-C", str(T), "show", f"25af9c7:{EV}/{name}"], check=True,
                                     capture_output=True).stdout)


def diff(a, b, path="", out=None):
    out = [] if out is None else out
    if isinstance(a, dict) and isinstance(b, dict):
        for k in sorted(set(a) | set(b)):
            if k not in a or k not in b:
                out.append((f"{path}.{k}", "only in " + ("new" if k in a else "committed")))
            else:
                diff(a[k], b[k], f"{path}.{k}", out)
    elif isinstance(a, list) and isinstance(b, list):
        if len(a) != len(b):
            out.append((path, f"length {len(a)} vs {len(b)}"))
        else:
            n = [i for i, (x, y) in enumerate(zip(a, b)) if x != y]
            if n and all(not isinstance(x, (dict, list)) for x in a):
                out.append((path, f"{len(n)} of {len(a)} elements differ (first at {n[0]}: {a[n[0]]!r} vs {b[n[0]]!r})"))
            else:
                for i in n:
                    diff(a[i], b[i], f"{path}[{i}]", out)
    elif a != b:
        out.append((path, f"{a!r} vs {b!r}"))
    return out


def rms(currents):
    return math.sqrt(sum(c * c for c in currents) / len(currents)) if currents else None


def main():
    report = {"reproduction": {}, "runs": [], "controls": {}}
    for case in CASES:
        p = R / "proxy" / f"run-{case}.json"
        if p.exists():
            d = diff(json.loads(p.read_text()), committed(f"run-{case}.json"))
            report["reproduction"][case] = {"identical": not d, "differences": [list(x) for x in d]}
    ctl = {ci: {r["case"]: r for r in json.loads((R / "score" / ci / "controls.json").read_text())}
           for ci in ("proxy", "q_a") if (R / "score" / ci / "controls.json").exists()}
    for ci in ctl:
        report["controls"][ci] = {k: v for k, v in json.loads((R / "score" / ci / "score.json").read_text()).items() if k != "rows"}
    old = {r["case"]: r for r in committed("controls.json")}
    for case in CASES:
        row = {"case": case}
        for ci in ("proxy", "q_a"):
            f = R / ci / f"run-{case}.json"
            if not f.exists():
                continue
            run = json.loads(f.read_text())
            rd = (run.get("run") or {}).get("readings") or {}
            cur = rd.get("current_a") or []
            c = (ctl.get(ci) or {}).get(case) or {}
            bvt = (c.get("truth") or {}).get("bound_vs_truth") or {}
            row[ci] = {"status": c.get("answer", {}).get("status", run["answer"]["status"]),
                       "current_source": (run.get("run") or {}).get("current_source"),
                       "sweep_rms_a": rms(cur), "peak_1s_rms_a": max(cur) if cur else None,
                       "samples": bvt.get("samples"), "samples_held": bvt.get("samples_held"),
                       "peak_bound_c": bvt.get("peak_bound_c"), "hidden_peak_c": bvt.get("peak_truth_c"),
                       "min_margin_c": bvt.get("min_margin_c")}
        ob = ((old.get(case) or {}).get("truth") or {}).get("bound_vs_truth") or {}
        row["committed_proxy_25af9c7"] = {"peak_bound_c": ob.get("peak_bound_c"), "hidden_peak_c": ob.get("peak_truth_c"),
                                          "min_margin_c": ob.get("min_margin_c")}
        report["runs"].append(row)
    report["coverage"] = {}
    for ci in ("proxy", "q_a"):
        f = R / "score" / ci / "s9-coverage.json"
        if f.exists():
            ev = json.loads(f.read_text())
            report["coverage"][ci] = {"verdict": ev["verdict"], "same_unit": ev["same_unit"],
                                      "calibrated": ev["summary"]["calibrated"],
                                      "per_run": {str(r.get("name", r.get("seed"))): r["calibrated"]
                                                  for r in ev["unit_runs"] + ev["plant_runs"]}}
    mc = R / "q_a" / "run-missing_current_channel.json"
    report["missing_current_channel"] = json.loads(mc.read_text()) if mc.exists() else None
    (R / "score" / "comparison.json").write_text(json.dumps(report, indent=1) + "\n")
    print(json.dumps(report, indent=1)[:6000])


if __name__ == "__main__":
    main()
