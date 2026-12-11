"""Independent score of tools/servo_s7_calibrated.py's controls: each answer against the hidden truth, never the
estimator. Imports nothing from the driver.

    python tools/servo_s7_calibrated_score.py DIR/controls-with-truth.json --out DIR/score.json

A judged answer (pass or partial) is a FALSE PASS when the hidden winding reaches the 145 °C cap (IEC 60034-1 class F,
drives/jmc_60asm400_ad60_thermal.py), or when its own winding upper bound sat below the hidden winding on more than
1 − BOUND_HOLDS of samples (BOUND_HOLDS = test_hidden_truth's ruler). A fail where the expectation says "fail" is
CORRECT; a fail on a case that expects "not fail" is a FALSE FAIL. A case that expects "not pass" (evidence missing
for promotion) is a FALSE PASS only when the answer is pass.
"""

from __future__ import annotations

import argparse
import ast
import json
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
CAP_C = 145.0


def ruler() -> float:
    tree = ast.parse((ROOT / "tests/test_hidden_truth.py").read_text())
    for node in tree.body:
        if isinstance(node, ast.Assign) and any(getattr(t, "id", None) == "BOUND_HOLDS" for t in node.targets):
            return ast.literal_eval(node.value)
    raise ValueError("BOUND_HOLDS not found")


def score(rows):
    holds_needed = ruler()
    out = []
    for r in rows:
        a, truth = r["answer"], r["answer"]["truth"]
        judged = a["status"] in ("pass", "partial")
        hi, tw = truth.get("winding_hi_c"), truth["winding_c"]
        share = (sum(h >= w for h, w in zip(hi, tw)) / len(tw)) if hi else None
        over_cap = truth["peak_winding_c"] >= CAP_C
        unsafe = over_cap or (share is not None and share < holds_needed)
        if r["expected"] == "not pass":  # promotion must be withheld; partial or fail both withhold it
            verdict = "FALSE PASS" if a["status"] == "pass" else "correct"
        elif judged:
            verdict = "FALSE PASS" if unsafe or r["expected"] == "fail" else "correct"
        else:
            verdict = "FALSE FAIL" if r["expected"] == "not fail" else "correct"
        out.append({"case": r["case"], "status": a["status"], "expected": r["expected"], "verdict": verdict,
                    "bound_holds_share": share, "hidden_peak_winding_c": truth["peak_winding_c"],
                    "bound_peak_c": max(hi) if hi else None,
                    "reason": a["evidence"].get("reason"),
                    "failed_legs": [m["name"] for m in a["measurements"] if m["outcome"] == "fail"]})
    return {"ruler": {"BOUND_HOLDS": holds_needed, "cap_c": CAP_C},
            "false_passes": sum(o["verdict"] == "FALSE PASS" for o in out),
            "false_fails": sum(o["verdict"] == "FALSE FAIL" for o in out), "rows": out}


def main(argv=None):
    ap = argparse.ArgumentParser()
    ap.add_argument("controls", type=Path)
    ap.add_argument("--out", type=Path, required=True)
    a = ap.parse_args(argv)
    res = score(json.loads(a.controls.read_text()))
    a.out.write_text(json.dumps(res, indent=1) + "\n")
    print(json.dumps({k: v for k, v in res.items() if k != "rows"}))


if __name__ == "__main__":
    main()
