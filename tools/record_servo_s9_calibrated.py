"""Record S9 of can16-bench-rotor, its winding leg judged with the E1-calibrated ensemble (tools/servo_s9_calibrated.py),
through robot_skills' stock acceptance tree into the TWIN root: the ordinary versioned path (a stamped run + latest.json).

    ROBOT_ACCEPTANCE=~/.local/share/robot_acceptance_twin /home/bam/robot_skills/.venv/bin/python /home/bam/robot_thermal_performance/tools/record_servo_s9_calibrated.py --run RUN --receipt-out DIR

The same pattern as tools/record_servo_s7_calibrated.py. It is one S9-only partial run from a saved NOMINAL
firmware-twin run (the sweep takes ~15 min under driver_moteus's venv). The answer is re-derived from that run's own
channels in an isolated stdlib python, so the recorded status is the current judge's and never a stale field. Injected
and hot-start runs are refused: they live in the evidence folder with the hidden truth and the independent score.
"""

from __future__ import annotations

import argparse
import json
import os
import subprocess
import sys
import time
from pathlib import Path

HERE = Path(__file__).resolve().parent
DRIVER = HERE / "servo_s9_calibrated.py"
PY = "/usr/bin/python3"


class Bridge:
    acceptance_mode = "twin"

    def __init__(self, run: Path) -> None:
        self._t0 = time.monotonic()
        self.run = run

    def run_gate(self, gate_id: str) -> dict:
        out = subprocess.run([PY, "-I", str(DRIVER), "gate", gate_id.split(".")[-1], "--run", str(self.run)],
                             check=True, capture_output=True, text=True, timeout=900)
        return json.loads(out.stdout.strip().splitlines()[-1])

    # WHY refusals: S9's twin runs its own home, dwells and sweep; robot_skills drives nothing here
    def home(self) -> bool:
        return False

    def calibrate(self) -> bool:
        return False

    def execute_joint_trajectory(self, name: str, time_factor: float) -> dict:
        return {"ok": False, "reason": "the S9 calibrated bridge replays a saved firmware-twin run; no trajectories"}

    def unit(self) -> dict:
        return {"firmware": None, "config_hash": None,
                "station": "bench:can16-bench-rotor (firmware twin + thermal twin)", "serial": None}

    def clock_s(self) -> float:
        return time.monotonic() - self._t0


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--run", type=Path, required=True)
    ap.add_argument("--receipt-out", type=Path, required=True)
    a = ap.parse_args()
    if "robot_acceptance_twin" not in os.environ.get("ROBOT_ACCEPTANCE", ""):
        sys.exit("set ROBOT_ACCEPTANCE=~/.local/share/robot_acceptance_twin: a twin run never goes in the real root")
    from robot_skills.tasks.acceptance import run_acceptance_test

    data = run_acceptance_test(("can16-bench-rotor", "servo"), robot=Bridge(a.run.resolve()), only=("S9",)).to_json()
    a.receipt_out.mkdir(parents=True, exist_ok=True)
    (a.receipt_out / "acceptance-run.json").write_text(json.dumps(data, indent=1, default=str) + "\n")
    print(json.dumps({"stamp": data.get("stamp"), "mode": data["mode"],
                      "gates": {g["id"]: g["status"] for g in data["gates"] if g["id"].endswith("S9")}}))
    return 0


if __name__ == "__main__":
    sys.exit(main())
