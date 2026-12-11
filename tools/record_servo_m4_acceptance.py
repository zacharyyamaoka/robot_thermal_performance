"""Record Servo M4's thermal gates (S7, S9) of can16-bench-rotor on the thermal twin through robot_skills' stock
acceptance tree, the same way driver_moteus records Servo M1.

    ROBOT_ACCEPTANCE=~/.local/share/robot_acceptance_twin /home/bam/robot_skills/.venv/bin/python \
        /home/bam/robot_thermal_performance/tools/record_servo_m4_acceptance.py [--evidence-out DIR]

Runs under robot_skills' python (robot_bt, the generated ServoAcceptance tree). Each RunGate asks this bridge, which
runs ``tools/servo_m4_can16.py gate <id>`` (standard library only) in a separate, isolated python and hands back its
answer unchanged: the measurement happens here, robot_skills only records it.

WHY one partial run per gate: S7 is in the performance stage and S9 in wear_in; a run selecting both would tick S9
only if performance were all green, and S6 (sim2real's) is not ours. WHY the negative controls are NOT saved under
the acceptance root: the roadmap reads the newest run of each gate and does not skip injected runs; they go to
``--evidence-out`` (with the hidden truth and the independent score) instead.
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
DRIVER = HERE / "servo_m4_can16.py"
SCORER = HERE / "servo_m4_score.py"
PY = "/usr/bin/python3"


class Bridge:
    acceptance_mode = "twin"

    def __init__(self, s9_firmware_run: Path | None = None) -> None:
        self._t0 = time.monotonic()
        self.s9_firmware_run = s9_firmware_run

    def run_gate(self, gate_id: str) -> dict:
        if gate_id.split(".")[-1] == "S9" and self.s9_firmware_run is not None:
            # WHY a saved run (2026-12-10): the firmware-twin sweep takes ~9 min of wall time under driver_moteus's venv;
            # its answer is re-derived from the run's own channels (servo_m4_s9_firmware.py rejudge) right here, so
            # the recorded status is the current judge's, never a stale field
            subprocess.run([PY, "-I", str(HERE / "servo_m4_s9_firmware.py"), "rejudge", str(self.s9_firmware_run)],
                           check=True, capture_output=True, text=True, timeout=600)
            row = json.loads(self.s9_firmware_run.read_text())
            if row.get("fault") is not None:
                raise ValueError(f"{self.s9_firmware_run}: an injected run never goes in the acceptance root")
            return {**row["answer"], "duration_s": row["run"].get("took_s", 0.0),
                    "evidence": {**row["answer"]["evidence"], "run_file": str(self.s9_firmware_run),
                                 "backend": "driver_moteus firmware twin on sim2real M2 plant + thermal twin"}}
        out = subprocess.run([PY, "-I", str(DRIVER), "gate", gate_id.split(".")[-1]], check=True,
                             capture_output=True, text=True, timeout=600)
        return json.loads(out.stdout.strip().splitlines()[-1])

    # WHY refusals, not passes: S7 and S9 need neither homing nor a trajectory from robot_skills (the twin replays
    # its own duty); a tree that asks gets False and the gate's own answer is what counts
    def home(self) -> bool:
        return False

    def calibrate(self) -> bool:
        return False

    def execute_joint_trajectory(self, name: str, time_factor: float) -> dict:
        return {"ok": False, "reason": "the Servo M4 thermal bridge runs no trajectories"}

    def unit(self) -> dict:
        return {"firmware": None, "config_hash": None, "station": "bench:can16-bench-rotor (thermal twin)",
                "serial": None}

    def clock_s(self) -> float:
        return time.monotonic() - self._t0


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--evidence-out", type=Path)
    ap.add_argument("--s9-firmware-run", type=Path,
                    help="record ONLY S9, from this nominal firmware-twin run (tools/servo_m4_s9_firmware.py)")
    a = ap.parse_args()
    if "robot_acceptance_twin" not in os.environ.get("ROBOT_ACCEPTANCE", ""):
        sys.exit("set ROBOT_ACCEPTANCE=~/.local/share/robot_acceptance_twin: a twin run never goes in the real root")
    from robot_skills.tasks.acceptance import run_acceptance_test

    runs = []
    if a.s9_firmware_run:
        data = run_acceptance_test(("can16-bench-rotor", "servo"), robot=Bridge(a.s9_firmware_run.resolve()),
                                   only=("S9",)).to_json()
        out = a.s9_firmware_run.resolve().parent / "acceptance-run.json"
        out.write_text(json.dumps(data, indent=1, default=str) + "\n")
        print(json.dumps({"stamp": data.get("stamp"), "mode": data["mode"],
                          "gates": {g["id"]: g["status"] for g in data["gates"] if g["id"] == "S9"}, "saved": str(out)}))
        return 0
    for only in (("S7",), ("S9",)):
        data = run_acceptance_test(("can16-bench-rotor", "servo"), robot=Bridge(), only=only).to_json()
        runs.append(data)
        print(json.dumps({"stamp": data.get("stamp"), "mode": data["mode"], "only": list(only),
                          "gates": {g["id"]: g["status"] for g in data["gates"] if g["id"] in only}}))
    if a.evidence_out:
        a.evidence_out.mkdir(parents=True, exist_ok=True)
        (a.evidence_out / "acceptance-runs.json").write_text(json.dumps(runs, indent=1, default=str) + "\n")
        subprocess.run([PY, "-I", str(DRIVER), "controls", "--out", str(a.evidence_out)], check=True)
        subprocess.run([PY, "-I", str(SCORER), str(a.evidence_out / "controls-with-truth.json"),
                        "--out", str(a.evidence_out / "score.json")], check=True)
    return 0


if __name__ == "__main__":
    sys.exit(main())
