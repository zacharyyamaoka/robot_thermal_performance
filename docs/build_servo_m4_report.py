"""Build the Servo M4 (S7, S9) thermal-twin report from the committed evidence folder, recomputing every curve.

    env -u VIRTUAL_ENV uv run --directory /home/bam/robot_thermal_performance --frozen --extra test --extra report python docs/build_servo_m4_report.py

Reads docs/evidence/servo-m4-can16-thermal-2026-12-10/ (regenerate it with tools/record_servo_m4_acceptance.py) and
writes reports/media/servo-m4-can16-thermal-2026-12-10.html (inline figures, so it lives in the gitignored media/).
"""

from __future__ import annotations

import base64
import html
import io
import json
import sys
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "tools"))
import servo_m4_can16 as m4  # noqa: E402

EVIDENCE = ROOT / "docs/evidence/servo-m4-can16-thermal-2026-12-10"
OUT = Path("/home/bam/robot_thermal_performance/reports/media/servo-m4-can16-thermal-2026-12-10.html")
TONE = {"correct_pass": "#1a7f37", "correct_partial": "#9a6700", "correct_fail": "#1a7f37", "MISS": "#cf222e",
        "FALSE_PASS": "#cf222e", "FALSE_FAIL": "#cf222e", "VOID": "#cf222e"}


def _png(fig) -> str:
    buf = io.BytesIO()
    fig.savefig(buf, format="png", dpi=96, bbox_inches="tight")
    plt.close(fig)
    return "data:image/png;base64," + base64.b64encode(buf.getvalue()).decode()


def _readings(ans):
    tr = ans["truth"]
    return m4.Readings(tuple(tr["trace"]["t_s"]), tuple(tr["readings"]["current_a"]), tuple(tr["readings"]["board_c"]),
                       ())


def figure(row, title):
    ans = row["answer"]
    tr = ans["truth"]["trace"]
    r = _readings(ans)
    hi, model_board = m4.observe(r)
    t = [v / 60 for v in tr["t_s"]]
    fig, (a1, a2) = plt.subplots(2, 1, figsize=(9, 5.2), sharex=True, gridspec_kw={"height_ratios": [1, 2.4]})
    a1.plot(t, r.current_a, color="#555", lw=0.8, label="logged current")
    if any(abs(x - y) > 1e-6 for x, y in zip(tr["true_current_a"], r.current_a)):
        a1.plot(t, tr["true_current_a"], color="#cf222e", lw=0.8, label="true current (hidden)")
    a1.set_ylabel("A")
    a1.legend(loc="upper right", fontsize=8, frameon=False)
    a2.plot(t, tr["winding_c"], color="#cf222e", lw=1.6, label="winding, hidden truth")
    a2.plot(t, hi, color="#cf222e", lw=1.0, ls="--", label="winding upper bound (gate's view)")
    a2.plot(t, tr["board_c"], color="#0969da", lw=1.4, label="board, hidden truth")
    a2.plot(t, r.board_c, color="#0969da", lw=0.6, alpha=0.6, label="board thermistor (simulated sensor)")
    a2.plot(t, model_board, color="#8250df", lw=1.0, ls=":", label="board, prior model")
    a2.axhline(m4.WINDING_CAP_C, color="#cf222e", lw=0.7, alpha=0.5)
    a2.text(30, m4.WINDING_CAP_C + 2, "winding cap 145 °C (IEC 60034-1 class F)", fontsize=7, color="#cf222e", ha="right")
    a2.axhline(m4.FIRMWARE_FAULT_TEMPERATURE_C, color="#0969da", lw=0.7, alpha=0.5)
    a2.text(30, m4.FIRMWARE_FAULT_TEMPERATURE_C + 2, "r4.11 firmware trip 80 °C", fontsize=7, color="#0969da", ha="right")
    a2.set_ylabel("°C")
    a2.set_xlabel("minutes")
    a2.set_ylim(15, 158)
    a2.legend(loc="upper center", bbox_to_anchor=(0.5, -0.2), fontsize=7, frameon=False, ncol=3)
    a1.set_title(title, fontsize=10, loc="left")
    return _png(fig)


FW = ROOT / "docs/evidence/servo-m4-s9-firmware-twin-2026-12-10"
FW_CASES = (("nominal", "nominal"), ("board_fault", "board fault at 15 min (bus over servo.max_voltage)"),
            ("slipped_reference", "slipped reference at 15 min (turn count +1 rotor turn)"),
            ("small_slip", "small slip at 15 min (encoder origin 20 mrad at the output)"))


OLD_INTRO = """<h2>S9 on the firmware twin, home through M2's stand-in (ba97e3d, kept for comparison)</h2>
<p class=verdict>S9 stays partial. The firmware's fault stream, its temperature telemetry and the paired camera drift are now
measured on one simulated unit, but sub-turn drift has no tolerance on record, and the unit isn't coupled end to end.</p>
<ul><li><b>Coupled:</b> the driver_moteus firmware twin, set up from CAN 16's config of record, drives the M2 hidden plant. Its physics step
(6 ticks = 200 µs) equals the plant's own step. The firmware's torque heats the hidden thermal network, and the simulated thermistor reading feeds back
into the firmware, so its own 80 °C trip is live. Its fault code and mode are read every 10 ms. The motions are the five stock tapes, each played
out and mirrored back, repeated for 30 min.</li>
<li><b>Not coupled:</b> the home and the camera dwells move the plant with M2's own stand-in for the board's position loop, not the firmware. Temperature doesn't change
friction or the encoder, because no such law is on record.</li>
<li><b>Judged:</b> firmware hard faults (codes 32–50; limiter codes 96–105 are logged but aren't faults), the thermal parts, a valid reference, and a lost
rotor turn (more than half of 36° at the output, compared without wrapping). <b>Measured but not judged:</b> sub-turn drift, because CAN 16 has no stop allocation on record.</li></ul>
"""
FW_HOME = ROOT / "docs/evidence/servo-m4-s9-firmware-home-2026-12-10"
FW_HOME_CASES = FW_CASES + (("post_home_board_fault", "board fault as the AFTER dwell starts (bus over servo.max_voltage)"),)
HEAD_HOME = """<h2>S9 on the firmware twin, home and dwells through the same firmware (one coupled unit)</h2>
<p class=verdict>S9 is still partial. The home, both camera dwells and the sweep now run through one firmware and one plant, on one clock with one fault
stream. Sub-turn drift has no tolerance on record, and temperature isn't coupled to the mechanics.</p>
<ul><li><b>Newly coupled:</b> M2's stock <code>run_plan(["re_reference"])</code> and <code>camera_dwell</code>, unchanged, command the plant through the
firmware twin at M2's 1 ms tick, with the firmware's gains of record and the 0.25 N·m host cap. The thermal clock and the fault stream run through every phase, so a fault
during the reference measurement fails S9.</li>
<li><b>Still not coupled:</b> temperature doesn't change friction, backlash or the encoder, because no law is on record.</li></ul>"""


def firmware_section(folder: Path = FW, cases=FW_CASES, head: str | None = None) -> str:
    """S9 on the firmware twin + M2 plant: one figure of the runs' telemetry, a drift chart, the table."""
    FW, FW_CASES = folder, cases  # noqa: N806 - the body below reads these names
    rows = [(k, label, json.loads((FW / f"run-{k}.json").read_text())) for k, label in FW_CASES
            if (FW / f"run-{k}.json").exists()]
    if not rows:
        return "<p>No firmware-twin runs in the evidence folder yet.</p>"
    fig, axes = plt.subplots(len(rows), 1, figsize=(9, 1.9 * len(rows)), sharex=True)
    for ax, (k, label, row) in zip(axes, rows):
        rd = row["run"]["readings"]
        t = [v / 60 for v in rd["t_s"]]
        ax.plot(t, rd["current_a"], color="#555", lw=0.6, label="current PROXY: |firmware torque| / pessimistic kt, 1 s RMS (A) (not q_A)")
        ax2 = ax.twinx()
        ax2.plot(t, rd["board_c"], color="#0969da", lw=1.0, label="firmware temperature telemetry (degC)")
        ax2.set_ylim(15, 85)
        for tc, code in rd["fault_codes"]:
            ax.axvline(tc / 60, color="#cf222e", lw=1.2)
            ax.text(tc / 60 + 0.3, ax.get_ylim()[1] * 0.8, f"fault {code}", color="#cf222e", fontsize=7)
        ax.set_title(f"{label} — {row['answer']['status']}", fontsize=9, loc="left")
        ax.set_ylabel("A", fontsize=8)
        ax2.set_ylabel("degC", fontsize=8, color="#0969da")
    axes[-1].set_xlabel("minutes")
    h1, l1 = axes[0].get_legend_handles_labels()
    fig.legend(h1 + [plt.Line2D([], [], color="#0969da")], l1 + ["firmware temperature telemetry (degC)"],
               loc="lower center", ncol=2, fontsize=7, frameon=False, bbox_to_anchor=(0.5, -0.03))
    tele = _png(fig)
    fig, ax = plt.subplots(figsize=(9, 2.6))
    names = [label.split(" (")[0] for _, label, _ in rows]
    meas = [r["run"]["drift"]["paired_drift_rad"] * 1e3 for _, _, r in rows]
    tru = [r["run"]["truth"]["drift_rad"] * 1e3 for _, _, r in rows]
    y = range(len(rows))
    ax.barh([v + 0.2 for v in y], meas, 0.38, color="#8250df", label="measured: camera pair before/after (mrad)")
    ax.barh([v - 0.2 for v in y], tru, 0.38, color="#cf222e", label="hidden truth (mrad)")
    ax.set_yticks(list(y), names, fontsize=8)
    ax.set_xscale("symlog", linthresh=1.0)
    ax.axvline(-314.16, color="#999", lw=0.7, ls="--")
    ax.text(-314.16, len(rows) - 0.4, " half a rotor turn (lost reference)", fontsize=7, color="#666")
    ax.legend(fontsize=7, frameon=False, loc="lower right")
    ax.set_xlabel("paired home drift, mrad (symlog)")
    drift_png = _png(fig)
    trs = "".join(
        f"<tr><td>{html.escape(label)}</td><td>{row['answer']['status']}</td>"
        f"<td>{[c for _, c in row['run']['readings']['fault_codes']]}</td>"
        f"<td>{row['run']['firmware'].get('limiter_code_samples', {})}</td>"
        f"<td>{row['run']['drift']['paired_drift_rad'] * 1e3:.3f}</td><td>{row['run']['truth']['drift_rad'] * 1e3:.3f}</td>"
        f"<td>{row['run']['truth']['peak_winding_c']:.2f} / {row['run']['truth']['peak_board_c']:.2f}</td>"
        f"<td>{max(row['run']['readings']['current_a']):.3f}</td>"
        f"<td>{row['run']['firmware']['peak_tracking_error_rad_in_position_mode']:.3f}</td>"
        f"<td>{row['run'].get('took_s')}</td></tr>" for _, label, row in rows)
    fw_score = FW / "score.json"
    sc = json.loads(fw_score.read_text()) if fw_score.exists() else None
    sc_html = "" if sc is None else "<p>Independent score of these runs: <code>" + html.escape(json.dumps(
        {r["fault"] or "nominal": r["outcome"] for r in sc["rows"] if r.get("backend")})) + "</code></p>"
    refused = []  # a run whose home refused has no telemetry or drift to plot; show the refusal itself
    for f in sorted(FW.glob("run-*.json")):
        row = json.loads(f.read_text())
        if row["answer"]["status"] == "fail" and "readings" not in row["run"]:
            refused.append(f"<li><b>{html.escape(str(row['fault']))}</b>: {row['answer']['status']} — "
                           f"{html.escape(str(row['answer']['evidence'].get('reason')))}</li>")
    if refused:
        sc_html += "<p>Refused before any motion (no telemetry to plot):</p><ul>" + "".join(refused) + "</ul>"
    return f"""{head or OLD_INTRO}
<figure><img src='{tele}' alt='firmware telemetry per run'></figure>
<figure><img src='{drift_png}' alt='paired drift measured against truth'></figure>
<table><tr><th>run</th><th>S9</th><th>firmware fault codes</th><th>limiter samples</th><th>measured drift mrad</th><th>truth drift mrad</th>
<th>hidden peak winding / board °C</th><th>peak current A</th><th>peak tracking error rad</th><th>wall s</th></tr>{trs}</table>{sc_html}"""


def main() -> int:
    rows = json.loads((EVIDENCE / "controls-with-truth.json").read_text())
    score = json.loads((EVIDENCE / "score.json").read_text())
    runs = json.loads((EVIDENCE / "acceptance-runs.json").read_text())

    def get(gate, fault=None, cond=None):
        return next(r for r in rows if r["gate"] == gate and r["fault"] == fault and r["condition"] == cond)

    figs = [
        ("S7 nominal — the burst rule at its limits on the free rotor (partial: winding bound not shown for the unit)", get("S7")),
        ("S7 fault — current sense reads 0.55×: the thermistor leaves the model (fail, caught)", get("S7", "current_sense_low")),
        ("S9 nominal — 30 min of the stock CAN 16 tapes (partial: drift unjudged)", get("S9")),
        ("S9 fault — 22.77 A d-axis stuck from 5 min: firmware trips at 80 °C board (fail, caught)", get("S9", "stuck_d_current")),
        ("S9 fault — stuck d-axis AND dead thermistor: no trip; worst winding 136.7 °C (fail, caught by flat-line)",
         get("S9", "stuck_d_current_dead_thermistor")),
        ("S9 fault — dead thermistor only: the cold sweep cannot tell (partial = MISS)", get("S9", "stuck_thermistor")),
    ]
    rec = {g["id"]: (run["stamp"], g["status"]) for run in runs for g in run["gates"] if g["id"] in ("S7", "S9")
           and g["status"] != "not_run"}
    nom = {g: get(g)["answer"] for g in ("S7", "S9")}

    def mrows(ans):
        return "".join(f"<tr><td>{html.escape(m['name'])}</td><td>{m['value']}</td><td>{m['unit']}</td>"
                       f"<td>{'' if m['high'] is None else m['high']}</td><td>{m['outcome']}</td></tr>"
                       for m in ans["measurements"])

    srows = "".join(
        f"<tr><td>{s['gate']}</td><td>{html.escape(s['fault'] or s['condition'] or 'nominal')}</td><td>{s['status']}</td>"
        f"<td style='color:{TONE.get(s['outcome'], '#000')};font-weight:600'>{s['outcome']}</td>"
        f"<td>{s['rk4_peak_winding_c']}</td><td>{s['rk4_peak_board_c']}</td><td>{s['replay_max_err_winding_c']}</td>"
        f"<td>{html.escape(s.get('why', ''))}</td></tr>" for s in score["rows"])
    unj = "".join(f"<li><b>{k}</b>: {html.escape(v)}</li>" for k, v in nom["S9"]["evidence"]["unjudged"].items())
    unj += "".join(f"<li><b>S7 {k}</b>: {html.escape(v)}</li>" for k, v in nom["S7"]["evidence"]["unjudged"].items())
    figs_html = "".join(f"<figure><img src='{figure(r, t)}' alt='{html.escape(t)}'></figure>" for t, r in figs)
    page = f"""<!doctype html><html><head><meta charset=utf-8><title>Servo M4 S7/S9 thermal twin — CAN 16</title>
<style>body{{font:15px/1.5 system-ui,sans-serif;max-width:1000px;margin:2em auto;padding:0 1em;color:#1f2328}}
table{{border-collapse:collapse;font-size:13px;margin:.6em 0}}td,th{{border:1px solid #d0d7de;padding:3px 7px;text-align:left}}
th{{background:#f6f8fa}}figure{{margin:1.2em 0}}img{{max-width:100%}}.verdict{{font-size:18px;font-weight:700}}
code{{background:#f6f8fa;padding:1px 4px;border-radius:4px}}pre{{white-space:pre-wrap;word-break:break-all}}@media(prefers-color-scheme:dark){{body{{background:#0d1117;color:#e6edf3}}
th{{background:#161b22}}td,th{{border-color:#30363d}}code{{background:#161b22}}img{{background:#fff}}}}</style></head><body>
<h1>Servo M4 · S7 / S9 on the thermal twin · can16-bench-rotor</h1>
<p class=verdict>S7 and S9 are both partial in simulation. Neither one qualifies the real unit.</p>
<ul>
<li><b>S7</b> (the unloaded burst) is <b>partial</b>: every check it judges passes, but the winding bound isn't shown for CAN 16 (on S7's own duty the prior's bound held on as little as 4.7 % of samples of a prior-consistent plant). Here the hidden winding peaks at {get('S7')['answer']['truth']['peak_winding_c']} °C,
against a 145 °C cap. The gate's own upper bound is {nom['S7']['measurements'][0]['value']} °C, and the thermistor stays within
{nom['S7']['measurements'][2]['value']} °C of the prior model, inside the 5 °C limit. The thermistor is simulated, so this does not show that the real sensor is calibrated.</li>
<li><b>S9</b> (the 30 min sweep) is <b>partial</b>. The heat and fault parts pass: the hidden winding reaches only
{get('S9')['answer']['truth']['peak_winding_c']} °C on the stock tapes, and no faults are seen. The homing-drift part is not judged:
CAN 16 has no stop allocation on record, and the tapes contain no homing.</li>
<li>The independent scorer found <b>0 false passes</b>, 6 of 7 faults caught, and <b>1 miss</b>: S9 cannot tell a dead thermistor
from a working one, because the free-rotor sweep warms the board by only about 2 °C.</li>
<li>Recorded through robot_skills <code>run_acceptance_test</code> (twin mode): S7 {rec.get('S7')}, S9 {rec.get('S9')}.</li>
</ul>
<h2>Simulated or physical</h2>
<ul><li><b>Simulated:</b> the plant (the stock hidden truth from <code>tests/test_hidden_truth.py</code>), the board thermistor (whole degrees plus 0.3 °C noise, read once per second),
the logged current, and the firmware's 80 °C board trip.</li>
<li><b>Physical calibration:</b> none on record for CAN 16. That covers the thermistor, the current sense, the winding resistance and Kv. The unit has no winding sensor.</li>
<li><b>Pessimistic choices:</b> kt = 8.270 / Kv 113.834 = {m4.KT_ROTOR_NM_PER_A:.4f} N·m/A, the highest Kv recorded for a 60ASM400. Tape torque is read as rotor torque, which gives ten times the current
of the record's output-side reading.</li></ul>
<h2>Not judged</h2><ul>{unj}</ul>
<h2>Nominal measurements</h2>
<h3>S7</h3><table><tr><th>measurement</th><th>value</th><th>unit</th><th>limit</th><th>result</th></tr>{mrows(nom['S7'])}</table>
<h3>S9</h3><table><tr><th>measurement</th><th>value</th><th>unit</th><th>limit</th><th>result</th></tr>{mrows(nom['S9'])}</table>
{firmware_section(FW_HOME, FW_HOME_CASES, HEAD_HOME)}
{firmware_section()}
<h2>Traces (thermal-only twin, S7 and the first S9)</h2>{figs_html}
<h2>Independent score</h2>
<p><code>tools/servo_m4_score.py</code> replays the hidden plant with its own RK4 integrator. It never imports the gate code.
It then states the answer each case must get.</p>
<table><tr><th>gate</th><th>case</th><th>answer</th><th>score</th><th>RK4 winding peak °C</th><th>RK4 board peak °C</th><th>replay error °C</th><th>why</th></tr>{srows}</table>
<p>Tally: <code>{json.dumps(score['tally'])}</code></p>
<h2>Reproduce</h2><pre>ROBOT_ACCEPTANCE=~/.local/share/robot_acceptance_twin /home/bam/robot_skills/.venv/bin/python /home/bam/robot_thermal_performance/tools/record_servo_m4_acceptance.py --evidence-out /home/bam/robot_thermal_performance/docs/evidence/servo-m4-can16-thermal-2026-12-10</pre>
</body></html>"""
    OUT.parent.mkdir(parents=True, exist_ok=True)
    OUT.write_text(page)
    print(OUT, f"{OUT.stat().st_size / 1e6:.2f} MB")
    return 0


if __name__ == "__main__":
    sys.exit(main())
