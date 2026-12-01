#!/usr/bin/env python3
"""Regressions for breakaway.py, run under ctest.

Synthetic breakaway-probe logs with a known history: the elbow comes to
rest at its still position from 20 counts below (or above, or from nowhere
further than 9 counts), stays still for the window, and the staircase
climbs until the elbow moves in level 5 (or never, up to the ceiling). The
current counts follow the level. Checked: the parsing (direction, outcome,
interval, the still position of the three joints in degrees, the gravity
term, the onset's time, the displacement after the end), the approach
direction (from below, from above, none; a displacement of 9 counts is not
an approach), the medians of the goal and present counts over the last
held level and the onset level, the run's ceiling (the "# probe:" line's
ceiling_nm) in the report and the JSON with the ceiling asked for (a
capped run says "capped from"), a ceiling run (a lower bound: the
header's ceiling, 0.6, 1.5 or 1.475, never a constant; no onset level), a
run that never became still, the repeatability per direction
(two positive measurements give a line, one negative does not; a ceiling
is no measurement), the JSON output, and the refusals (an x7_pd PD log,
no rows, wrong arguments).
"""

import json
import math
import pathlib
import subprocess
import sys
import tempfile

TOOL = "tools/breakaway.py"
DT = 0.01
COUNT = 2.0 * math.pi / 4096.0
STEP = 0.025
T_RAMP = 5.0  # the staircase begins; the still window is 3.0 .. 5.0 s


def write_log(d, name, *, sign=1, approach_counts=-20, onset_level=5,
              still=True, run_mode="elbow-breakaway", rows=True,
              q_rest=(0.1, -0.2, 0.3, -1.2, 0.4, 0.5, -0.6),
              gravity=0.837, ceiling="0.6", summary_last_still=None,
              requested=None):
    """One synthetic probe log at 100 Hz from t = 0 to 12 s. The elbow
    rests approach_counts counts from its still position until 2 s, then
    moves to it by 2.5 s; with still=False the forearm twist keeps
    turning and the probe ends not_still at 11.0 s."""
    lines = [f"# run_mode: {run_mode}",
             "# pd: joint=3 level=0 kp=0 kd=0 cap_nm=0.5",
             f"# probe: joint=3 sign={sign:+d} step_nm=0.025 step_s=0.5 "
             f"ceiling_nm={ceiling} "
             f"ceiling_requested_nm={ceiling if requested is None else requested} "
             "still_window_s=2 still_counts=2 "
             "still_deadline_s=8 onset_counts=3 onset_sustain_s=0.005 "
             "other_counts=6"]
    cols = (["t", "released"] + [f"q{j}" for j in range(8)]
            + ["goal_cnt3", "present_cnt3", "pd_q_ref", "pd_tau",
               "probe_gravity", "probe_bias", "probe_level", "probe_state"])
    lines.append(",".join(cols))
    n = int(round(12.0 / DT)) + 1
    t_onset = T_RAMP + (onset_level - 1) * 0.5 + 0.2 if onset_level else None
    t_end = None
    if not still:
        t_end = 11.0
    elif onset_level:
        t_end = t_onset + 0.005
    else:
        t_end = T_RAMP + 20.0  # past the synthetic run's 12 s
    peak_after = 0.0
    for i in range(n if rows else 0):
        t = i * DT
        q = list(q_rest) + [0.0]
        # the elbow's approach, from approach_counts counts away
        if t < 2.0:
            q[3] += approach_counts * COUNT
        elif t < 2.5:
            q[3] += approach_counts * COUNT * (2.5 - t) / 0.5
        if not still:
            q[4] += 0.01 * t
        level, state = 0, 0
        if t >= 3.0:
            state = 1
        if still and t >= T_RAMP - 1e-9:
            state, level = 2, 1 + int((t - T_RAMP) / 0.5 + 1e-9)
            if onset_level and t >= t_onset - 1e-9:
                # the elbow moves 6 counts along the bias and stays
                q[3] += sign * 6 * COUNT
            if t_end is not None and t >= t_end - 1e-9:
                state, level = (3 if onset_level else 4), 0
        if not still and t >= t_end - 1e-9:
            state = 5
        if state >= 3:
            peak_after = max(peak_after, 6 * COUNT)
        bias = sign * level * STEP
        goal = 100 + 10 * level
        cells = [f"{t:.4f}", str(int(t >= 3.0))]
        cells += [f"{x:.6f}" for x in q]
        cells += [str(goal), str(goal - 2), f"{q[3]:.6f}", "0.0000",
                  f"{gravity:.6f}", f"{bias:.6f}", str(level), str(state)]
        lines.append(",".join(cells))
    if still and onset_level:
        summary = (f"state=onset sign={sign:+d} t_start=3.000000 "
                   f"t_ramp={T_RAMP:.6f} t_end={t_end:.6f} "
                   f"steps_held={onset_level - 1} "
                   f"last_still_nm={(onset_level - 1) * STEP:.6f} "
                   f"onset_nm={onset_level * STEP:.6f} "
                   f"t_onset={t_onset:.6f} other_joint=-1 "
                   f"peak_after_rad={peak_after:.6f}")
    elif still:
        last = float(ceiling if summary_last_still is None
                     else summary_last_still)
        summary = (f"state=ceiling sign={sign:+d} t_start=3.000000 "
                   f"t_ramp={T_RAMP:.6f} t_end=25.000000 "
                   f"steps_held={round(last / STEP)} "
                   f"last_still_nm={last:.6f} onset_nm=0.000000 t_onset=-1 "
                   "other_joint=-1 peak_after_rad=0.000000")
    else:
        summary = (f"state=not_still sign={sign:+d} t_start=3.000000 "
                   "t_ramp=-1 t_end=11.000000 steps_held=0 "
                   "last_still_nm=0.000000 onset_nm=0.000000 t_onset=-1 "
                   "other_joint=-1 peak_after_rad=0.000000")
    q_still = ",".join(f"{x:.6f}" for x in q_rest) if still else ",".join(
        ["0.000000"] * 7)
    summary += (f" gravity_at_ramp_nm={gravity if still else 0.0:.6f} "
                f"q_still={q_still}")
    lines.append("# pd_summary: clamped_updates=0 move_started=0 move_t0=-1")
    lines.append(f"# probe_summary: {summary}")
    lines.append("# motion_stop_summary: stopped=0 kind=none joint=-1")
    path = pathlib.Path(d) / name
    path.write_text("\n".join(lines) + "\n")
    return str(path)


def run(*args):
    return subprocess.run([sys.executable, TOOL, *args], capture_output=True,
                          text=True)


def result(*paths):
    r = run(*paths, "--json")
    assert r.returncode == 0, r.stderr
    return json.loads(r.stdout)


def near(a, b, tol=1e-6):
    assert abs(a - b) <= tol, (a, b)


with tempfile.TemporaryDirectory() as d:
    # An onset in level 5, positive, approached from below.
    up = write_log(d, "up.csv")
    out = result(up)
    r = out["runs"][0]
    assert r["direction"] == "positive" and r["joint"] == 3, r
    assert r["ceiling_nm"] == 0.6, r["ceiling_nm"]
    assert r["ceiling_requested_nm"] == 0.6 and not r["ceiling_capped"], r
    assert r["outcome"] == "onset" and r["measurement"], r
    assert r["interval_nm"] == [0.1, 0.125], r["interval_nm"]
    assert r["lower_bound_nm"] is None
    near(r["still_deg"]["elbow"], math.degrees(-1.2), 1e-4)
    near(r["still_deg"]["forearm_twist"], math.degrees(0.4), 1e-4)
    near(r["still_deg"]["wrist_bend"], math.degrees(0.5), 1e-4)
    near(r["gravity_at_ramp_nm"], 0.837)
    near(r["t_ramp"], T_RAMP)
    near(r["t_onset"], T_RAMP + 4 * 0.5 + 0.2)
    near(r["peak_after_deg"], math.degrees(6 * COUNT), 1e-4)
    assert r["approach"] == "from below", r["approach"]
    # the currents follow the level: 100 + 10 per level, present 2 below
    held, onset = r["held"], r["onset_level"]
    assert held["level"] == 4 and onset["level"] == 5, (held, onset)
    assert (held["goal_cnt"], held["present_cnt"]) == (140, 138), held
    assert (onset["goal_cnt"], onset["present_cnt"]) == (150, 148), onset
    near(held["bias_nm"], 0.1)
    assert held["rows"] == 50, held  # one level: 0.5 s at 100 Hz
    # the onset level's rows: from its start to the end (0.2 s + 5 ms)
    assert onset["rows"] == 21, onset
    assert out["repeatability"] == {}, out["repeatability"]

    # Approached from above, and a 9-count displacement is no approach.
    r = result(write_log(d, "down.csv", approach_counts=20))["runs"][0]
    assert r["approach"] == "from above", r["approach"]
    r = result(write_log(d, "near.csv", approach_counts=-9))["runs"][0]
    assert r["approach"] == "none", r["approach"]

    # The text form.
    t = run(up)
    assert t.returncode == 0, t.stderr
    for words in ("positive direction, ceiling 0.600 Nm, onset: first "
                  "motion between 0.100 and 0.125 Nm", "approached from below",
                  "elbow -68.75", "last held level 4 (0.100 Nm, 50 rows): "
                  "goal 140, present 138", "onset level 5 (0.125 Nm, 21 "
                  "rows): goal 150, present 148",
                  "largest displacement after the end: +0.53 deg"):
        assert words in t.stdout, (words, t.stdout)

    # A ceiling: a lower bound (the run's own ceiling, from its header), no
    # onset level, no measurement.
    r = result(write_log(d, "ceiling.csv", onset_level=0))["runs"][0]
    assert r["outcome"] == "ceiling" and not r["measurement"], r
    assert r["interval_nm"] is None and r["lower_bound_nm"] == 0.6, r
    assert r["ceiling_nm"] == 0.6, r
    assert r["onset_level"] is None and r["t_onset"] is None, r
    # the last held level is the ceiling's (the synthetic run stops at 12 s,
    # in level 15: level 24 has no rows of its own)
    assert r["held"] is None, r["held"]
    t = run(str(pathlib.Path(d) / "ceiling.csv")).stdout
    assert "ceiling 0.600 Nm, ceiling: > 0.600 Nm" in t, t
    # The bound is the header's ceiling, never a constant: 1.5 Nm, and a
    # header that says 1.475 while the summary says otherwise.
    r = result(write_log(d, "ceiling15.csv", onset_level=0,
                         ceiling="1.5"))["runs"][0]
    assert r["lower_bound_nm"] == 1.5 and r["ceiling_nm"] == 1.5, r
    assert "ceiling: > 1.500 Nm" in run(
        str(pathlib.Path(d) / "ceiling15.csv")).stdout
    r = result(write_log(d, "ceiling1475.csv", onset_level=0,
                         ceiling="1.475", summary_last_still="1.0"))["runs"][0]
    assert r["lower_bound_nm"] == 1.475, r
    # A capped run: 2.5 Nm asked for, the maximum 2.0 used.
    capped = write_log(d, "capped.csv", ceiling="2", requested="2.5")
    r = result(capped)["runs"][0]
    assert r["ceiling_nm"] == 2.0 and r["ceiling_requested_nm"] == 2.5, r
    assert r["ceiling_capped"], r
    t = run(capped).stdout
    assert "ceiling 2.000 Nm (capped from 2.500 Nm), onset" in t, t
    assert "capped" not in run(up).stdout

    # Never still: no still position, no approach, no currents.
    r = result(write_log(d, "moving.csv", still=False))["runs"][0]
    assert r["outcome"] == "not_still" and r["still_deg"] is None, r
    assert r["approach"] is None and r["held"] is None, r
    assert r["peak_after_deg"] is None, r
    t = run(str(pathlib.Path(d) / "moving.csv")).stdout
    assert "never still" in t and "after the end" not in t, t

    # Repeatability: two positive measurements (levels 5 and 7) give a line,
    # one negative does not, and the ceiling is no measurement.
    up7 = write_log(d, "up7.csv", onset_level=7)
    neg = write_log(d, "neg.csv", sign=-1, approach_counts=20)
    ceiling = str(pathlib.Path(d) / "ceiling.csv")
    out = result(up, up7, neg, ceiling)
    assert [x["direction"] for x in out["runs"]] == [
        "positive", "positive", "negative", "positive"]
    assert out["runs"][2]["interval_nm"] == [0.1, 0.125], out["runs"][2]
    assert out["repeatability"] == {
        "positive": {"runs": 2, "last_still_nm": [0.1, 0.15],
                     "onset_nm": [0.125, 0.175]}}, out["repeatability"]
    t = run(up, up7, neg, ceiling)
    assert ("positive: 2 measurements, last_still_nm 0.100..0.150 Nm, "
            "onset_nm 0.125..0.175 Nm") in t.stdout, t.stdout
    assert "negative: " not in t.stdout, t.stdout

    # Refusals.
    r = run(write_log(d, "pd.csv", run_mode="elbow-pd"))
    assert r.returncode == 1 and "not a breakaway-probe log" in r.stderr, r
    r = run(write_log(d, "empty.csv", rows=False))
    assert r.returncode == 1 and "no rows" in r.stderr, r.stderr
    r = run()
    assert r.returncode == 2 and "usage" in r.stderr, r.stderr
    r = run(up, "--bogus")
    assert r.returncode == 2 and "usage" in r.stderr, r.stderr

print("breakaway regressions OK")
