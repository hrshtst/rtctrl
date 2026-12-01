#!/usr/bin/env python3
"""The breakaway-probe runs of x7_pd (--joint elbow --breakaway), one or
more logs.

Per run, from the log's own records (its "# probe:" line, its
"# probe_summary:" line and its rows):

  direction      the bias direction on the joint (positive or negative)
  ceiling        the run's ceiling [Nm]: the "# probe:" line's ceiling_nm
                 (x7_pd --breakaway-ceiling, 0.6 Nm by default), and the
                 ceiling asked for (ceiling_requested_nm): a request above
                 the maximum was capped at it, and the report says "capped
                 from" the request
  outcome        the probe's end: onset (a measurement), ceiling (a lower
                 bound), or one of not_still, reverse, other_moved, aborted
                 (no measurement), or settling/ramping/idle (still running or
                 never started when the run ended)
  interval       onset: [last_still_nm, onset_nm], the last bias held for a
                 full step without motion and the bias at which the motion
                 began; ceiling: > the run's ceiling (no motion up to it)
  still position the elbow, forearm twist and wrist bend (canonical joints
                 3, 4, 5) at the still position the staircase started from,
                 in degrees
  gravity        the joint's gravity term when the staircase began [Nm]
  approach       the direction the elbow arrived from: the side of the still
                 position it was last on at 10 encoder counts or more, in
                 the rows before the still window (the window is the
                 probe's still_window_s before the staircase began). "from
                 below": it was last below, so it arrived moving in the
                 positive direction; "from above": the reverse; "none": it
                 never was that far from it before the window
  currents       the median goal and present current counts of the elbow
                 (goal_cnt3, present_cnt3: raw servo units) over the rows of
                 the last fully held level and over the rows of the onset
                 level; a level's rows are those whose probe_bias (the bias
                 in that row's command) is that level's
  after          the elbow's largest displacement from the still position
                 after the probe ended, along the bias [degrees] (none
                 without a still position)
  t_onset        the run time of the motion's first sample [s]

Then, per direction with two or more measurements (onset runs; a ceiling
is a bound, not a measurement): the lowest and highest last_still_nm and
onset_nm, and the number of runs.

A log that is not a breakaway-probe log (no "# run_mode: elbow-breakaway",
"# probe:" or "# probe_summary:" line, or without the probe's columns), or
one without rows, is refused (exit status 1). check_float_log.py --pd
validates the logs; this tool reports them.

usage: breakaway.py LOG.csv [LOG.csv ...] [--json]
"""

import csv
import json
import math
import statistics
import sys

USAGE = "usage: breakaway.py LOG.csv [LOG.csv ...] [--json]"
COUNT_RAD = 2.0 * math.pi / 4096.0
# The approach: a displacement of this many counts or more from the still
# position (half a count less, for the positions' print rounding).
APPROACH_COUNTS = 10
# The joints the still position is reported on (canonical order).
STILL_JOINTS = (("elbow", 3), ("forearm_twist", 4), ("wrist_bend", 5))
COLUMNS = ("t", "goal_cnt3", "present_cnt3", "probe_bias", "probe_level",
           "probe_state")


def key_values(line):
    out = {}
    for token in line.split(":", 1)[1].split():
        if "=" in token:
            key, value = token.split("=", 1)
            out[key] = value
    return out


def read_log(path):
    comments, rows, header = [], [], None
    with open(path, newline="") as f:
        for line in f:
            if line.startswith("#"):
                comments.append(line.rstrip("\n"))
            elif header is None:
                header = next(csv.reader([line]))
            else:
                rows.append(next(csv.reader([line])))
    probe = [c for c in comments if c.startswith("# probe:")]
    summary = [c for c in comments if c.startswith("# probe_summary:")]
    if ("# run_mode: elbow-breakaway" not in comments or len(probe) != 1
            or len(summary) != 1 or header is None
            or any(c not in header for c in COLUMNS)):
        raise SystemExit(f"{path}: not a breakaway-probe log (x7_pd "
                         "--breakaway: run_mode, probe and probe_summary "
                         "lines, probe columns)")
    if not rows:
        raise SystemExit(f"{path}: no rows")
    return header, rows, key_values(probe[0]), key_values(summary[0])


def approach_of(t, q, q_still, window_start):
    """The side of q_still the joint was last on at APPROACH_COUNTS counts
    or more, among the rows before window_start: "from below" (it arrived
    moving in the positive direction), "from above", or "none"."""
    far = (APPROACH_COUNTS - 0.5) * COUNT_RAD
    for k in range(len(t) - 1, -1, -1):
        if t[k] >= window_start:
            continue
        d = q[k] - q_still
        if abs(d) >= far:
            return "from below" if d < 0.0 else "from above"
    return "none"


def level_currents(bias, goal, present, level, step):
    """The median goal and present counts over the rows whose bias is
    `level` steps; None when there are none."""
    if level < 1:
        return None
    rows = [k for k, b in enumerate(bias)
            if abs(abs(b) - level * step) <= 1e-6]
    if not rows:
        return None
    return {"level": level, "bias_nm": level * step, "rows": len(rows),
            "goal_cnt": statistics.median(goal[k] for k in rows),
            "present_cnt": statistics.median(present[k] for k in rows)}


def analyse(path):
    header, rows, probe, s = read_log(path)
    col = {name: i for i, name in enumerate(header)}
    joint = int(probe["joint"])
    sign = int(probe["sign"])
    step = float(probe["step_nm"])
    window = float(probe["still_window_s"])
    ceiling = float(probe["ceiling_nm"])
    requested = float(probe.get("ceiling_requested_nm", probe["ceiling_nm"]))
    t = [float(r[col["t"]]) for r in rows]
    q = [float(r[col[f"q{joint}"]]) for r in rows]
    bias = [float(r[col["probe_bias"]]) for r in rows]
    goal = [int(r[col[f"goal_cnt{joint}"]]) for r in rows]
    present = [int(r[col[f"present_cnt{joint}"]]) for r in rows]
    q_still = [float(v) for v in s["q_still"].split(",")]
    state = s["state"]
    t_ramp = float(s["t_ramp"])
    last_still = float(s["last_still_nm"])
    onset = float(s["onset_nm"])
    stilled = t_ramp >= 0.0
    result = {
        "log": path,
        "direction": "positive" if sign > 0 else "negative",
        "joint": joint,
        "ceiling_nm": ceiling,
        "ceiling_requested_nm": requested,
        "ceiling_capped": requested > ceiling,
        "outcome": state,
        "measurement": state == "onset",
        "interval_nm": [last_still, onset] if state == "onset" else None,
        # the bound is the run's own ceiling, as its header records it
        "lower_bound_nm": ceiling if state == "ceiling" else None,
        "still_deg": ({name: math.degrees(q_still[j])
                       for name, j in STILL_JOINTS} if stilled else None),
        "gravity_at_ramp_nm": float(s["gravity_at_ramp_nm"]),
        "approach": (approach_of(t, q, q_still[joint], t_ramp - window)
                     if stilled else None),
        "held": level_currents(bias, goal, present, int(s["steps_held"]),
                               step),
        "onset_level": (level_currents(bias, goal, present,
                                       round(onset / step), step)
                        if state == "onset" else None),
        # Measured from the still position: none without one (the probe's
        # summary then measures from zero).
        "peak_after_deg": (math.degrees(float(s["peak_after_rad"]))
                           if stilled else None),
        "t_ramp": t_ramp if stilled else None,
        "t_onset": float(s["t_onset"]) if state == "onset" else None,
        "t_end": float(s["t_end"]) if float(s["t_end"]) >= 0.0 else None,
    }
    return result


def repeatability(results):
    """Per direction with two or more measurements (onset runs): the range
    of last_still_nm and onset_nm and the number of runs."""
    out = {}
    for direction in ("positive", "negative"):
        runs = [r for r in results
                if r["direction"] == direction and r["measurement"]]
        if len(runs) < 2:
            continue
        last = [r["interval_nm"][0] for r in runs]
        onset = [r["interval_nm"][1] for r in runs]
        out[direction] = {"runs": len(runs),
                          "last_still_nm": [min(last), max(last)],
                          "onset_nm": [min(onset), max(onset)]}
    return out


def currents_text(c, what):
    if c is None:
        return f"{what}: none"
    return (f"{what} {c['level']} ({c['bias_nm']:.3f} Nm, {c['rows']} rows): "
            f"goal {c['goal_cnt']:g}, present {c['present_cnt']:g}")


def render(results, repeat):
    lines = []
    for r in results:
        if r["outcome"] == "onset":
            what = (f"onset: first motion between {r['interval_nm'][0]:.3f} "
                    f"and {r['interval_nm'][1]:.3f} Nm at t="
                    f"{r['t_onset']:.3f} s")
        elif r["outcome"] == "ceiling":
            what = (f"ceiling: > {r['lower_bound_nm']:.3f} Nm (no motion up "
                    "to it: a lower bound)")
        else:
            what = f"{r['outcome']}: no measurement"
        capped = (f" (capped from {r['ceiling_requested_nm']:.3f} Nm)"
                  if r["ceiling_capped"] else "")
        lines.append(f"{r['log']}: joint {r['joint']}, {r['direction']} "
                     f"direction, ceiling {r['ceiling_nm']:.3f} Nm{capped}, "
                     f"{what}")
        if r["still_deg"] is not None:
            still = ", ".join(f"{name.replace('_', ' ')} {deg:+.2f}"
                              for name, deg in r["still_deg"].items())
            approach = (f"approached {r['approach']}"
                        if r["approach"] != "none" else
                        f"no approach ({APPROACH_COUNTS} counts or more "
                        "away) before the still window")
            lines.append(f"  still position [deg]: {still}; {approach}; "
                         "gravity term "
                         f"{r['gravity_at_ramp_nm']:+.3f} Nm when the "
                         f"staircase began (t={r['t_ramp']:.3f} s)")
        else:
            lines.append("  never still: no staircase")
        lines.append("  elbow current counts (median): "
                     + currents_text(r["held"], "last held level") + "; "
                     + currents_text(r["onset_level"], "onset level"))
        if r["peak_after_deg"] is not None:
            lines.append(f"  largest displacement after the end: "
                         f"{r['peak_after_deg']:+.2f} deg along the bias")
    for direction, x in repeat.items():
        lines.append(f"{direction}: {x['runs']} measurements, last_still_nm "
                     f"{x['last_still_nm'][0]:.3f}..{x['last_still_nm'][1]:.3f}"
                     f" Nm, onset_nm {x['onset_nm'][0]:.3f}.."
                     f"{x['onset_nm'][1]:.3f} Nm")
    return "\n".join(lines)


def main(argv):
    args = [a for a in argv[1:] if a != "--json"]
    if not args or any(a.startswith("--") for a in args):
        print(USAGE, file=sys.stderr)
        return 2
    results = [analyse(path) for path in args]
    repeat = repeatability(results)
    if "--json" in argv:
        print(json.dumps({"runs": results, "repeatability": repeat},
                         indent=1))
    else:
        print(render(results, repeat))
    return 0


if __name__ == "__main__":
    sys.exit(main(sys.argv))
