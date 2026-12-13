#!/usr/bin/env python3
"""The reference-step response of an x7_pd step run, scored: PASS, MISS or
INDETERMINATE.

x7_pd --step positive|negative holds the PD joint hands-off after the
release marker and, move_delay_s (8 s) after it, steps the joint's
reference pd_q_ref by the header's amplitude_rad (10 degrees) all at once
when the joint is at rest on its anchor then (the starting condition,
below): the joint swings to the new reference, or stays where friction
holds it. The criteria C1 to C5 below, their figures and the speed
estimate are the owner's criteria of 2026-12-03 for candidate A's
reference-step response to 10 degrees, applied to the reference step
chosen 2026-12-03; the same measures as
tests/integration/joint_pd_elbow_sim_test.cpp, Parts 5 and 6. They were
stated before any run on the arm. They describe the response to a step of
the reference only: recovery from an external push is a separate
capability (the step was compared with a hand release on the rigid
simulation model only).

The starting condition: the program takes the step, at the first update
after the marker plus move_delay_s, only when every reading of the joint
in the updates of the 0.5 s up to and including that update lay within
1 encoder count of the anchor's count; otherwise it drops the step for
good, the reference stays at the anchor, and the summary says
move_started=0 move_refused=2 (move_refused=1 is a step refused at the
release marker for want of room to the joint's limit or, in a log of
x7_pd --lift-only, whose "# pd:" line carries lift_only=1, because the
step would not have lifted the arm against gravity; the text then names
both, as this tool does not read the "# pd_lift:" line that says which).
In a log of x7_pd --lift-only a step whose time came with the joint at
rest is also dropped when it would not have lifted the arm then:
move_refused=3, the reference at the anchor as for move_refused=2.

The step row is taken from the column: the first row whose pd_q_ref
differs from the anchor's (pd_q_ref on the engaging row, the row after the
first row with released = 1). t_step is its time; q_step the PD joint's
reading on the last row before it; ref its new reference; D = ref minus
the anchor, the signed step. Readings are whole encoder counts where a
criterion says counts (round(q / LSB) with LSB = 2 pi / 4096 rad, half away
from zero as the simulation's std::lround). The window is the rows from
the step row to t_step + 4.0 s, both ends included; q_final is the reading
on its last row (the last row at or before t_step + 4.0 s). The measures
read the window's rows only (and, for q_step and the other joints'
displacements, the row before the step row); no row after the window
counts.

  C1 started    on some row with t_step <= t <= t_step + 0.5 s the reading
                is more than 2 counts toward the new reference from
                q_step's: sign(D) * (count - count(q_step)) > 2;
  C2 at rest    the settling time (the time after t_step of the window's
                last row whose reading is more than 2 counts from
                q_final's; 0 if none) is at most 2.0 s, and every row in
                [t_step + 3.5, t_step + 4.0] s reads within 1 count of
                q_final's (the arm's encoder toggles by one count at rest);
  C3 speed      the peak 10 ms encoder speed is at most 2.0 rad/s, and the
                motion stop did not fire by the window's end;
  C4 overshoot  the largest excursion past the new reference, max of
                sign(D) * (q - ref) over the window, 0 if it never passes,
                is at most 5 degrees;
  C5 residual   sign(D) * (ref - q_final), in degrees and counts: "short"
                when positive, "past" when negative; recorded, no figure.

The peak 10 ms encoder speed (C3): for each row i of the window, the first
later row j with t_j >= t_i + 0.010 s, j inside the window too (a row
without one has no estimate); speed_i = |q_j - q_i| / (t_j - t_i), with q
the logged position in rad; the peak is the largest. It estimates the
joint's peak speed and does not bound it: in simulation it read 0.01 to
0.14 rad/s above the true peak on the 16 nominal cases, and up to
0.016 rad/s below it in cases beyond them. The peak 20 ms and 50 ms
encoder speeds (the same over 20 and 50 ms), the largest |dqservo<j>| (the
servo's own velocity reading) and the largest |pd_v| (the host's filtered
estimate) are printed beside it with no criterion.

Verdict: PASS when C1 to C4 are met; MISS when one or more is not (each
named with its value and figure). When C1 is not met the output says that
the joint did not start and what the PD answers at the window's end (its
pd_tau there, against its cap), and C2 and C4 are printed as measured but
are not applicable: neither met nor missed; the verdict is MISS all the
same.

INDETERMINATE, which earns nothing: no release marker; the step was
refused (move_refused=1), not taken (move_refused=2; the output gives the
largest offset from the anchor's count over the 0.5 s up to the first row
after the step's time, that row included, the step's time being the
summary's move_t0, or the marker row's time plus move_delay_s), not taken
as not a lift (move_refused=3, x7_pd --lift-only) or never happened (no
step row); or, the step taken:
  the last row is before t_step + 4.0 s (how much of the window there is
  is reported);
  more than 2 ms separate two consecutive rows anywhere in
  [t_step - 0.5 s, t_step + 4.0 s] (every interval between rows that
  overlaps it; the largest is reported, with where), or the
  feedback_time stamps cannot give such an interval (below);
  the starting condition fails in the rows: a reading over the rows with
  t_step - 0.5 s <= t <= t_step (the step row included: the program
  decides on its reading) lies more than 1 count from the anchor's count
  (the largest offset is reported, in counts and degrees, with when): the
  run is not a step from the tested starting condition, and the program
  should not have taken it (an older log, a tampered one, or a defect).
The measures of an INDETERMINATE run are still printed, over the rows it
has, as "not scored".

The row gap rule measures each interval as the difference of the two
rows' feedback_time stamps (the cycle's feedback, 6 decimals) when the
log has that column, and of their t otherwise: t is printed to 0.1 ms,
and the reviewer found on 2026-12-03 that this rounding showed a
1.584 ms interval in the window of the first hardware hold at candidate A
as 1.5 ms. Which intervals count is still decided by t, as is everything
else (the step row, the window, the starting condition's rows, the
settling time and the speed estimates, whose pairs and denominators are
t's); nothing else reads feedback_time. An interval in that span that
the stamps cannot give (a stamp missing or not a number, or one not
after the previous row's) leaves the run without evidence as a gap does,
naming the rows. The output says which column the intervals came from.

A recorded motion stop keeps its C3 miss: when the log's
"# motion_stop_summary:" line says the stop fired at or before
t_step + 4.0 s on a run whose step was taken, C3 is not met and the
verdict is MISS (the stop's kind, joint, value and time), whatever else is
wrong with the rows. Each of the three conditions above (the stop's own
end of the run inside the window is the first) then leaves C1, C2 and C4
without evidence: they are printed "not scored" with the conditions, and
the verdict line names the C3 miss and the evidence that is missing. A
stop after the window is noted.

Printed beside, with no criterion on them, over the window: the peak 20
and 50 ms encoder speeds; the start delay (the time after the step of the
first row more than 2 counts toward the reference); the rows with
pd_clamped = 1 and the time of the last one; pd_tau on the step row; the
measured torque tau_meas<j>, its largest magnitude and its value at the
window's end; and the largest displacement of each other arm joint (0 to
6) from its reading on the row before the step row, in degrees (the text
names the largest three, the JSON all). A step row other than the first
row after the summary's move_t0 (or the marker row's time plus
move_delay_s) is noted.

Contact is not recorded: this scores the rows, not whether the hands were
off.

The joint scored: the elbow (joint 3), whose candidate A and 10 degree
step the figures were chosen for. Every other joint (x7_pd --joint pan,
tilt, twist, forearm, flex or wrist: joints 0, 1, 2, 4, 5 and 6) has no
pass figures: its step run is measured as above and nothing is scored (the
wrist was scored by the elbow's figures until its own step, 5 degrees,
came with candidate A on every joint; no wrist step log existed then).
The verdict is NONE (exit status 4), which says that no
pass figures are set for the joint, named by its --joint name; C1 to C4
are printed with their values and "no figure" (JSON: their figures and met
null, their state "no figure"; "no_figures" says why), C5 as ever, and
what would leave a scored run INDETERMINATE or its figures without
evidence (the motion stop's end inside the window included) is listed as
what the measures lack ("indeterminate" in the JSON). The first line names
such a joint by its --joint name too ("joint 0 (pan)"); the elbow's logs
keep their words.

A log of x7_pd --rest-on-grid (its "# pd:" line ends with ref_grid_rad)
has its stepped reference on the encoder's grid: the nearest whole number
of ref_grid_rad from the anchor. The header's amplitude_rad and the
summary's move_amplitude are then the step asked for, and the column's
step is compared with each rounded onto that grid. Every measure is taken
against the reference in force, as ever.

A log of x7_pd --gains (its "# pd:" line ends with gains=own: the joint ran
with its own gains, candidate A's figures set for the run) has no pass
figures on any joint, the elbow included: C1 to C4's figures were chosen
for candidate A's gains. It is measured as above and never scored: the
verdict is NONE (exit status 4), whose reason says that the run used its
own gains, and the first line ends with gains=own.

Refused (nothing scored, exit status 3): wrong arguments, a log without
rows, not an x7_pd log, a log whose motion is not step (a hold or a move
log), a breakaway probe log (level=0), a ref_grid_rad that is not a
positive number, a gains key other than gains=own, a step in pd_q_ref that
disagrees
with the header's amplitude_rad or the summary's signed move_amplitude by
more than 1e-6 rad (or with a summary that says the step was not taken:
move_started other than 1 or move_refused other than 0), and a pd_q_ref
that changes more than once from the engaging row on.

usage: pd_step.py LOG.csv [--json]
exit status: 0 PASS, 1 MISS, 2 INDETERMINATE, 3 refused, 4 no pass figures
(a joint other than the elbow, or a run with its own gains: measured, not
scored)
"""

import csv
import json
import math
import sys
from decimal import Decimal, InvalidOperation

USAGE = ("usage: pd_step.py LOG.csv [--json]\n"
         "exit status: 0 PASS, 1 MISS, 2 INDETERMINATE, 3 refused (nothing "
         "scored: wrong arguments, not an x7_pd step log, a breakaway probe "
         "log, a step in pd_q_ref that disagrees with the header or the "
         "summary), 4 no pass figures (a joint other than the elbow, or a "
         "run with its own gains: measured, not scored)")
LSB = 2.0 * math.pi / 4096.0  # one encoder count [rad]
STARTED_COUNTS = 2        # C1: more than this many counts toward the ref.
START_WINDOW_S = 0.5      # C1: within this long after the step
WINDOW_S = 4.0            # the scored window after the step
SETTLE_COUNTS = 2         # C2: rows more than this from the final reading
SETTLE_S = 2.0            # C2: the settling time, at most
REST_TAIL_S = 0.5         # C2: the window's last span ...
REST_COUNTS = 1           # C2: ... within this many counts of the final
SPEED_WINDOW_S = 0.010    # C3: the peak 10 ms encoder speed's window
BESIDE_SPEED_WINDOWS_S = (0.020, 0.050)
PEAK_SPEED_RAD_S = 2.0    # C3: the peak 10 ms encoder speed, at most
OVERSHOOT_DEG = 5.0       # C4: past the reference, at most
MAX_ROW_GAP_S = 0.002     # more between rows: INDETERMINATE
PRE_REST_S = 0.5          # the starting condition: over this long ...
PRE_REST_COUNTS = 1       # ... every reading within this many counts of
#                           the anchor's count
GAP_LEAD_S = PRE_REST_S   # the gap check starts this long before the step
AMPLITUDE_MATCH_RAD = 1e-6  # the column's step against header and summary
TIME_SLACK_S = 0.0001     # the log prints t to 0.1 ms (the timing note)
OTHER_JOINTS = range(7)   # the arm's joints; the PD joint is left out
LISTED_OTHERS = 3
CRITERIA = ("C1", "C2", "C3", "C4")
EXIT_PASS, EXIT_MISS, EXIT_INDETERMINATE, EXIT_REFUSED = 0, 1, 2, 3
EXIT_NO_FIGURES = 4
CLOSING = ("contact is not recorded: this scores the rows, not whether the "
           "hands were off")
# x7_pd --joint's names, canonical arm joints 0..6.
JOINT_NAMES = dict(enumerate(("pan", "tilt", "twist", "elbow", "forearm",
                              "flex", "wrist")))
# The joints C1 to C4 score (the docstring): the elbow. Every other joint
# has no pass figures.
FIGURE_JOINTS = (3,)


def joint_name(joint):
    """x7_pd --joint's name for the joint, or "joint N" off the arm's."""
    return JOINT_NAMES.get(joint, f"joint {joint}")


def no_figures_text(joint, own_gains=False):
    if own_gains:
        return (f"no pass figures are set for a run with its own gains "
                f"(x7_pd --gains, gains=own) on the {joint_name(joint)} "
                f"(joint {joint}): C1 to C4's figures were chosen for "
                "candidate A's gains on the elbow and score its step runs "
                "only; the measures are printed, not scored")
    return (f"no pass figures are set for the {joint_name(joint)} (joint "
            f"{joint}): C1 to C4's figures were chosen for the elbow's "
            "candidate A and score the elbow's step runs only; the measures "
            "are printed, not scored")


class Refused(Exception):
    pass


def key_values(line):
    out = {}
    for token in line.split(":", 1)[1].split():
        if "=" in token:
            key, value = token.split("=", 1)
            out[key] = value
    return out


def ns(seconds):
    """Whole nanoseconds, so that the window's edges and the row gaps
    compare exactly (the log prints t to 0.1 ms)."""
    return round(seconds * 1e9)


def stamp_ns(text):
    """A feedback_time cell in whole nanoseconds, read exactly (so that an
    interval of exactly 2 ms compares as 2 ms), or None when the cell is
    empty or not a finite number."""
    try:
        x = Decimal(text)
    except (InvalidOperation, ValueError):
        return None
    return int(x.scaleb(9).to_integral_value()) if x.is_finite() else None


def stamps_of(header, rows):
    """The rows' feedback_time cells (stripped text) when the log has that
    column, else None."""
    k = {name: i for i, name in enumerate(header)}.get("feedback_time")
    if k is None:
        return None
    return [r[k].strip() if k < len(r) else "" for r in rows]


def row_intervals(tn, fn, pairs):
    """The row gap rule over the pairs of consecutive rows (i, i + 1), i in
    pairs: (the largest interval [ns] and its i, or None and None; the i
    whose interval the stamps do not give). The interval is the
    difference of the rows' feedback_time stamps fn [ns] when the log has
    them, of their t [ns] (tn) otherwise."""
    if fn is None:
        known, unknown = [(tn[i + 1] - tn[i], i) for i in pairs], []
    else:
        def given(i):
            return (fn[i] is not None and fn[i + 1] is not None
                    and fn[i + 1] > fn[i])
        known = [(fn[i + 1] - fn[i], i) for i in pairs if given(i)]
        unknown = [i for i in pairs if not given(i)]
    gap, at = max(known) if known else (None, None)
    return gap, at, unknown


def unknown_cause(t, texts, fn, i):
    """Why the feedback_time stamps of the rows i and i + 1 give no
    interval."""
    bad = [f"the row at t={t[k]:.4f} s " + (
        f"has the stamp \"{texts[k]}\", not a number" if texts[k]
        else "has no stamp") for k in (i, i + 1) if fn[k] is None]
    if bad:
        return "; ".join(bad)
    return f"the stamps {texts[i]} and {texts[i + 1]} s do not increase"


def count(q):
    """Whole encoder counts, half away from zero (std::lround)."""
    c = int(math.floor(abs(q) / LSB + 0.5))
    return c if q >= 0 else -c


def counts(x):
    return f"{x} count" if x == 1 else f"{x} counts"


def read_log(path):
    comments, rows, header = [], [], None
    try:
        with open(path, newline="") as f:
            for line in f:
                if line.startswith("#"):
                    comments.append(line.rstrip("\n"))
                elif header is None:
                    header = next(csv.reader([line]))
                else:
                    rows.append(next(csv.reader([line])))
    except OSError as e:
        raise Refused(f"{path}: {e.strerror}") from None
    if header is None or not rows:
        raise Refused(f"{path}: no rows")
    pd = [c for c in comments if c.startswith("# pd:")]
    summary = [c for c in comments if c.startswith("# pd_summary:")]
    if len(pd) != 1 or len(summary) != 1:
        raise Refused(f"{path}: not an x7_pd log (pd/pd_summary lines)")
    pd = key_values(pd[0])
    if pd.get("level") == "0" or any(c.startswith("# probe:")
                                     for c in comments):
        raise Refused(f"{path}: a breakaway probe log (level=0), not a PD "
                      "step run")
    if pd.get("motion") != "step":
        raise Refused(f"{path}: motion={pd.get('motion')}, not a step run")
    stop = [c for c in comments if c.startswith("# motion_stop_summary:")]
    return (header, rows, pd, key_values(summary[0]),
            key_values(stop[0]) if stop else {})


def columns_of(path, header, rows, joint):
    col = {name: i for i, name in enumerate(header)}
    names = ["t", "released", "pd_q_ref", "pd_v", "pd_tau", "pd_clamped",
             f"dqservo{joint}", f"tau_meas{joint}"]
    names += [f"q{j}" for j in sorted(set(OTHER_JOINTS) | {joint})]
    missing = [n for n in names if n not in col]
    if missing:
        raise Refused(f"{path}: no column {', '.join(missing)}")
    try:
        return {n: [float(r[col[n]]) for r in rows] for n in names}
    except (ValueError, IndexError):
        raise Refused(f"{path}: a row that does not parse") from None


def peak_speed(tn, q, idx, window_ns):
    """(largest |q_j - q_i| / (t_j - t_i), its row i) over the rows idx (a
    run of consecutive rows), j the first later row of idx with
    t_j >= t_i + window: both rows of a pair inside idx; None when no row
    of idx has one."""
    best, j, last = None, idx[0], idx[-1]
    for i in idx:
        j = max(j, i + 1)
        while j <= last and tn[j] < tn[i] + window_ns:
            j += 1
        if j > last:
            break
        v = abs(q[j] - q[i]) / ((tn[j] - tn[i]) / 1e9)
        if best is None or v > best[0]:
            best = (v, i)
    return best


def largest_abs(values, idx):
    """(largest |values[i]|, its first row) over idx."""
    i = max(idx, key=lambda k: abs(values[k]))
    return abs(values[i]), i


def rest_of(t, tn, q, c_anchor, hi):
    """The starting condition's figures over the rows with
    hi - 0.5 s <= t <= hi [ns]: the largest |count(q) - c_anchor|, its
    signed value in counts and degrees, the time of its first row and how
    long before hi; None when there is no such row."""
    rows = [i for i in range(len(tn)) if hi - ns(PRE_REST_S) <= tn[i] <= hi]
    if not rows:
        return None
    i = max(rows, key=lambda k: abs(count(q[k]) - c_anchor))
    off = count(q[i]) - c_anchor
    return {"largest_counts": abs(off), "signed_counts": off,
            "signed_deg": math.degrees(off * LSB), "t": t[i],
            "before_s": (hi - tn[i]) / 1e9, "rows": len(rows),
            "span_s": PRE_REST_S, "figure_counts": PRE_REST_COUNTS}


def analyse(path):
    """The step run measured, and scored on the elbow only
    (FIGURE_JOINTS) with candidate A's gains; on any other joint, and in a
    run with its own gains (gains=own), every figure, outcome and verdict
    is left out (the verdict NONE, the docstring)."""
    result = measure(path)
    joint = result["joint"]
    if joint in FIGURE_JOINTS and not result["own_gains"]:
        return result
    result["verdict"] = "NONE"
    result["no_figures"] = no_figures_text(joint, result["own_gains"])
    cr = result["criteria"]
    if cr is not None:
        for k, keys in (("C1", ("figure",)), ("C2", ("figure_s",
                                                     "tail_figure")),
                        ("C3", ("figure",)), ("C4", ("figure_deg",))):
            for key in keys:
                cr[k][key] = None
            cr[k].update(met=None, state="no figure", not_scored_because=[])
    return result


def measure(path):
    """The step run measured and, on a joint in FIGURE_JOINTS, scored."""
    header, rows, pd, summary, stop = read_log(path)
    try:
        joint = int(pd["joint"])
        setting = {"level": pd["level"], "kp": float(pd["kp"]),
                   "kd": float(pd["kd"]), "cap_nm": float(pd["cap_nm"]),
                   "ramp_s": float(pd["ramp_s"]),
                   "amplitude_rad": float(pd["amplitude_rad"]),
                   "move_delay_s": float(pd["move_delay_s"])}
    except (KeyError, ValueError):
        raise Refused(f"{path}: a \"# pd:\" line without joint, level, kp, "
                      "kd, cap_nm, ramp_s, amplitude_rad or move_delay_s") \
            from None
    grid = None
    if "ref_grid_rad" in pd:
        try:
            grid = float(pd["ref_grid_rad"])
        except ValueError:
            grid = float("nan")
        if not (math.isfinite(grid) and grid > 0.0):
            raise Refused(f"{path}: ref_grid_rad={pd['ref_grid_rad']} is "
                          "not a positive number")
    # x7_pd --gains: the joint ran with its own gains (never scored)
    own_gains = "gains" in pd
    if own_gains and pd["gains"] != "own":
        raise Refused(f"{path}: gains={pd['gains']} is not gains=own (the "
                      "only value x7_pd --gains writes)")

    def in_force(amplitude):
        """The step asked for as the reference takes it: on the grid."""
        return amplitude if grid is None else grid * round(amplitude / grid)

    c = columns_of(path, header, rows, joint)
    t, tn = c["t"], [ns(x) for x in c["t"]]
    # the row gap rule's interval lengths only (see the docstring)
    texts = stamps_of(header, rows)
    fn = None if texts is None else [stamp_ns(x) for x in texts]
    q, q_ref, tau = c[f"q{joint}"], c["pd_q_ref"], c["pd_tau"]
    n = len(rows)
    name = joint_name(joint)
    figures = joint in FIGURE_JOINTS and not own_gains
    result = {"log": path, "joint": joint, "setting": setting,
              "own_gains": own_gains,
              "t_marker": None, "t_engage": None, "anchor": None,
              "step": None, "not_taken": None, "window": None,
              "verdict": "INDETERMINATE", "scored": False,
              "indeterminate": [], "lacking_evidence": [], "criteria": None,
              "did_not_start": None, "notes": [], "beside": None,
              "contact": CLOSING}
    why = result["indeterminate"]
    marker = next((i for i, r in enumerate(c["released"]) if r == 1), None)
    if marker is None:
        why.append("no release marker: released never goes from 0 to 1")
        return result
    engage = marker + 1
    result["t_marker"] = t[marker]
    if engage == n:
        why.append("the run ends on the release marker's row: no engaging "
                   "row")
        return result
    result["t_engage"] = t[engage]
    anchor = q_ref[engage]
    c_anchor = count(anchor)
    result["anchor"] = {"pd_q_ref": anchor, "count": c_anchor}

    changes = [i for i in range(engage + 1, n) if q_ref[i] != q_ref[i - 1]]
    if len(changes) > 1:
        at = ", ".join(f"t={t[i]:.4f}" for i in changes[:3])
        more = ", ..." if len(changes) > 3 else ""
        raise Refused(f"{path}: pd_q_ref changes {len(changes)} times from "
                      f"the engaging row on ({at}{more} s): a step run "
                      "changes it once")
    if stop.get("stopped") == "1":
        stop_t = float(stop["t"])
        stop_what = (f"the motion stop ended the run at t={stop_t:.4f} s "
                     f"({stop.get('kind')}, joint {stop.get('joint')})")
    else:
        stop_t, stop_what = None, None
    try:
        expected = float(summary.get("move_t0", "-1"))
    except ValueError:
        expected = -1.0
    source = "the summary's move_t0"
    if expected < 0:
        expected = t[marker] + setting["move_delay_s"]
        source = "the marker row's time plus move_delay_s"
    if not changes:
        refused = summary.get("move_refused")
        if refused == "1" and pd.get("lift_only") == "1":
            # x7_pd --lift-only: the room or the lift refused it (the
            # "# pd_lift:" line says which; not read here)
            why.append("the step was refused (move_refused=1: no room to "
                       "the joint's limit, or with --lift-only not a lift "
                       "against gravity): pd_q_ref stays at the anchor; "
                       "the run is a plain hold (pd_hold.py scores it)")
        elif refused == "1":
            why.append("the step was refused (move_refused=1: no room to "
                       "the joint's limit): pd_q_ref stays at the anchor; "
                       "the run is a plain hold (pd_hold.py scores it)")
        elif refused == "2":
            why.append(f"the step was not taken: the {name} was not at rest "
                       "on its anchor when its time came (move_refused=2); "
                       "the run is a plain hold (pd_hold.py scores it)")
            due = next((i for i in range(n) if tn[i] > ns(expected)), None)
            result["not_taken"] = {
                "due_t": expected, "due_from": source,
                "decision_t": None if due is None else t[due],
                "rest": rest_of(t, tn, q, c_anchor,
                                ns(expected) if due is None else tn[due])}
        elif refused == "3":
            # x7_pd --lift-only: at rest when its time came, but the step
            # would not have lifted the arm against gravity then
            why.append(f"the step was not taken: with --lift-only it would "
                       f"not have lifted the arm against gravity when its "
                       f"time came, the {name} at rest on its anchor "
                       "(move_refused=3); the run is a plain hold "
                       "(pd_hold.py scores it)")
        else:
            why.append(f"no step row: pd_q_ref stays at the anchor to the "
                       f"last row at t={t[-1]:.4f} s (the summary says "
                       f"move_started={summary.get('move_started')})")
        if stop_what is not None:
            why.append(stop_what)
        return result

    step = changes[0]
    ref = q_ref[step]
    d = ref - anchor
    on_grid = "" if grid is None else f" on the grid of {pd['ref_grid_rad']}"
    if abs(abs(d) - in_force(setting["amplitude_rad"])) > AMPLITUDE_MATCH_RAD:
        raise Refused(f"{path}: the step in pd_q_ref, {d:+.9f} rad at "
                      f"t={t[step]:.4f} s, disagrees with the header's "
                      f"amplitude_rad={pd['amplitude_rad']}{on_grid} (by "
                      f"more than {AMPLITUDE_MATCH_RAD:g} rad)")
    if summary.get("move_started") != "1":
        raise Refused(f"{path}: pd_q_ref steps at t={t[step]:.4f} s but the "
                      f"summary says move_started="
                      f"{summary.get('move_started')}")
    if summary.get("move_refused", "0") != "0":
        raise Refused(f"{path}: pd_q_ref steps at t={t[step]:.4f} s but the "
                      f"summary says move_refused={summary['move_refused']}")
    try:
        summary_amplitude = float(summary["move_amplitude"])
    except (KeyError, ValueError):
        raise Refused(f"{path}: a \"# pd_summary:\" line without "
                      "move_amplitude") from None
    if abs(d - in_force(summary_amplitude)) > AMPLITUDE_MATCH_RAD:
        raise Refused(f"{path}: the step in pd_q_ref, {d:+.9f} rad at "
                      f"t={t[step]:.4f} s, disagrees with the summary's "
                      f"move_amplitude={summary['move_amplitude']}{on_grid} "
                      f"(by more than {AMPLITUDE_MATCH_RAD:g} rad)")
    sign = 1 if d > 0 else -1
    before = step - 1
    s0 = tn[step]
    we = s0 + ns(WINDOW_S)
    # the window: the run of rows from the step row to its end, none after
    last = step
    while last + 1 < n and tn[last + 1] <= we:
        last += 1
    idx = list(range(step, last + 1))
    rest = rest_of(t, tn, q, c_anchor, s0)
    c_step = count(q[before])
    result["step"] = {
        "t": t[step], "after_engage_s": (s0 - tn[engage]) / 1e9,
        "after_marker_s": (s0 - tn[marker]) / 1e9,
        "signed_rad": d, "signed_deg": math.degrees(d), "pd_q_ref": ref,
        "reading": q[before], "reading_count": c_step, "rest": rest}

    if (t[step] < expected - TIME_SLACK_S
            or t[before] > expected + TIME_SLACK_S):
        result["notes"].append(
            f"the step row (t={t[step]:.4f} s) is not the first row after "
            f"{source}, t={expected:.4f} s")

    g0 = s0 - ns(GAP_LEAD_S)
    pairs = [i for i in range(n - 1) if tn[i] < we and tn[i + 1] > g0]
    gap, gap_at, unknown = row_intervals(tn, fn, pairs)
    source = "t" if fn is None else "feedback_time"
    result["window"] = {
        "start": t[step], "end": we / 1e9, "rows": len(idx),
        "largest_gap_s": None if gap is None else gap / 1e9,
        "largest_gap_from_t": None if gap is None else t[gap_at],
        "largest_gap_to_t": None if gap is None else t[gap_at + 1],
        "gap_source": source}

    # What leaves the trajectory's figures without evidence: (the reason,
    # its short form).
    lacking = []
    if tn[-1] < we:
        ends = (tn[-1] - s0) / 1e9
        lacking.append((f"the window is not fully inside the run: its last "
                        f"row is at t={t[-1]:.4f} s, {ends:.4f} s of the "
                        f"window's {WINDOW_S:g} s after the step",
                        f"the run ends {ends:.4f} s after the step"))
    if gap is not None and gap > ns(MAX_ROW_GAP_S):
        if fn is None:
            between = (f"{gap / 1e6:.1f} ms between the rows at "
                       f"t={t[gap_at]:.4f} and {t[gap_at + 1]:.4f} s")
        else:
            between = (f"{gap / 1e6:.3f} ms between the rows at "
                       f"t={t[gap_at]:.4f} and {t[gap_at + 1]:.4f} s by "
                       "their feedback_time stamps")
        lacking.append((f"rows missing around the step: {between} (more "
                        f"than {MAX_ROW_GAP_S * 1e3:g} ms, from "
                        f"{GAP_LEAD_S:g} s before the step to the window's "
                        "end)", between))
    if unknown:
        i = unknown[0]
        between = (f"no feedback_time interval between the rows at "
                   f"t={t[i]:.4f} and {t[i + 1]:.4f} s")
        more = ("" if len(unknown) == 1
                else f"{len(unknown)} such intervals ")
        lacking.append((f"interval between rows not established around the "
                        f"step: {between} ({unknown_cause(t, texts, fn, i)}; "
                        f"{more}from {GAP_LEAD_S:g} s before the step to "
                        "the window's end)", between))
    if rest["largest_counts"] > PRE_REST_COUNTS:
        where = ("on the step row" if rest["before_s"] == 0 else
                 f"{rest['before_s']:.4f} s before the step row")
        lacking.append((
            f"not a step from the tested starting condition: the reading at "
            f"t={rest['t']:.4f} s ({where}) lies "
            f"{rest['signed_counts']:+d} counts "
            f"({rest['signed_deg']:+.2f} deg) from the anchor's count, more "
            f"than {counts(PRE_REST_COUNTS)}; the program takes the step "
            f"only when every reading over the {PRE_REST_S:g} s before the "
            f"step row and on it lies within {counts(PRE_REST_COUNTS)} of "
            "the anchor's (an older log, a tampered one, or a defect)",
            f"not at rest on the anchor: {rest['signed_counts']:+d} counts "
            f"at t={rest['t']:.4f} s"))

    fired = stop_t is not None and ns(stop_t) <= we
    if stop_t is not None and not fired:
        result["notes"].append(f"{stop_what}, after the window")
    if not fired or not figures:
        why.extend(reason for reason, _ in lacking)

    # The measures, over the window's rows (all of them scored or not).
    def after(i):
        return (tn[i] - s0) / 1e9

    toward = {i: sign * (count(q[i]) - c_step) for i in idx}
    c1 = max(toward[i] for i in idx if tn[i] <= s0 + ns(START_WINDOW_S))
    started = c1 > STARTED_COUNTS
    first_toward = next((i for i in idx if toward[i] > STARTED_COUNTS), None)
    fin = idx[-1]
    c_final = count(q[fin])
    off = [i for i in idx if abs(count(q[i]) - c_final) > SETTLE_COUNTS]
    settle_ns = tn[off[-1]] - s0 if off else 0
    tail = [abs(count(q[i]) - c_final) for i in idx
            if tn[i] >= s0 + ns(WINDOW_S - REST_TAIL_S)]
    tail_max = max(tail) if tail and tn[-1] >= we else None
    c2 = (settle_ns <= ns(SETTLE_S) and tail_max is not None
          and tail_max <= REST_COUNTS)
    speed = peak_speed(tn, q, idx, ns(SPEED_WINDOW_S))
    c3 = (speed is not None and speed[0] <= PEAK_SPEED_RAD_S
          and not fired)
    over_deg = math.degrees(max(0.0, max(sign * (q[i] - ref) for i in idx)))
    c4 = over_deg <= OVERSHOOT_DEG
    residual = sign * (ref - q[fin])
    stop_info = None
    if fired:
        stop_info = {"kind": stop.get("kind"), "joint": int(stop["joint"]),
                     "value": float(stop["value"]),
                     "limit": float(stop["limit"]), "t": stop_t,
                     "after_step_s": (ns(stop_t) - s0) / 1e9}

    scored = not why and figures
    result["scored"] = scored
    tags = [tag for _, tag in lacking]
    if not scored:
        states = {k: (None, "not scored") for k in CRITERIA}
    elif lacking:
        # (only when the motion stop fired inside the window: otherwise the
        # conditions made the run INDETERMINATE above) C3's miss stands,
        # C1, C2 and C4 lack evidence
        result["lacking_evidence"] = [reason for reason, _ in lacking]
        states = {k: (None, "not scored") for k in ("C1", "C2", "C4")}
        states["C3"] = (False, "not met")
    else:
        states = {"C1": (started, "met" if started else "not met"),
                  "C3": (c3, "met" if c3 else "not met")}
        for k, met in (("C2", c2), ("C4", c4)):
            states[k] = ((met, "met" if met else "not met") if started
                         else (None, "not applicable"))
    result["criteria"] = {
        "C1": {"value": c1, "figure": STARTED_COUNTS,
               "window_s": START_WINDOW_S},
        "C2": {"settling_s": settle_ns / 1e9, "figure_s": SETTLE_S,
               "final_q": q[fin], "final_count": c_final,
               "tail_max_counts": tail_max, "tail_figure": REST_COUNTS,
               "tail_s": REST_TAIL_S},
        "C3": {"value": None if speed is None else speed[0],
               "after_s": None if speed is None else after(speed[1]),
               "window_s": SPEED_WINDOW_S, "figure": PEAK_SPEED_RAD_S,
               "motion_stop": stop_info},
        "C4": {"value_deg": over_deg, "figure_deg": OVERSHOOT_DEG},
        "C5": {"value_deg": math.degrees(residual),
               "value_counts": residual / LSB,
               "side": ("short" if residual > 0 else
                        "past" if residual < 0 else "on the reference")}}
    for k, (met, state) in states.items():
        result["criteria"][k]["met"] = met
        result["criteria"][k]["state"] = state
        result["criteria"][k]["not_scored_because"] = (
            tags if state == "not scored" else [])
    if scored:
        if result["criteria"]["C1"]["met"] is False:
            answer = (f"the PD's answer at the end of the window is "
                      f"{tau[fin]:+.4f} Nm (cap {setting['cap_nm']:g} Nm)")
            if first_toward is None:
                result["did_not_start"] = (
                    f"did not start: the {name} stayed where it was; "
                    f"{answer}")
            else:
                result["did_not_start"] = (
                    f"did not start within {START_WINDOW_S:g} s: the "
                    f"{name} first read more than {STARTED_COUNTS} counts "
                    f"toward the reference {after(first_toward):.4f} s "
                    f"after the step; {answer}")
        met = [x["met"] for x in result["criteria"].values()
               if "met" in x and x["met"] is not None]
        result["verdict"] = ("PASS" if all(met) and len(met) == 4
                             else "MISS")

    meas = c[f"tau_meas{joint}"]
    beside_speeds = []
    for w in BESIDE_SPEED_WINDOWS_S:
        s = peak_speed(tn, q, idx, ns(w))
        beside_speeds.append({"window_s": w,
                              "value": None if s is None else s[0],
                              "after_s": None if s is None else after(s[1])})
    dqs, dqs_at = largest_abs(c[f"dqservo{joint}"], idx)
    pdv, pdv_at = largest_abs(c["pd_v"], idx)
    tm, tm_at = largest_abs(meas, idx)
    clamped = [i for i in idx if c["pd_clamped"][i] == 1]
    others = []
    for j in OTHER_JOINTS:
        if j == joint:
            continue
        qj = c[f"q{j}"]
        others.append({"joint": j, "max_deg": math.degrees(
            max(abs(qj[i] - qj[before]) for i in idx))})
    others.sort(key=lambda x: (-x["max_deg"], x["joint"]))
    result["beside"] = {
        "peak_encoder_speeds": beside_speeds,
        "max_abs_dqservo": {"column": f"dqservo{joint}", "value": dqs,
                            "after_s": after(dqs_at)},
        "max_abs_pd_v": {"value": pdv, "after_s": after(pdv_at)},
        "start_delay_s": None if first_toward is None else after(first_toward),
        "pd_clamped": {"rows": len(clamped),
                       "last_after_s": after(clamped[-1]) if clamped
                       else None},
        "pd_tau_step_row": tau[step],
        "tau_meas": {"column": f"tau_meas{joint}", "max_abs": tm,
                     "max_abs_after_s": after(tm_at), "end": meas[fin]},
        "other_joints": others}
    return result


def speed_name(window_s):
    return f"peak {window_s * 1e3:g} ms encoder speed"


def and_list(items):
    return (items[0] if len(items) == 1 else
            f"{', '.join(items[:-1])} and {items[-1]}")


def miss_names(r):
    cr, out = r["criteria"], []
    if cr["C1"]["met"] is False:
        out.append(f"C1 started: {counts(cr['C1']['value'])} toward the "
                   f"reference within {cr['C1']['window_s']:g} s, figure more "
                   f"than {counts(cr['C1']['figure'])}")
    if cr["C2"]["met"] is False:
        c2 = cr["C2"]
        parts = []
        if c2["settling_s"] > c2["figure_s"]:
            parts.append(f"settling time {c2['settling_s']:.4f} s, figure "
                         f"{c2['figure_s']:g} s")
        if c2["tail_max_counts"] > c2["tail_figure"]:
            parts.append(f"last {c2['tail_s']:g} s up to "
                         f"{counts(c2['tail_max_counts'])} from the final "
                         f"reading, figure {counts(c2['tail_figure'])}")
        out.append("C2 at rest: " + ", ".join(parts))
    if cr["C3"]["met"] is False:
        c3, parts = cr["C3"], []
        if c3["value"] is not None and c3["value"] > c3["figure"]:
            parts.append(f"{speed_name(c3['window_s'])} {c3['value']:.4f} "
                         f"rad/s, figure {c3['figure']:g} rad/s")
        if c3["motion_stop"] is not None:
            parts.append(stop_text(c3["motion_stop"]))
        out.append("C3 speed: " + ", ".join(parts))
    if cr["C4"]["met"] is False:
        out.append(f"C4 overshoot {cr['C4']['value_deg']:.4f} deg, figure "
                   f"{cr['C4']['figure_deg']:g} deg")
    return out


def interval_text(w):
    """The largest interval between rows, as printed: to 0.1 ms from t, to
    the microsecond from the feedback_time stamps."""
    if w["gap_source"] == "t":
        return f"{w['largest_gap_s'] * 1e3:.1f} ms"
    return f"{w['largest_gap_s'] * 1e3:.3f} ms ({w['gap_source']})"


def stop_text(s):
    unit = "rad/s" if s["kind"] == "speed" else "rad"
    return (f"the motion stop fired at t={s['t']:.4f} s, "
            f"{s['after_step_s']:.4f} s after the step ({s['kind']}, joint "
            f"{s['joint']}, value {s['value']:.4f} {unit}, limit "
            f"{s['limit']:g} {unit})")


def render(r):
    s = r["setting"]
    figures = r["verdict"] != "NONE"
    joint = (f"joint {r['joint']}" if figures
             else f"joint {r['joint']} ({joint_name(r['joint'])})")
    lines = [f"{r['log']}: reference-step response of a PD step run on "
             f"{joint}, level={s['level']} kp={s['kp']:g} "
             f"kd={s['kd']:g} cap_nm={s['cap_nm']:g} ramp_s={s['ramp_s']:g} "
             f"amplitude_rad={s['amplitude_rad']:g} "
             f"move_delay_s={s['move_delay_s']:g}"
             + (" gains=own" if r["own_gains"] else "")]
    a, st, w, nt = r["anchor"], r["step"], r["window"], r["not_taken"]
    if a is not None:
        lines.append(f"  marker row t={r['t_marker']:.4f} s, engaging row "
                     f"t={r['t_engage']:.4f} s; anchor pd_q_ref "
                     f"{a['pd_q_ref']:+.6f} rad = count {a['count']:+d}")
    if nt is not None:
        rest = nt["rest"]
        if nt["decision_t"] is None:
            span = (f"over the {PRE_REST_S:g} s up to it (no row after it)")
        else:
            span = (f"over the {PRE_REST_S:g} s up to the first row after "
                    f"it (t={nt['decision_t']:.4f} s), that row included")
        found = ("no rows" if rest is None else
                 f"the largest |reading - anchor's count| is "
                 f"{counts(rest['largest_counts'])}: "
                 f"{rest['signed_counts']:+d} counts "
                 f"({rest['signed_deg']:+.2f} deg) at t={rest['t']:.4f} s "
                 f"(the starting condition: at most "
                 f"{counts(rest['figure_counts'])})")
        lines.append(f"  step due at t={nt['due_t']:.4f} s ({nt['due_from']})"
                     f", not taken; {span}, {found}")
    if st is not None:
        lines.append(f"  step row t={st['t']:.4f} s: "
                     f"{st['after_engage_s']:.4f} s after the engaging row, "
                     f"{st['after_marker_s']:.4f} s after the marker row; "
                     f"step {st['signed_deg']:+.4f} deg to pd_q_ref "
                     f"{st['pd_q_ref']:+.6f} rad")
        lines.append(f"  reading at the step (the row before the step row) "
                     f"{st['reading']:+.6f} rad = count "
                     f"{st['reading_count']:+d}; largest |reading - anchor's "
                     f"count| over the {PRE_REST_S:g} s before the step row "
                     f"and on the step row "
                     f"{counts(st['rest']['largest_counts'])} (the starting "
                     f"condition: at most {counts(PRE_REST_COUNTS)})")
        gap = ("" if w["largest_gap_s"] is None else
               f"; largest interval between rows from {GAP_LEAD_S:g} s "
               f"before the step {interval_text(w)}")
        lines.append(f"  window [{w['start']:.4f}, {w['end']:.4f}] s: "
                     f"{w['rows']} rows{gap}")
    cr = r["criteria"]
    if not figures:
        lines.append(f"verdict: NONE ({r['no_figures']})")
        lines += [f"  the measures lack: {x}" for x in r["indeterminate"]]
    elif r["verdict"] == "INDETERMINATE":
        lines.append("verdict: INDETERMINATE (earns nothing)")
        lines += [f"  why: {x}" for x in r["indeterminate"]]
    elif r["verdict"] == "MISS":
        line = f"verdict: MISS ({'; '.join(miss_names(r))})"
        unscored = [k for k in CRITERIA if cr[k]["state"] == "not scored"]
        if unscored:
            line += (f"; the other figures lack evidence: "
                     f"{and_list(unscored)} not scored ("
                     f"{'; '.join(cr[unscored[0]]['not_scored_because'])})")
        lines.append(line)
        lines += [f"  why not scored: {x}" for x in r["lacking_evidence"]]
    else:
        lines.append("verdict: PASS")
    if r["did_not_start"] is not None:
        lines.append(f"  {r['did_not_start']}")
    if cr is not None:
        def state(x):
            if x["state"] == "not scored" and r["verdict"] == "MISS":
                return f"not scored ({'; '.join(x['not_scored_because'])})"
            return {"met": "met", "not met": "NOT MET",
                    "not applicable": "not applicable (did not start)",
                    "not scored": "not scored"}[x["state"]]
        c1, c2, c3, c4, c5 = (cr[k] for k in ("C1", "C2", "C3", "C4", "C5"))
        none = ("(no figure with its own gains)" if r["own_gains"]
                else f"(no figure on the {joint_name(r['joint'])})")
        lines.append(f"  C1 started:   largest move toward the reference "
                     f"within {c1['window_s']:g} s of the step "
                     f"{counts(c1['value'])} " + (
                         f"(figure: more than {counts(c1['figure'])}): "
                         f"{state(c1)}" if figures else none))
        tail = ("n/a (the run ends first)" if c2["tail_max_counts"] is None
                else counts(c2["tail_max_counts"]))
        if figures:
            lines.append(f"  C2 at rest:   settling time "
                         f"{c2['settling_s']:.4f} s (figure: at most "
                         f"{c2['figure_s']:g} s); last {c2['tail_s']:g} s "
                         f"within {tail} of the final reading count "
                         f"{c2['final_count']:+d} (figure: at most "
                         f"{counts(c2['tail_figure'])}): {state(c2)}")
        else:
            lines.append(f"  C2 at rest:   settling time "
                         f"{c2['settling_s']:.4f} s; last {c2['tail_s']:g} s "
                         f"within {tail} of the final reading count "
                         f"{c2['final_count']:+d} {none}")
        peak = ("n/a" if c3["value"] is None else
                f"{c3['value']:.4f} rad/s, {c3['after_s']:.4f} s after the "
                "step")
        stopped = ("the motion stop did not fire by the window's end"
                   if c3["motion_stop"] is None
                   else stop_text(c3["motion_stop"]))
        lines.append(f"  C3 speed:     {speed_name(c3['window_s'])} {peak}"
                     + (f" (figure: at most {c3['figure']:g} rad/s); "
                        f"{stopped}: {state(c3)}" if figures
                        else f"; {stopped} {none}"))
        lines.append(f"  C4 overshoot: largest excursion past the reference "
                     f"{c4['value_deg']:.4f} deg " + (
                         f"(figure: at most {c4['figure_deg']:g} deg): "
                         f"{state(c4)}" if figures else none))
        lines.append(f"  C5 residual:  {c5['value_deg']:+.4f} deg = "
                     f"{c5['value_counts']:+.1f} counts, {c5['side']} "
                     "(recorded, no figure)")
    lines += [f"  note: {x}" for x in r["notes"]]
    b = r["beside"]
    if b is not None:
        lines.append("  beside, with no criterion on them:")
        lines.append("    " + ", ".join(
            f"{speed_name(x['window_s'])} " + (
                "n/a" if x["value"] is None else
                f"{x['value']:.4f} rad/s at {x['after_s']:.4f} s")
            for x in b["peak_encoder_speeds"]) + " after the step")
        dq, pv = b["max_abs_dqservo"], b["max_abs_pd_v"]
        lines.append(f"    largest |{dq['column']}| {dq['value']:.4f} rad/s "
                     f"at {dq['after_s']:.4f} s, largest |pd_v| "
                     f"{pv['value']:.4f} rad/s at {pv['after_s']:.4f} s "
                     "after the step")
        delay = ("never" if b["start_delay_s"] is None else
                 f"{b['start_delay_s']:.4f} s after the step")
        lines.append(f"    start delay (the first reading more than "
                     f"{counts(STARTED_COUNTS)} toward the reference): "
                     f"{delay}")
        pc = b["pd_clamped"]
        last = ("" if pc["last_after_s"] is None else
                f", the last {pc['last_after_s']:.4f} s after the step")
        lines.append(f"    rows with pd_clamped = 1 from the step on: "
                     f"{pc['rows']}{last}; pd_tau on the step row "
                     f"{b['pd_tau_step_row']:+.4f} Nm")
        m = b["tau_meas"]
        lines.append(f"    {m['column']}: largest magnitude "
                     f"{m['max_abs']:.4f} Nm at {m['max_abs_after_s']:.4f} s "
                     f"after the step, {m['end']:+.4f} Nm at the window's "
                     "end")
        lines.append("    other arm joints, largest displacement from the "
                     "reading at the step: " + ", ".join(
                         f"joint {x['joint']} {x['max_deg']:.2f} deg"
                         for x in b["other_joints"][:LISTED_OTHERS]))
    lines.append(f"  {r['contact']}")
    return "\n".join(lines)


def main(argv):
    args = [a for a in argv[1:] if a != "--json"]
    if len(args) != 1 or args[0].startswith("--"):
        print(USAGE, file=sys.stderr)
        return EXIT_REFUSED
    try:
        result = analyse(args[0])
    except Refused as e:
        print(e, file=sys.stderr)
        return EXIT_REFUSED
    print(json.dumps(result, indent=1) if "--json" in argv else render(result))
    return {"PASS": EXIT_PASS, "MISS": EXIT_MISS,
            "NONE": EXIT_NO_FIGURES}.get(result["verdict"],
                                         EXIT_INDETERMINATE)


if __name__ == "__main__":
    sys.exit(main(sys.argv))
