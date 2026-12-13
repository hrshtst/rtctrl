#!/usr/bin/env python3
"""The hands-off hold of an x7_pd log, scored: PASS, MISS or INDETERMINATE.

The three criteria H1 to H3 below and their 6 s window are the owner's
criteria of 2026-12-03 for candidate A's first hands-off hold; the same
three measures as the simulation's hold cases in
tests/integration/joint_pd_elbow_sim_test.cpp, Part 5. They score any hold
log of either joint (the ladder's levels as well as candidate A), so that
earlier logs can be checked against them: the elbow's (joint 3) and the
wrist's (joint 6).

Every other joint (x7_pd --joint pan, tilt, twist, forearm or flex: joints
0, 1, 2, 4 and 5) has no pass figures: its log is measured as below and
nothing is scored. The verdict is NONE (exit status 4), which says that no
pass figures are set for the joint, named by its --joint name; H1 to H3
are printed with their values and "no figure" (JSON: their figures, met
and H3's would_meet_2026_12_03 null, "decides" false; "no_figures" says
why), and what would make a scored run INDETERMINATE is listed as what
the measures lack ("indeterminate" in the JSON). The rule (--rule) is
still named, and decides nothing there.

The window is [t_engage + ramp_s + 0.5, t_engage + ramp_s + 6.5) s, where
t_engage is the time of the engaging row (the first row after the first
row with released = 1: the PD anchors its reference pd_q_ref there and
ramps its gains in over ramp_s from the "# pd:" line). On the PD joint's
columns (the "# pd:" line's joint: q3 on the elbow, q6 on the wrist, q0 on
the pan):

  H1 encoder  every reading within one count either side of the
              reference's count, max |round(q/LSB) - round(pd_q_ref/LSB)|
              <= 1 with LSB = 2 pi / 4096 rad, each row against its own
              pd_q_ref, rounded half away from zero as the simulation's
              std::lround;
  H2 answer   max |pd_tau| <= 0.12 Nm (the PD's feedback torque after its
              cap);
  H3 ripple   RMS(pd_tau over the window's last 2 s) <= 1.5 x RMS(pd_tau
              over its first 2 s), applied as written: 0 and 0 meet it,
              0 followed by anything above 0 does not (a note says so
              where H3 decides).

Two rules say which criteria decide (--rule; the output names the rule
used, the JSON under "rule"):

  2026-12-04  the default: H1 and H2 decide; H3 is recorded, with no
              figure. Its two RMS values and their ratio are printed,
              with what the 2026-12-03 rule's figure would have said
              (JSON: "decides" false, "met" null,
              "would_meet_2026_12_03"); it never makes a MISS. This is
              the owner's decision of 2026-12-04: under the first rule
              H3's figure missed a quiet hold on 2026-12-04 (ratio
              1.5042) by one-count flicker, the share of readings off
              the reference's count growing from 0.35 % to 0.80 %;
  2026-12-03  the original rule: H1, H2 and H3 decide. Kept so that a
              log scored under it replays to its recorded verdict (that
              hold's MISS among them).

Verdict: PASS when the criteria that decide are all met; MISS when one
or more is not (each named with its value and figure); INDETERMINATE,
which earns nothing, when
the release marker is missing, the last row is before the window's end
(how much of the window there is is reported), the motion stop ended the
run before the window's end, or more than 2 ms separate two consecutive
rows anywhere in the window (any interval between rows that overlaps the
window; the largest is reported, with where). The measures of an
INDETERMINATE run are still printed, over the rows it has, as "not
scored". The tool checks that pd_q_ref stays constant from the engaging
row on and says so when it does not.

The row gap rule measures each interval as the difference of the two
rows' feedback_time stamps (the cycle's feedback, 6 decimals) when the
log has that column, and of their t otherwise: t is printed to 0.1 ms,
and the reviewer found on 2026-12-03 that this rounding showed a
1.584 ms interval in the window of the first hardware hold at candidate A
as 1.5 ms. Which intervals count is still decided by t, as is everything
else (the window, its rows, the step row); nothing else reads
feedback_time. An interval in the window that the stamps cannot give (a
stamp missing or not a number, or one not after the previous row's)
makes the run INDETERMINATE as well, naming the rows. The output says
which column the intervals came from.

Printed beside, with no criterion on them: the encoder readings visited
(counts from the reference's count, samples on each; past 7 counts, a run
that moved, the text gives their range and the five most visited, the
JSON every one), the readings off the reference's count over the
window's first and last 2 s (rows, and the number and share off: each
row's reading against its own pd_q_ref's count, rounded as for H1), the
number of
reading changes and of changes by two counts or more (one two-count step
can exceed 0.12 Nm without visible movement), when the largest |pd_tau|
came; the measured torque tau_meas<j> (mean, RMS about each 2 s span's own
mean over the first and last 2 s, peak-to-peak over the window), the
largest |pd_v| and the rows with pd_clamped = 1 in the window.

Contact is not recorded: this scores the rows, not whether the hands were
off.

A step run (motion=step, x7_pd --step: its reference steps move_delay_s
after the marker; pd_step.py scores the reference-step response) holds
hands-off before the step, and its window is scored as a hold's when the
window ends at or before the step row (the first row whose pd_q_ref
differs from the anchor's): the output says the log is a step run and by
how many seconds the window ends before the step. A step row inside the
window (or before it) makes the run INDETERMINATE. A refused step
(move_refused=1), a step that was not taken (move_refused=2: the joint
was not at rest on its anchor when the step's time came, and the program
dropped the step) and, with x7_pd --lift-only, a step not taken as not a
lift (move_refused=3: at rest, but the step would not have lifted the arm
against gravity when its time came) leave pd_q_ref at the anchor: the run
is scored as a hold, and the output says which. In a step run the reference is checked
to be constant from the engaging row to the step and from the step on.

Refused (nothing scored, exit status 3): wrong arguments (among them a
--rule without a value, with another value or given twice), a log
without rows, not an x7_pd log, a log whose motion is neither hold nor
step (a move log), and a breakaway probe log (level=0).

The first line names the PD joint by its number, and a joint without pass
figures by its --joint name too ("joint 0 (pan)"); the elbow's and the
wrist's logs keep their words.

usage: pd_hold.py LOG.csv [--rule 2026-12-03|2026-12-04] [--json]
exit status: 0 PASS, 1 MISS, 2 INDETERMINATE, 3 refused, 4 no pass figures
(a joint other than the elbow and the wrist: measured, not scored)
"""

import csv
import json
import math
import sys
from decimal import Decimal, InvalidOperation

USAGE = ("usage: pd_hold.py LOG.csv [--rule 2026-12-03|2026-12-04] [--json]\n"
         "rules: 2026-12-04 (the default): H1 and H2 decide, H3 recorded; "
         "2026-12-03: H1, H2 and H3 decide\n"
         "exit status: 0 PASS, 1 MISS, 2 INDETERMINATE, 3 refused (nothing "
         "scored: wrong arguments, not an x7_pd hold or step log, a "
         "breakaway probe log), 4 no pass figures (a joint other than the "
         "elbow and the wrist: measured, not scored)")
# the rules: which criteria decide (see the docstring)
RULES = {"2026-12-03": "H1, H2 and H3 decide",
         "2026-12-04": "H1 and H2 decide; H3 is recorded, with no figure"}
DEFAULT_RULE = "2026-12-04"
RULE_NAMES = "the rules are 2026-12-03 and 2026-12-04 (the default)"
LSB = 2.0 * math.pi / 4096.0  # one encoder count [rad]
H1_ENCODER_COUNTS = 1     # H1: readings within this many counts of the ref.
H2_ANSWER_NM = 0.12       # H2: the largest |pd_tau| [Nm]
H3_RIPPLE_GROWTH = 1.5    # H3: RMS(pd_tau) last 2 s / first 2 s, at most
WINDOW_DELAY_S = 0.5      # the window starts this long after the ramp ends
WINDOW_S = 6.0            # the window's length
RMS_SPAN_S = 2.0          # H3's first and last spans of the window
MAX_ROW_GAP_S = 0.002     # more between rows in the window: INDETERMINATE
LISTED_COUNTS = 7         # the text lists every count visited up to this
EXIT_PASS, EXIT_MISS, EXIT_INDETERMINATE, EXIT_REFUSED = 0, 1, 2, 3
EXIT_NO_FIGURES = 4
CLOSING = ("contact is not recorded: this scores the rows, not whether the "
           "hands were off")
# x7_pd --joint's names, canonical arm joints 0..6.
JOINT_NAMES = ("pan", "tilt", "twist", "elbow", "forearm", "flex", "wrist")
# The joints H1 to H3 score (the docstring): the elbow and the wrist. Every
# other joint has no pass figures.
FIGURE_JOINTS = (3, 6)


def joint_name(joint):
    """x7_pd --joint's name for the joint, or "joint N" off the arm's."""
    return (JOINT_NAMES[joint] if 0 <= joint < len(JOINT_NAMES)
            else f"joint {joint}")


def no_figures_text(joint):
    return (f"no pass figures are set for the {joint_name(joint)} (joint "
            f"{joint}): H1 to H3's figures were chosen for the elbow's "
            "candidate A and score the elbow's and the wrist's logs only; "
            "the measures are printed, not scored")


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


def rms(values, about=0.0):
    if not values:
        return None
    return math.sqrt(math.fsum((x - about) ** 2 for x in values)
                     / len(values))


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
                      "hold")
    if pd.get("motion") not in ("hold", "step"):
        raise Refused(f"{path}: motion={pd.get('motion')}, not a hold or a "
                      "step run")
    stop = [c for c in comments if c.startswith("# motion_stop_summary:")]
    return (header, rows, pd, key_values(summary[0]),
            key_values(stop[0]) if stop else {})


def columns_of(path, header, rows, joint):
    col = {name: i for i, name in enumerate(header)}
    names = ["t", "released", f"q{joint}", f"tau_meas{joint}", "pd_q_ref",
             "pd_v", "pd_tau", "pd_clamped"]
    missing = [n for n in names if n not in col]
    if missing:
        raise Refused(f"{path}: no column {', '.join(missing)}")
    try:
        return {n: [float(r[col[n]]) for r in rows] for n in names}
    except (ValueError, IndexError):
        raise Refused(f"{path}: a row that does not parse") from None


def analyse(path, rule=DEFAULT_RULE):
    """The log measured, and scored on the elbow and the wrist only
    (FIGURE_JOINTS); on any other joint every figure, outcome and verdict
    is left out (the verdict NONE, the docstring)."""
    result = measure(path, rule)
    joint = result["joint"]
    if joint in FIGURE_JOINTS:
        return result
    result["verdict"] = "NONE"
    result["no_figures"] = no_figures_text(joint)
    cr = result["criteria"]
    if cr is not None:
        for h in ("H1", "H2"):
            cr[h]["figure"] = cr[h]["met"] = None
        cr["H3"].update(figure=None, met=None, decides=False,
                        would_meet_2026_12_03=None)
    return result


def measure(path, rule):
    """The log measured and, on a joint in FIGURE_JOINTS, scored."""
    header, rows, pd, summary, stop = read_log(path)
    step_run = pd.get("motion") == "step"
    try:
        joint = int(pd["joint"])
        setting = {"level": pd["level"], "kp": float(pd["kp"]),
                   "kd": float(pd["kd"]), "cap_nm": float(pd["cap_nm"]),
                   "ramp_s": float(pd["ramp_s"])}
    except (KeyError, ValueError):
        raise Refused(f"{path}: a \"# pd:\" line without joint, level, kp, "
                      "kd, cap_nm or ramp_s") from None
    c = columns_of(path, header, rows, joint)
    t, tn = c["t"], [ns(x) for x in c["t"]]
    # the row gap rule's interval lengths only (see the docstring)
    texts = stamps_of(header, rows)
    fn = None if texts is None else [stamp_ns(x) for x in texts]
    q, q_ref, tau = c[f"q{joint}"], c["pd_q_ref"], c["pd_tau"]
    result = {"log": path, "joint": joint, "setting": setting,
              "anchor": "release" if pd.get("anchor") == "release"
              else "start",
              "t_engage": None, "reference": None, "window": None,
              "rule": rule, "verdict": "INDETERMINATE", "scored": False,
              "indeterminate": [], "criteria": None, "notes": [],
              "encoder": None, "beside": None, "contact": CLOSING}
    if result["anchor"] == "start":
        result["notes"].append(
            "anchor at start (an earlier log): its PD engaged at the first "
            "row; the window is still timed from the row after the release "
            "marker")
    marker = next((i for i, r in enumerate(c["released"]) if r == 1), None)
    if marker is None:
        result["indeterminate"].append(
            "no release marker: released never goes from 0 to 1")
        return result
    engage = marker + 1
    if engage == len(rows):
        result["indeterminate"].append(
            "the run ends on the release marker's row: no engaging row")
        return result
    result["t_engage"] = t[engage]
    change = next((i for i in range(engage, len(rows))
                   if q_ref[i] != q_ref[engage]), None)
    step = None
    if step_run and change is not None:
        # the step row; the reference is constant when it changes no more
        step, change = change, next((i for i in range(change, len(rows))
                                     if q_ref[i] != q_ref[change]), None)
    result["reference"] = {
        "pd_q_ref": q_ref[engage], "count": count(q_ref[engage]),
        "constant": change is None,
        "first_change_t": None if change is None else t[change]}

    w0 = tn[engage] + ns(setting["ramp_s"]) + ns(WINDOW_DELAY_S)
    w1 = w0 + ns(WINDOW_S)
    if step_run:
        result["step"] = {
            "t": None if step is None else t[step],
            "signed_rad": None if step is None
            else q_ref[step] - q_ref[engage],
            "window_end_before_step_s": None if step is None
            else (tn[step] - w1) / 1e9,
            "refused": summary.get("move_refused") == "1",
            "move_started": summary.get("move_started"),
            "move_refused": summary.get("move_refused")}
    idx = [i for i in range(len(rows)) if w0 <= tn[i] < w1]
    pairs = [i for i in range(len(rows) - 1)
             if tn[i] < w1 and tn[i + 1] > w0]
    gap, gap_at, unknown = row_intervals(tn, fn, pairs)
    source = "t" if fn is None else "feedback_time"
    result["window"] = {
        "start": w0 / 1e9, "end": w1 / 1e9, "rows": len(idx),
        "largest_gap_s": None if gap is None else gap / 1e9,
        "largest_gap_from_t": None if gap is None else t[gap_at],
        "largest_gap_to_t": None if gap is None else t[gap_at + 1],
        "gap_source": source}

    why = result["indeterminate"]
    if stop.get("stopped") == "1":
        stop_t = float(stop["t"])
        what = (f"the motion stop ended the run at t={stop_t:.4f} s "
                f"({stop.get('kind')}, joint {stop.get('joint')})")
        if ns(stop_t) < w1:
            why.append(f"{what}, before the window's end")
        else:
            result["notes"].append(f"{what}, after the window")
    if tn[-1] < w1:
        available = max(0, tn[-1] - w0) / 1e9
        why.append(f"the window is not fully inside the run: its last row "
                   f"is at t={t[-1]:.4f} s, {available:.3f} s of the "
                   f"window's {WINDOW_S:g} s available")
    if gap is not None and gap > ns(MAX_ROW_GAP_S):
        if fn is None:
            why.append(f"rows missing in the window: {gap / 1e6:.1f} ms "
                       f"between the rows at t={t[gap_at]:.4f} and "
                       f"{t[gap_at + 1]:.4f} s (more than "
                       f"{MAX_ROW_GAP_S * 1e3:g} ms)")
        else:
            why.append(f"rows missing in the window: {gap / 1e6:.3f} ms "
                       f"between the rows at t={t[gap_at]:.4f} and "
                       f"{t[gap_at + 1]:.4f} s by their feedback_time "
                       f"stamps (more than {MAX_ROW_GAP_S * 1e3:g} ms)")
    if unknown:
        i = unknown[0]
        more = ("" if len(unknown) == 1
                else f"; {len(unknown)} such intervals in the window")
        why.append(f"interval between rows not established in the window: "
                   f"no feedback_time interval between the rows at "
                   f"t={t[i]:.4f} and {t[i + 1]:.4f} s "
                   f"({unknown_cause(t, texts, fn, i)}{more})")
    if step is not None and tn[step] < w1:
        why.append(f"the reference steps at t={t[step]:.4f} s, before the "
                   f"window's end at t={w1 / 1e9:.4f} s (a step run's "
                   "window must end at or before its step)")
    if not idx:
        return result

    readings = [count(q[i]) for i in idx]
    offsets = [count(q[i]) - count(q_ref[i]) for i in idx]
    steps = [(abs(readings[k] - readings[k - 1]), idx[k])
             for k in range(1, len(idx)) if readings[k] != readings[k - 1]]
    big = [i for s, i in steps if s >= 2]
    peak = max(idx, key=lambda i: abs(tau[i]))
    first_rows = [i for i in idx if tn[i] < w0 + ns(RMS_SPAN_S)]
    last_rows = [i for i in idx if tn[i] >= w1 - ns(RMS_SPAN_S)]
    first = [tau[i] for i in first_rows]
    last = [tau[i] for i in last_rows]
    rms_first, rms_last = rms(first), rms(last)
    h1 = max(abs(o) for o in offsets)
    h2 = abs(tau[peak])
    h3 = (None if rms_first is None or rms_last is None
          else rms_last <= H3_RIPPLE_GROWTH * rms_first)
    figures = joint in FIGURE_JOINTS
    scored = not why and figures
    h3_decides = figures and rule == "2026-12-03"
    result["scored"] = scored
    result["criteria"] = {
        "H1": {"value": h1, "figure": H1_ENCODER_COUNTS,
               "met": h1 <= H1_ENCODER_COUNTS if scored else None},
        "H2": {"value": h2, "figure": H2_ANSWER_NM,
               "met": h2 <= H2_ANSWER_NM if scored else None},
        "H3": {"rms_last": rms_last, "rms_first": rms_first,
               "ratio": (rms_last / rms_first
                         if rms_first and rms_last is not None else None),
               "figure": H3_RIPPLE_GROWTH,
               "met": h3 if scored and h3_decides else None,
               "decides": h3_decides,
               "would_meet_2026_12_03": h3 if scored else None}}
    if scored:
        met = [x["met"] for h, x in result["criteria"].items()
               if h != "H3" or h3_decides]
        result["verdict"] = "PASS" if all(met) else "MISS"
        if h3_decides and h3 is False and rms_first == 0:
            result["notes"].append(
                f"H3's miss comes from a quiet first window: RMS 0 over the "
                f"first {RMS_SPAN_S:g} s, {rms_last:.5f} Nm over the last "
                f"{RMS_SPAN_S:g} s")

    def off_reference(span):
        return {"rows": len(span),
                "off": sum(1 for i in span if count(q[i]) != count(q_ref[i]))}

    result["encoder"] = {
        "readings": [{"offset": o, "samples": offsets.count(o)}
                     for o in sorted(set(offsets))],
        "off_reference": {"first": off_reference(first_rows),
                          "last": off_reference(last_rows)},
        "changes": len(steps), "steps_two_or_more": len(big),
        "first_two_count_step_t": t[big[0]] if big else None,
        "max_abs_pd_tau_t": t[peak], "pd_tau_at_max": tau[peak]}

    meas = c[f"tau_meas{joint}"]
    span_first = [meas[i] for i in idx if tn[i] < w0 + ns(RMS_SPAN_S)]
    span_last = [meas[i] for i in idx if tn[i] >= w1 - ns(RMS_SPAN_S)]
    window_meas = [meas[i] for i in idx]

    def spread(values):
        return rms(values, math.fsum(values) / len(values)) if values else None

    result["beside"] = {
        "tau_meas": {"column": f"tau_meas{joint}",
                     "mean": math.fsum(window_meas) / len(window_meas),
                     "rms_first": spread(span_first),
                     "rms_last": spread(span_last),
                     "peak_to_peak": max(window_meas) - min(window_meas)},
        "max_abs_pd_v": max(abs(c["pd_v"][i]) for i in idx),
        "pd_clamped_rows": sum(1 for i in idx if c["pd_clamped"][i] == 1)}
    return result


def counts(n):
    return f"{n} count" if n == 1 else f"{n} counts"


def number(x, digits, unit):
    return "n/a" if x is None else f"{x:.{digits}f} {unit}"


def miss_names(cr):
    out = []
    if cr["H1"]["met"] is False:
        out.append(f"H1 encoder {counts(cr['H1']['value'])}, figure "
                   f"{counts(cr['H1']['figure'])}")
    if cr["H2"]["met"] is False:
        out.append(f"H2 answer {cr['H2']['value']:.4f} Nm, figure "
                   f"{cr['H2']['figure']:g} Nm")
    if cr["H3"]["met"] is False:
        h3 = cr["H3"]
        out.append(f"H3 ripple last 2 s RMS {h3['rms_last']:.5f} Nm, figure "
                   f"{h3['figure']:g} x first = "
                   f"{h3['figure'] * h3['rms_first']:.5f} Nm")
    return out


def interval_text(w):
    """The window's largest interval between rows, as printed: to 0.1 ms
    from t, to the microsecond from the feedback_time stamps."""
    if w["gap_source"] == "t":
        return f"{w['largest_gap_s'] * 1e3:.1f} ms"
    return f"{w['largest_gap_s'] * 1e3:.3f} ms ({w['gap_source']})"


def step_text(st):
    """The line a step run's output adds below the window's."""
    if st["t"] is None:
        why = ("the step was refused (move_refused=1)" if st["refused"]
               else "the step was not taken (move_refused=2: not at rest "
               "when its time came)" if st["move_refused"] == "2"
               else "the step was not taken (move_refused=3: with "
               "--lift-only not a lift against gravity when its time came)"
               if st["move_refused"] == "3"
               else f"pd_q_ref never steps (move_started="
               f"{st['move_started']})")
        return f"step run: {why}; scored as a hold"
    margin = st["window_end_before_step_s"]
    where = (f"the window lies before the step: it ends {margin:.4f} s "
             "before the step row" if margin >= 0 else
             f"the window does NOT lie before the step: it ends "
             f"{-margin:.4f} s after the step row")
    return (f"step run: pd_q_ref steps by "
            f"{math.degrees(st['signed_rad']):+.4f} deg at "
            f"t={st['t']:.4f} s; {where}")


def render(r):
    s = r["setting"]
    figures = r["verdict"] != "NONE"
    joint = (f"joint {r['joint']}" if figures
             else f"joint {r['joint']} ({joint_name(r['joint'])})")
    lines = [f"{r['log']}: PD hold on {joint}, level={s['level']} "
             f"kp={s['kp']:g} kd={s['kd']:g} cap_nm={s['cap_nm']:g} "
             f"ramp_s={s['ramp_s']:g}"]
    ref, w = r["reference"], r["window"]
    if r["t_engage"] is None:
        lines.append("  no engaging row: no window")
    else:
        stepped = r.get("step") is not None and r["step"]["t"] is not None
        span = ("from the engaging row to the step and from the step on"
                if stepped else "from the engaging row on")
        constant = (f"constant {span}" if ref["constant"]
                    else f"NOT constant {span}: it "
                    f"{'changes again' if stepped else 'first changes'} at "
                    f"t={ref['first_change_t']:.4f} s")
        lines.append(f"  engaging row t={r['t_engage']:.4f} s; reference "
                     f"pd_q_ref {ref['pd_q_ref']:+.6f} rad = count "
                     f"{ref['count']:+d}, {constant}")
        gap = ("" if w["largest_gap_s"] is None else
               f", largest interval between rows {interval_text(w)}")
        lines.append(f"  window [{w['start']:.4f}, {w['end']:.4f}) s: "
                     f"{w['rows']} rows{gap}")
        st = r.get("step")
        if st is not None:
            lines.append(f"  {step_text(st)}")
    if not figures:
        lines.append(f"  rule {r['rule']}: decides nothing here (no pass "
                     f"figures on the {joint_name(r['joint'])})")
    else:
        lines.append(f"  rule {r['rule']}: {RULES[r['rule']]}")
    if not figures:
        lines.append(f"verdict: NONE ({r['no_figures']})")
        lines += [f"  the measures lack: {x}" for x in r["indeterminate"]]
    elif r["verdict"] == "INDETERMINATE":
        lines.append("verdict: INDETERMINATE (earns nothing)")
        lines += [f"  why: {x}" for x in r["indeterminate"]]
    elif r["verdict"] == "MISS":
        lines.append(f"verdict: MISS ({'; '.join(miss_names(r['criteria']))})")
    else:
        lines.append("verdict: PASS")
    cr = r["criteria"]
    if cr is not None:
        def state(met):
            return "not scored" if met is None else "met" if met else \
                "NOT MET"
        h1, h2, h3 = cr["H1"], cr["H2"], cr["H3"]
        none = f"(no figure on the {joint_name(r['joint'])})"
        lines.append(f"  H1 encoder: largest |reading - reference's count| "
                     f"{counts(h1['value'])} " + (
                         f"(figure: at most {counts(h1['figure'])}): "
                         f"{state(h1['met'])}" if figures else none))
        lines.append(f"  H2 answer:  largest |pd_tau| {h2['value']:.4f} Nm "
                     + (f"(figure: at most {h2['figure']:g} Nm): "
                        f"{state(h2['met'])}" if figures else none))
        ratio = ("n/a" if h3["ratio"] is None else f"{h3['ratio']:.4f}")
        if figures:
            bound = (None if h3["rms_first"] is None
                     else h3["figure"] * h3["rms_first"])
            figure = (f"last at most {h3['figure']:g} x first = "
                      f"{number(bound, 5, 'Nm')}")
        if not figures:
            judged = none
        elif h3["decides"]:
            judged = f"(figure: {figure}): {state(h3['met'])}"
        else:
            old = h3["would_meet_2026_12_03"]
            outcome = ("not scored" if old is None else "would be met" if old
                       else "would be NOT MET")
            judged = (f"(recorded, no figure; the 2026-12-03 rule's figure, "
                      f"{figure}, {outcome})")
        lines.append(f"  H3 ripple:  RMS of pd_tau, last 2 s "
                     f"{number(h3['rms_last'], 5, 'Nm')}, first 2 s "
                     f"{number(h3['rms_first'], 5, 'Nm')}, ratio {ratio} "
                     f"{judged}")
    lines += [f"  note: {x}" for x in r["notes"]]
    e = r["encoder"]
    if e is not None:
        seen = e["readings"]
        if len(seen) > LISTED_COUNTS:
            most = sorted(sorted(seen, key=lambda x: -x["samples"])[:5],
                          key=lambda x: x["offset"])
            seen_text = (f"{len(seen)} distinct counts between "
                         f"{seen[0]['offset']:+d} and {seen[-1]['offset']:+d} "
                         f"(every one in --json), the five most visited ")
        else:
            most, seen_text = seen, ""
        visited = ", ".join(f"{x['offset']:+d} ({x['samples']})"
                            for x in most)
        lines.append(f"  encoder readings, counts from the reference's "
                     f"count (samples): {seen_text}{visited}")

        def off(span):
            share = ("n/a" if not span["rows"] else
                     f"{100.0 * span['off'] / span['rows']:.2f} %")
            return f"{span['off']} of {span['rows']} ({share})"
        o = e["off_reference"]
        lines.append(f"  readings off the reference's count: first 2 s "
                     f"{off(o['first'])}, last 2 s {off(o['last'])}")
        big = ("" if e["first_two_count_step_t"] is None else
               f", the first at t={e['first_two_count_step_t']:.4f} s")
        lines.append(f"  {e['changes']} reading changes, "
                     f"{e['steps_two_or_more']} by two counts or more{big}")
        lines.append(f"  largest |pd_tau| at t={e['max_abs_pd_tau_t']:.4f} "
                     f"s: pd_tau {e['pd_tau_at_max']:+.4f} Nm")
    b = r["beside"]
    if b is not None:
        m = b["tau_meas"]
        lines.append("  beside, with no criterion on them:")
        lines.append(f"    {m['column']}: mean {m['mean']:+.4f} Nm; RMS "
                     f"about each span's mean, first 2 s "
                     f"{number(m['rms_first'], 5, 'Nm')}, last 2 s "
                     f"{number(m['rms_last'], 5, 'Nm')}; peak-to-peak "
                     f"{m['peak_to_peak']:.4f} Nm")
        lines.append(f"    largest |pd_v| {b['max_abs_pd_v']:.4f} rad/s; rows "
                     f"with pd_clamped = 1: {b['pd_clamped_rows']}")
    lines.append(f"  {r['contact']}")
    return "\n".join(lines)


def arguments(argv):
    """(the log, the rule) from the command line, --json left to main();
    Refused, saying what is wrong, for anything else."""
    args, rules, logs = iter(argv[1:]), [], []
    for a in args:
        if a == "--rule":
            value = next(args, None)
            if value is None or value.startswith("--"):
                raise Refused(f"--rule without a value: {RULE_NAMES}")
            if value not in RULES:
                raise Refused(f"--rule {value}: no such rule; {RULE_NAMES}")
            rules.append(value)
        elif a != "--json":
            logs.append(a)
    if len(rules) > 1:
        raise Refused(f"--rule given {len(rules)} times: once at most")
    if len(logs) != 1 or logs[0].startswith("--"):
        raise Refused(None)
    return logs[0], rules[0] if rules else DEFAULT_RULE


def main(argv):
    try:
        path, rule = arguments(argv)
    except Refused as e:
        if e.args[0] is not None:
            print(f"pd_hold.py: {e}", file=sys.stderr)
        print(USAGE, file=sys.stderr)
        return EXIT_REFUSED
    try:
        result = analyse(path, rule)
    except Refused as e:
        print(e, file=sys.stderr)
        return EXIT_REFUSED
    print(json.dumps(result, indent=1) if "--json" in argv else render(result))
    return {"PASS": EXIT_PASS, "MISS": EXIT_MISS,
            "NONE": EXIT_NO_FIGURES}.get(result["verdict"],
                                         EXIT_INDETERMINATE)


if __name__ == "__main__":
    sys.exit(main(sys.argv))
