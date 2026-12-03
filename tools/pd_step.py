#!/usr/bin/env python3
"""The return of an x7_pd step run, scored: PASS, MISS or INDETERMINATE.

x7_pd --step positive|negative holds the PD joint hands-off after the
release marker and, move_delay_s (8 s) after it, steps the joint's
reference pd_q_ref by the header's amplitude_rad (10 degrees) all at once:
the joint swings to the new reference, or stays where friction holds it.
The criteria C1 to C5 below, their figures and the speed estimate are the
owner's criteria of 2026-12-03 for candidate A's return from 10 degrees,
applied to the reference step chosen 2026-12-03; the same measures as
tests/integration/joint_pd_elbow_sim_test.cpp, Parts 5 and 6. They were
stated before any run on the arm.

The step row is taken from the column: the first row whose pd_q_ref
differs from the anchor's (pd_q_ref on the engaging row, the row after the
first row with released = 1). t_step is its time; q_step the PD joint's
reading on the last row before it; ref its new reference; D = ref minus
the anchor, the signed step. Readings are whole encoder counts where a
criterion says counts (round(q / LSB) with LSB = 2 pi / 4096 rad, half away
from zero as the simulation's std::lround). The window is the rows from
the step row to t_step + 4.0 s, both ends included; q_final is the reading
on its last row (the last row at or before t_step + 4.0 s).

  C1 started    on some row with t_step <= t <= t_step + 0.5 s the reading
                is more than 2 counts toward the new reference from
                q_step's: sign(D) * (count - count(q_step)) > 2;
  C2 at rest    the settling time (the time after t_step of the window's
                last row whose reading is more than 2 counts from
                q_final's; 0 if none) is at most 2.0 s, and every row in
                [t_step + 3.5, t_step + 4.0] s reads within 1 count of
                q_final's (the arm's encoder toggles by one count at rest);
  C3 speed      the peak speed is at most 2.0 rad/s, and the motion stop
                did not fire by the window's end;
  C4 overshoot  the largest excursion past the new reference, max of
                sign(D) * (q - ref) over the window, 0 if it never passes,
                is at most 5 degrees;
  C5 residual   sign(D) * (ref - q_final), in degrees and counts: "short"
                when positive, "past" when negative; recorded, no figure.

The speed estimate (C3): the encoder's displacement over a 10 ms window.
For each row i of the window, the first later row j of the log with
t_j >= t_i + 0.010 s (j may lie past the window's end; a row without one
has no estimate); speed_i = |q_j - q_i| / (t_j - t_i), with q the logged
position in rad; the peak is the largest. The same over 20 ms and 50 ms,
the largest |dqservo<j>| (the servo's own velocity reading) and the
largest |pd_v| (the host's filtered estimate) are printed beside it with
no criterion.

Verdict: PASS when C1 to C4 are met; MISS when one or more is not (each
named with its value and figure). When C1 is not met the output says that
the joint did not start and what the PD answers at the window's end (its
pd_tau there, against its cap), and C2 and C4 are printed as measured but
are not applicable: neither met nor missed; the verdict is MISS all the
same. INDETERMINATE, which earns nothing, when there is no release marker;
the step was refused or never happened (no step row); the last row is
before t_step + 4.0 s (how much of the window there is is reported),
unless the motion stop ended the run inside the window: then the verdict
is MISS on C3 (the stop's kind, joint, value and time, from the log's
"# motion_stop_summary:" line) and C1, C2 and C4 are not scored; more
than 2 ms separate two consecutive rows anywhere in [t_step - 0.1 s,
t_step + 4.0 s] (the largest interval is reported, with where); or the
joint was not at rest before the step (more than 1 count between the
readings over the 0.5 s before the step row: the figures assume a step
from rest). The measures of an INDETERMINATE run are still printed, over
the rows it has, as "not scored".

Printed beside, with no criterion on them, over the window: the other
speed estimates; the start delay (the time after the step of the first
row more than 2 counts toward the reference); the rows with pd_clamped = 1
and the time of the last one; pd_tau on the step row; the measured torque
tau_meas<j>, its largest magnitude and its value at the window's end; and
the largest displacement of each other arm joint (0 to 6) from its reading
on the row before the step row, in degrees (the text names the largest
three, the JSON all). A step row other than the first row after the
summary's move_t0 (or the marker row's time plus move_delay_s) is noted.

Contact is not recorded: this scores the rows, not whether the hands were
off.

Refused (nothing scored, exit status 3): wrong arguments, a log without
rows, not an x7_pd log, a log whose motion is not step (a hold or a move
log), a breakaway probe log (level=0), a step in pd_q_ref that disagrees
with the header's amplitude_rad or the summary's signed move_amplitude by
more than 1e-6 rad (or with a summary that says the step did not start),
and a pd_q_ref that changes more than once from the engaging row on.

usage: pd_step.py LOG.csv [--json]
exit status: 0 PASS, 1 MISS, 2 INDETERMINATE, 3 refused
"""

import csv
import json
import math
import sys

USAGE = ("usage: pd_step.py LOG.csv [--json]\n"
         "exit status: 0 PASS, 1 MISS, 2 INDETERMINATE, 3 refused (nothing "
         "scored: wrong arguments, not an x7_pd step log, a breakaway probe "
         "log, a step in pd_q_ref that disagrees with the header or the "
         "summary)")
LSB = 2.0 * math.pi / 4096.0  # one encoder count [rad]
STARTED_COUNTS = 2        # C1: more than this many counts toward the ref.
START_WINDOW_S = 0.5      # C1: within this long after the step
WINDOW_S = 4.0            # the scored window after the step
SETTLE_COUNTS = 2         # C2: rows more than this from the final reading
SETTLE_S = 2.0            # C2: the settling time, at most
REST_TAIL_S = 0.5         # C2: the window's last span ...
REST_COUNTS = 1           # C2: ... within this many counts of the final
SPEED_WINDOW_S = 0.010    # C3: the speed estimate's window
BESIDE_SPEED_WINDOWS_S = (0.020, 0.050)
PEAK_SPEED_RAD_S = 2.0    # C3: the peak speed, at most
OVERSHOOT_DEG = 5.0       # C4: past the reference, at most
MAX_ROW_GAP_S = 0.002     # more between rows: INDETERMINATE
GAP_LEAD_S = 0.1          # the gap check starts this long before the step
PRE_REST_S = 0.5          # at rest over this long before the step row ...
PRE_REST_COUNTS = 1       # ... within this many counts
AMPLITUDE_MATCH_RAD = 1e-6  # the column's step against header and summary
TIME_SLACK_S = 0.0001     # the log prints t to 0.1 ms (the timing note)
OTHER_JOINTS = range(7)   # the arm's joints; the PD joint is left out
LISTED_OTHERS = 3
EXIT_PASS, EXIT_MISS, EXIT_INDETERMINATE, EXIT_REFUSED = 0, 1, 2, 3
CLOSING = ("contact is not recorded: this scores the rows, not whether the "
           "hands were off")
JOINT_NAMES = {3: "elbow", 6: "wrist"}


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


def count(q):
    """Whole encoder counts, half away from zero (std::lround)."""
    c = int(math.floor(abs(q) / LSB + 0.5))
    return c if q >= 0 else -c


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
    """(largest |q_j - q_i| / (t_j - t_i), its row i) over the rows idx,
    j the first later row with t_j >= t_i + window; None when no row of
    idx has one."""
    best, j = None, idx[0]
    for i in idx:
        j = max(j, i + 1)
        while j < len(tn) and tn[j] < tn[i] + window_ns:
            j += 1
        if j >= len(tn):
            break
        v = abs(q[j] - q[i]) / ((tn[j] - tn[i]) / 1e9)
        if best is None or v > best[0]:
            best = (v, i)
    return best


def largest_abs(values, idx):
    """(largest |values[i]|, its first row) over idx."""
    i = max(idx, key=lambda k: abs(values[k]))
    return abs(values[i]), i


def analyse(path):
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
    c = columns_of(path, header, rows, joint)
    t, tn = c["t"], [ns(x) for x in c["t"]]
    q, q_ref, tau = c[f"q{joint}"], c["pd_q_ref"], c["pd_tau"]
    n = len(rows)
    result = {"log": path, "joint": joint, "setting": setting,
              "t_marker": None, "t_engage": None, "anchor": None,
              "step": None, "window": None,
              "verdict": "INDETERMINATE", "scored": False,
              "indeterminate": [], "criteria": None, "did_not_start": None,
              "notes": [], "beside": None, "contact": CLOSING}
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
    result["anchor"] = {"pd_q_ref": anchor, "count": count(anchor)}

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
    if not changes:
        if summary.get("move_refused") == "1":
            why.append("the step was refused (move_refused=1: no room to "
                       "the joint's limit): pd_q_ref stays at the anchor; "
                       "the run is a plain hold (pd_hold.py scores it)")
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
    if abs(abs(d) - setting["amplitude_rad"]) > AMPLITUDE_MATCH_RAD:
        raise Refused(f"{path}: the step in pd_q_ref, {d:+.9f} rad at "
                      f"t={t[step]:.4f} s, disagrees with the header's "
                      f"amplitude_rad={pd['amplitude_rad']} (by more than "
                      f"{AMPLITUDE_MATCH_RAD:g} rad)")
    if summary.get("move_started") != "1":
        raise Refused(f"{path}: pd_q_ref steps at t={t[step]:.4f} s but the "
                      f"summary says move_started="
                      f"{summary.get('move_started')}")
    try:
        summary_amplitude = float(summary["move_amplitude"])
    except (KeyError, ValueError):
        raise Refused(f"{path}: a \"# pd_summary:\" line without "
                      "move_amplitude") from None
    if abs(d - summary_amplitude) > AMPLITUDE_MATCH_RAD:
        raise Refused(f"{path}: the step in pd_q_ref, {d:+.9f} rad at "
                      f"t={t[step]:.4f} s, disagrees with the summary's "
                      f"move_amplitude={summary['move_amplitude']} (by more "
                      f"than {AMPLITUDE_MATCH_RAD:g} rad)")
    sign = 1 if d > 0 else -1
    before = step - 1
    s0 = tn[step]
    we = s0 + ns(WINDOW_S)
    idx = [i for i in range(step, n) if tn[i] <= we]
    # the row before the step row always counts (a longer gap before the
    # step is INDETERMINATE by the gap rule)
    pre = [count(q[i]) for i in range(step)
           if tn[i] >= s0 - ns(PRE_REST_S) or i == before]
    c_step = count(q[before])
    result["step"] = {
        "t": t[step], "after_engage_s": (s0 - tn[engage]) / 1e9,
        "after_marker_s": (s0 - tn[marker]) / 1e9,
        "signed_rad": d, "signed_deg": math.degrees(d), "pd_q_ref": ref,
        "reading": q[before], "reading_count": c_step,
        "rest_spread_counts": max(pre) - min(pre)}

    try:
        expected = float(summary.get("move_t0", "-1"))
    except ValueError:
        expected = -1.0
    source = "the summary's move_t0"
    if expected < 0:
        expected = t[marker] + setting["move_delay_s"]
        source = "the marker row's time plus move_delay_s"
    if (t[step] < expected - TIME_SLACK_S
            or t[before] > expected + TIME_SLACK_S):
        result["notes"].append(
            f"the step row (t={t[step]:.4f} s) is not the first row after "
            f"{source}, t={expected:.4f} s")

    g0 = s0 - ns(GAP_LEAD_S)
    gaps = [(tn[i + 1] - tn[i], i) for i in range(n - 1)
            if tn[i] < we and tn[i + 1] > g0]
    gap, gap_at = max(gaps) if gaps else (None, None)
    result["window"] = {
        "start": t[step], "end": we / 1e9, "rows": len(idx),
        "largest_gap_s": None if gap is None else gap / 1e9,
        "largest_gap_from_t": None if gap is None else t[gap_at],
        "largest_gap_to_t": None if gap is None else t[gap_at + 1]}

    fired = stop_t is not None and ns(stop_t) <= we
    cut = False
    if stop_t is not None and not fired:
        result["notes"].append(f"{stop_what}, after the window")
    if tn[-1] < we:
        if fired:
            cut = True
        else:
            why.append(f"the window is not fully inside the run: its last "
                       f"row is at t={t[-1]:.4f} s, "
                       f"{(tn[-1] - s0) / 1e9:.4f} s of the window's "
                       f"{WINDOW_S:g} s after the step")
    if gap is not None and gap > ns(MAX_ROW_GAP_S):
        why.append(f"rows missing around the step: {gap / 1e6:.1f} ms "
                   f"between the rows at t={t[gap_at]:.4f} and "
                   f"{t[gap_at + 1]:.4f} s (more than "
                   f"{MAX_ROW_GAP_S * 1e3:g} ms, from {GAP_LEAD_S:g} s before "
                   f"the step to the window's end)")
    spread = result["step"]["rest_spread_counts"]
    if spread > PRE_REST_COUNTS:
        why.append(f"not at rest before the step: the readings over the "
                   f"{PRE_REST_S:g} s before the step row span "
                   f"{spread} counts (more than {PRE_REST_COUNTS}): the "
                   "figures assume a step from rest")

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

    scored = not why
    result["scored"] = scored
    states = {}
    if not scored:
        states = {k: (None, "not scored") for k in ("C1", "C2", "C3", "C4")}
    elif cut:
        states = {k: (None, "not scored") for k in ("C1", "C2", "C4")}
        states["C3"] = (False, "not met")
    else:
        states["C1"] = (started, "met" if started else "not met")
        states["C3"] = (c3, "met" if c3 else "not met")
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
    if scored:
        if not cut and not started:
            name = JOINT_NAMES.get(joint, f"joint {joint}")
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
        "speeds": beside_speeds,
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


def counts(x):
    return f"{x} count" if x == 1 else f"{x} counts"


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
            parts.append(f"peak {c3['value']:.4f} rad/s by the "
                         f"{c3['window_s'] * 1e3:g} ms estimate, figure "
                         f"{c3['figure']:g} rad/s")
        if c3["motion_stop"] is not None:
            parts.append(stop_text(c3["motion_stop"]))
        out.append("C3 speed: " + ", ".join(parts))
    if cr["C4"]["met"] is False:
        out.append(f"C4 overshoot {cr['C4']['value_deg']:.4f} deg, figure "
                   f"{cr['C4']['figure_deg']:g} deg")
    return out


def stop_text(s):
    unit = "rad/s" if s["kind"] == "speed" else "rad"
    return (f"the motion stop fired at t={s['t']:.4f} s, "
            f"{s['after_step_s']:.4f} s after the step ({s['kind']}, joint "
            f"{s['joint']}, value {s['value']:.4f} {unit}, limit "
            f"{s['limit']:g} {unit})")


def render(r):
    s = r["setting"]
    lines = [f"{r['log']}: PD step run on joint {r['joint']}, "
             f"level={s['level']} kp={s['kp']:g} kd={s['kd']:g} "
             f"cap_nm={s['cap_nm']:g} ramp_s={s['ramp_s']:g} "
             f"amplitude_rad={s['amplitude_rad']:g} "
             f"move_delay_s={s['move_delay_s']:g}"]
    a, st, w = r["anchor"], r["step"], r["window"]
    if a is not None:
        lines.append(f"  marker row t={r['t_marker']:.4f} s, engaging row "
                     f"t={r['t_engage']:.4f} s; anchor pd_q_ref "
                     f"{a['pd_q_ref']:+.6f} rad = count {a['count']:+d}")
    if st is not None:
        lines.append(f"  step row t={st['t']:.4f} s: "
                     f"{st['after_engage_s']:.4f} s after the engaging row, "
                     f"{st['after_marker_s']:.4f} s after the marker row; "
                     f"step {st['signed_deg']:+.4f} deg to pd_q_ref "
                     f"{st['pd_q_ref']:+.6f} rad")
        lines.append(f"  reading at the step (the row before the step row) "
                     f"{st['reading']:+.6f} rad = count "
                     f"{st['reading_count']:+d}; over the {PRE_REST_S:g} s "
                     f"before the step row the readings span "
                     f"{counts(st['rest_spread_counts'])}")
        gap = ("" if w["largest_gap_s"] is None else
               f"; largest interval between rows from {GAP_LEAD_S:g} s "
               f"before the step {w['largest_gap_s'] * 1e3:.1f} ms")
        lines.append(f"  window [{w['start']:.4f}, {w['end']:.4f}] s: "
                     f"{w['rows']} rows{gap}")
    if r["verdict"] == "INDETERMINATE":
        lines.append("verdict: INDETERMINATE (earns nothing)")
        lines += [f"  why: {x}" for x in r["indeterminate"]]
    elif r["verdict"] == "MISS":
        lines.append(f"verdict: MISS ({'; '.join(miss_names(r))})")
    else:
        lines.append("verdict: PASS")
    if r["did_not_start"] is not None:
        lines.append(f"  {r['did_not_start']}")
    cr = r["criteria"]
    if cr is not None:
        def state(x):
            return {"met": "met", "not met": "NOT MET",
                    "not applicable": "not applicable (did not start)",
                    "not scored": "not scored"}[x["state"]]
        c1, c2, c3, c4, c5 = (cr[k] for k in ("C1", "C2", "C3", "C4", "C5"))
        lines.append(f"  C1 started:   largest move toward the reference "
                     f"within {c1['window_s']:g} s of the step "
                     f"{counts(c1['value'])} (figure: more than "
                     f"{counts(c1['figure'])}): {state(c1)}")
        tail = ("n/a (the run ends first)" if c2["tail_max_counts"] is None
                else counts(c2["tail_max_counts"]))
        lines.append(f"  C2 at rest:   settling time {c2['settling_s']:.4f} s "
                     f"(figure: at most {c2['figure_s']:g} s); last "
                     f"{c2['tail_s']:g} s within {tail} of the final reading "
                     f"count {c2['final_count']:+d} (figure: at most "
                     f"{counts(c2['tail_figure'])}): {state(c2)}")
        peak = ("n/a" if c3["value"] is None else
                f"{c3['value']:.4f} rad/s, {c3['after_s']:.4f} s after the "
                "step")
        stopped = ("the motion stop did not fire by the window's end"
                   if c3["motion_stop"] is None
                   else stop_text(c3["motion_stop"]))
        lines.append(f"  C3 speed:     peak by the "
                     f"{c3['window_s'] * 1e3:g} ms estimate {peak} (figure: "
                     f"at most {c3['figure']:g} rad/s); {stopped}: "
                     f"{state(c3)}")
        lines.append(f"  C4 overshoot: largest excursion past the reference "
                     f"{c4['value_deg']:.4f} deg (figure: at most "
                     f"{c4['figure_deg']:g} deg): {state(c4)}")
        lines.append(f"  C5 residual:  {c5['value_deg']:+.4f} deg = "
                     f"{c5['value_counts']:+.1f} counts, {c5['side']} "
                     "(recorded, no figure)")
    lines += [f"  note: {x}" for x in r["notes"]]
    b = r["beside"]
    if b is not None:
        lines.append("  beside, with no criterion on them:")
        lines.append("    peak speed " + ", ".join(
            f"over {x['window_s'] * 1e3:g} ms " + (
                "n/a" if x["value"] is None else
                f"{x['value']:.4f} rad/s at {x['after_s']:.4f} s")
            for x in b["speeds"]) + " after the step")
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
    return {"PASS": EXIT_PASS, "MISS": EXIT_MISS}.get(result["verdict"],
                                                      EXIT_INDETERMINATE)


if __name__ == "__main__":
    sys.exit(main(sys.argv))
