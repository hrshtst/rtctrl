#!/usr/bin/env python3
"""The breakaway-probe runs of x7_pd (--joint elbow --breakaway), one or
more logs.

What a result is (gate-2 follow-up review, findings 1 to 3): the probe
reports the first COMMANDED bias at which it DETECTED a sustained
displacement of the joint (detected_nm), and the highest level held for its
full dwell with none detected (undetected_nm), at the log's dwell and
detection threshold. That is not a bracket of the joint's static friction:
a joint whose friction is only just exceeded slides too slowly to be
detected within a level. A ceiling is "none detected through" it, not a
lower bound; an inconclusive run (the staircase ended with a displacement
pending) is neither. And a run the motion stop ended must be reviewed
before its result is used.

Per run, from the log's own records (its "# probe:", "# probe_summary:" and
"# motion_stop_summary:" lines and its rows):

  banner         a run the motion stop ended starts with a line of its own:
                 "*** MOTION STOP: joint J at X degrees from the release
                 posture (limit L): ... ***"
  direction      the bias direction on the joint (positive or negative)
  ceiling        the run's ceiling [Nm] (ceiling_nm), and the ceiling asked
                 for (ceiling_requested_nm): a request above the maximum was
                 capped at it, and the report says "capped from" it
  outcome        onset: "sustained displacement first detected at D Nm of
                 commanded bias, none detected through U Nm"; ceiling: "none
                 detected through C Nm, the ceiling (not a lower bound)";
                 inconclusive: "INCONCLUSIVE at the ceiling" (along or against
                 the bias); any other end: no result. Each outcome line gives
                 the dwell (step_s per level) and the detection threshold
                 (onset_counts for onset_sustain_s) of the "# probe:" line,
                 and the still posture
  posture        canonical joints 1..5 (shoulder tilt, upper-arm twist,
                 elbow, forearm twist, wrist bend) at the still position, in
                 degrees, and how far the elbow settled from its release
                 posture (q_release) before the staircase
  gravity        the joint's gravity term when the staircase began [Nm]
  approach       the side of the still position the elbow was last on at 10
                 encoder counts or more, in the rows before the still window:
                 "from below" (it arrived moving in the positive direction),
                 "from above", or "none". For the second leg of a
                 two-direction log only the rows from the start of the
                 first leg's staircase on are searched (the first leg's
                 motion and the settling after it), and when the elbow
                 was never that far in them the approach is "unresolved":
                 the operator's placement before the first leg is not the
                 approach to the second
  limiter        the current limiter on the leg's biased commands, from the
                 applied records (clamped3, gated3 on the row whose
                 applied_seq is the command's submitted_seq: the row
                 after the command's). The app ends a leg when it sees
                 such a flag, but the flag of a leg's LAST biased command
                 arrives one sample after the leg's end, when the result
                 already stands. A leg with any such flag starts with a
                 "*** LIMITER" line:
                 what it recorded is kept and shown, and it is excluded
                 from every combination pending review
  currents       the median goal and present current counts of the elbow
                 (goal_cnt3, present_cnt3: raw servo units) over the rows of
                 the last level held with none detected and of the level of
                 the detection; a level's rows are those whose probe_bias is
                 that level's
  travel         the elbow's observed travel after the probe ended, from the
                 ROWS (the end's sample, or the one after it, through the
                 last row: the motion stop's tripping sample too), against
                 both references: from the still position along the bias,
                 and from the release posture (absolute) [degrees]
  match          the first log is the reference; every other run's still
                 posture on joints 1..5 and gravity term are compared with
                 its, and it is "matched" only when every joint is within
                 MATCH_POSTURE_DEG and the gravity term within
                 MATCH_GRAVITY_NM

  loop stop      how the control loop ended, from the "# reply_paced:"
                 footer: a run the loop itself ended (the arm refused a
                 read or a command, a step failed, or the sample policy
                 ended it: any end but observer_veto and completed, or any
                 arm stop but none) starts with a "*** LOOP STOP" line that
                 gives the end, the arm's stop and how long after the
                 probe's end it came. What the probe recorded before it is
                 kept and shown

Both directions in one launch (x7_pd --breakaway positive-negative or
negative-positive: legs=2 on the "# probe:" line, a "# probe_summary2:"
line and the probe_leg column) give two entries, "LOG [leg 1]" and
"LOG [leg 2]", each reported as above from its own summary and its own
rows (those whose probe_leg is that leg: the currents), with these
differences: the first leg's travel after its end runs up to the row where
the second leg's staircase began (through the last row when it never
began); the second leg's entry says how far the elbow was from the first
leg's still position when it took its own (the observed
inter-leg displacement: the signed difference of the two settled elbow
positions), and for a second leg that did not start its staircase at the
first leg's posture (posture_changed) what the posture gate found; the banners come once per
log, before its first leg, and a stop excludes both entries. A
one-direction log, with or without the legs key, gives one entry, "LOG",
as ever. After the entries, one line per two-direction log under
"within-launch pairs (both directions in one launch):": with both legs
detected and no stop, the two detected biases, their mean and
half-difference (which by themselves measure neither the friction nor a
gravity error), the excursion and the difference of the gravity terms;
otherwise why there is no pair, in the outcome's own words (a stop:
"ended by a stop: excluded pending review"; a limiter flag on a biased
command of either leg: "limiter event ...: excluded pending review").

Then the summary of the detections, per direction: by default only runs
whose outcome is onset, that neither the motion stop nor a loop stop
ended, and that match the reference (--include-stopped puts onset runs the
MOTION stop ended back in, marked; never a run a loop stop ended). Every
other run is listed with its reason: "excluded pending review" (motion
stop, loop stop, inconclusive, unmatched and which quantity was out) or
"no detection" (ceiling, or no result). Per direction with two or more included
runs: the lowest and highest undetected_nm and detected_nm. When both
directions have at least one: the mean of the two directions' median
detected_nm and half their difference, which by themselves measure neither
the friction nor a gravity error. Every included run is listed with its
gravity term's difference from the reference's: MATCH_GRAVITY_NM is two
staircase steps wide, so a one-step difference between runs is read
against it.

A log that is not a breakaway-probe log (no "# run_mode: elbow-breakaway",
"# probe:", "# probe_summary:" or "# motion_stop_summary:" line, a summary
of the earlier format, or without the probe's columns), one whose legs,
second summary and probe_leg column disagree, or one without rows, is
refused (exit status 1). check_float_log.py --pd validates the logs; this
tool reports them.

--json writes the entries ("runs": each with its leg and the log's legs;
a second leg's also its excursion_deg and gate), the summary, and the
within-launch pairs ("pairs").

usage: breakaway.py LOG.csv [LOG.csv ...] [--include-stopped] [--json]
"""

import csv
import json
import math
import statistics
import sys

USAGE = ("usage: breakaway.py LOG.csv [LOG.csv ...] [--include-stopped] "
         "[--json]")
COUNT_RAD = 2.0 * math.pi / 4096.0
# The approach: a displacement of this many counts or more from the still
# position (half a count less, for the positions' print rounding).
APPROACH_COUNTS = 10
# Pair matching (review finding 3: a changed load must be visible before
# results are combined). PREDECLARED for the first sitting, before any of
# its results: a run is combined with the reference (the first log) only
# when its still posture is within MATCH_POSTURE_DEG on every one of
# canonical joints 1..5 and its gravity term within MATCH_GRAVITY_NM.
MATCH_POSTURE_DEG = 3.0
MATCH_GRAVITY_NM = 0.05
# The joints the posture is compared on (canonical order), shoulder tilt
# included: it changes the elbow's load.
POSTURE_JOINTS = (("shoulder_tilt", 1), ("upper_arm_twist", 2),
                  ("elbow", 3), ("forearm_twist", 4), ("wrist_bend", 5))
COLUMNS = ("t", "goal_cnt3", "present_cnt3", "probe_bias", "probe_level",
           "probe_state", "submitted_seq", "applied_valid", "applied_seq",
           "clamped3", "gated3")
STATE_CODES = ("idle", "settling", "ramping", "onset", "ceiling",
               "not_still", "reverse", "other_moved", "aborted",
               "inconclusive")
# The reply-paced loop's ordinary ends (its footer's "end"), when the arm
# itself did not stop ("stop=none"): everything else is a loop stop.
LOOP_ENDS_ORDINARY = ("observer_veto", "completed")
PAIR_LABEL = ("mean and half-difference of the detected biases (not a "
              "friction or gravity-error measurement by themselves)")


def label(name):
    """A posture key as the report prints it."""
    return name.replace("upper_arm", "upper-arm").replace("_", " ")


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

    def lines(prefix):
        return [c for c in comments if c.startswith(prefix)]

    probe = lines("# probe:")
    summary = lines("# probe_summary:")
    summary2 = lines("# probe_summary2:")
    stop = lines("# motion_stop_summary:")
    # How the control loop ended: the reply-paced loop's footer (the probe
    # runs on that loop only), its lines taken together.
    loop = {}
    for c in lines("# reply_paced:"):
        loop.update(key_values(c))
    if ("# run_mode: elbow-breakaway" not in comments or len(probe) != 1
            or len(summary) != 1 or len(stop) != 1 or header is None
            or any(c not in header for c in COLUMNS)
            or "end" not in loop or "stop" not in loop):
        raise SystemExit(f"{path}: not a breakaway-probe log (x7_pd "
                         "--breakaway: run_mode, probe, probe_summary, "
                         "motion_stop_summary and reply_paced lines, probe "
                         "columns)")
    p = key_values(probe[0])
    # Both directions in one launch (legs=2): a second summary line and the
    # probe_leg column. A log without the legs key is one direction.
    legs = p.get("legs", "1")
    if legs not in ("1", "2") or len(summary2) != (1 if legs == "2" else 0) \
            or (legs == "2" and "probe_leg" not in header):
        raise SystemExit(f"{path}: a breakaway-probe log whose legs "
                         f"({legs}), probe_summary2 lines ({len(summary2)}) "
                         "and probe_leg column do not agree")
    summaries = [key_values(summary[0])] + [key_values(c) for c in summary2]
    for s in summaries:
        if any(k not in s for k in ("detected_nm", "undetected_nm",
                                    "pending", "q_release")):
            raise SystemExit(f"{path}: a breakaway-probe log of an earlier "
                             "format (no detected_nm, undetected_nm, pending "
                             "or q_release in its probe_summary)")
    if not rows:
        raise SystemExit(f"{path}: no rows")
    return header, rows, p, summaries, key_values(stop[0]), loop


def approach_of(t, q, q_still, window_start, since=None):
    """The side of q_still the joint was last on at APPROACH_COUNTS counts
    or more, among the rows before window_start (and, with `since`, not
    before it): "from below" (it arrived moving in the positive direction),
    "from above", or "none"."""
    far = (APPROACH_COUNTS - 0.5) * COUNT_RAD
    for k in range(len(t) - 1, -1, -1):
        if t[k] >= window_start:
            continue
        if since is not None and t[k] < since:
            break
        d = q[k] - q_still
        if abs(d) >= far:
            return "from below" if d < 0.0 else "from above"
    return "none"


def level_currents(bias, goal, present, level, step, among=None):
    """The median goal and present counts over the rows whose bias is
    `level` steps (among the rows `among`, every row by default: a leg's
    own rows in a two-direction log); None when there are none."""
    if level < 1:
        return None
    rows = [k for k in (range(len(bias)) if among is None else among)
            if abs(abs(bias[k]) - level * step) <= 1e-6]
    if not rows:
        return None
    return {"level": level, "bias_nm": level * step, "rows": len(rows),
            "goal_cnt": statistics.median(goal[k] for k in rows),
            "present_cnt": statistics.median(present[k] for k in rows)}


def motion_stop_of(stop):
    """The motion stop's account, or None when it did not end the run."""
    if stop.get("stopped") != "1":
        return None
    kind = stop["kind"]
    value, limit = abs(float(stop["value"])), float(stop["limit"])
    if kind == "displacement":
        value_text = f"{math.degrees(value):.2f} degrees"
        limit_text = f"{math.degrees(limit):.2f}"
        where = "from the release posture "
    else:
        value_text = f"{value:.2f} rad/s"
        limit_text = f"{limit:.2f} rad/s"
        where = ""
    return {"kind": kind, "joint": int(stop["joint"]), "value": value,
            "limit": limit, "t": float(stop["t"]),
            "banner": (f"*** MOTION STOP: joint {stop['joint']} at "
                       f"{value_text} {where}(limit {limit_text}): this run "
                       "ended by the stop; review it before using its "
                       "result ***")}


def loop_stop_of(loop, t_last, t_probe_end):
    """The control loop's own stop, or None when the loop ended in one of
    its ordinary ways (the observer: the window, the operator, the marker
    timeout or the motion stop; or the outer deadline) with no stop of the
    arm. A read the arm refused, a rejected command, a failed step or a
    sample-policy end released the arm on the spot, whatever the probe had
    already recorded."""
    end, stop = loop["end"], loop["stop"]
    if end in LOOP_ENDS_ORDINARY and stop == "none":
        return None
    if t_probe_end is None:
        when = ""
    elif t_last >= t_probe_end:
        when = f", {t_last - t_probe_end:.2f} s after the probe ended"
    else:
        when = ", before the probe ended"
    return {"end": end, "stop": stop, "t": t_last,
            "after_probe_end_s": (t_last - t_probe_end
                                  if t_probe_end is not None else None),
            "banner": (f"*** LOOP STOP: the control loop ended this run at "
                       f"t={t_last:.2f} s{when} (end {end}, arm stop "
                       f"{stop}) and released the arm; what the probe "
                       "recorded before it is kept; review the run before "
                       "using its result ***")}


def limiter_of(rows, col, t, applied_row, biased):
    """The current limiter on a leg's biased commands (rows `biased`), from
    the applied records: applied_row maps a command's sequence number to
    the row that carries its applied record. None when no biased command
    was clamped or gated. (A command whose applied record is not in the
    log, the last row's, cannot be judged: only a result reached on a
    run's very last sample would hide a flag there.)"""
    clamped = gated = 0
    first = None
    last_flagged = False
    for k in biased:
        a = applied_row.get(int(rows[k][col["submitted_seq"]]))
        last_flagged = False
        if a is None:
            continue
        c = rows[a][col["clamped3"]] == "1"
        g = rows[a][col["gated3"]] == "1"
        clamped += c
        gated += g
        if c or g:
            last_flagged = True
            if first is None:
                first = k
    if not (clamped or gated):
        return None
    last = ("; its last biased command among them, a flag the app sees "
            "only after the leg's end" if last_flagged else "")
    return {"clamped": clamped, "gated": gated,
            "last_command_flagged": last_flagged, "t_first": t[first],
            "reason": (f"the limiter acted on a biased command ({clamped} "
                       f"clamped, {gated} gated)"),
            "banner": (f"*** LIMITER: the current limiter clamped {clamped} "
                       f"and gated {gated} of this leg's biased commands "
                       f"(first at t={t[first]:.3f} s{last}): the bias was "
                       "not delivered as commanded; what the leg recorded "
                       "is kept and shown below, and excluded from every "
                       "combination pending review ***")}


def gate_text(s):
    """A second leg's posture-gate finding (its summary's gate_joint and
    gate_diff), "forearm twist +4.02 deg" or "gravity term +0.060 Nm"."""
    joint, diff = int(s["gate_joint"]), float(s["gate_diff"])
    if joint >= 0:
        name = next((n for n, j in POSTURE_JOINTS if j == joint),
                    f"joint {joint}")
        return f"{label(name)} {math.degrees(diff):+.2f} deg"
    return f"gravity term {diff:+.3f} Nm"


def analyse(path):
    """The log's entries (one per leg: one, or two for both directions in
    one launch) and, for two, the launch's pair (pair_of)."""
    header, rows, probe, summaries, stop, loop = read_log(path)
    col = {name: i for i, name in enumerate(header)}
    joint = int(probe["joint"])
    sign = int(probe["sign"])
    step = float(probe["step_nm"])
    window = float(probe["still_window_s"])
    ceiling = float(probe["ceiling_nm"])
    requested = float(probe.get("ceiling_requested_nm", probe["ceiling_nm"]))
    legs = len(summaries)
    t = [float(r[col["t"]]) for r in rows]
    q = [float(r[col[f"q{joint}"]]) for r in rows]
    bias = [float(r[col["probe_bias"]]) for r in rows]
    goal = [int(r[col[f"goal_cnt{joint}"]]) for r in rows]
    present = [int(r[col[f"present_cnt{joint}"]]) for r in rows]
    states = [int(r[col["probe_state"]]) for r in rows]
    # Each leg's rows: those reporting it (probe_leg) in a two-direction
    # log, every row in a one-direction log.
    if legs == 2:
        reported = [int(r[col["probe_leg"]]) for r in rows]
        leg_rows = {i: [k for k in range(len(rows)) if reported[k] == i]
                    for i in (1, 2)}
    else:
        leg_rows = {1: list(range(len(rows)))}
    # The row where the second leg's staircase began, if it did.
    k_ramp2 = (next((k for k in leg_rows[2] if states[k] == 2), None)
               if legs == 2 else None)
    # The row that carries each command's applied record (the limiter's
    # flags): the one whose applied_seq is the command's submitted_seq.
    applied_row = {}
    for k, r in enumerate(rows):
        if r[col["applied_valid"]] == "1":
            applied_row.setdefault(int(r[col["applied_seq"]]), k)
    t_ramp1 = float(summaries[0]["t_ramp"])
    entries = []
    for i, s in enumerate(summaries, start=1):
        leg_sign = sign if i == 1 else -sign
        q_still = [float(v) for v in s["q_still"].split(",")]
        q_release = [float(v) for v in s["q_release"].split(",")]
        state = s["state"]
        t_ramp = float(s["t_ramp"])
        undetected = float(s["undetected_nm"])
        detected = float(s["detected_nm"])
        pending = int(s["pending"])
        stilled = t_ramp >= 0.0
        # The release posture exists once the leg started (the engaging
        # sample, where the motion stop was armed): zeros otherwise, but a
        # posture of zeros is a posture too (the emulator's).
        released = float(s["t_start"]) >= 0.0
        # The travel after the end, from the rows: the end's own sample when
        # an abort ended the leg, else the one after it, through the last
        # row (a motion stop's tripping sample is the last row); the first
        # leg of two only up to the row where the second leg's staircase
        # began, when it did.
        k_end = next((k for k in leg_rows[i] if states[k] > 2), None)
        last = k_ramp2 if i == 1 and k_ramp2 is not None else len(rows) - 1
        travel = None
        if stilled and k_end is not None:
            first = (k_end if STATE_CODES[states[k_end]] == "aborted"
                     else k_end + 1)
            seg = q[first:last + 1]
            if seg:
                along = [leg_sign * (x - q_still[joint]) for x in seg]
                peak = max(along, key=abs)
                travel = {
                    "rows": len(seg),
                    "through_last_row": last == len(rows) - 1,
                    "from_still_deg_along_bias": math.degrees(peak),
                    "from_release_deg": (math.degrees(max(
                        abs(x - q_release[joint]) for x in seg))
                        if released else None)}
                if legs == 1:
                    del travel["through_last_row"]
        approach = None
        if stilled and i == 1:
            approach = approach_of(t, q, q_still[joint], t_ramp - window)
        elif stilled:
            approach = approach_of(t, q, q_still[joint], t_ramp - window,
                                   t_ramp1)
            if approach == "none":
                approach = "unresolved"
        result = {
            "log": path if legs == 1 else f"{path} [leg {i}]",
            "leg": i,
            "legs": legs,
            "direction": "positive" if leg_sign > 0 else "negative",
            "joint": joint,
            "ceiling_nm": ceiling,
            "ceiling_requested_nm": requested,
            "ceiling_capped": requested > ceiling,
            "outcome": state,
            "detection": state == "onset",
            "detected_nm": detected if state == "onset" else None,
            "undetected_nm": (undetected if state in (
                "onset", "ceiling", "inconclusive") else None),
            "pending": (("along" if pending > 0 else "against")
                        if state == "inconclusive" else None),
            "t_pending": (float(s["t_pending"]) if state == "inconclusive"
                          else None),
            "dwell_s": float(probe["step_s"]),
            "detection_counts": int(probe["onset_counts"]),
            "detection_sustain_s": float(probe["onset_sustain_s"]),
            "still_deg": ({name: math.degrees(q_still[j])
                           for name, j in POSTURE_JOINTS} if stilled
                          else None),
            "release_deg": ({name: math.degrees(q_release[j])
                             for name, j in POSTURE_JOINTS} if released
                            else None),
            "settled_deg": (math.degrees(q_still[joint] - q_release[joint])
                            if stilled and released else None),
            "gravity_at_ramp_nm": float(s["gravity_at_ramp_nm"]),
            # The second leg's approach: from the first leg's motion and
            # the settling after it only (never the operator's placement
            # before the first leg), "unresolved" when the elbow was never
            # APPROACH_COUNTS away in them.
            "approach": approach,
            "held": level_currents(bias, goal, present,
                                   int(s["steps_held"]), step, leg_rows[i]),
            "detected_level": (level_currents(bias, goal, present,
                                              round(detected / step), step,
                                              leg_rows[i])
                               if state == "onset" else None),
            "travel": travel,
            "t_ramp": t_ramp if stilled else None,
            "t_onset": float(s["t_onset"]) if state == "onset" else None,
            "t_end": float(s["t_end"]) if float(s["t_end"]) >= 0.0 else None,
            "motion_stop": motion_stop_of(stop),
            # The leg's biased commands: those whose bias has its sign.
            "limiter": limiter_of(
                rows, col, t, applied_row,
                [k for k in range(len(rows)) if leg_sign * bias[k] > 0.0]),
        }
        if i == 2:
            # How far the elbow was from the first leg's still position when
            # this leg took its own (nan: it took none), and the posture
            # gate's finding when it did not start its staircase.
            excursion = s.get("excursion_rad", "nan")
            result["excursion_deg"] = (None if excursion == "nan"
                                       else math.degrees(float(excursion)))
            result["gate"] = (gate_text(s) if state == "posture_changed"
                              else None)
        entries.append(result)
    # The control loop's own stop, once per log: measured from the end of
    # the last leg that ran.
    last_leg = entries[-1] if entries[-1]["outcome"] != "idle" else entries[0]
    loop_stop = loop_stop_of(loop, t[-1], last_leg["t_end"])
    for result in entries:
        result["loop_stop"] = loop_stop
    return entries, (pair_of(path, entries) if legs == 2 else None)


def leg_words(r):
    """One leg's outcome in a few words, for the within-launch pairs."""
    if r["outcome"] == "onset":
        return f"{r['direction']} detected at {r['detected_nm']:.3f} Nm"
    if r["outcome"] == "ceiling":
        return (f"{r['direction']} none detected through "
                f"{r['undetected_nm']:.3f} Nm (not a lower bound)")
    if r["outcome"] == "inconclusive":
        return (f"{r['direction']} INCONCLUSIVE at the ceiling "
                f"{r['ceiling_nm']:.3f} Nm")
    return f"{r['direction']} {r['outcome']}: no result"


def pair_of(path, entries):
    """Both directions of one launch (a two-direction log): the pair when
    both legs detected and no stop ended the run, else why there is none,
    in the outcome's own words."""
    first, second = entries
    out = {"log": path, "first": first["direction"], "paired": False,
           "positive_detected_nm": None, "negative_detected_nm": None,
           "mean_nm": None, "half_difference_nm": None,
           "excursion_deg": second["excursion_deg"],
           "gravity_diff_nm": None, "reason": None}
    head = f"{path}: {first['direction']} first: "
    if first["motion_stop"] is not None or first["loop_stop"] is not None:
        out["reason"] = "ended by a stop: excluded pending review"
        out["line"] = f"{path}: {out['reason']}"
        return out
    flagged = [r["leg"] for r in entries if r["limiter"] is not None]
    if flagged:
        out["reason"] = ("limiter event on a biased command (leg "
                         + " and leg ".join(str(x) for x in flagged)
                         + "): excluded pending review")
        out["line"] = f"{path}: {out['reason']}"
        return out
    if second["outcome"] == "idle":
        why = {"idle": "the first never started",
               "settling": "the first was still running when the run ended",
               "ramping": "the first was still running when the run ended",
               }.get(first["outcome"],
                     "the first ended without a completed observation")
        out["reason"] = f"second direction not run ({why}): no pair"
        out["line"] = head + f"{leg_words(first)}; {out['reason']}"
        return out
    if second["outcome"] == "posture_changed":
        out["reason"] = (f"second direction: posture_changed "
                         f"({second['gate']}): no pair")
        out["line"] = head + f"{leg_words(first)}; {out['reason']}"
        return out
    pos, neg = ((first, second) if first["direction"] == "positive"
                else (second, first))
    if not (first["detection"] and second["detection"]):
        out["reason"] = f"{leg_words(pos)}, {leg_words(neg)}: no pair"
        out["line"] = head + out["reason"]
        return out
    gravity = second["gravity_at_ramp_nm"] - first["gravity_at_ramp_nm"]
    out.update({"paired": True,
                "positive_detected_nm": pos["detected_nm"],
                "negative_detected_nm": neg["detected_nm"],
                "mean_nm": 0.5 * (pos["detected_nm"] + neg["detected_nm"]),
                "half_difference_nm": 0.5 * (pos["detected_nm"]
                                             - neg["detected_nm"]),
                "gravity_diff_nm": gravity})
    out["line"] = (
        head + f"positive detected at {pos['detected_nm']:.3f} Nm, "
        f"negative detected at {neg['detected_nm']:.3f} Nm; mean "
        f"{out['mean_nm']:.4f} Nm, half-difference "
        f"{out['half_difference_nm']:+.4f} Nm (not a friction or "
        "gravity-error measurement by themselves); inter-leg displacement "
        f"{second['excursion_deg']:+.2f} deg, gravity term "
        f"{gravity:+.3f} Nm")
    return out


def match_of(run, ref):
    """The run's still posture (joints 1..5) and gravity term against the
    reference's, and whether every one is within the predeclared
    tolerance."""
    if run is ref:
        return {"reference": True, "matched": True, "out": []}
    if ref["still_deg"] is None:
        return {"reference": False, "matched": False,
                "out": ["the reference has no still position"]}
    if run["still_deg"] is None:
        return {"reference": False, "matched": False,
                "out": ["no still position"]}
    diff = {name: run["still_deg"][name] - ref["still_deg"][name]
            for name, _ in POSTURE_JOINTS}
    gravity = run["gravity_at_ramp_nm"] - ref["gravity_at_ramp_nm"]
    out = [f"{label(name)} {d:+.2f} deg"
           for name, d in diff.items() if abs(d) > MATCH_POSTURE_DEG]
    if abs(gravity) > MATCH_GRAVITY_NM:
        out.append(f"gravity {gravity:+.3f} Nm")
    return {"reference": False, "matched": not out,
            "posture_diff_deg": diff, "gravity_diff_nm": gravity,
            "out": out}


def classify(results, include_stopped):
    """Marks each run included in the summary of the detections or not,
    and why not."""
    ref = results[0]
    for r in results:
        r["match"] = match_of(r, ref)
        review = []
        if r["motion_stop"] is not None and not (
                include_stopped and r["detection"]):
            review.append("ended by the motion stop")
        if r["loop_stop"] is not None:
            # Never put back by --include-stopped: that option is the
            # motion stop's.
            review.append(f"ended by a loop stop (end {r['loop_stop']['end']}"
                          f", arm stop {r['loop_stop']['stop']})")
        if r["limiter"] is not None:
            # Never put back by --include-stopped either.
            review.append(r["limiter"]["reason"])
        if r["outcome"] == "inconclusive":
            review.append("inconclusive: a displacement pending at the "
                          "ceiling")
        if not r["match"]["matched"]:
            review.append("unmatched: " + ", ".join(r["match"]["out"]))
        r["included"] = r["detection"] and not review
        r["excluded"] = None
        if review:
            r["excluded"] = {"list": "excluded pending review",
                             "reason": "; ".join(review)}
        elif not r["detection"]:
            r["excluded"] = {"list": "no detection",
                             "reason": (f"none detected through "
                                        f"{r['undetected_nm']:.3f} Nm, the "
                                        "ceiling"
                                        if r["outcome"] == "ceiling"
                                        else f"{r['outcome']}: no result")}


def summary_of(results):
    """Per direction: the included runs' ranges (two or more), and the pair
    line when both directions have one."""
    out = {"directions": {}, "pair": None}
    medians = {}
    for direction in ("positive", "negative"):
        runs = [r for r in results
                if r["direction"] == direction and r["included"]]
        if not runs:
            continue
        detected = [r["detected_nm"] for r in runs]
        undetected = [r["undetected_nm"] for r in runs]
        medians[direction] = (statistics.median(detected), len(runs))
        if len(runs) >= 2:
            out["directions"][direction] = {
                "runs": len(runs),
                "stopped_included": sum(r["motion_stop"] is not None
                                        for r in runs),
                "undetected_nm": [min(undetected), max(undetected)],
                "detected_nm": [min(detected), max(detected)]}
    if len(medians) == 2:
        pos, neg = medians["positive"], medians["negative"]
        out["pair"] = {"label": PAIR_LABEL,
                       "mean_nm": 0.5 * (pos[0] + neg[0]),
                       "half_difference_nm": 0.5 * (pos[0] - neg[0]),
                       "positive_median_nm": pos[0], "positive_runs": pos[1],
                       "negative_median_nm": neg[0], "negative_runs": neg[1]}
    return out


def currents_text(c, what):
    if c is None:
        return f"{what}: none"
    return (f"{what} {c['level']} ({c['bias_nm']:.3f} Nm, {c['rows']} rows): "
            f"goal {c['goal_cnt']:g}, present {c['present_cnt']:g}")


def posture_text(r):
    if r["still_deg"] is None:
        return "no still posture"
    return "still posture " + ", ".join(
        f"{label(name)} {deg:+.2f}"
        for name, deg in r["still_deg"].items()) + " deg"


def render(results, summary, pairs=()):
    lines = []
    for r in results:
        # The banners: once per log (before its first leg).
        if r["motion_stop"] is not None and r["leg"] == 1:
            lines.append(r["motion_stop"]["banner"])
        if r["loop_stop"] is not None and r["leg"] == 1:
            lines.append(r["loop_stop"]["banner"])
        # The limiter's banner: per leg (its own biased commands).
        if r["limiter"] is not None:
            lines.append(r["limiter"]["banner"])
        method = (f"dwell {r['dwell_s']:g} s per level; detection "
                  f"{r['detection_counts']} counts for "
                  f"{1e3 * r['detection_sustain_s']:g} ms; "
                  f"{posture_text(r)}")
        if r["outcome"] == "onset":
            what = (f"sustained displacement first detected at "
                    f"{r['detected_nm']:.3f} Nm of commanded bias, none "
                    f"detected through {r['undetected_nm']:.3f} Nm, at "
                    f"t={r['t_onset']:.3f} s ({method})")
        elif r["outcome"] == "ceiling":
            what = (f"none detected through {r['undetected_nm']:.3f} Nm, "
                    f"the ceiling (not a lower bound) ({method})")
        elif r["outcome"] == "inconclusive":
            what = (f"INCONCLUSIVE at the ceiling {r['ceiling_nm']:.3f} Nm: "
                    f"a displacement {r['pending']} the bias pending since "
                    f"t={r['t_pending']:.3f} s, none detected through "
                    f"{r['undetected_nm']:.3f} Nm; not a \"none detected\" "
                    f"result ({method})")
        elif r["outcome"] == "posture_changed":
            what = f"posture_changed ({r['gate']}): no result"
        else:
            what = f"{r['outcome']}: no result"
        capped = (f" (capped from {r['ceiling_requested_nm']:.3f} Nm)"
                  if r["ceiling_capped"] else "")
        lines.append(f"{r['log']}: joint {r['joint']}, {r['direction']} "
                     f"direction, ceiling {r['ceiling_nm']:.3f} Nm{capped}: "
                     f"{what}")
        if r["still_deg"] is not None:
            approach = (f"no approach ({APPROACH_COUNTS} counts or more "
                        "away) before the still window"
                        if r["approach"] == "none" else
                        f"approach unresolved (never {APPROACH_COUNTS} "
                        "counts or more away since the first leg's "
                        "staircase began)"
                        if r["approach"] == "unresolved" else
                        f"approached {r['approach']}")
            settled = (f"settled {r['settled_deg']:+.2f} deg from its release "
                       "posture" if r["settled_deg"] is not None
                       else "no release posture")
            lines.append(f"  elbow {settled}; {approach}; gravity term "
                         f"{r['gravity_at_ramp_nm']:+.3f} Nm when the "
                         f"staircase began (t={r['t_ramp']:.3f} s)")
        elif r["outcome"] == "posture_changed":
            lines.append("  no staircase: the posture changed between the "
                         "two directions")
        elif r["leg"] == 2 and r["outcome"] == "idle":
            lines.append("  second direction not run")
        else:
            lines.append("  never still: no staircase")
        if r["leg"] == 2 and r["outcome"] != "idle":
            if r["excursion_deg"] is not None:
                counts = math.radians(r["excursion_deg"]) / COUNT_RAD
                lines.append(f"  observed inter-leg displacement: leg 2's "
                             f"still position {r['excursion_deg']:+.2f} deg "
                             f"({counts:+.1f} counts) from leg 1's")
            else:
                lines.append("  leg 2 took no still position (no "
                             "inter-leg displacement)")
        lines.append("  elbow current counts (median): "
                     + currents_text(r["held"], "last level with none "
                                     "detected") + "; "
                     + currents_text(r["detected_level"], "detection level"))
        tr = r["travel"]
        if tr is not None:
            release = (f"{tr['from_release_deg']:.2f} deg from the release "
                       "posture" if tr["from_release_deg"] is not None
                       else "no release posture")
            through = ("through the last"
                       if tr.get("through_last_row", True)
                       else "up to the second leg's staircase")
            lines.append(f"  observed travel after the end ({tr['rows']} "
                         f"rows {through}): "
                         f"{tr['from_still_deg_along_bias']:+.2f} deg along "
                         f"the bias from the still position, {release}")
        m = r["match"]
        if m["reference"]:
            lines.append("  match: the reference (first log)")
        elif "posture_diff_deg" in m:
            diffs = ", ".join(f"{label(name)} {d:+.2f}"
                              for name, d in m["posture_diff_deg"].items())
            lines.append(f"  match: {'matched' if m['matched'] else 'UNMATCHED'}"
                         f" (posture {diffs} deg, gravity "
                         f"{m['gravity_diff_nm']:+.3f} Nm; tolerance "
                         f"{MATCH_POSTURE_DEG:g} deg, {MATCH_GRAVITY_NM:g} Nm)")
        else:
            lines.append(f"  match: UNMATCHED ({', '.join(m['out'])})")
    if pairs:
        lines.append("within-launch pairs (both directions in one launch):")
        for p in pairs:
            lines.append(f"  {p['line']}")
    lines.append("detections combined (onset runs not ended by the motion "
                 "stop or a loop stop, matched to the first log):")
    for direction, x in summary["directions"].items():
        stopped = (f" ({x['stopped_included']} ended by the motion stop, "
                   "included by --include-stopped)"
                   if x["stopped_included"] else "")
        lines.append(f"  {direction}: {x['runs']} detections{stopped}, "
                     f"undetected_nm {x['undetected_nm'][0]:.3f}.."
                     f"{x['undetected_nm'][1]:.3f} Nm, detected_nm "
                     f"{x['detected_nm'][0]:.3f}..{x['detected_nm'][1]:.3f} "
                     "Nm")
    included = [r for r in results if r["included"]]
    for r in included:
        mark = " (ended by the motion stop)" if r["motion_stop"] else ""
        # The gravity tolerance is two staircase steps wide: each combined
        # run keeps its actual gravity difference next to its level.
        gravity = ("gravity term: the reference's" if r["match"]["reference"]
                   else f"gravity term {r['match']['gravity_diff_nm']:+.3f} "
                        "Nm from the reference's")
        lines.append(f"  included: {r['log']} ({r['direction']}, detected at "
                     f"{r['detected_nm']:.3f} Nm; {gravity}){mark}")
    if len(included) >= 2:
        lines.append(f"  a matched run's gravity term can differ from the "
                     f"reference's by up to {MATCH_GRAVITY_NM:g} Nm: read a "
                     "difference between detected levels against the gravity "
                     "differences above")
    if not included:
        lines.append("  none")
    p = summary["pair"]
    if p is not None:
        lines.append(f"  {p['label']}: mean {p['mean_nm']:.4f} Nm, "
                     f"half-difference {p['half_difference_nm']:+.4f} Nm "
                     f"(positive median {p['positive_median_nm']:.3f} Nm "
                     f"over {p['positive_runs']}, negative median "
                     f"{p['negative_median_nm']:.3f} Nm over "
                     f"{p['negative_runs']})")
    for heading in ("excluded pending review", "no detection"):
        listed = [r for r in results
                  if r["excluded"] and r["excluded"]["list"] == heading]
        if listed:
            lines.append(f"{heading}:")
            for r in listed:
                lines.append(f"  {r['log']}: {r['excluded']['reason']}")
    return "\n".join(lines)


def main(argv):
    flags = {"--json", "--include-stopped"}
    args = [a for a in argv[1:] if a not in flags]
    if not args or any(a.startswith("--") for a in args):
        print(USAGE, file=sys.stderr)
        return 2
    include_stopped = "--include-stopped" in argv
    results, pairs = [], []
    for path in args:
        entries, pair = analyse(path)
        results += entries
        if pair is not None:
            pairs.append(pair)
    classify(results, include_stopped)
    summary = summary_of(results)
    if "--json" in argv:
        print(json.dumps({"reference": results[0]["log"],
                          "include_stopped": include_stopped,
                          "match_posture_deg": MATCH_POSTURE_DEG,
                          "match_gravity_nm": MATCH_GRAVITY_NM,
                          "runs": results, "summary": summary,
                          "pairs": pairs}, indent=1))
    else:
        print(render(results, summary, pairs))
    return 0


if __name__ == "__main__":
    sys.exit(main(sys.argv))
