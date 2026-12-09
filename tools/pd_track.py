#!/usr/bin/env python3
"""A plain report of an x7_pd --track log: what the PD joint and the arm
did, with no verdict.

x7_pd --joint NAME --level A --track FILE.zvs holds the joint hands-off
after the release marker, moves its reference home to the first frame of
the recorded motion's column for that joint (from 3 s after the marker: a
minimum-jerk home move over home_T), rests there 1 s, and follows the
motion only when the joint arrived (JointPd's arrival watch over the
rest's last 0.5 s: within 5 degrees of the first frame and slower than
0.5 rad/s); then it holds the last frame. The track ends early as NOT
ARRIVED (the watch broke: the joint held at the deciding reading) or TRACK
LOST (the joint more than 20 degrees off its reference for 0.5 s in the
home move or the motion: held at that reading). The joint is the "# pd:"
line's (any arm joint, 0 to 6), named in the texts by its --joint name
(pan, tilt, twist, elbow, forearm, flex or wrist: "the elbow", q3, on the
elbow's logs); every figure below reads its columns (q<j>, written q3
below). The rows carry the track's state (pd_track_state, 0..7:
none, pending, home, rest, tracking, done, not arrived, held), and the
"# track:" and "# track_summary:" lines its settings and its account.

The report reads those; it scores nothing. Its first line after the
title is "outcome: " and one of

  MOTION STOP               the motion stop ended the run, arm limp,
                            whatever the track had reached by then (the
                            detail says where it stood: before, during or
                            after the motion, or in a hold)
  COMPLETED                 the motion followed to its end (state 5)
  BAD SAMPLE                the motion gave a value that is not a number
                            and ended there, on its previous reference
                            (state 5 with bad_sample=1): not a completed
                            motion
  NOT ARRIVED               the arrival watch broke (state 6)
  TRACK LOST                the loss watch held the joint (state 7)
  REFUSED                   the track was never set (track_summary set=0)
                            although the PD engaged: refused=1 (the anchor
                            outside the soft limits), refused=2 (the track
                            does not fit the evaluation window from the
                            anchor) or refused=0 (the controller's own)
  ENDED BEFORE THE MOTION   the run ended pending, in the home move or at
                            rest (or on the marker's row, before the PD
                            engaged)
  ENDED DURING THE MOTION   the run ended in state 4
  NO RELEASE MARKER         released never goes from 0 to 1

taken from the track_summary's set, refused and state (the state the run
ended in) and the motion_stop_summary's stopped, in that order of
precedence after the marker. The figures, each printed whenever the run
reached it (otherwise "not reached"):

  home move     its distance (first_rad less the anchor, the engaging
                row's reading of the joint), home_T, and the largest
                |q3 - pd_q_ref| on its rows (state 2);
  arrival       the joint's reading less first_rad on the deciding row (the
                first row after the rest: state 4 or 6), in degrees and in
                encoder counts (2 pi / 4096 rad, not rounded: first_rad is
                no whole count), and the arrival reading the summary
                records, if any;
  motion        over its rows (state 4): the largest |q3 - pd_q_ref| (signed,
                in degrees), where (the reference and the reading there)
                and when (t, and the time into the motion), the RMS, and
                the reference's range against the track's min_rad..max_rad;
  speed         the fastest 50 ms mean speed of the arm's joints 0 to 6
                after the marker, computed as apps/gravity/
                motion_envelope.hpp does (from the engaging row, the release
                posture; each row against the newest earlier row at least
                50 ms older, by the feedback_time stamps), against the
                run's stop limit (the "# track:" line's speed_stop_rad_s);
                and the joint's peak 10 ms encoder speed after the marker,
                computed as pd_step.py computes it (its own function, over
                the rows from the engaging row on, by the t column; the
                JSON's key is elbow_10ms on every joint, as it was when the
                elbow was the only one);
  torques       the largest |x| (signed, with its t) of pd_tau, pd_tau_ff,
                its three terms (pd_ff_model, pd_ff_rotor, pd_ff_friction)
                and pd_tau_applied;
  bounds        the rows each bound acted in: the PD's cap (pd_clamped), the
                feedforward's bound (pd_ff_clamped) and the effort limit
                (pd_effort_clamped);
  steps         the largest |change| of pd_tau_applied between consecutive
                rows from the engaging row on, and its change at the home ->
                rest and rest -> motion hand-overs (the first row of the
                later state against the last of the earlier);
  other joints  the largest displacement of each other arm joint (0 to 6
                but the PD joint) from its reading on the marker's row, signed,
                in degrees;
  residual      the mean of q3 - pd_q_ref over the rows of the log's last
                second (t within 1 s of the last row's), in degrees and
                counts, with the states those rows are in;
  intervals     the row intervals from the marker's row on, as pd_step.py
                takes them (its own function: the feedback_time stamps'
                differences): the largest, where, and how many exceed
                2 ms; intervals the stamps do not give (not increasing) are
                counted apart.

Of equal largest values the first row's is given (the row intervals' tie
is pd_step.py's own). A motion stop that fired is reported on its own line
whatever the outcome.

EVERY ARM JOINT. A log of x7_pd --joint all --track (run_mode arm-pd: the
"# pd:" line's joints=0-6 in place of joint) moves every arm joint at once:
one home move of home_T for all, one rest, the motion on every joint's own
column, and a watch that breaks ends the track for every joint, each held
at its own reading. Each joint's column and figures are on its own
"# pd_joint:" line (first_rad, last_rad, min_rad, max_rad), the shared
keys on "# track:"; the PD's columns carry the joint (pd_q_ref1, pd_dq_ref1,
pd_tau1 and pd_flags1 for the tilt, the bounds as pd_flags' bits: 0 the
cap, 1 the feedforward's bound, 2 the effort limit), pd_track_state is the
run's; "# track_summary:" names the joint that broke a watch
(arrival_joint, loss_joint) and adds the stall watch's (stall_joint,
stall_progress, stall_error, stall_since, stall_t: a joint at its
feedback cap without moving stall_progress_rad the way it is pushed for
stall_time_s ends the track as a loss does). The report's outcome is as above, with
one more:

  TRACK STALLED             the stall watch held the arm (state 7 with
                            track_summary stall_joint)

and its texts name the joint a watch named ("the tilt (joint 1)") and say
that every arm joint was held. Then the run's lines: the track's length
and the marker, the home move's and the motion's rows, the watches (the
run's state and each watch's joint, the stall's progress, error, since and
t, and what each watch asks), the fastest 50 ms mean speed after the
marker as above, the row intervals and the motion stop; and one block per
arm joint, named by its --joint name and number ("pan (joint 0)"), its
column's frames, and each figure from its own columns, the error being
q<j> - pd_q_ref<j> as above:

  home move     the distance from its anchor, the largest error, the
                time standing and the time on the stall watch (both
                below);
  arrival       its reading less its first_rad on the deciding row, in
                degrees and counts;
  motion        over the motion's rows (state 4): the largest error with
                where and when, the RMS over every row and over the moving
                rows (pd_dq_ref<j> not 0 as logged, 6 decimals), the mean,
                the error on its last row (at its end), the time standing
                and the time on the stall watch (two different figures,
                below), the joint's fastest 50 ms mean speed (the envelope's
                speeds above, on the motion's rows) and the reference's
                range against its column's;
  bounds        the rows each bound acted in (pd_flags<j>'s bits);
  residual      the mean error over the log's last second.

The time standing is the encoder's figure, whatever the feedback does: the
sum of the row intervals (t less the row before's) of the phase's rows on
which the reference moves faster than 0.05 rad/s (pd_dq_ref<j>) while the
readings before that row, back to the newest one at least 0.2 s older,
span at most one encoder count (q<j> in counts of 2 pi / 4096, rounded).
It is the figure sitting 18's scoring and the simulation call the time
stalled (the tilt's 3.7 to 3.9 s there), and the one to compare with
them: a joint held by its friction below its cap has it and no time on
the stall watch. A reference slower than 0.05 rad/s gives none (most
joints' share of the common home move, every row of a dwell).

The time on the stall watch is JointPd's stall watch re-run on the joint's
rows, the rows as logged (t to 0.1 ms, readings to 1e-6 rad): on each row whose
update ran the watch (the home move's and the motion's rows, states 2 and
4, and the first held row when the stall watch ended the track, the loss
watch being decided before it), the push is the row before's (its cap
acted, bit 0, with pd_tau<j> above zero: +1, otherwise -1); a row without
one, or one that did not run the watch, ends it; a push on the other side,
or a reading come stall_progress_rad or more closer in the push's
direction than the watch's first reading, starts it again on that row;
any other row has run it for its t less the watch's first row's t. The
figure is the longest such time on a row of the phase (the held row that
ended the phase counted with it), 0 when none: the stall watch's own
clock, stall_time_s on the joint it named (its stall_t less stall_since,
to the t column's 0.1 ms), less on any other. A reading within 1e-6 rad
of the progress bound can come out the other way than the controller's.
The stall watch is the all-joint track's alone: a single joint's log has
neither figure here.

Contact is not recorded: this reports the rows, not whether the hands were
off.

Refused (nothing reported, exit status 1): a file that cannot be read, a
log without rows, not an x7_pd log, a log whose motion is not track, a
track log without its "# track:" or "# track_summary:" line, a column, key
or cell the report needs missing or not a number; of every arm joint's
log, joints other than 0-6, or not one "# pd_joint:" line for each.

usage: pd_track.py LOG.csv [--json]
exit status: 0 a report, 1 refused, 2 wrong arguments
"""

import csv
import json
import math
import sys
from collections import deque

import pd_step  # the peak 10 ms encoder speed, stamps and row intervals

USAGE = ("usage: pd_track.py LOG.csv [--json]\n"
         "exit status: 0 a report (any readable track log), 1 refused (not "
         "readable, or not an x7_pd track log), 2 wrong arguments")
EXIT_REPORT, EXIT_REFUSED, EXIT_USAGE = 0, 1, 2
LSB = 2.0 * math.pi / 4096.0  # one encoder count [rad]
DOF = 8
ARM_JOINTS = range(7)         # motion_envelope.hpp's kStopJoints
STOP_WINDOW_NS = 50_000_000   # its kStopSpeedWindowS (0.05 s)
ENVELOPE_CAPACITY = 256       # its kCapacity
SPEED_WINDOW_NS = 10_000_000  # pd_step.py's 10 ms encoder speed
RESIDUAL_NS = 1_000_000_000   # the log's last second
LONG_INTERVAL_NS = 2_000_000  # pd_step.py's MAX_ROW_GAP_S
STATES = ("none", "pending", "home", "rest", "tracking", "done",
          "not arrived", "held")
T_PENDING, T_HOME, T_REST, T_TRACKING, T_DONE, T_NOT_ARRIVED, T_HELD = \
    range(1, 8)
PHASES = {0: "wait for the home move", 1: "wait for the home move",
          2: "home move", 3: "rest",
          4: "motion", 5: "after the motion", 6: "held", 7: "held"}
TRACK_FLOATS = ("first_rad", "last_rad", "min_rad", "max_rad", "duration_s",
                "speed_stop_rad_s", "arrival_tol_rad", "arrival_speed_rad_s",
                "loss_error_rad", "loss_time_s")
SUMMARY_INTS = ("set", "refused", "state", "arrival_joint",
                "arrival_by_speed", "loss_joint", "bad_sample")
SUMMARY_FLOATS = ("t_start", "home_T", "motion_t0", "arrival_value",
                  "arrival_t", "loss_error", "loss_since", "loss_t")
VALUE_COLUMNS = ("t", "pd_q_ref", "pd_tau", "pd_tau_ff", "pd_ff_model",
                 "pd_ff_rotor", "pd_ff_friction", "pd_tau_applied")
FLAG_COLUMNS = ("released", "pd_clamped", "pd_ff_clamped",
                "pd_effort_clamped", "pd_track_state")
PEAK_COLUMNS = ("pd_tau", "pd_tau_ff", "pd_ff_model", "pd_ff_rotor",
                "pd_ff_friction", "pd_tau_applied")
BOUNDS = (("pd_clamped", "the PD's cap"),
          ("pd_ff_clamped", "the feedforward's bound"),
          ("pd_effort_clamped", "the effort limit"))
CLOSING = ("contact is not recorded: this reports the rows, not whether the "
           "hands were off")
# x7_pd --joint's names, canonical arm joints 0..6 (a log of any other
# joint is refused).
JOINT_NAMES = ("pan", "tilt", "twist", "elbow", "forearm", "flex", "wrist")
# x7_pd --joint all --track: the shared "# track:" keys the report reads,
# each joint's column on its "# pd_joint:" line, the summary's stall watch,
# and the bounds as the bits of pd_flags<j> (in BOUNDS' order).
ARM_TRACK_FLOATS = ("duration_s", "speed_stop_rad_s", "arrival_tol_rad",
                    "arrival_speed_rad_s", "loss_error_rad", "loss_time_s",
                    "stall_time_s", "stall_progress_rad")
ARM_COLUMN_FLOATS = ("first_rad", "last_rad", "min_rad", "max_rad")
ARM_SUMMARY_INTS = SUMMARY_INTS + ("stall_joint",)
ARM_SUMMARY_FLOATS = SUMMARY_FLOATS + ("stall_progress", "stall_error",
                                       "stall_since", "stall_t")
ARM_BOUND_BITS = (1, 2, 4)
CAP_BIT = 1
COUNT_RAD = 2.0 * math.pi / 4096.0   # one encoder count
STAND_REF_RAD_S = 0.05   # the time standing: a reference faster than this,
STAND_WINDOW_S = 0.2     # the readings within one count over this long


class Refused(Exception):
    pass


def key_values(line):
    out = {}
    for token in line.split(":", 1)[1].split():
        if "=" in token:
            key, value = token.split("=", 1)
            out[key] = value
    return out


def numbers(path, where, values, keys, kind):
    try:
        return {k: kind(values[k]) for k in keys}
    except (KeyError, ValueError):
        missing = [k for k in keys if k not in values]
        raise Refused(f"{path}: the {where} line "
                      + (f"has no {', '.join(missing)}" if missing
                         else "has a value that is not a number")) from None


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
    except (OSError, UnicodeDecodeError) as e:
        raise Refused(f"{path}: {getattr(e, 'strerror', None) or e}") \
            from None
    if header is None or not rows:
        raise Refused(f"{path}: no rows")

    def lines(prefix):
        return [c for c in comments if c.startswith(prefix)]

    pd, pd_summary = lines("# pd:"), lines("# pd_summary:")
    if len(pd) != 1 or len(pd_summary) != 1:
        raise Refused(f"{path}: not an x7_pd log (pd/pd_summary lines)")
    pd = key_values(pd[0])
    if pd.get("motion") != "track":
        raise Refused(f"{path}: motion={pd.get('motion')}, not a track run "
                      "(x7_pd --track)")
    track, summary = lines("# track:"), lines("# track_summary:")
    if len(track) != 1 or len(summary) != 1:
        raise Refused(f"{path}: a track log (motion=track) without one "
                      "\"# track:\" and one \"# track_summary:\" line")
    stop = lines("# motion_stop_summary:")
    if "joints" in pd:
        # x7_pd --joint all: every arm joint, each column on its own line
        return read_arm(path, header, rows, pd, lines("# pd_joint:"),
                        track[0], summary[0], stop)
    try:
        joint = int(pd["joint"])
    except (KeyError, ValueError):
        raise Refused(f"{path}: a \"# pd:\" line without its joint") from None
    if not 0 <= joint < 7:
        raise Refused(f"{path}: the PD on joint {joint}, not an arm joint")
    track = numbers(path, "\"# track:\"", key_values(track[0]), TRACK_FLOATS,
                    float)
    summary = key_values(summary[0])
    fields = numbers(path, "\"# track_summary:\"", summary, SUMMARY_INTS, int)
    fields.update(numbers(path, "\"# track_summary:\"", summary,
                          SUMMARY_FLOATS, float))
    stop = key_values(stop[0]) if stop else {}
    return header, rows, joint, track, fields, stop, None


def read_arm(path, header, rows, pd, joint_lines, track, summary, stop):
    """read_log's account of an x7_pd --joint all log: its columns (each
    joint's name and ARM_COLUMN_FLOATS, from its "# pd_joint:" line) in
    place of the joint."""
    if pd["joints"] != "0-6":
        raise Refused(f"{path}: the PD on joints {pd['joints']}, not on "
                      "every arm joint (0-6)")
    columns = [None] * len(JOINT_NAMES)
    for line in joint_lines:
        values = key_values(line)
        try:
            joint = int(values["joint"])
        except (KeyError, ValueError):
            joint = -1
        if not 0 <= joint < len(columns) or columns[joint] is not None:
            raise Refused(f"{path}: a \"# pd_joint:\" line of no arm joint "
                          "or of one named twice")
        columns[joint] = numbers(path, f"joint {joint}'s \"# pd_joint:\"",
                                 values, ARM_COLUMN_FLOATS, float)
        columns[joint]["name"] = values.get("name", JOINT_NAMES[joint])
    if None in columns:
        raise Refused(f"{path}: no \"# pd_joint:\" line for joint "
                      f"{columns.index(None)}")
    track = numbers(path, "\"# track:\"", key_values(track),
                    ARM_TRACK_FLOATS, float)
    summary = key_values(summary)
    fields = numbers(path, "\"# track_summary:\"", summary, ARM_SUMMARY_INTS,
                     int)
    fields.update(numbers(path, "\"# track_summary:\"", summary,
                          ARM_SUMMARY_FLOATS, float))
    stop = key_values(stop[0]) if stop else {}
    return header, rows, None, track, fields, stop, columns


def columns_of(path, header, rows, joint, values=VALUE_COLUMNS,
               flags=FLAG_COLUMNS):
    """The columns the report reads: values (numbers) and flags (whole
    numbers, pd_track_state among them), every joint's q, and the
    feedback_time stamps (fb_ns)."""
    col = {name: i for i, name in enumerate(header)}
    names = (list(values) + list(flags) + ["feedback_time"]
             + [f"q{j}" for j in range(DOF)])
    missing = [n for n in names if n not in col]
    if missing:
        raise Refused(f"{path}: no column {', '.join(missing)}")
    try:
        c = {n: [float(r[col[n]]) for r in rows]
             for n in tuple(values) + tuple(f"q{j}" for j in range(DOF))}
        c.update({n: [int(r[col[n]]) for r in rows] for n in flags})
        texts = [r[col["feedback_time"]].strip() for r in rows]
    except (ValueError, IndexError):
        raise Refused(f"{path}: a row that does not parse") from None
    stamps = [pd_step.stamp_ns(x) for x in texts]
    if None in stamps:
        k = stamps.index(None)
        raise Refused(f"{path}: the row at t={c['t'][k]:.4f} s has the "
                      f"feedback_time \"{texts[k]}\", not a number")
    c["fb_ns"] = stamps
    if any(not 0 <= s < len(STATES) for s in c["pd_track_state"]):
        raise Refused(f"{path}: a pd_track_state outside 0..7")
    return c


def envelope_speeds(fb_ns, q, engage):
    """motion_envelope.hpp's mean speeds: armed on the engaging row's sample,
    then each later row against the newest stored sample at least the
    window older (none while the history is shorter: the first window has
    no speed); a sample is stored only when its time advances, and one that
    does not fit replaces the newest. [(row, joint, signed speed)] per row,
    every arm joint."""
    out = []
    history = deque([(fb_ns[engage], engage)])
    for k in range(engage + 1, len(fb_ns)):
        now = fb_ns[k]
        while len(history) > 1 and history[1][0] <= now - STOP_WINDOW_NS:
            history.popleft()
        if history[0][0] <= now - STOP_WINDOW_NS:
            then, i = history[0]
            dt = (now - then) / 1e9
            out += [(k, j, (q[j][k] - q[j][i]) / dt) for j in ARM_JOINTS]
        if now > history[-1][0]:
            if len(history) == ENVELOPE_CAPACITY:
                history.pop()
            history.append((now, k))
    return out


def signed_peak(values, t, idx):
    """{value, t} of the largest |values[i]| over idx (its first row), or
    None when idx is empty."""
    if not idx:
        return None
    i = max(idx, key=lambda k: abs(values[k]))
    return {"value": values[i], "t": t[i]}


def first_change(states, a, b, start):
    """The first row k > start with states[k] == b and states[k - 1] == a."""
    return next((k for k in range(max(start, 0) + 1, len(states))
                 if states[k] == b and states[k - 1] == a), None)


def arm_title(joint):
    """An arm joint as the texts name it: "the tilt (joint 1)"."""
    if 0 <= joint < len(JOINT_NAMES):
        return f"the {JOINT_NAMES[joint]} (joint {joint})"
    return f"joint {joint}"


def held_during(n, states):
    """The phase the hold began in: the state of the row before the first
    held row (the log's last state's when there is no held row)."""
    k = next((k for k in range(1, n) if states[k] == T_HELD
              and states[k - 1] != T_HELD), None)
    return PHASES[states[k - 1]] if k is not None else (
        PHASES[states[-1]] + " (no held row)")


def outcome_of(n, marker, fields, stop, states, name="elbow", arm=False):
    """(outcome, its detail phrase); name: the joint's (JOINT_NAMES). arm:
    an x7_pd --joint all log (every arm joint held, the joint a watch
    named in the texts, and its stall watch's TRACK STALLED)."""
    if marker is None:
        return "NO RELEASE MARKER", "released never goes from 0 to 1"
    stopped = stop.get("stopped") == "1"
    state = fields["state"]
    stalled = arm and state == T_HELD and fields["stall_joint"] >= 0
    if stopped:
        # The stop is the headline whatever the track had reached: the run
        # ended on it, arm limp. Where the track stood is the detail.
        if not fields["set"]:
            where = ("with the track never set (every arm joint held at its "
                     "anchor)" if arm else f"with the track never set (the "
                     f"{name} held at the anchor)")
        elif state == T_DONE:
            where = (f"after the motion (followed from "
                     f"t={fields['motion_t0']:.3f} s to its end"
                     + (" on a bad sample" if fields["bad_sample"] else "")
                     + "), in the hold that follows it")
        elif state == T_NOT_ARRIVED:
            where = (f"in the hold after NOT ARRIVED (the arrival watch "
                     f"broke at t={fields['arrival_t']:.3f} s)")
        elif stalled:
            where = (f"in the hold after TRACK STALLED (held at "
                     f"t={fields['stall_t']:.3f} s)")
        elif state == T_HELD:
            where = (f"in the hold after TRACK LOST (held at "
                     f"t={fields['loss_t']:.3f} s)")
        else:
            where = f"during the {PHASES[state]}"
        return ("MOTION STOP", f"the motion stop ended the run at "
                f"t={float(stop['t']):.3f} s {where} "
                f"(track_summary state={state}, {STATES[state]})")
    if not fields["set"]:
        if marker + 1 >= n:
            return ("ENDED BEFORE THE MOTION", "the run ended on the release "
                    "marker's row, before the PD engaged (track_summary "
                    "set=0)")
        if arm:
            why = {1: "an arm joint's anchor outside its soft limits",
                   2: "the track does not fit the evaluation window from "
                      "the anchors"}.get(fields["refused"], "the controller "
                                         "did not set it")
            held = "every arm joint held at its anchor"
        else:
            why = {1: f"the anchor outside the {name}'s soft limits",
                   2: "the track does not fit the evaluation window from "
                      "the anchor"}.get(fields["refused"], "the controller "
                                        "did not set it")
            held = f"the {name} held at the anchor"
        return ("REFUSED", f"{why} (track_summary set=0 "
                f"refused={fields['refused']}); {held}")
    if state == T_DONE and fields["bad_sample"]:
        return ("BAD SAMPLE", f"the motion gave a value that is not a "
                f"number: followed from t={fields['motion_t0']:.3f} s until "
                "then, the last tracking row's reference held "
                "(track_summary bad_sample=1)")
    if state == T_DONE:
        return ("COMPLETED", f"the motion followed from "
                f"t={fields['motion_t0']:.3f} s to its end, its last frame "
                "held")
    if state == T_NOT_ARRIVED:
        what = (f"velocity estimate {fields['arrival_value']:+.6f} rad/s"
                if fields["arrival_by_speed"] else
                f"position {fields['arrival_value']:+.6f} rad "
                f"({math.degrees(fields['arrival_value']):+.2f} deg) off the "
                "first frame")
        if arm:
            return ("NOT ARRIVED", f"the arrival watch broke at "
                    f"t={fields['arrival_t']:.3f} s on "
                    f"{arm_title(fields['arrival_joint'])}: {what}; every "
                    "arm joint held at its deciding reading")
        return ("NOT ARRIVED", f"the arrival watch broke at "
                f"t={fields['arrival_t']:.3f} s: {what}; the {name} held at "
                "the deciding reading")
    if stalled:
        return ("TRACK STALLED", f"{arm_title(fields['stall_joint'])} at "
                f"its feedback cap from t={fields['stall_since']:.3f} s "
                f"without moving the way it was pushed: "
                f"{fields['stall_progress']:+.6f} rad "
                f"({math.degrees(fields['stall_progress']):+.2f} deg) that "
                f"way, {fields['stall_error']:+.4f} rad "
                f"({math.degrees(fields['stall_error']):+.2f} deg) off its "
                f"reference; every arm joint held at "
                f"t={fields['stall_t']:.3f} s during the "
                f"{held_during(n, states)}")
    if state == T_HELD:
        during = held_during(n, states)
        if arm:
            return ("TRACK LOST", f"{arm_title(fields['loss_joint'])} "
                    f"{fields['loss_error']:+.4f} rad "
                    f"({math.degrees(fields['loss_error']):+.2f} deg) off its "
                    f"reference since t={fields['loss_since']:.3f} s, every "
                    f"arm joint held at t={fields['loss_t']:.3f} s during "
                    f"the {during}")
        return ("TRACK LOST", f"the {name} {fields['loss_error']:+.4f} rad "
                f"({math.degrees(fields['loss_error']):+.2f} deg) off its "
                f"reference since t={fields['loss_since']:.3f} s, held at "
                f"t={fields['loss_t']:.3f} s during the {during}")
    if state == T_TRACKING:
        return ("ENDED DURING THE MOTION", f"the run ended in the motion "
                f"(from t={fields['motion_t0']:.3f} s)")
    return ("ENDED BEFORE THE MOTION", f"the run ended in the "
            f"{PHASES[state]} (track_summary state={state}, "
            f"{STATES[state]})")


def motion_stop_of(stop):
    """The stop's account when it fired, from the motion_stop_summary."""
    return {"kind": stop.get("kind"), "joint": int(stop.get("joint", -1)),
            "value": float(stop.get("value", "nan")),
            "limit": float(stop.get("limit", "nan")),
            "t": float(stop.get("t", "nan"))}


def residual_of(err, t, tn, states):
    """The mean error over the rows of the log's last second (t within 1 s
    of the last row's), with the states those rows are in."""
    last = [k for k in range(len(t)) if tn[k] >= tn[-1] - RESIDUAL_NS]
    mean = sum(err[k] for k in last) / len(last)
    return {
        "mean_deg": math.degrees(mean), "mean_counts": mean / LSB,
        "t_from": t[last[0]], "t_to": t[-1], "rows": len(last),
        "states": [STATES[x] for x in sorted({states[k] for k in last})]}


def intervals_of(t, tn, fb, marker):
    """The row intervals from the marker's row on (pd_step.py's rule)."""
    pairs = range(marker, len(t) - 1)
    gap, at, unknown = pd_step.row_intervals(tn, fb, pairs)
    return {
        "pairs": len(pairs),
        "largest_ms": None if gap is None else gap / 1e6,
        "largest_at_t": None if at is None else t[at + 1],
        "over_2ms": sum(1 for i in pairs if i not in unknown
                        and fb[i + 1] - fb[i] > LONG_INTERVAL_NS),
        "not_given": len(unknown)}


def fastest_of(speeds, t):
    """The fastest of envelope_speeds' [(row, joint, speed)], or None."""
    fastest = max(speeds, key=lambda x: abs(x[2]), default=None)
    return None if fastest is None else {
        "joint": fastest[1], "value": fastest[2], "t": t[fastest[0]]}


def home_of(err, t, states, qj, engage, first, home_T):
    """The home move (state 2) of the joint read by qj (err: its q less
    pd_q_ref): its distance from the anchor (qj on the engaging row) to
    first, and its largest error; None when no row is in it."""
    home = [k for k in range(len(t)) if states[k] == T_HOME]
    if not home:
        return None
    e = signed_peak(err, t, home)
    return {
        "anchor": qj[engage], "distance_rad": first - qj[engage],
        "home_T": home_T, "t_from": t[home[0]],
        "t_to": t[home[-1]], "largest_error_deg": math.degrees(e["value"]),
        "largest_error_t": e["t"]}


def arrival_of(qj, t, states, engage, first):
    """The deciding row (the first after the rest: state 4 or 6) and the
    joint's reading less first there; None when the run has none."""
    k = next((k for k in range(engage + 1, len(t))
              if states[k - 1] == T_REST
              and states[k] in (T_TRACKING, T_NOT_ARRIVED)), None)
    if k is None:
        return None
    off = qj[k] - first
    return {"t": t[k], "deg": math.degrees(off), "counts": off / LSB,
            "state": STATES[states[k]]}


def motion_of(err, t, ref, qj, motion):
    """The motion's rows (state 4): the largest error with where and when,
    the RMS and the reference's range; None when there are none."""
    if not motion:
        return None
    k = max(motion, key=lambda i: abs(err[i]))
    rms = math.sqrt(sum(err[i] ** 2 for i in motion) / len(motion))
    return {
        "rows": len(motion), "t_from": t[motion[0]],
        "t_to": t[motion[-1]],
        "largest_deg": math.degrees(err[k]), "largest_t": t[k],
        "largest_into_s": t[k] - t[motion[0]],
        "largest_ref_rad": ref[k], "largest_reading_rad": qj[k],
        "rms_deg": math.degrees(rms),
        "ref_min_rad": min(ref[i] for i in motion),
        "ref_max_rad": max(ref[i] for i in motion)}


def analyse(path):
    header, rows, joint, track, fields, stop, columns = read_log(path)
    if columns is not None:
        return analyse_arm(path, header, rows, track, fields, stop, columns)
    c = columns_of(path, header, rows, joint)
    n = len(rows)
    t, fb = c["t"], c["fb_ns"]
    tn = [pd_step.ns(x) for x in t]
    q = [c[f"q{j}"] for j in range(DOF)]
    qj, ref, states = q[joint], c["pd_q_ref"], c["pd_track_state"]
    err = [qj[k] - ref[k] for k in range(n)]
    first = track["first_rad"]
    marker = next((i for i, r in enumerate(c["released"]) if r == 1), None)
    engage = marker + 1 if marker is not None and marker + 1 < n else None
    outcome, detail = outcome_of(n, marker, fields, stop, states,
                                 JOINT_NAMES[joint])
    result = {"log": path, "joint": joint, "outcome": outcome,
              "detail": detail, "t_marker": None if marker is None
              else t[marker], "t_engage": None if engage is None
              else t[engage], "track": track, "summary": fields,
              "home": None, "arrival": None, "motion": None, "speed": None,
              "peaks": {}, "bound_rows": {}, "applied_steps": None,
              "other_joints": None, "residual": None, "intervals": None,
              "motion_stop": None, "contact": CLOSING}
    if stop.get("stopped") == "1":
        result["motion_stop"] = motion_stop_of(stop)
    every = list(range(n))
    result["peaks"] = {name: signed_peak(c[name], t, every)
                       for name in PEAK_COLUMNS}
    result["bound_rows"] = {name: sum(c[name]) for name, _ in BOUNDS}
    # the residual: the log's last second
    result["residual"] = residual_of(err, t, tn, states)
    if marker is None:
        return result
    # the row intervals from the marker's row on (pd_step.py's rule)
    result["intervals"] = intervals_of(t, tn, fb, marker)
    # the other arm joints from the marker's row
    result["other_joints"] = {}
    for j in ARM_JOINTS:
        if j == joint:
            continue
        k = max(range(marker, n), key=lambda i: abs(q[j][i] - q[j][marker]))
        result["other_joints"][j] = {
            "deg": math.degrees(q[j][k] - q[j][marker]), "t": t[k]}
    if engage is None:
        return result
    # the speeds after the marker
    speeds = envelope_speeds(fb, q, engage)
    per_joint = {j: max((abs(v) for _, jj, v in speeds if jj == j),
                        default=None) for j in ARM_JOINTS}
    peak10 = pd_step.peak_speed(tn, qj, list(range(engage, n)),
                                SPEED_WINDOW_NS)
    result["speed"] = {
        "fastest_50ms": fastest_of(speeds, t),
        "per_joint_50ms": per_joint,
        "stop_limit": track["speed_stop_rad_s"],
        "elbow_10ms": None if peak10 is None else {
            "value": peak10[0], "t": t[peak10[1]]}}
    # pd_tau_applied's steps, from the engaging row on
    applied = c["pd_tau_applied"]
    big = max(range(engage + 1, n),
              key=lambda k: abs(applied[k] - applied[k - 1]), default=None)
    handovers = {}
    for name, a, b in (("home_to_rest", T_HOME, T_REST),
                       ("rest_to_motion", T_REST, T_TRACKING)):
        k = first_change(states, a, b, engage)
        handovers[name] = None if k is None else {
            "delta": applied[k] - applied[k - 1], "t": t[k]}
    result["applied_steps"] = {
        "largest": None if big is None else {
            "delta": applied[big] - applied[big - 1], "t": t[big]},
        **handovers}
    result["home"] = home_of(err, t, states, qj, engage, first,
                             fields["home_T"])
    result["arrival"] = arrival_of(qj, t, states, engage, first)
    result["motion"] = motion_of(err, t, ref, qj,
                                 [k for k in every
                                  if states[k] == T_TRACKING])
    return result


def stall_ran(states, fields):
    """Per row, whether JointPd's stall watch ran in its update: the rows
    of the home move and the motion (states 2 and 4) and, when the stall
    watch ended the track (track_summary stall_joint), the first held row
    after them (a hold by the loss watch is decided before the stall
    watch runs: its row did not run it)."""
    ran = [s in (T_HOME, T_TRACKING) for s in states]
    if fields["stall_joint"] >= 0:
        k = next((k for k in range(1, len(states)) if states[k] == T_HELD
                  and states[k - 1] in (T_HOME, T_TRACKING)), None)
        if k is not None:
            ran[k] = True
    return ran


def stall_watch(t, flags, tau, q, ran, progress_rad):
    """JointPd's stall watch re-run on one joint's rows (the docstring's
    time on the stall watch): {row: the time it had run on it}, the rows on
    which it started (again) or did not run left out. flags: pd_flags<j>,
    tau: pd_tau<j>, q: q<j>, ran: stall_ran's."""
    out = {}
    side, since, q0 = 0, 0.0, 0.0
    for k in range(1, len(t)):
        if not ran[k]:
            side = 0
            continue
        # the push: the row before's capped feedback, by its sign
        before = tau[k - 1]
        push = (0 if not flags[k - 1] & CAP_BIT or not math.isfinite(before)
                else 1 if before > 0.0 else -1)
        if push == 0 or not math.isfinite(q[k]):
            side = 0
            continue
        if push != side or push * (q[k] - q0) >= progress_rad:
            # a new stretch at the cap, or the joint came closer: the watch
            # starts (again) from this reading
            side, since, q0 = push, t[k], q[k]
            continue
        out[k] = t[k] - since
    return out


def longest_stall(stalled, states, phase):
    """The longest time on the stall watch on a row of the phase (T_HOME or
    T_TRACKING), the held row that ended it counted with it; 0 when the
    watch never ran there."""
    rows = [k for k in stalled if states[k] == phase
            or (states[k] == T_HELD and states[k - 1] == phase)]
    return max((stalled[k] for k in rows), default=0.0)


def standing_time(t, q, dq_ref, rows):
    """The time standing over the rows given (the docstring's: the
    encoder's figure, sitting 18's and the simulation's time stalled): the
    sum of t[i] - t[i - 1] over the rows i whose reference moves faster
    than STAND_REF_RAD_S while the readings before row i, back to the
    newest row at least STAND_WINDOW_S older, span at most one count."""
    counts = [round(x / COUNT_RAD) for x in q]
    total, k = 0.0, 0
    for i in rows:
        while k + 1 < i and t[k + 1] <= t[i] - STAND_WINDOW_S:
            k += 1
        if abs(dq_ref[i]) > STAND_REF_RAD_S \
                and t[k] <= t[i] - STAND_WINDOW_S \
                and max(counts[k:i]) - min(counts[k:i]) <= 1:
            total += t[i] - t[i - 1]
    return total


def analyse_arm(path, header, rows, track, fields, stop, columns):
    """analyse's account of an x7_pd --joint all --track log: the run's
    figures once, and every arm joint's from its own columns (columns:
    read_arm's, its "# pd_joint:" line's figures)."""
    joints = range(len(JOINT_NAMES))
    c = columns_of(path, header, rows, None,
                   ("t",) + tuple(f"{name}{j}" for j in joints
                                  for name in ("pd_q_ref", "pd_dq_ref",
                                               "pd_tau")),
                   ("released",) + tuple(f"pd_flags{j}" for j in joints)
                   + ("pd_track_state",))
    n = len(rows)
    t, fb = c["t"], c["fb_ns"]
    tn = [pd_step.ns(x) for x in t]
    q = [c[f"q{j}"] for j in range(DOF)]
    states = c["pd_track_state"]
    marker = next((i for i, r in enumerate(c["released"]) if r == 1), None)
    engage = marker + 1 if marker is not None and marker + 1 < n else None
    outcome, detail = outcome_of(n, marker, fields, stop, states, arm=True)
    home = [k for k in range(n) if states[k] == T_HOME]
    motion = [k for k in range(n) if states[k] == T_TRACKING]
    result = {"log": path, "outcome": outcome, "detail": detail,
              "t_marker": None if marker is None else t[marker],
              "t_engage": None if engage is None else t[engage],
              "track": track, "summary": fields,
              "home": None if not home else {
                  "home_T": fields["home_T"], "t_from": t[home[0]],
                  "t_to": t[home[-1]], "rows": len(home)},
              "motion": None if not motion else {
                  "rows": len(motion), "t_from": t[motion[0]],
                  "t_to": t[motion[-1]]},
              "speed": None, "intervals": None, "motion_stop": None,
              "joints": [], "contact": CLOSING}
    if stop.get("stopped") == "1":
        result["motion_stop"] = motion_stop_of(stop)
    if marker is not None:
        result["intervals"] = intervals_of(t, tn, fb, marker)
    speeds = [] if engage is None else envelope_speeds(fb, q, engage)
    if engage is not None:
        result["speed"] = {
            "fastest_50ms": fastest_of(speeds, t),
            "per_joint_50ms": {j: max((abs(v) for _, jj, v in speeds
                                       if jj == j), default=None)
                               for j in ARM_JOINTS},
            "stop_limit": track["speed_stop_rad_s"]}
    ran = stall_ran(states, fields)
    in_motion = set(motion)
    for j in joints:
        column = columns[j]
        qj, ref, flags = q[j], c[f"pd_q_ref{j}"], c[f"pd_flags{j}"]
        err = [qj[k] - ref[k] for k in range(n)]
        x = {"joint": j, "name": column["name"],
             "column": {key: column[key] for key in ARM_COLUMN_FLOATS},
             "home": None, "arrival": None, "motion": None,
             "bound_rows": {name: sum(1 for f in flags if f & bit)
                            for (name, _), bit in zip(BOUNDS,
                                                      ARM_BOUND_BITS)},
             "residual": residual_of(err, t, tn, states)}
        result["joints"].append(x)
        if engage is None:
            continue
        stalled = stall_watch(t, flags, c[f"pd_tau{j}"], qj, ran,
                              track["stall_progress_rad"])
        dq_ref = c[f"pd_dq_ref{j}"]
        x["home"] = home_of(err, t, states, qj, engage, column["first_rad"],
                            fields["home_T"])
        if x["home"] is not None:
            x["home"]["standing_s"] = standing_time(t, qj, dq_ref, home)
            x["home"]["stall_watch_s"] = longest_stall(stalled, states,
                                                       T_HOME)
        x["arrival"] = arrival_of(qj, t, states, engage, column["first_rad"])
        x["motion"] = motion_of(err, t, ref, qj, motion)
        if x["motion"] is not None:
            moving = [k for k in motion if dq_ref[k] != 0.0]
            own = [(k, v) for k, jj, v in speeds
                   if jj == j and k in in_motion]
            fast = max(own, key=lambda p: abs(p[1]), default=None)
            x["motion"].update({
                "moving_rows": len(moving),
                "rms_moving_deg": None if not moving else math.degrees(
                    math.sqrt(sum(err[k] ** 2 for k in moving)
                              / len(moving))),
                "mean_deg": math.degrees(sum(err[k] for k in motion)
                                         / len(motion)),
                "end_deg": math.degrees(err[motion[-1]]),
                "end_t": t[motion[-1]],
                "standing_s": standing_time(t, qj, dq_ref, motion),
                "stall_watch_s": longest_stall(stalled, states, T_TRACKING),
                "fastest_50ms": None if fast is None else {
                    "value": fast[1], "t": t[fast[0]]}})
    return result


def deg(x):
    return f"{math.degrees(x):+.2f} deg"


def at(p, unit, fmt=".4f"):
    if p is None:
        return "not reached"
    if p["value"] == 0.0:
        return "0 on every row"
    return f"{p['value']:+{fmt}} {unit} at t={p['t']:.4f} s"


def home_text(h, label, span=True):
    """The home move's line (h: home_of's); label: the error's ("q3 -
    pd_q_ref"); span: with home_T and its rows."""
    return (f"home move: from the anchor {h['anchor']:.6f} rad, "
            f"{h['distance_rad']:+.6f} rad ({deg(h['distance_rad'])})"
            + (f" over home_T {h['home_T']:.6f} s (rows t={h['t_from']:.4f}.."
               f"{h['t_to']:.4f} s)" if span else "")
            + f"; largest {label} {h['largest_error_deg']:+.3f} deg at "
            f"t={h['largest_error_t']:.4f} s")


def arrival_text(a, label):
    """The deciding row's account (a: arrival_of's); label: the offset's
    ("q3 - first_rad")."""
    return (f"arrival: on the deciding row (t={a['t']:.4f} s, {a['state']}) "
            f"{label} {a['deg']:+.3f} deg ({a['counts']:+.2f} counts)")


def largest_text(m, label):
    """The motion's largest error with where and when (m: motion_of's)."""
    return (f"{label} largest {m['largest_deg']:+.3f} deg at "
            f"t={m['largest_t']:.4f} s ({m['largest_into_s']:.3f} s into the "
            f"motion; reference {m['largest_ref_rad']:.6f} rad, reading "
            f"{m['largest_reading_rad']:.6f} rad)")


def range_text(m, column, whose):
    """The motion's reference range against the column's (min_rad and
    max_rad), whose: "the track's" or "its column's"."""
    return (f"the reference's range {m['ref_min_rad']:.6f}.."
            f"{m['ref_max_rad']:.6f} rad ({whose} {column['min_rad']:.6f}.."
            f"{column['max_rad']:.6f})")


def fastest_text(f50):
    """speed's fastest 50 ms mean speed after the marker, in words."""
    return ("none (under 50 ms of rows)" if f50 is None else
            "0 (no arm joint moved)" if f50["value"] == 0.0 else
            f"{f50['value']:+.4f} rad/s on joint {f50['joint']} at "
            f"t={f50['t']:.4f} s")


def residual_text(res, label, span=True):
    """The residual's line; span: with its rows and their states."""
    return (f"residual: mean {label} over the last second"
            + (f" (t={res['t_from']:.4f}..{res['t_to']:.4f} s, "
               f"{res['rows']} rows, {', '.join(res['states'])})" if span
               else "")
            + f" {res['mean_deg']:+.3f} deg ({res['mean_counts']:+.2f} "
            "counts)")


def tail_lines(r):
    """The row intervals, the motion stop and the closing line."""
    lines = []
    iv = r["intervals"]
    if iv is not None:
        lines.append(
            "row intervals (feedback_time stamps, from the marker's row): "
            + ("none" if iv["largest_ms"] is None else
               f"largest {iv['largest_ms']:.3f} ms ending at "
               f"t={iv['largest_at_t']:.4f} s")
            + f", {iv['over_2ms']} over 2 ms of {iv['pairs']}"
            + (f", {iv['not_given']} the stamps do not give (not "
               "increasing)" if iv["not_given"] else ""))
    ms = r["motion_stop"]
    lines.append("motion stop: did not fire" if ms is None else (
        f"motion stop: fired at t={ms['t']:.4f} s, joint {ms['joint']} "
        f"{ms['kind']} {ms['value']:+.4f} against {ms['limit']:g}"))
    lines.append(r["contact"])
    return lines


def render(r):
    if "joints" in r:
        return render_arm(r)
    tr, s = r["track"], r["summary"]
    joint = r["joint"]
    name = JOINT_NAMES[joint]
    lines = [f"{r['log']}: x7_pd --track on the {name} (q{joint}); a plain "
             "report, no verdict",
             f"outcome: {r['outcome']}",
             f"  {r['detail']}",
             f"track: first frame {tr['first_rad']:.6f} rad "
             f"({deg(tr['first_rad'])}), last {tr['last_rad']:.6f} rad, "
             f"range {tr['min_rad']:.6f}..{tr['max_rad']:.6f} rad, "
             f"{tr['duration_s']:g} s; marker at "
             + ("none" if r["t_marker"] is None else f"t={r['t_marker']:.4f} s")]
    h = r["home"]
    lines.append("home move: not reached" if h is None else
                 home_text(h, f"q{joint} - pd_q_ref"))
    a = r["arrival"]
    recorded = "" if s["arrival_joint"] < 0 else (
        "; track_summary's arrival reading: "
        + ("velocity estimate" if s["arrival_by_speed"] else "position")
        + f" {s['arrival_value']:+.6f} at t={s['arrival_t']:.3f} s")
    lines.append(("arrival: not reached" if a is None else (
        arrival_text(a, f"q{joint} - first_rad")
        + f"; the watch allows {math.degrees(tr['arrival_tol_rad']):.2f}"
        f" deg and {tr['arrival_speed_rad_s']:g} rad/s")) + recorded)
    m = r["motion"]
    lines.append("motion: not reached" if m is None else (
        f"motion: {m['rows']} rows, t={m['t_from']:.4f}..{m['t_to']:.4f} s; "
        + largest_text(m, f"q{joint} - pd_q_ref")
        + f", RMS {m['rms_deg']:.3f} deg; "
        + range_text(m, tr, "the track's")))
    sp = r["speed"]
    if sp is None:
        lines.append("speed: not reached (no engaging row)")
    else:
        e10 = sp["elbow_10ms"]
        lines.append(
            "speed: fastest 50 ms mean speed after the marker "
            + fastest_text(sp["fastest_50ms"])
            + f", the stop limit {sp['stop_limit']:g} rad/s; the {name}'s "
            "peak 10 ms encoder speed "
            + ("none (under 10 ms of rows)" if e10 is None else
               "0 (it never moved)" if e10["value"] == 0.0 else
               f"{e10['value']:.4f} rad/s at t={e10['t']:.4f} s"))
    lines.append("torques (largest |x|): " + "; ".join(
        f"{k} {at(p, 'Nm')}" for k, p in r["peaks"].items()))
    lines.append("bounds acted: " + ", ".join(
        f"{what} ({k}) on {r['bound_rows'][k]} rows" for k, what in BOUNDS))
    st = r["applied_steps"]
    if st is not None:
        def step(p):
            if p is None:
                return "not reached"
            if p["delta"] == 0.0:
                return "0 (no change)"
            return f"{p['delta']:+.6f} Nm at t={p['t']:.4f} s"
        lines.append(f"pd_tau_applied steps: largest {step(st['largest'])}; "
                     f"home -> rest {step(st['home_to_rest'])}; rest -> "
                     f"motion {step(st['rest_to_motion'])}")
    oj = r["other_joints"]
    if oj is not None:
        lines.append("other joints from the marker (largest): " + ", ".join(
            f"j{j} {x['deg']:+.2f} deg" for j, x in oj.items()))
    lines.append(residual_text(r["residual"], f"q{joint} - pd_q_ref"))
    lines += tail_lines(r)
    return "\n".join(lines)


def watch_lines(tr, s):
    """An all-joint track's watches: the run's state, what each watch
    asks and the joint it named, with its reading (track_summary)."""
    def named(joint, what):
        return "no joint named" if joint < 0 else (
            f"{arm_title(joint)}, {what}")
    arrival = named(s["arrival_joint"], (
        f"velocity estimate {s['arrival_value']:+.6f} rad/s"
        if s["arrival_by_speed"] else
        f"position {s['arrival_value']:+.6f} rad "
        f"({deg(s['arrival_value'])}) off its first frame")
        + f" at t={s['arrival_t']:.3f} s")
    loss = named(s["loss_joint"], (
        f"error {s['loss_error']:+.6f} rad ({deg(s['loss_error'])}) since "
        f"t={s['loss_since']:.3f} s, at t={s['loss_t']:.3f} s"))
    stall = named(s["stall_joint"], (
        f"progress {s['stall_progress']:+.6f} rad "
        f"({deg(s['stall_progress'])}), error {s['stall_error']:+.6f} rad "
        f"({deg(s['stall_error'])}), since t={s['stall_since']:.3f} s, at "
        f"t={s['stall_t']:.3f} s"))
    state = s["state"]
    return [f"watches (track_summary state={state}, "
            + (STATES[state] if 0 <= state < len(STATES) else "unknown")
            + "):",
            f"  arrival  within {math.degrees(tr['arrival_tol_rad']):.2f} deg "
            f"and {tr['arrival_speed_rad_s']:g} rad/s: {arrival}",
            f"  loss     {math.degrees(tr['loss_error_rad']):.2f} deg for "
            f"{tr['loss_time_s']:g} s: {loss}",
            f"  stall    {math.degrees(tr['stall_progress_rad']):.2f} deg "
            f"the way it is pushed in {tr['stall_time_s']:g} s: {stall}"]


def seconds(x):
    return "0 s" if x == 0.0 else f"{x:.4f} s"


def joint_lines(x):
    """One arm joint's block of an all-joint track's report."""
    j, col = x["joint"], x["column"]
    error = f"q{j} - pd_q_ref{j}"
    lines = [f"{x['name']} (joint {j}): first frame {col['first_rad']:.6f} "
             f"rad ({deg(col['first_rad'])}), last {col['last_rad']:.6f} "
             f"rad, range {col['min_rad']:.6f}..{col['max_rad']:.6f} rad"]
    h, a, m = x["home"], x["arrival"], x["motion"]
    lines.append("  home move: not reached" if h is None else
                 "  " + home_text(h, error, span=False)
                 + f"; standing {seconds(h['standing_s'])}; on the stall "
                 f"watch {seconds(h['stall_watch_s'])}")
    lines.append("  arrival: not reached" if a is None else
                 "  " + arrival_text(a, f"q{j} - first_rad"))
    if m is None:
        lines.append("  motion: not reached")
    else:
        fast = m["fastest_50ms"]
        lines.append(
            "  motion: " + largest_text(m, error)
            + f"; RMS {m['rms_deg']:.3f} deg over its {m['rows']} rows, "
            + ("no moving row" if m["rms_moving_deg"] is None else
               f"{m['rms_moving_deg']:.3f} deg over the {m['moving_rows']} "
               "moving")
            + f" (pd_dq_ref{j} not 0); mean {m['mean_deg']:+.3f} deg; at "
            f"its end (t={m['end_t']:.4f} s) {m['end_deg']:+.3f} deg")
        lines.append(
            f"  motion: standing {seconds(m['standing_s'])}; on the stall "
            f"watch {seconds(m['stall_watch_s'])}; fastest 50 ms mean speed "
            + ("none" if fast is None else
               "0 (it never moved)" if fast["value"] == 0.0 else
               f"{fast['value']:+.4f} rad/s at t={fast['t']:.4f} s")
            + "; " + range_text(m, col, "its column's"))
    lines.append("  bounds acted: " + ", ".join(
        f"{what} (pd_flags{j} bit {bit.bit_length() - 1}) on "
        f"{x['bound_rows'][k]} rows"
        for (k, what), bit in zip(BOUNDS, ARM_BOUND_BITS)))
    lines.append("  " + residual_text(x["residual"], error, span=False))
    return lines


def render_arm(r):
    """render's account of an x7_pd --joint all --track log."""
    tr, s = r["track"], r["summary"]
    lines = [f"{r['log']}: x7_pd --joint all --track on every arm joint "
             "(q0 to q6); a plain report, no verdict",
             f"outcome: {r['outcome']}",
             f"  {r['detail']}",
             f"track: {tr['duration_s']:g} s, every arm joint on its own "
             "column (its block below); marker at "
             + ("none" if r["t_marker"] is None else f"t={r['t_marker']:.4f} s")]
    h, m = r["home"], r["motion"]
    lines.append("home move: not reached" if h is None else (
        f"home move: one for every arm joint over home_T "
        f"{h['home_T']:.6f} s (rows t={h['t_from']:.4f}..{h['t_to']:.4f} s)"))
    lines.append("motion: not reached" if m is None else (
        f"motion: {m['rows']} rows, t={m['t_from']:.4f}..{m['t_to']:.4f} s"))
    lines += watch_lines(tr, s)
    sp = r["speed"]
    lines.append("speed: not reached (no engaging row)" if sp is None else
                 "speed: fastest 50 ms mean speed after the marker "
                 + fastest_text(sp["fastest_50ms"])
                 + f", the stop limit {sp['stop_limit']:g} rad/s")
    res = r["joints"][0]["residual"]
    lines.append(f"residual (each joint's below): the log's last second, "
                 f"t={res['t_from']:.4f}..{res['t_to']:.4f} s, {res['rows']} "
                 f"rows, {', '.join(res['states'])}")
    for x in r["joints"]:
        lines += joint_lines(x)
    lines += tail_lines(r)
    return "\n".join(lines)


def main(argv):
    args = [a for a in argv[1:] if a != "--json"]
    if len(args) != 1 or args[0].startswith("--"):
        print(USAGE, file=sys.stderr)
        return EXIT_USAGE
    try:
        result = analyse(args[0])
    except Refused as e:
        print(e, file=sys.stderr)
        return EXIT_REFUSED
    print(json.dumps(result, indent=1) if "--json" in argv else render(result))
    return EXIT_REPORT


if __name__ == "__main__":
    sys.exit(main(sys.argv))
