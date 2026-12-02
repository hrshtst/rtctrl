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
  shift          the probed joint's shift per level of the staircase, in
                 counts along the bias from the still position (the
                 detector's reference, q_still of the leg's summary): a
                 row's shift is sign * (q - q_still) / one count, rounded
                 to the nearest half count (the still position is a whole
                 or a half count; positions print with 6 decimals). A leg's
                 staircase rows are its ramping rows (probe_state 2) at
                 their own probe_level, and the row that ended the
                 staircase when the probe judged the joint on it (onset,
                 ceiling, inconclusive, reverse: it carries the sample that
                 confirmed a detection) at the level of the row before it
                 (its own is 0). A level's first row was sampled while the
                 probe still held the level before: the table keeps the
                 row's own level, the replay (below) gives a detection
                 starting on it the level before, as the probe does. Per
                 level: its bias, its rows, the mean
                 shift, the largest shift sustained (held at least that far
                 along the bias over consecutive rows of the level spanning
                 onset_sustain_s; negative when the joint was held on the
                 other side) and the longest time [ms] of consecutive rows
                 of the level at one count or more along the bias (from the
                 run's first row to its last: "0.0" is a single row, "-" no
                 row). One line gives the first level whose sustained shift
                 is one count or more (or that none was) beside the logged
                 result; the table then runs from two levels before it
                 through the leg's last level, and without such a level
                 only the largest sustained shift over the staircase is
                 given. A leg with a staircase row more than
                 GRID_TOL_COUNTS from a half count gets a line saying so,
                 and no table and no replay. A leg whose staircase never
                 began gets nothing. The shifts are observations of the
                 encoder, not a friction value or a gravity error by
                 themselves
  replay         a log without compare=counts on its "# probe:" line is
                 from before the probe compared positions in whole
                 half-counts: it compared them in floating-point radians,
                 and a sample exactly on the threshold fell on either side.
                 For each of its legs, the first level at which the count
                 rule (at least onset_counts - 0.5 counts along the bias,
                 the tie included, for onset_sustain_s) is met in the same
                 rows; the level is the one the probe held when the first
                 such sample came (the probe_level of the row before it),
                 as the probe attributes a detection. When it differs from
                 the logged result, a paragraph beside it says: the logged
                 result is what the run did; the replay is the first level
                 that qualifies under the count rule in the same rows; the
                 bias would have been removed there, so the rows after it
                 are not what a count-rule run would have recorded, and the
                 replayed level must not replace the logged one in any pair.
                 Only the onset rule is replayed (not the reverse or the
                 other joints' rules), and the rows' times print to 0.1 ms
  still band     per leg whose staircase began, beside the detection: the
                 width in counts of the probed joint's band over the still
                 window, recomputed from the rows (from the last at or
                 before t_ramp - still_window_s through the row at t_ramp)
                 as counts from the still position; they must lie within
                 GRID_TOL_COUNTS of its half-count grid and a whole number
                 of counts apart, or the line says they are not on whole
                 counts. Whether the still position is a whole or a half
                 count, and the detection threshold's distance from it:
                 onset_counts - 0.5 (2.5) counts from a half count, and
                 onset_counts (3) from a whole one, where no sample can
                 stand at 2.5. A log without compare=counts adds, for a
                 half-count still position, that it compared in radians,
                 where a sample exactly there fell on either side; a band
                 whose middle is not the logged still position says so
  detection      a leg that ended with a detection: the probed joint's
                 shift (counts along the bias from the still position, as
                 in the shift table) at the sustained displacement's first
                 sample (t_onset) and at the sample that confirmed it (the
                 leg's end row): "detection: began at +2.5 counts,
                 confirmed at +3.5 counts"
  rest           per leg whose staircase began: for how long, up to
                 t_ramp, the probed joint had stayed within a band of
                 still_counts counts (from the row at t_ramp backwards
                 while the band of every position seen stays that wide, to
                 the log's first row at most for the first leg, to the
                 leg's first row for a second leg), and "at least T s: the
                 log begins there" (or "leg 2 begins there") when the walk
                 reached that row. The elbow's elapsed rest: a
                 hand-supported part of the run counts when the joint did
                 not move
  twist limit    a log with the upper-arm twist's own limit (twist_joint,
                 twist_counts and twist_range_rad on its "# probe:" line;
                 twist_limit_counts, old_limit_t and old_limit_level on
                 each leg's summary), per leg whose staircase began: which
                 limit applied to the twist (twist_counts when its still
                 position was within twist_range_rad of zero, the other
                 joints' other_counts otherwise) and that still position.
                 Under the wider limit, either that the earlier limit would
                 not have ended the staircase, or (old_limit_t, the first
                 sample with the twist more than other_counts + 0.5 counts
                 from its still position) at which level and time it would
                 have, and the staircase rows before and from that sample
                 on: their number, the probed joint's mean shift and
                 largest sustained shift (as in the shift table, over the
                 part's consecutive rows), the mean and range of the
                 gravity term (probe_gravity), the median of present minus
                 goal current counts (present_cnt, goal_cnt) and the
                 twist's largest distance from its still position (over the
                 row that ended the staircase too). When old_limit_t is the
                 sample that ended the staircase (an other_moved end on the
                 twist at that time: a jump beyond both limits at once,
                 which the probe records so since the fix of 2026-12-03),
                 the line says the same sample was also beyond the wider
                 limit and ended the staircase; that row is no staircase
                 row, so from it on there are none and only the twist's
                 distance (that sample's) is given, "-" for the rest. Under
                 the wider limit with no crossing recorded, the rows the
                 other joints were judged on (as in the other joints'
                 line) are checked against that record: when they show the
                 twist more than other_counts + 0.5 counts from its still
                 position, a line says that the log's record and its rows
                 disagree (the twist's largest distance, the first such
                 row's time; a log from before that fix does this when the
                 twist jumped beyond both limits in one sample) in place of
                 the earlier limit's "would not have ended". Observations
                 of the encoder and the model, not a friction value or a
                 gravity error
  other joints   every log, per leg whose staircase began: each other arm
                 joint's (canonical 0..6, the probed one left out) largest
                 distance from its still position in counts over the
                 staircase rows and the row that ended the staircase (the
                 sample an other_moved end was judged on)
  temperature    the "# servo_temperature_c:" line (eight joints before the
                 run's first cycle and after its last), once per log in its
                 first entry: the probed joint's at both and the range
                 over all joints at each. A log with the twist keys
                 without the line: "not recorded"; an older log: nothing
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
command of either leg: "limiter event ...: excluded pending review"). When
the count-rule replay of either leg differs from its logged result, one
more line under it: the pair (or the launch's result) is sensitive to the
tie on the detection threshold and is not to be read as a pair. The pair's
figures are the logged ones, never the replayed.
The combined detections say the same: an included run whose replay differs
is marked ("count-rule replay differs: sensitive to the tie"), and the
combined mean and half-difference then carry a line that they are not to
be read as a pair.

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
second summary and probe_leg column disagree, one with a compare key other
than counts, one whose twist keys are malformed (on the probe line without
compare=counts, not all three once each on the probe line or on a summary
line, on the summary lines without the probe line's or the reverse, or
values that are not numbers or not a limit the probe records), one whose
"# servo_temperature_c:" line is malformed, or one without rows, is
refused (exit status 1).
check_float_log.py --pd validates the logs; this tool reports them.

--json writes the entries ("runs": each with its leg and the log's legs,
its compare key, its shift (every level) and its replay (null for a log
with compare=counts), its still_band, rest and other_joints_counts (null
when the staircase never began), detection_shift (null without a
detection), twist (null for a log without the twist keys; its
same_sample, and its unrecorded_crossing, null unless the rows show a
crossing that the summary does not record) and
servo_temperature (null for an older log without the line); a second
leg's also its excursion_deg and gate), the summary, and the within-launch
pairs ("pairs": each also with tie_sensitive_legs and tie_line).

usage: breakaway.py LOG.csv [LOG.csv ...] [--include-stopped] [--json]
"""

import csv
import json
import math
import statistics
import sys
import textwrap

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
COLUMNS = (("t", "goal_cnt3", "present_cnt3", "probe_gravity", "probe_bias",
            "probe_level", "probe_state", "submitted_seq", "applied_valid",
            "applied_seq", "clamped3", "gated3")
           + tuple(f"q{j}" for j in range(7)))
# The seven arm joints (canonical 0..6) as the report names them.
ARM_JOINTS = ("base pan", "shoulder tilt", "upper-arm twist", "elbow",
              "forearm twist", "wrist bend", "wrist roll")
# The upper-arm twist's own limit (logs from 2026-12-02 on): its keys on the
# "# probe:" line and on each leg's summary line, all three once or none.
TWIST_PROBE_KEYS = ("twist_joint", "twist_counts", "twist_range_rad")
TWIST_SUMMARY_KEYS = ("twist_limit_counts", "old_limit_t", "old_limit_level")
STATE_CODES = ("idle", "settling", "ramping", "onset", "ceiling",
               "not_still", "reverse", "other_moved", "aborted",
               "inconclusive")
# The reply-paced loop's ordinary ends (its footer's "end"), when the arm
# itself did not stop ("stop=none"): everything else is a loop stop.
LOOP_ENDS_ORDINARY = ("observer_veto", "completed")
PAIR_LABEL = ("mean and half-difference of the detected biases (not a "
              "friction or gravity-error measurement by themselves)")
# The per-level shift: a staircase row's shift must lie within this many
# counts of a half count (on the arm it does, within the positions' print
# rounding of a few 1e-4 count); otherwise no table is given.
GRID_TOL_COUNTS = 0.05
# The ends on whose sample the probe judged the probed joint (its onset and
# reverse checks ran): that row belongs to the staircase.
JUDGED_ENDS = ("onset", "ceiling", "reverse", "inconclusive")
# A span of row times against the sustain time: the binary residue of the
# printed times only, far below their 0.1 ms resolution.
SPAN_EPS_S = 1e-9
# A summary's time (printed to 1 us) and the row it names (its time printed
# to 0.1 ms): within half of the rows' resolution.
ROW_TIME_TOL_S = 0.5e-4 + SPAN_EPS_S
# The width of the added paragraphs.
WIDTH = 100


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
    # compare=counts: the probe compared positions in whole half-counts; a
    # log without the key compared them in floating-point radians.
    if p.get("compare", "counts") != "counts":
        raise SystemExit(f"{path}: a breakaway-probe log with an unknown "
                         f"compare={p['compare']} on its probe line")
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
    twist = twist_keys_of(path, probe[0], p,
                          [("probe_summary", summary[0])]
                          + [("probe_summary2", c) for c in summary2],
                          summaries)
    temperature = temperature_line_of(path, lines("# servo_temperature_c:"))
    if not rows:
        raise SystemExit(f"{path}: no rows")
    return (header, rows, p, summaries, key_values(stop[0]), loop, twist,
            temperature)


def key_count(line, key):
    """How many times `key` is given on a comment line."""
    return sum(token.startswith(key + "=")
               for token in line.split(":", 1)[1].split())


def twist_keys_of(path, probe_line, p, summary_lines, summaries):
    """The upper-arm twist's own limit from the "# probe:" line (twist_joint,
    twist_counts, twist_range_rad), or None for a log from before it. A log
    whose twist keys are malformed is refused: on the probe line without
    compare=counts, not all three once each (or none) on the probe line or
    on a summary line, on the summary lines but not on the probe line or the
    reverse, or values that are not numbers or not a limit the probe
    records (0, other_counts or twist_counts; an old_limit_t only under the
    wider one)."""
    given = [key_count(probe_line, k) for k in TWIST_PROBE_KEYS]
    if given not in ([0, 0, 0], [1, 1, 1]):
        raise SystemExit(f"{path}: a breakaway-probe log whose probe line "
                         "does not give twist_joint, twist_counts and "
                         "twist_range_rad once each (or none of them)")
    has = given == [1, 1, 1]
    if has and p.get("compare") != "counts":
        raise SystemExit(f"{path}: a breakaway-probe log with the twist keys "
                         "on its probe line but no compare=counts")
    for tag, line in summary_lines:
        given = [key_count(line, k) for k in TWIST_SUMMARY_KEYS]
        if has and given != [1, 1, 1]:
            raise SystemExit(f"{path}: a breakaway-probe log with the twist "
                             f"keys on its probe line whose {tag} line does "
                             "not give twist_limit_counts, old_limit_t and "
                             "old_limit_level once each")
        if not has and any(given):
            raise SystemExit(f"{path}: a breakaway-probe log whose {tag} line "
                             "gives twist keys (twist_limit_counts, "
                             "old_limit_t, old_limit_level) that its probe "
                             "line does not (twist_joint, twist_counts, "
                             "twist_range_rad)")
    if not has:
        return None
    try:
        twist = {"joint": int(p["twist_joint"]),
                 "counts": int(p["twist_counts"]),
                 "range_rad": float(p["twist_range_rad"])}
        other = int(p["other_counts"])
        legs = [(int(s["twist_limit_counts"]), float(s["old_limit_t"]),
                 int(s["old_limit_level"])) for s in summaries]
    except ValueError:
        legs = None
    if legs is None or not 0 <= twist["joint"] < len(ARM_JOINTS) or any(
            limit not in (0, other, twist["counts"])
            or (t_old >= 0.0 and limit <= other)
            for limit, t_old, _ in legs):
        raise SystemExit(f"{path}: a breakaway-probe log whose twist keys "
                         "have malformed values (twist_joint an arm joint; "
                         "twist_limit_counts 0, other_counts or twist_counts; "
                         "an old_limit_t only under the wider limit)")
    return twist


def temperature_line_of(path, lines):
    """The servo temperatures (eight joints, canonical order, degrees C) at
    the probe's start and at the last row, from the one
    "# servo_temperature_c:" line; None when the log has none."""
    if not lines:
        return None
    bad = (f"{path}: a breakaway-probe log whose servo_temperature_c line is "
           "malformed (one line, start= and end= with eight values each)")
    if len(lines) != 1:
        raise SystemExit(bad)
    kv = key_values(lines[0])
    try:
        start = [float(v) for v in kv["start"].split(",")]
        end = [float(v) for v in kv["end"].split(",")]
    except (KeyError, ValueError):
        raise SystemExit(bad) from None
    if len(start) != 8 or len(end) != 8:
        raise SystemExit(bad)
    return {"start_c": start, "end_c": end}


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


def staircase_of(among, states, levels):
    """A leg's staircase rows, as (row, level, held): its ramping rows
    (probe_state 2, among the leg's rows `among`) at their own probe_level,
    then the row that ended the staircase when the probe judged the joint
    on it (JUDGED_ENDS: it carries the sample that confirmed a detection)
    at the level of the row before it (its own is 0 after the end). held
    is the level the probe held when the row's sample came: the
    probe_level of the row before it (the first row's own: that sample
    completed the still window and was not judged). Empty when the
    staircase never began."""
    out = []
    for k in among:
        if states[k] == 2:
            out.append((k, levels[k], out[-1][1] if out else levels[k]))
        elif out:
            if (states[k] < len(STATE_CODES)
                    and STATE_CODES[states[k]] in JUDGED_ENDS):
                out.append((k, out[-1][1], out[-1][1]))
            break
    return out


def longest_span(times, half, at_least):
    """The longest time from the first to the last row of a run of
    consecutive rows whose shift (in half-counts) is at least `at_least`;
    None when no row is."""
    best, start = None, None
    for i, h in enumerate(half):
        if h >= at_least:
            if start is None:
                start = i
            span = times[i] - times[start]
            best = span if best is None else max(best, span)
        else:
            start = None
    return best


def sustained_of(times, half, sustain):
    """The largest shift [counts] the joint was held at or beyond along the
    bias over consecutive rows spanning `sustain`; None when the rows span
    less."""
    for h in sorted(set(half), reverse=True):
        span = longest_span(times, half, h)
        if span is not None and span >= sustain - SPAN_EPS_S:
            return h / 2.0
    return None


def shift_of(t, q, stair, q_still, sign, step, ceiling, sustain):
    """The probed joint's shift per level of the staircase rows `stair`, in
    counts along the bias from the still position (the detector's
    reference), and the rows' shifts in half-counts (None when any is not
    on a half count). None when the staircase never began."""
    if not stair:
        return None, None
    half, off, worst = [], 0, 0.0
    for k, _, _ in stair:
        x = 2.0 * sign * (q[k] - q_still) / COUNT_RAD
        h = round(x)
        e = abs(x - h) / 2.0
        off += e > GRID_TOL_COUNTS
        worst = max(worst, e)
        half.append(h)
    if off:
        return {"on_grid": False, "rows": len(stair), "off_grid_rows": off,
                "largest_off_counts": worst}, None
    by_level = {}
    for (k, level, _), h in zip(stair, half):
        times, shifts = by_level.setdefault(level, ([], []))
        times.append(t[k])
        shifts.append(h)
    levels = []
    for level in sorted(by_level):
        times, shifts = by_level[level]
        at_one = longest_span(times, shifts, 2)
        levels.append({
            "level": level,
            "bias_nm": min(level * step, ceiling),
            "rows": len(shifts),
            "mean_counts": sum(shifts) / (2.0 * len(shifts)),
            "sustained_counts": sustained_of(times, shifts, sustain),
            "longest_at_one_count_ms": (None if at_one is None
                                        else 1e3 * at_one)})
    first = next((x["level"] for x in levels
                  if x["sustained_counts"] is not None
                  and x["sustained_counts"] >= 1.0), None)
    held = [x["sustained_counts"] for x in levels
            if x["sustained_counts"] is not None]
    return {"on_grid": True, "rows": len(stair), "levels": levels,
            "first_sustained_level": first,
            "largest_sustained_counts": max(held) if held else None}, half


def replay_of(t, stair, half, onset_counts, sustain, step, ceiling):
    """The first level at which the count rule (at least onset_counts - 0.5
    counts along the bias, the tie included, for `sustain`) is met in the
    staircase rows: the level the probe held when the first such sample
    came, as the probe attributes a detection."""
    threshold = 2 * onset_counts - 1
    since = None
    for i, (k, _, _) in enumerate(stair):
        if half[i] < threshold:
            since = None
            continue
        if since is None:
            since = i
        if t[k] - t[stair[since][0]] >= sustain - SPAN_EPS_S:
            level = stair[since][2]
            return {"level": level, "detected_nm": min(level * step, ceiling),
                    "t_onset": t[stair[since][0]]}
    return {"level": None, "detected_nm": None, "t_onset": None}


def counts_of(x):
    """A distance or shift in counts, on its half-count grid when it lies
    within GRID_TOL_COUNTS of it (the positions print to 6 decimals),
    unrounded otherwise."""
    h = round(2.0 * x) / 2.0
    return h if abs(x - h) <= GRID_TOL_COUNTS else x


def row_near(t, among, when):
    """The row among `among` that a summary's time names (the nearest within
    ROW_TIME_TOL_S); None when there is none."""
    k = min(among, key=lambda k: abs(t[k] - when), default=None)
    return k if k is not None and abs(t[k] - when) <= ROW_TIME_TOL_S else None


def still_band_of(t, q, k_ramp, t_ramp, window, q_still, onset_counts):
    """The probed joint's band over the still window, from the rows: those
    from the last at or before t_ramp - window through the row at t_ramp
    (k_ramp), as counts from the still position. They are on whole counts
    when each lies within GRID_TOL_COUNTS of the still position's
    half-count grid and all are a whole number of counts apart. The still
    position is then a whole count (the rows whole counts from it) or a
    half count, and the detection threshold (onset_counts - 0.5 counts,
    the tie included) lies onset_counts - 0.5 counts from a half-count
    still position, onset_counts from a whole-count one (where no sample
    can stand onset_counts - 0.5 counts away). middle_counts: the band's
    middle from the logged still position (0 when the rows are the probe's
    own window)."""
    k0 = k_ramp
    while k0 > 0 and t[k0] > t_ramp - window + ROW_TIME_TOL_S:
        k0 -= 1
    x = [(q[k] - q_still) / COUNT_RAD for k in range(k0, k_ramp + 1)]
    half = [round(2.0 * v) for v in x]
    off = max(abs(2.0 * v - h) / 2.0 for v, h in zip(x, half))
    out = {"window_s": window, "rows": len(x), "t_first": t[k0],
           # the log begins inside the window
           "partial": t[k0] > t_ramp - window + ROW_TIME_TOL_S,
           # within the tolerance of the half-count grid, and a whole
           # number of counts apart (every row a whole, or every one a
           # half count from the still position)
           "on_grid": (off <= GRID_TOL_COUNTS
                       and len({h % 2 for h in half}) == 1),
           "largest_off_counts": off, "width_counts": None, "still_on": None,
           "threshold_counts": None, "middle_counts": None}
    if out["on_grid"]:
        whole = half[0] % 2 == 0
        out.update({"width_counts": (max(half) - min(half)) // 2,
                    "still_on": "whole" if whole else "half",
                    "threshold_counts": (float(onset_counts) if whole
                                         else onset_counts - 0.5),
                    "middle_counts": (max(half) + min(half)) / 4.0})
    return out


def rest_of(t, q, k_ramp, k_first, counts):
    """How long, up to the row at t_ramp (k_ramp), the probed joint had
    stayed within a band of `counts` counts: from that row backwards while
    the band of every position seen stays that wide (GRID_TOL_COUNTS for
    the positions' print rounding), down to the row k_first at most
    (at_least: the walk reached it)."""
    lo = hi = q[k_ramp]
    k0 = k_ramp
    width = (counts + GRID_TOL_COUNTS) * COUNT_RAD
    for k in range(k_ramp - 1, k_first - 1, -1):
        lo2, hi2 = min(lo, q[k]), max(hi, q[k])
        if hi2 - lo2 > width:
            break
        lo, hi, k0 = lo2, hi2, k
    return {"band_counts": counts, "seconds": t[k_ramp] - t[k0],
            "since_t": t[k0], "at_least": k0 == k_first}


def block_of(t, stair, half, part, sustain, gravity, present, goal, q_twist,
             twist_still, extra=None):
    """The staircase rows `part` (positions in `stair`) on one side of the
    sample where the earlier twist limit would have ended the staircase:
    their number, the probed joint's mean shift and largest sustained shift
    (as in the per-level table, over the part's consecutive rows; None off
    the half-count grid), the gravity term's mean and range, the median of
    present minus goal current counts, and the twist's largest distance
    from its still position [counts] (over `extra` too: the row that ended
    the staircase when it is not a staircase row; that row alone when the
    part has no staircase row, every other figure then None)."""
    ks = [stair[n][0] for n in part]
    out = {"rows": len(ks), "mean_counts": None, "sustained_counts": None,
           "gravity_mean_nm": None, "gravity_range_nm": None,
           "present_minus_goal_cnt": None, "twist_largest_counts": None}
    judged = ks + ([extra] if extra is not None else [])
    if judged:
        out["twist_largest_counts"] = counts_of(max(
            abs(q_twist[k] - twist_still) for k in judged) / COUNT_RAD)
    if not ks:
        return out
    if half is not None:
        h = [half[n] for n in part]
        out["mean_counts"] = sum(h) / (2.0 * len(h))
        out["sustained_counts"] = sustained_of([t[k] for k in ks], h, sustain)
    g = [gravity[k] for k in ks]
    out["gravity_mean_nm"] = sum(g) / len(g)
    out["gravity_range_nm"] = max(g) - min(g)
    out["present_minus_goal_cnt"] = statistics.median(present[k] - goal[k]
                                                      for k in ks)
    return out


def twist_of(twist_keys, s, other_counts, q_still, stair, half, after, t,
             sustain, gravity, present, goal, qs):
    """A leg's upper-arm twist limit (a log with the twist keys): which
    limit applied, and when the wider one applied and the twist went beyond
    the earlier one (old_limit_t), the staircase rows before and from that
    sample on (block_of), and whether that sample is the one that ended the
    staircase, the twist beyond the wider limit there too (same_sample:
    an other_moved end on the twist at old_limit_t, a jump beyond both
    limits at once). When the wider one applied and the log records no
    crossing, the rows the other joints were judged on (the staircase rows
    and the row that ended the staircase, `after`) are checked against
    that record: unrecorded_crossing gives the twist's largest distance
    over them and the first of them more than other_counts + 0.5 counts
    from its still position, None when there is no such row."""
    j = twist_keys["joint"]
    limit = int(s["twist_limit_counts"])
    t_old = float(s["old_limit_t"])
    out = {"joint": j, "limit_counts": limit, "other_counts": other_counts,
           "twist_counts": twist_keys["counts"],
           "range_deg": math.degrees(twist_keys["range_rad"]),
           "still_deg": math.degrees(q_still[j]) if limit else None,
           "within_range": (abs(q_still[j]) <= twist_keys["range_rad"]
                            if limit else None),
           "old_limit_t": t_old if t_old >= 0.0 else None,
           "old_limit_level": (int(s["old_limit_level"]) if t_old >= 0.0
                               else None),
           # the summary's times print alike: the same sample's are equal
           "same_sample": (t_old >= 0.0 and s["state"] == "other_moved"
                           and int(s.get("other_joint", "-1")) == j
                           and float(s["t_end"]) == t_old),
           "unrecorded_crossing": None,
           "before": None, "from": None}
    if t_old >= 0.0 and stair:
        split = next((n for n, (k, _, _) in enumerate(stair)
                      if t[k] >= t_old - ROW_TIME_TOL_S), len(stair))
        common = (sustain, gravity, present, goal, qs[j], q_still[j])
        out["before"] = block_of(t, stair, half, range(split), *common)
        out["from"] = block_of(t, stair, half, range(split, len(stair)),
                               *common, extra=after)
    elif t_old < 0.0 and limit > other_counts and stair:
        judged = ([k for k, _, _ in stair]
                  + ([after] if after is not None else []))
        dist = [abs(qs[j][k] - q_still[j]) / COUNT_RAD for k in judged]
        first = next((n for n, x in enumerate(dist)
                      if counts_of(x) > other_counts + 0.5), None)
        if first is not None:
            out["unrecorded_crossing"] = {
                "t_first": t[judged[first]],
                "twist_largest_counts": counts_of(max(dist))}
    return out


def temperature_of(temperature, joint, twist_keys):
    """The servo temperatures for a run's JSON: the probed joint's at the
    probe's start and at the last row and the range over the eight joints
    at each; {"recorded": False} for a log with the twist keys without the
    line, None for an older log without it."""
    if temperature is None:
        return None if twist_keys is None else {"recorded": False}

    def span(values):
        finite = [v for v in values if math.isfinite(v)]
        return [min(finite), max(finite)] if finite else None

    start, end = temperature["start_c"], temperature["end_c"]
    return {"recorded": True, "start_c": start, "end_c": end,
            "probed_start_c": start[joint], "probed_end_c": end[joint],
            "all_start_c": span(start), "all_end_c": span(end)}


def tie_of(pair, entries):
    """The launch's pair and the legs whose count-rule replay differs from
    their logged result: the line under the pair when any does."""
    legs = [r["leg"] for r in entries
            if r["replay"] is not None and r["replay"]["differs"]]
    pair["tie_sensitive_legs"] = legs
    pair["tie_line"] = None
    if legs:
        which = ("legs 1 and 2" if len(legs) == 2 else f"leg {legs[0]}")
        pair["tie_line"] = (
            f"the pair is sensitive to the tie (count-rule replay of {which} "
            "differs): do not read it as a pair" if pair["paired"]
            else f"the launch's result is sensitive to the tie (count-rule "
                 f"replay of {which} differs)")
    return pair


def analyse(path):
    """The log's entries (one per leg: one, or two for both directions in
    one launch) and, for two, the launch's pair (pair_of)."""
    (header, rows, probe, summaries, stop, loop, twist_keys,
     temperature) = read_log(path)
    col = {name: i for i, name in enumerate(header)}
    joint = int(probe["joint"])
    sign = int(probe["sign"])
    step = float(probe["step_nm"])
    window = float(probe["still_window_s"])
    ceiling = float(probe["ceiling_nm"])
    requested = float(probe.get("ceiling_requested_nm", probe["ceiling_nm"]))
    legs = len(summaries)
    t = [float(r[col["t"]]) for r in rows]
    # every arm joint's positions (the other joints' distances), the probed
    # joint's among them
    qs = [[float(r[col[f"q{j}"]]) for r in rows]
          for j in range(len(ARM_JOINTS))]
    q = qs[joint]
    gravity = [float(r[col["probe_gravity"]]) for r in rows]
    bias = [float(r[col["probe_bias"]]) for r in rows]
    goal = [int(r[col[f"goal_cnt{joint}"]]) for r in rows]
    present = [int(r[col[f"present_cnt{joint}"]]) for r in rows]
    states = [int(r[col["probe_state"]]) for r in rows]
    levels = [int(r[col["probe_level"]]) for r in rows]
    compare = probe.get("compare")
    sustain = float(probe["onset_sustain_s"])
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
        # The shift per level, from the leg's staircase rows; for a log
        # from before compare=counts, the count rule replayed on them.
        stair = staircase_of(leg_rows[i], states, levels) if stilled else []
        shift, half = shift_of(t, q, stair, q_still[joint], leg_sign, step,
                               ceiling, sustain)
        replay = None
        if compare is None and half is not None:
            replay = replay_of(t, stair, half, int(probe["onset_counts"]),
                               sustain, step, ceiling)
            replay["logged_level"] = (round(detected / step)
                                      if state == "onset" else None)
            replay["differs"] = replay["level"] != replay["logged_level"]
        # The still band, the detection's first and confirming samples, the
        # rest before the staircase and the other joints' distances, for a
        # leg whose staircase began. The other joints were judged on the
        # row that ended the staircase too: it is added when it is not a
        # staircase row (an other_moved end).
        band = rest = detection_shift = others = None
        after = None
        if stair:
            k_ramp = stair[0][0]
            band = still_band_of(t, q, k_ramp, t_ramp, window, q_still[joint],
                                 int(probe["onset_counts"]))
            k_first = leg_rows[2][0] if i == 2 else 0
            rest = rest_of(t, q, k_ramp, k_first, int(probe["still_counts"]))
            rest["first_row_of"] = "leg 2" if i == 2 else "log"
            if k_end is not None and k_end > stair[-1][0]:
                after = k_end
            judged = ([k for k, _, _ in stair]
                      + ([after] if after is not None else []))
            others = {
                ARM_JOINTS[j].replace("-", "_").replace(" ", "_"): counts_of(
                    max(abs(qs[j][k] - q_still[j]) for k in judged)
                    / COUNT_RAD)
                for j in range(len(ARM_JOINTS)) if j != joint}
            if state == "onset" and k_end is not None:
                # the shift along the bias at the sustained displacement's
                # first sample and at the one that confirmed it
                k_onset = row_near(t, judged, float(s["t_onset"]))
                began, confirmed = (
                    None if k is None else counts_of(
                        leg_sign * (q[k] - q_still[joint]) / COUNT_RAD)
                    for k in (k_onset, k_end))
                detection_shift = {"t_onset": float(s["t_onset"]),
                                   "began_counts": began,
                                   "t_confirmed": t[k_end],
                                   "confirmed_counts": confirmed}
        twist = None
        if twist_keys is not None:
            twist = twist_of(twist_keys, s, int(probe["other_counts"]),
                             q_still, stair, half, after, t, sustain, gravity,
                             present, goal, qs)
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
            "compare": compare,
            "shift": shift,
            "replay": replay,
            "still_band": band,
            "detection_shift": detection_shift,
            "rest": rest,
            "other_joints_counts": others,
            "twist": twist,
            "servo_temperature": temperature_of(temperature, joint,
                                                twist_keys),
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
    return entries, (tie_of(pair_of(path, entries), entries) if legs == 2
                     else None)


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


def logged_words(r):
    """The leg's logged result in a few words, beside its shift."""
    if r["outcome"] == "onset":
        return f"detected at {r['detected_nm']:.3f} Nm"
    if r["outcome"] == "ceiling":
        return f"none detected through {r['undetected_nm']:.3f} Nm"
    if r["outcome"] == "inconclusive":
        return "INCONCLUSIVE at the ceiling"
    return f"{r['outcome']}, no result"


def paragraph(text, indent="    "):
    """An added paragraph under an entry, within WIDTH columns."""
    return textwrap.wrap(text, WIDTH, initial_indent=indent,
                         subsequent_indent=indent + "  ")


def replay_text(r):
    """The count-rule replay beside the logged result, when it differs."""
    rp = r["replay"]
    rule = (f"count-rule replay (this log has no compare=counts): in the same "
            f"rows, {r['detection_counts'] - 0.5:g} counts or more along the "
            f"bias (tie included) for {1e3 * r['detection_sustain_s']:g} ms ")
    logged = (f"; logged: {logged_words(r)}. The logged result is what the "
              "run did: it compared in floating-point radians then.")
    if rp["level"] is None:
        return paragraph(rule + "is never met" + logged + " The replay "
                         "does not replace it in any pair.")
    return paragraph(
        rule + f"is first met in level {rp['level']} "
        f"({rp['detected_nm']:.3f} Nm)" + logged + " The replay is the "
        "first level that qualifies under the count rule in the same rows. "
        "The bias would have been removed there, so the rows after it are "
        "not what a count-rule run would have recorded, and the replayed "
        "level must not replace the logged one in any pair.")


def shift_lines(r):
    """The leg's shift per level (and, for a log from before
    compare=counts, the replay when it differs): nothing when the
    staircase never began."""
    s = r["shift"]
    if s is None:
        return []
    if not s["on_grid"]:
        return paragraph(
            f"per-level shift: not shown: {s['off_grid_rows']} of the "
            f"staircase's {s['rows']} rows lie more than "
            f"{GRID_TOL_COUNTS:g} count from a half count of the still "
            f"position (up to {s['largest_off_counts']:.3f} count); the "
            "positions are not on the encoder's grid, so there is no "
            "per-level table" + ("" if r["compare"] == "counts"
                                 else " and no count-rule replay"), "  ")
    ms = f"{1e3 * r['detection_sustain_s']:g} ms"
    lines = ["  per-level shift, in counts along the bias from the still "
             "position (the detector's reference):"]
    first = s["first_sustained_level"]
    levels = s["levels"]
    if first is None:
        lines.append(f"    1 count or more never sustained ({ms}); logged: "
                      f"{logged_words(r)}")
    else:
        x = next(v for v in levels if v["level"] == first)
        lines.append(f"    1 count or more first sustained ({ms}) in level "
                     f"{first} ({x['bias_nm']:.3f} Nm); logged: "
                     f"{logged_words(r)}")
    if r["replay"] is not None and r["replay"]["differs"]:
        lines += replay_text(r)
    if first is None:
        largest = s["largest_sustained_counts"]
        lines.append("    largest sustained shift over the staircase: "
                     + (f"{largest:+.1f} counts" if largest is not None
                        else f"none (no level spans {ms})"))
        return lines
    lines.append(f"    level  bias [Nm]  rows   mean  sustained {ms}  "
                 "longest at 1 count or more [ms]")
    for x in levels:
        if x["level"] < first - 2:
            continue
        sustained = ("-" if x["sustained_counts"] is None
                     else f"{x['sustained_counts']:+.1f}")
        longest = ("-" if x["longest_at_one_count_ms"] is None
                   else f"{x['longest_at_one_count_ms']:.1f}")
        lines.append(f"    {x['level']:5d}  {x['bias_nm']:9.3f}  "
                     f"{x['rows']:4d}  {x['mean_counts']:+5.2f}  "
                     f"{sustained:>{len('sustained ' + ms)}}  "
                     f"{longest:>31}")
    return lines


def counts_text(v, signed=False):
    """A figure in counts: one decimal on the half-count grid, two off it."""
    sign = "+" if signed else ""
    return (f"{v:{sign}.1f}" if (2.0 * v).is_integer()
            else f"{v:{sign}.2f}")


def still_lines(r):
    """The still band, the detection's first and confirming samples and the
    rest before the staircase: nothing when the staircase never began."""
    b, d, rest = r["still_band"], r["detection_shift"], r["rest"]
    if b is None:
        return []
    window = (f"{b['window_s']:g} s window"
              + (", the log begins inside it" if b["partial"] else ""))
    if not b["on_grid"]:
        lines = paragraph(f"still band ({window}): its {b['rows']} rows are "
                          f"not on whole counts (within {GRID_TOL_COUNTS:g} "
                          "count), so no width is given", "  ")
    else:
        w = b["width_counts"]
        text = (f"still band {w} count{'' if w == 1 else 's'} wide "
                f"({window}): a {b['still_on']}-count still position, "
                f"threshold {b['threshold_counts']:g} counts from it")
        if r["compare"] is None and b["still_on"] == "half":
            text += (" (this log compared in radians, where a sample exactly "
                     "there fell on either side)")
        if b["middle_counts"] != 0.0:
            text += (f"; the band's middle is {b['middle_counts']:+.1f} counts "
                     "from the logged still position")
        lines = paragraph(text, "  ")
    if d is not None:
        began = ("its first sample (t_onset) is not among the rows"
                 if d["began_counts"] is None else
                 f"began at {counts_text(d['began_counts'], True)} counts")
        lines.append(f"  detection: {began}, confirmed at "
                     f"{counts_text(d['confirmed_counts'], True)} counts "
                     "(along the bias from the still position)")
    where = "the log" if rest["first_row_of"] == "log" else "leg 2"
    held = (f"for at least {rest['seconds']:.2f} s: {where} begins there"
            if rest["at_least"]
            else f"for {rest['seconds']:.2f} s (since t={rest['since_t']:.3f} "
                 "s)")
    lines.append(f"  rest before the staircase: the elbow within "
                 f"{rest['band_counts']} counts {held}")
    return lines


def block_cells(x):
    """One row of the twist's before/after block, as printed: "-" for a
    figure the rows do not give."""
    def cell(v, f, scale=1.0):
        return "-" if v is None else format(scale * v, f)

    return (str(x["rows"]), cell(x["mean_counts"], "+.2f"),
            cell(x["sustained_counts"], "+.1f"),
            cell(x["gravity_mean_nm"], ".4f"),
            cell(x["gravity_range_nm"], ".2f", 1e3),
            cell(x["present_minus_goal_cnt"], "g"),
            ("-" if x["twist_largest_counts"] is None
             else counts_text(x["twist_largest_counts"])))


def twist_lines(r):
    """The upper-arm twist's limit (a log with the twist keys, a leg whose
    staircase began) and the other joints' largest distances (every leg
    whose staircase began)."""
    lines = []
    tw, others = r["twist"], r["other_joints_counts"]
    if tw is not None and r["still_band"] is not None:
        name = ARM_JOINTS[tw["joint"]]
        where = ("" if tw["still_deg"] is None else
                 f"its still position {tw['still_deg']:+.2f} deg, "
                 + ("within" if tw["within_range"] else "not within")
                 + f" {tw['range_deg']:g} deg of zero")
        if tw["limit_counts"] == 0:
            lines.append(f"  {name} limit: none recorded "
                         "(twist_limit_counts=0)")
        elif tw["limit_counts"] > tw["other_counts"]:
            lines += paragraph(f"{name} limit: {tw['limit_counts']} counts "
                               f"({where})", "  ")
        else:
            lines += paragraph(f"{name} limit: {tw['limit_counts']} counts, as "
                               f"the other joints ({where})", "  ")
        old = tw["other_counts"]
        unrecorded = tw["unrecorded_crossing"]
        if (tw["limit_counts"] > old and tw["old_limit_t"] is None
                and unrecorded is not None):
            # The record says no crossing, the rows say otherwise: never
            # "never" from the key alone.
            lines += paragraph(
                f"the log records no crossing of the earlier limit of {old} "
                "counts (old_limit_t=-1) although its rows show the twist up "
                f"to {counts_text(unrecorded['twist_largest_counts'])} counts "
                f"from its still position (the first row more than "
                f"{old + 0.5:g} counts from it at "
                f"t={unrecorded['t_first']:.3f} s): the log's record and its "
                "rows disagree; a log written before the fix of 2026-12-03 "
                "does this when the twist jumped beyond both limits in one "
                "sample")
        elif tw["limit_counts"] > old and tw["old_limit_t"] is None:
            lines += paragraph(f"the earlier limit of {old} counts would not "
                               "have ended the staircase (the twist never "
                               f"more than {old + 0.5:g} counts from its still "
                               "position)")
        elif tw["old_limit_t"] is not None:
            text = (f"the earlier limit of {old} counts would have ended the "
                    f"staircase in level {tw['old_limit_level']} at "
                    f"t={tw['old_limit_t']:.3f} s")
            if tw["same_sample"]:
                # A jump beyond both limits at once: that sample ended the
                # staircase (other_moved), and it is no staircase row.
                text += (f"; the same sample was also beyond the limit of "
                         f"{tw['limit_counts']} counts and ended the "
                         "staircase")
            if tw["from"]["rows"] == 0:
                # The row that ended the staircase is no staircase row
                # unless the probe judged the elbow on it (staircase_of).
                text += (" (from it on, no staircase row: the twist's "
                         "distance is that sample's)"
                         if tw["from"]["twist_largest_counts"] is not None
                         else " (from it on, no staircase row)")
            lines += paragraph(text + ":")
            ms = f"sustained {1e3 * r['detection_sustain_s']:g} ms"
            heads = ("rows", "elbow mean", ms, "gravity [Nm]", "range [mNm]",
                     "present-goal", "twist")
            lines.append(f"    {'':10}  " + "  ".join(heads))
            for what, x in (("before", tw["before"]),
                            ("from it on", tw["from"])):
                lines.append(f"    {what:10}  " + "  ".join(
                    f"{cell:>{len(head)}}"
                    for cell, head in zip(block_cells(x), heads)))
            lines += paragraph(
                "(the elbow's shift along the bias and the twist's distance "
                "in counts from their still positions; present-goal: the "
                "elbow's median current counts; observations of the encoder "
                "and the model, not a friction value or a gravity error)")
    if others is not None:
        lines += paragraph(
            "other joints' largest distance from their still positions in "
            "the staircase [counts]: " + ", ".join(
                f"{label(name)} {counts_text(v)}"
                for name, v in others.items()), "  ")
    return lines


def temperature_lines(r):
    """The servo temperatures, once per log (its first entry): nothing for
    an older log without the line."""
    st = r["servo_temperature"]
    if st is None or r["leg"] != 1:
        return []
    if not st["recorded"]:
        return ["  servo temperature: not recorded"]

    def span(x):
        return "n/a" if x is None else f"{x[0]:g}..{x[1]:g}"

    return paragraph(f"servo temperature [C]: elbow {st['probed_start_c']:g} "
                     f"before the run, {st['probed_end_c']:g} after it; "
                     f"all joints {span(st['all_start_c'])} before, "
                     f"{span(st['all_end_c'])} after", "  ")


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
        lines += still_lines(r)
        lines.append("  elbow current counts (median): "
                     + currents_text(r["held"], "last level with none "
                                     "detected") + "; "
                     + currents_text(r["detected_level"], "detection level"))
        lines += shift_lines(r)
        lines += twist_lines(r)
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
        lines += temperature_lines(r)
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
            if p["tie_line"] is not None:
                lines.append(f"    {p['tie_line']}")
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
        # A combined level whose count-rule replay differs carries that
        # beside it: the combined figures below use the logged level.
        tie = ("; count-rule replay differs: sensitive to the tie"
               if r["replay"] is not None and r["replay"]["differs"] else "")
        lines.append(f"  included: {r['log']} ({r['direction']}, detected at "
                     f"{r['detected_nm']:.3f} Nm; {gravity}{tie}){mark}")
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
        if any(r["replay"] is not None and r["replay"]["differs"]
               for r in included):
            lines.append("    these figures are sensitive to the tie (a "
                         "combined run's count-rule replay differs): do not "
                         "read them as a pair")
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
