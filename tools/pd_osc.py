#!/usr/bin/env python3
"""Second by second trace of the PD joint in an x7_pd log: does it keep
swinging, and does its feedback keep running into its cap?

The motion stop of x7_pd measures a joint's net displacement over 50 ms,
so a joint that reverses within that window passes under it. This tool
looks at what the stop cannot see: from the release marker on, the swing
of the joint's error, the number of its reversals and the number of rows
whose feedback torque was capped. It is the check between two powered
runs of a sitting.

THE TABLE (for the reader). The run is cut at its own records into
spans, each cut into windows of one second from the span's first row (a
last piece of 0.5 s or more is shown with its length; a shorter one is
left out of the table, not out of the flags):

  hold   released  the marker .. the last row
  step   released  the marker .. the row before the step row
         step      the step row .. the last row
  track  waiting, home, rest, motion, after, held: the rows'
         pd_track_state, as pd_phases.py

A refused step, a step that was not taken and a track that was never set
give the one span of a hold.

Per window: the reference at its last row [deg], the error's swing (peak
to peak) [encoder counts], the error's mean [deg], the reversals (the
error turns back by REVERSAL_COUNTS or more), the largest feedback
torque [Nm], the feedback torque's ripple (its RMS about the window's
own mean: a constant holding torque reads zero) [Nm], and the capped
rows (pd_clamped).

THE FLAGS are judged on the rows themselves, in stretches, and within a
stretch on ROLLING windows of one second, so that a burst across a table
boundary counts whole and no row of a stretch is left out. The capped
rows are counted in the window starting at EVERY row of the stretch: the
largest count is that of any one second. The reversals and the mean
error are taken in windows SAMPLED every ROLL_STEP_S, with a last one
flush with the stretch's end: a count that needs one particular second
can come out lower by what 0.1 s holds. No window reaches outside its
stretch:

  quiet   nothing is asked of the joint and nobody is expected at the
          arm:
            hold   from 2 s after the marker to 12 s after it (the
                   operator takes hold of the arm again after 15 s)
            step   from 2 s after the marker to the step row; from 2 s
                   after the step row to the last row
            track  waiting from 2 s after the marker; after from 1 s
                   after the motion's end to its last row; and a dwell
                   (below) from the motion's first row to 1 s after its
                   end
  step    the 2 s from the step row
  moving  a track's home, rest and motion and the first second after
          the motion (a dwell: its home and rest alone)

A DWELL is a track whose motion asks nothing of the joint: pd_dq_ref (of
every arm joint, in a log of x7_pd --joint all) is 0 as logged on every
row of the motion. Its motion is then a quiet stretch, named dwell, and
is judged as rest: a swing there raises swinging-at-rest at two reversals
in a sampled second, where a moving stretch asks for twelve (the
reviewer's finding on the all-joint sheet, 2026-12-10: a joint could
swing through the dwell, settle before the motion's end and raise
nothing).

Flags, each a reason to stop and look before the next powered run (they
are fixed before the runs; a flag is not a verdict on the controller):

  capped-at-rest   a capped row in a quiet stretch
  swinging-at-rest REST_REVERSALS or more reversals within a sampled
                   second of a quiet stretch
  off-reference    the mean error over a sampled second of a quiet
                   stretch beyond OFF_REFERENCE_DEG
  rings            RING_REVERSALS or more reversals within a sampled
                   second of the step stretch, or TRACK_RING_REVERSALS
                   or more within one of the moving stretch (a joint with
                   friction moves in catches there: the elbow's accepted
                   track runs of 2026-12-04 show up to 6 a second, which
                   is why the count asked there is twice that; a slower
                   swing while the track moves is left to at-the-cap, to
                   the quiet stretch after the motion and to the reader
                   of the table)
  at-the-cap       more than STEP_CAPPED_ROWS capped rows within any one
                   second of the step stretch, or more than
                   TRACK_CAPPED_ROWS within any one of the moving stretch
  near-the-stop    the program's largest 50 ms speed of an arm joint at
                   SPEED_FRACTION of the stop's limit or more
  passive-travel   an arm joint other than the PD joint more than
                   PASSIVE_TRAVEL_DEG from its reading on the marker's
                   row, on any row from the marker to the log's last
                   (the row that tripped a motion stop included): the
                   joint, the direction, the largest displacement, and
                   the time and the span of the first row beyond it. A
                   reporting threshold: it does not say that less is
                   safe in a given posture
  motion-stop      the motion stop ended the run
  step-missing     a step run without a step row (refused, not taken, or
                   ended before the step's time)
  track-incomplete a track run that did not follow its motion to the end
                   (refused, NOT ARRIVED, TRACK LOST, ended early, or
                   ended on a bad sample: track_summary bad_sample)
  no-quiet-window  not enough rows to judge the rest by: a taken step
                   without a full second of quiet stretch AFTER it, a
                   completed track without one AFTER its motion, any
                   other run without one at all. A quiet second before
                   the motion says nothing about how the motion ended.

A quiet stretch shorter than a second is still read for the first three
flags; it does not count as the evidence no-quiet-window asks for.

The log does not record contact: a hand on the arm in a quiet stretch
raises the same flags as the controller would.

EVERY ARM JOINT. A log of x7_pd --joint all (run_mode arm-pd: the "# pd:"
line's joints=0-6 in place of joint, a hold or a track) is cut into the
same spans and stretches, and each arm joint is traced on its own: one
block per joint, named by its --joint name and number ("pan (joint 0)",
with its cap_nm from its "# pd_joint:" line), with the table and the
stretches as above, read from its own columns (q<j>, pd_q_ref<j>,
pd_tau<j>, and for the capped rows bit 0 of pd_flags<j>). The five flags
judged on a joint's stretches (capped-at-rest, swinging-at-rest,
off-reference, rings, at-the-cap) name every joint that raised them, on
one line per flag; the others are the run's, raised once. Every arm joint
is a PD joint there, so passive-travel has no joint to watch (the gripper
is not an arm joint). The JSON has the joints' traces as a list, joints,
in place of the single joint's joint, cap_nm, stretches and windows.

usage: pd_osc.py LOG.csv [--json]
exit: 0 no flag, 1 a flag, 2 usage or not an x7_pd log, 3 no release
marker (the PD never engaged: nothing to trace)
"""

import bisect
import csv
import json
import math
import sys

USAGE = "usage: pd_osc.py LOG.csv [--json]"
LSB = 2.0 * math.pi / 4096.0  # one encoder count [rad]
WINDOW_S = 1.0
ROLL_STEP_S = 0.1         # reversals and mean error: a window this often
MIN_PIECE_S = 0.5
REVERSAL_COUNTS = 3       # a reversal: the error turns back this far
REST_REVERSALS = 2        # swinging-at-rest: this many in a quiet window
RING_REVERSALS = 6        # rings: this many in a second after the step
TRACK_RING_REVERSALS = 12  # rings: this many in a window while it moves
OFF_REFERENCE_DEG = 2.0   # off-reference: a quiet window's mean error
STEP_CAPPED_ROWS = 200    # at-the-cap: a second after the step
TRACK_CAPPED_ROWS = 500   # at-the-cap: a window while the track moves
SPEED_FRACTION = 0.8      # near-the-stop: of the stop's speed limit
PASSIVE_TRAVEL_DEG = 30.0  # passive-travel: from the marker's reading
ARM_JOINTS = 7            # canonical 0..6; 7 is the gripper
HOLD_QUIET_FROM_S = 2.0   # after the marker
HOLD_QUIET_TO_S = 12.0    # after the marker (a hold ends hands-on)
STEP_QUIET_FROM_S = 2.0   # after the step row (the step stretch before)
TRACK_QUIET_FROM_S = 1.0  # after the motion's end (moving until then)
TRACK_PHASES = ("waiting", "waiting", "home", "rest", "motion", "after",
                "held", "held")
MOVING_PHASES = ("home", "rest", "motion")
TIME_SLACK_S = 1e-6
# The flags judged on one PD joint's stretches, in their order; the rest
# are the run's.
STRETCH_FLAGS = ("capped-at-rest", "swinging-at-rest", "off-reference",
                 "rings", "at-the-cap")
# x7_pd --joint's names, canonical arm joints 0..6; x7_pd --joint all puts
# every one of them under the PD, its PD cap as bit 0 of pd_flags<j>.
JOINT_NAMES = ("pan", "tilt", "twist", "elbow", "forearm", "flex", "wrist")
CAP_BIT = 1


def key_values(line):
    out = {}
    for token in line.split():
        if "=" in token:
            k, v = token.split("=", 1)
            out[k] = v
    return out


def read_log(path):
    """The header's records by name (the last of a name wins, the pd and
    track summaries apart), every "# pd_joint:" record in the log's order
    (x7_pd --joint all's, one per arm joint) and the rows as dicts."""
    records = {}
    joint_records = []
    lines = []
    with open(path, newline="") as f:
        for line in f:
            if line.startswith("#"):
                name, _, rest = line[1:].partition(":")
                records[name.strip()] = rest.strip()
                if name.strip() == "pd_joint":
                    joint_records.append(rest.strip())
            else:
                lines.append(line)
    rows = list(csv.DictReader(lines))
    return records, joint_records, rows


def joint_label(joint):
    """An arm joint by its --joint name and number: "pan (joint 0)"."""
    return f"{JOINT_NAMES[joint]} (joint {joint})"


def reversals(e, h):
    """The number of times e turns back by h or more."""
    n = 0
    lo = hi = ext = e[0]
    d = 0
    for v in e[1:]:
        if d == 0:
            lo = min(lo, v)
            hi = max(hi, v)
            if v - lo >= h:
                d, ext = 1, v
            elif hi - v >= h:
                d, ext = -1, v
        elif d == 1:
            if v > ext:
                ext = v
            elif ext - v >= h:
                n, d, ext = n + 1, -1, v
        else:
            if v < ext:
                ext = v
            elif v - ext >= h:
                n, d, ext = n + 1, 1, v
    return n


def spans_of(kind, t, ref, state, i0):
    """[(name, first row, one past the last row)] from the marker on, and
    the step row (or None)."""
    n = len(t)
    if kind == "track" and state is not None:
        out = []
        i = i0
        while i < n:
            name = TRACK_PHASES[state[i]]
            j = i
            while j < n and TRACK_PHASES[state[j]] == name:
                j += 1
            out.append((name, i, j))
            i = j
        return out, None
    if kind == "step" and i0 + 1 < n:
        anchor = ref[i0 + 1]
        for i in range(i0 + 2, n):
            if abs(ref[i] - anchor) > 1e-9:
                return [("released", i0, i), ("step", i, n)], i
    return [("released", i0, n)], None


def row_at(t, x):
    """The first row at or after time x."""
    return bisect.bisect_left(t, x - TIME_SLACK_S)


def is_dwell(spans, dq_refs):
    """Whether a track's motion is a dwell: it has motion rows and every
    reference rate given (one list per PD joint) is 0 as logged on all of
    them."""
    rows = [i for name, a, b in spans if name == "motion"
            for i in range(a, b)]
    return bool(rows) and all(dq[i] == 0.0 for dq in dq_refs for i in rows)


def stretches_of(kind, track_set, t, spans, step_row, i0, dwell=False):
    """[(class, span name, first row, one past the last row)]: the rows
    the flags are judged on (classes quiet, step and moving). dwell: the
    track's motion asks nothing of the joint (is_dwell) and is a quiet
    stretch, to the end of the first second after it."""
    n = len(t)
    t_rel = t[i0]
    quiet_from = row_at(t, t_rel + HOLD_QUIET_FROM_S)
    out = []
    if kind == "track" and track_set:
        by_name = {}
        for name, a, b in spans:
            lo, hi = by_name.get(name, (a, b))
            by_name[name] = (min(lo, a), max(hi, b))
        if "waiting" in by_name:
            out.append(("quiet", "waiting", quiet_from,
                        by_name["waiting"][1]))
        dwell = dwell and "motion" in by_name
        moving = [by_name[m] for m in MOVING_PHASES if m in by_name
                  and not (dwell and m == "motion")]
        after = by_name.get("after")
        settled = None
        if after:
            settled = min(row_at(t, t[after[0]] + TRACK_QUIET_FROM_S),
                          after[1])
        if moving:
            out.append(("moving", "moving", min(a for a, _ in moving),
                        settled if settled is not None and not dwell
                        else max(b for _, b in moving)))
        if dwell:
            out.append(("quiet", "dwell", by_name["motion"][0],
                        settled if settled is not None
                        else by_name["motion"][1]))
        if after:
            out.append(("quiet", "after", settled, after[1]))
    elif step_row is not None:
        settled = min(row_at(t, t[step_row] + STEP_QUIET_FROM_S), n)
        out += [("quiet", "released", quiet_from, step_row),
                ("step", "step", step_row, settled),
                ("quiet", "step", settled, n)]
    elif kind == "hold":
        out.append(("quiet", "released", quiet_from,
                    min(row_at(t, t_rel + HOLD_QUIET_TO_S), n)))
    else:
        out.append(("quiet", "released", quiet_from, n))
    return [(c, name, a, b) for c, name, a, b in out if b > a]


def rolling(t, a, b):
    """Row ranges of the sampled one-second windows through rows a..b:
    one every ROLL_STEP_S and a last one flush with the end, none
    reaching before row a; the rows themselves when they span less than
    a second."""
    if t[b - 1] - t[a] < WINDOW_S - 0.002:
        return [(a, b)]
    out = []
    # the last window ends on the last row: it starts on the first row
    # less than a second before it, and never before the stretch
    last = max(a, bisect.bisect_right(
        t, t[b - 1] - WINDOW_S + TIME_SLACK_S, a, b))
    start = t[a]
    while True:
        i = row_at(t, start)
        if i >= last:
            break
        out.append((i, row_at(t, start + WINDOW_S)))
        start += ROLL_STEP_S
    out.append((last, b))
    return out


def judge(t, e, cap, c, name, a, b):
    """What the flags need of one stretch: the worst window of each
    kind, with the time it starts at. The capped rows in the window from
    every row (any one second); the reversals and the mean error in the
    sampled windows."""
    worst = {"reversals": (0, t[a]), "capped_rows": (0, t[a]),
             "mean_error_deg": (0.0, t[a])}
    for i, j in rolling(t, a, b):
        rev = reversals(e[i:j], REVERSAL_COUNTS)
        mean = math.degrees(sum(e[i:j]) / (j - i) * LSB)
        if rev > worst["reversals"][0]:
            worst["reversals"] = (rev, t[i])
        if abs(mean) > abs(worst["mean_error_deg"][0]):
            worst["mean_error_deg"] = (mean, t[i])
    j = a
    inside = 0  # capped rows in rows i..j, j the window's end
    for i in range(a, b):
        while j < b and t[j] < t[i] + WINDOW_S - TIME_SLACK_S:
            inside += cap[j]
            j += 1
        if inside > worst["capped_rows"][0]:
            worst["capped_rows"] = (inside, t[i])
        inside -= cap[i]
    length = t[b - 1] - t[a]
    return {"class": c, "span": name, "from_t": t[a], "to_t": t[b - 1],
            "first_row": a, "end_row": b,
            "full_second": length >= WINDOW_S - 0.002,
            "capped_rows_total": sum(cap[a:b]), **worst}


def analyse(path):
    records, joint_records, rows = read_log(path)
    if "pd" not in records or not rows:
        raise ValueError("not an x7_pd log with rows")
    pd = key_values(records["pd"])
    if "joints" in pd:
        return analyse_arm(path, records, joint_records, rows, pd)
    joint = int(pd["joint"])
    kind = pd.get("motion", "hold")
    need = ["t", "released", f"q{joint}", "pd_q_ref", "pd_tau", "pd_clamped"]
    missing = [c for c in need if c not in rows[0]]
    if missing:
        raise ValueError("columns missing: " + ", ".join(missing))
    t = [float(r["t"]) for r in rows]
    rel = [int(float(r["released"])) for r in rows]
    q = [float(r[f"q{joint}"]) for r in rows]
    ref = [float(r["pd_q_ref"]) for r in rows]
    tau = [float(r["pd_tau"]) for r in rows]
    cap = [int(float(r["pd_clamped"])) for r in rows]
    state = None
    if "pd_track_state" in rows[0]:
        state = [int(float(r["pd_track_state"])) for r in rows]
    result = {"log": path, "joint": joint, "motion": kind, "rows": len(t),
              "cap_nm": float(pd["cap_nm"]) if "cap_nm" in pd else None}
    if 1 not in rel:
        result["released"] = False
        return result
    i0 = rel.index(1)
    t_rel = t[i0]
    track = key_values(records.get("track_summary", ""))
    track_set = kind == "track" and track.get("set") == "1"
    spans, step_row = spans_of(kind if kind != "track" or track_set
                               else "hold", t, ref, state, i0)
    result.update(released=True, release_t=t_rel, end_t=t[-1],
                  step_t=t[step_row] if step_row is not None else None)

    dwell = (track_set and "pd_dq_ref" in rows[0]
             and is_dwell(spans, [[float(r["pd_dq_ref"]) for r in rows]]))
    stretches, windows = trace(
        t, q, ref, tau, cap, spans,
        stretches_of(kind, track_set, t, spans, step_row, i0, dwell), t_rel)
    result["stretches"] = stretches
    result["windows"] = windows
    result["passive_travel"] = passive_of(rows, t, i0, spans, (joint,))
    run_records(result, records, track)
    result["flags"] = flags_of(result, kind, track_set, step_row)
    return result


def trace(t, q, ref, tau, cap, spans, stretch_list, t_rel):
    """One PD joint's trace from its reading q, reference ref, feedback
    torque tau and capped rows cap: its stretches judged for the flags
    (stretch_list: stretches_of's) and the table's windows over the
    spans."""
    e_all = [(q[k] - ref[k]) / LSB for k in range(len(t))]
    stretches = [judge(t, e_all, cap, *s) for s in stretch_list]

    windows = []
    for name, a, b in spans:
        start = t[a]
        i = a
        while i < b:
            j = i
            w0 = t[i]
            while j < b and t[j] < w0 + WINDOW_S - TIME_SLACK_S:
                j += 1
            length = (t[j] if j < len(t) else t[-1]) - w0
            full = j < b or length >= WINDOW_S - 0.002
            if not full and length < MIN_PIECE_S:
                break
            e = e_all[i:j]
            mean_tau = sum(tau[i:j]) / (j - i)
            w = {"span": name, "from_marker_s": w0 - t_rel,
                 "from_span_s": w0 - start, "length_s": length,
                 "full": full,
                 "ref_deg": math.degrees(ref[j - 1]),
                 "swing_counts": max(e) - min(e),
                 "mean_error_deg": math.degrees(sum(e) / len(e) * LSB),
                 "reversals": reversals(e, REVERSAL_COUNTS),
                 "tau_max_nm": max(abs(x) for x in tau[i:j]),
                 "tau_ripple_rms_nm": math.sqrt(
                     sum((x - mean_tau) ** 2 for x in tau[i:j]) / (j - i)),
                 "capped_rows": sum(cap[i:j])}
            # the table's mark: a full window inside a quiet stretch
            w["quiet"] = full and any(
                s["class"] == "quiet" and s["first_row"] <= i
                and j <= s["end_row"] for s in stretches)
            windows.append(w)
            i = j
    return stretches, windows


def passive_of(rows, t, i0, spans, pd_joints):
    """The travel of the arm joints other than the PD joints (pd_joints)
    from their reading on the marker's row."""
    passive = []
    for j in range(ARM_JOINTS):
        column = f"q{j}"
        if j in pd_joints or column not in rows[0]:
            continue
        q0 = float(rows[i0][column])
        largest, largest_row, first = 0.0, i0, None
        for k in range(i0, len(rows)):
            d = math.degrees(float(rows[k][column]) - q0)
            if abs(d) > abs(largest):
                largest, largest_row = d, k
            if first is None and abs(d) > PASSIVE_TRAVEL_DEG:
                first = k
        entry = {"joint": j, "largest_deg": largest,
                 "largest_t": t[largest_row], "first_beyond_t": None,
                 "first_beyond_span": None}
        if first is not None:
            entry["first_beyond_t"] = t[first]
            entry["first_beyond_span"] = next(
                (name for name, a, b in spans if a <= first < b), None)
        passive.append(entry)
    return passive


def run_records(result, records, track):
    """The run's own records into result: the program's largest speeds
    and the stop's limit, whether the stop ended the run, the track's
    state and its bad sample."""
    stop = key_values(records.get("motion_stop", ""))
    stopped = key_values(records.get("motion_stop_summary", ""))
    speeds = None
    limit = None
    if "max_speed_rad_s" in stopped:
        speeds = [float(x) for x in stopped["max_speed_rad_s"].split(",")]
    if stop.get("speed_rad_s", "none") != "none":
        limit = float(stop["speed_rad_s"])
    result["largest_speed_rad_s"] = speeds
    result["speed_limit_rad_s"] = limit
    result["motion_stop"] = stopped.get("stopped") == "1"
    result["track_state"] = (int(track["state"]) if "state" in track
                             else None)
    result["track_bad_sample"] = track.get("bad_sample", "0") != "0"


def analyse_arm(path, records, joint_records, rows, pd):
    """analyse's account of an x7_pd --joint all log: the run's spans,
    stretches and records as a single joint's, and every arm joint traced
    from its own columns."""
    kind = pd.get("motion", "hold")
    if kind not in ("hold", "track"):
        raise ValueError(f"an x7_pd --joint all log of motion={kind}, not "
                         "a hold or a track")
    need = ["t", "released"] + [
        c for j in range(ARM_JOINTS)
        for c in (f"q{j}", f"pd_q_ref{j}", f"pd_tau{j}", f"pd_flags{j}")]
    missing = [c for c in need if c not in rows[0]]
    if missing:
        raise ValueError("columns missing: " + ", ".join(missing))
    caps = {}
    for line in joint_records:
        x = key_values(line)
        if "joint" in x and "cap_nm" in x:
            caps[int(x["joint"])] = float(x["cap_nm"])
    t = [float(r["t"]) for r in rows]
    rel = [int(float(r["released"])) for r in rows]
    state = None
    if "pd_track_state" in rows[0]:
        state = [int(float(r["pd_track_state"])) for r in rows]
    joints = [{"joint": j, "name": JOINT_NAMES[j], "cap_nm": caps.get(j)}
              for j in range(ARM_JOINTS)]
    result = {"log": path, "joints": joints, "motion": kind,
              "rows": len(t)}
    if 1 not in rel:
        result["released"] = False
        return result
    i0 = rel.index(1)
    t_rel = t[i0]
    track = key_values(records.get("track_summary", ""))
    track_set = kind == "track" and track.get("set") == "1"
    # (the spans need no reference: there is no step run of every joint)
    spans, step_row = spans_of(kind if kind != "track" or track_set
                               else "hold", t, None, state, i0)
    result.update(released=True, release_t=t_rel, end_t=t[-1],
                  step_t=t[step_row] if step_row is not None else None)
    dwell = track_set and is_dwell(
        spans, [[float(r[f"pd_dq_ref{j}"]) for r in rows]
                for j in range(ARM_JOINTS)])
    stretch_list = stretches_of(kind, track_set, t, spans, step_row, i0,
                                dwell)
    for x in joints:
        j = x["joint"]
        x["stretches"], x["windows"] = trace(
            t, [float(r[f"q{j}"]) for r in rows],
            [float(r[f"pd_q_ref{j}"]) for r in rows],
            [float(r[f"pd_tau{j}"]) for r in rows],
            [int(float(r[f"pd_flags{j}"])) & CAP_BIT for r in rows],
            spans, stretch_list, t_rel)
    result["passive_travel"] = passive_of(rows, t, i0, spans,
                                          range(ARM_JOINTS))
    run_records(result, records, track)
    result["flags"] = flags_of(result, kind, track_set, step_row)
    return result


def stretch_flags(stretches):
    """{flag: what raised it} of the flags judged on one PD joint's
    stretches (STRETCH_FLAGS)."""
    out = {}

    def at(s, key):
        return f"in the second from t={s[key][1]:.2f} s"

    quiet = [s for s in stretches if s["class"] == "quiet"]
    stepped = [s for s in stretches if s["class"] == "step"]
    moving = [s for s in stretches if s["class"] == "moving"]
    hit = [s for s in quiet if s["capped_rows_total"] > 0]
    if hit:
        out["capped-at-rest"] = ", ".join(
            f"{s['span']}: {s['capped_rows_total']} rows" for s in hit)
    hit = [s for s in quiet if s["reversals"][0] >= REST_REVERSALS]
    if hit:
        out["swinging-at-rest"] = ", ".join(
            f"{s['span']}: {s['reversals'][0]} reversals "
            f"{at(s, 'reversals')}" for s in hit)
    hit = [s for s in quiet
           if abs(s["mean_error_deg"][0]) > OFF_REFERENCE_DEG]
    if hit:
        out["off-reference"] = ", ".join(
            f"{s['span']}: {s['mean_error_deg'][0]:+.2f} deg "
            f"{at(s, 'mean_error_deg')}" for s in hit)
    hit = ([s for s in stepped if s["reversals"][0] >= RING_REVERSALS]
           + [s for s in moving
              if s["reversals"][0] >= TRACK_RING_REVERSALS])
    if hit:
        out["rings"] = ", ".join(
            f"{s['span']}: {s['reversals'][0]} reversals "
            f"{at(s, 'reversals')}" for s in hit)
    hit = ([s for s in stepped if s["capped_rows"][0] > STEP_CAPPED_ROWS]
           + [s for s in moving
              if s["capped_rows"][0] > TRACK_CAPPED_ROWS])
    if hit:
        out["at-the-cap"] = ", ".join(
            f"{s['span']}: {s['capped_rows'][0]} rows "
            f"{at(s, 'capped_rows')}" for s in hit)
    return out


def flags_of(r, kind, track_set, step_row):
    """[(flag, what raised it)] in a fixed order. Of every arm joint's
    log (joints), a flag judged on the joints' stretches names each joint
    that raised it."""
    if "joints" in r:
        found = [(joint_label(x["joint"]), stretch_flags(x["stretches"]))
                 for x in r["joints"]]
        out = [(flag, "; ".join(f"{who}: {hits[flag]}"
                                for who, hits in found if flag in hits))
               for flag in STRETCH_FLAGS
               if any(flag in hits for _, hits in found)]
        # (the stretches' rows are the run's, the same for every joint)
        quiet = [s for s in r["joints"][0]["stretches"]
                 if s["class"] == "quiet"]
    else:
        hits = stretch_flags(r["stretches"])
        out = [(flag, hits[flag]) for flag in STRETCH_FLAGS if flag in hits]
        quiet = [s for s in r["stretches"] if s["class"] == "quiet"]
    speeds, limit = r["largest_speed_rad_s"], r["speed_limit_rad_s"]
    if speeds and limit:
        fast = [(j, v) for j, v in enumerate(speeds)
                if v >= SPEED_FRACTION * limit - 1e-9]
        if fast:
            out.append(("near-the-stop", ", ".join(
                f"joint {j}: {v:.2f} rad/s of {limit:g}" for j, v in fast)))
    far = [p for p in r["passive_travel"] if p["first_beyond_t"] is not None]
    if far:
        out.append(("passive-travel", ", ".join(
            f"joint {p['joint']}: {p['largest_deg']:+.1f} deg from its "
            f"release reading at t={p['largest_t']:.2f} s, first beyond "
            f"{PASSIVE_TRAVEL_DEG:g} deg at t={p['first_beyond_t']:.2f} s "
            f"({p['first_beyond_t'] - r['release_t']:.2f} s after the "
            "marker"
            + (f", in {p['first_beyond_span']}"
               if p["first_beyond_span"] else "") + ")"
            for p in far)))
    if r["motion_stop"]:
        out.append(("motion-stop", "the motion stop ended the run"))
    if kind == "step" and step_row is None:
        out.append(("step-missing", "no step row"))
    completed = (kind == "track" and track_set and r["track_state"] == 5
                 and not r["track_bad_sample"])
    if kind == "track" and not completed:
        state = r["track_state"]
        out.append(("track-incomplete",
                    "never set" if not track_set
                    else "ended on a bad sample" if state == 5
                    else f"state {state}"))
    evidence = [s for s in quiet if s["full_second"]]
    if step_row is not None or completed:
        what = "step" if step_row is not None else "motion"
        if not any(s["span"] == ("step" if step_row is not None
                                 else "after") for s in evidence):
            out.append(("no-quiet-window",
                        f"no full quiet second after the {what}: the "
                        f"log ends at t={r['end_t']:.2f} s"))
    elif not evidence:
        out.append(("no-quiet-window", "nothing to judge the rest by"))
    return out


def trace_lines(windows, stretches):
    """One PD joint's table and its stretches, in lines."""
    lines = ["span      +s  len s | ref deg | swing cnt | mean err deg "
             "| rev | |tau| max | tau ripple rms | capped | quiet"]
    for w in windows:
        lines.append(
            f"{w['span']:<8} {w['from_span_s']:3.0f}  {w['length_s']:5.2f} "
            f"| {w['ref_deg']:7.2f} | {w['swing_counts']:9.1f} "
            f"| {w['mean_error_deg']:+12.2f} | {w['reversals']:3d} "
            f"| {w['tau_max_nm']:9.3f} | {w['tau_ripple_rms_nm']:14.3f} "
            f"| {w['capped_rows']:6d} | {'yes' if w['quiet'] else ''}")
    lines.append("the flags' stretches: class span from..to [s] | most "
                 "reversals in a sampled second | most capped rows in any "
                 "one second | capped rows in all | largest mean error "
                 "over a sampled second [deg]")
    for st in stretches:
        lines.append(
            f"  {st['class']:<6} {st['span']:<8} {st['from_t']:7.2f}.."
            f"{st['to_t']:7.2f} | {st['reversals'][0]:3d} "
            f"| {st['capped_rows'][0]:4d} | {st['capped_rows_total']:5d} "
            f"| {st['mean_error_deg'][0]:+6.2f}"
            + ("" if st["full_second"] else " | shorter than a second"))
    return lines


def render(r):
    name = r["log"].rsplit("/", 1)[-1]
    arm = "joints" in r
    head = (f"{name}: joints 0-6 (x7_pd --joint all)" if arm
            else f"{name}: joint {r['joint']}") \
        + f", {r['motion']}, {r['rows']} rows"
    if not r["released"]:
        return head + "\nno release marker: the PD never engaged"
    lines = [head + f", release at {r['release_t']:.2f} s, last row at "
             f"{r['end_t']:.2f} s"]
    if r["step_t"] is not None:
        lines.append(f"step row at {r['step_t']:.2f} s "
                     f"({r['step_t'] - r['release_t']:.2f} s after the "
                     "marker)")
    if arm:
        # one block per arm joint: its name, its cap and its trace
        for x in r["joints"]:
            lines.append(joint_label(x["joint"]) + (
                "" if x["cap_nm"] is None else f", cap {x['cap_nm']:g} Nm"))
            lines += trace_lines(x["windows"], x["stretches"])
    else:
        lines += trace_lines(r["windows"], r["stretches"])
    if r["largest_speed_rad_s"]:
        limit = r["speed_limit_rad_s"]
        lines.append(
            "largest 50 ms speed per arm joint (the program's own) [rad/s]: "
            + " ".join(f"{v:.2f}" for v in r["largest_speed_rad_s"])
            + (f" (stop at {limit:g})" if limit else ""))
    else:
        lines.append("largest 50 ms speed: not recorded in this log")
    if r["passive_travel"]:
        lines.append(
            "largest travel of the other arm joints from their reading at "
            "the marker [deg]: "
            + " ".join(f"j{p['joint']} {p['largest_deg']:+.1f}"
                       for p in r["passive_travel"]))
    if r["flags"]:
        lines += [f"FLAG {name}: {what}" for name, what in r["flags"]]
    else:
        lines.append("no flag")
    lines.append("contact is not recorded: a hand on the arm in a quiet "
                 "window raises the same flags")
    return "\n".join(lines)


def main(argv):
    args = [a for a in argv[1:] if a != "--json"]
    if len(args) != 1 or len(argv) - len(args) > 2:
        print(USAGE, file=sys.stderr)
        return 2
    try:
        r = analyse(args[0])
    except (OSError, ValueError, KeyError) as e:
        print(f"pd_osc.py: {args[0]}: {e}", file=sys.stderr)
        return 2
    if "--json" in argv:
        print(json.dumps(r, indent=1))
    else:
        print(render(r))
    if not r["released"]:
        return 3
    return 1 if r["flags"] else 0


if __name__ == "__main__":
    sys.exit(main(sys.argv))
