#!/usr/bin/env python3
"""Second by second trace of the PD joint in an x7_pd log: does it keep
swinging, and does its feedback keep running into its cap?

The motion stop of x7_pd measures a joint's net displacement over 50 ms,
so a joint that reverses within that window passes under it. This tool
looks at what the stop cannot see: per window of one second from the
release marker on, the swing of the joint's error, the number of its
reversals and the number of rows whose feedback torque was capped. It is
the check between two powered runs of a sitting.

The run is cut at its own records into spans, each cut into windows of
one second from the span's first row (a last piece of 0.5 s or more is
shown with its length; a shorter one is left out):

  hold   released  the marker .. the last row
  step   released  the marker .. the row before the step row
         step      the step row .. the last row
  track  waiting, home, rest, motion, after, held: the rows'
         pd_track_state, as pd_phases.py

A refused step, a step that was not taken and a track that was never set
give the one span of a hold.

Per window: the reference at its last row [deg], the error's swing (peak
to peak) [encoder counts], the error's mean [deg], the reversals (the
error turns back by REVERSAL_COUNTS or more), the largest feedback torque
and its RMS about the window's mean [Nm], and the capped rows
(pd_clamped).

QUIET windows are the full windows in which nothing is asked of the joint
and nobody is expected at the arm:

  hold   from 2 s after the marker to 12 s after it (the operator takes
         hold of the arm again after 15 s)
  step   before the step from 2 s after the marker; after it from 2 s
         after the step row
  track  waiting from 2 s after the marker; after from 1 s after the
         motion's end

Flags, each a reason to stop and look before the next powered run (they
are fixed before the runs; a flag is not a verdict on the controller):

  capped-at-rest   a capped row in a quiet window
  swinging-at-rest REST_REVERSALS or more reversals in a quiet window
  off-reference    the mean error of a quiet window beyond OFF_REFERENCE_DEG
  rings            RING_REVERSALS or more reversals in the step's first
                   second, or TRACK_RING_REVERSALS or more in a window of
                   a track's home, rest or motion (a joint with friction
                   moves in catches there: the elbow's accepted track
                   runs of 2026-12-04 show up to 6 a second, which is why
                   the count asked there is twice that; a slower swing
                   while the track moves is left to at-the-cap, to the
                   quiet windows after the motion and to the reader of
                   the table)
  at-the-cap       more than STEP_CAPPED_ROWS capped rows in the step's
                   first second, or more than TRACK_CAPPED_ROWS in a window
                   of a track's home, rest or motion
  near-the-stop    the program's largest 50 ms speed of an arm joint at
                   SPEED_FRACTION of the stop's limit or more
  motion-stop      the motion stop ended the run
  step-missing     a step run without a step row (refused, not taken, or
                   ended before the step's time)
  track-incomplete a track run that did not reach the hold after the
                   motion (refused, NOT ARRIVED, TRACK LOST, ended early)
  no-quiet-window  the run has no quiet window to judge

The log does not record contact: a hand on the arm in a quiet window
raises the same flags as the controller would.

usage: pd_osc.py LOG.csv [--json]
exit: 0 no flag, 1 a flag, 2 usage or not an x7_pd log, 3 no release
marker (the PD never engaged: nothing to trace)
"""

import csv
import json
import math
import sys

USAGE = "usage: pd_osc.py LOG.csv [--json]"
LSB = 2.0 * math.pi / 4096.0  # one encoder count [rad]
WINDOW_S = 1.0
MIN_PIECE_S = 0.5
REVERSAL_COUNTS = 3       # a reversal: the error turns back this far
REST_REVERSALS = 2        # swinging-at-rest: this many in a quiet window
RING_REVERSALS = 6        # rings: this many in the step's first second
TRACK_RING_REVERSALS = 12  # rings: this many in a window while it moves
OFF_REFERENCE_DEG = 2.0   # off-reference: a quiet window's mean error
STEP_CAPPED_ROWS = 200    # at-the-cap: the step's first second
TRACK_CAPPED_ROWS = 500   # at-the-cap: a window while the track moves
SPEED_FRACTION = 0.8      # near-the-stop: of the stop's speed limit
HOLD_QUIET_FROM_S = 2.0   # after the marker
HOLD_QUIET_TO_S = 12.0    # after the marker (a hold ends hands-on)
STEP_QUIET_FROM_S = 2.0   # after the step row
TRACK_QUIET_FROM_S = 1.0  # after the motion's end
TRACK_PHASES = ("waiting", "waiting", "home", "rest", "motion", "after",
                "held", "held")
MOVING_PHASES = ("home", "rest", "motion")
TIME_SLACK_S = 1e-6


def key_values(line):
    out = {}
    for token in line.split():
        if "=" in token:
            k, v = token.split("=", 1)
            out[k] = v
    return out


def read_log(path):
    """The header's records by name (the last of a name wins, the pd and
    track summaries apart) and the rows as dicts."""
    records = {}
    lines = []
    with open(path, newline="") as f:
        for line in f:
            if line.startswith("#"):
                name, _, rest = line[1:].partition(":")
                records[name.strip()] = rest.strip()
            else:
                lines.append(line)
    rows = list(csv.DictReader(lines))
    return records, rows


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


def analyse(path):
    records, rows = read_log(path)
    if "pd" not in records or not rows:
        raise ValueError("not an x7_pd log with rows")
    pd = key_values(records["pd"])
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
            e = [(q[k] - ref[k]) / LSB for k in range(i, j)]
            mean_tau = sum(tau[i:j]) / (j - i)
            w = {"span": name, "from_marker_s": w0 - t_rel,
                 "from_span_s": w0 - start, "length_s": length,
                 "full": full,
                 "ref_deg": math.degrees(ref[j - 1]),
                 "swing_counts": max(e) - min(e),
                 "mean_error_deg": math.degrees(sum(e) / len(e) * LSB),
                 "reversals": reversals(e, REVERSAL_COUNTS),
                 "tau_max_nm": max(abs(x) for x in tau[i:j]),
                 "tau_rms_nm": math.sqrt(
                     sum((x - mean_tau) ** 2 for x in tau[i:j]) / (j - i)),
                 "capped_rows": sum(cap[i:j])}
            w["quiet"] = full and is_quiet(kind, track_set, w)
            windows.append(w)
            i = j
    result["windows"] = windows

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
    result["flags"] = flags_of(result, kind, track_set, step_row)
    return result


def is_quiet(kind, track_set, w):
    """Whether a full window is one in which nothing is asked of the joint
    and nobody is expected at the arm."""
    from_marker = w["from_marker_s"]
    if kind == "track" and track_set:
        if w["span"] == "waiting":
            return from_marker >= HOLD_QUIET_FROM_S - TIME_SLACK_S
        return (w["span"] == "after"
                and w["from_span_s"] >= TRACK_QUIET_FROM_S - TIME_SLACK_S)
    if w["span"] == "step":
        return w["from_span_s"] >= STEP_QUIET_FROM_S - TIME_SLACK_S
    if from_marker < HOLD_QUIET_FROM_S - TIME_SLACK_S:
        return False
    if kind == "hold":
        return (from_marker + w["length_s"]
                <= HOLD_QUIET_TO_S + 0.002)
    return True


def flags_of(r, kind, track_set, step_row):
    """[(flag, what raised it)] in a fixed order."""
    out = []

    def where(w):
        return f"{w['span']} +{w['from_span_s']:.0f} s"

    quiet = [w for w in r["windows"] if w["quiet"]]
    hit = [w for w in quiet if w["capped_rows"] > 0]
    if hit:
        out.append(("capped-at-rest", ", ".join(
            f"{where(w)}: {w['capped_rows']} rows" for w in hit)))
    hit = [w for w in quiet if w["reversals"] >= REST_REVERSALS]
    if hit:
        out.append(("swinging-at-rest", ", ".join(
            f"{where(w)}: {w['reversals']} reversals, swing "
            f"{w['swing_counts']:.0f} counts" for w in hit)))
    hit = [w for w in quiet if abs(w["mean_error_deg"]) > OFF_REFERENCE_DEG]
    if hit:
        out.append(("off-reference", ", ".join(
            f"{where(w)}: {w['mean_error_deg']:+.2f} deg" for w in hit)))
    first = [w for w in r["windows"]
             if w["span"] == "step" and w["from_span_s"] < TIME_SLACK_S]
    moving = [w for w in r["windows"] if w["span"] in MOVING_PHASES]
    hit = ([w for w in first if w["reversals"] >= RING_REVERSALS]
           + [w for w in moving if w["reversals"] >= TRACK_RING_REVERSALS])
    if hit:
        out.append(("rings", ", ".join(
            f"{where(w)}: {w['reversals']} reversals" for w in hit)))
    hit = ([w for w in first if w["capped_rows"] > STEP_CAPPED_ROWS]
           + [w for w in moving if w["capped_rows"] > TRACK_CAPPED_ROWS])
    if hit:
        out.append(("at-the-cap", ", ".join(
            f"{where(w)}: {w['capped_rows']} rows" for w in hit)))
    speeds, limit = r["largest_speed_rad_s"], r["speed_limit_rad_s"]
    if speeds and limit:
        fast = [(j, v) for j, v in enumerate(speeds)
                if v >= SPEED_FRACTION * limit - 1e-9]
        if fast:
            out.append(("near-the-stop", ", ".join(
                f"joint {j}: {v:.2f} rad/s of {limit:g}" for j, v in fast)))
    if r["motion_stop"]:
        out.append(("motion-stop", "the motion stop ended the run"))
    if kind == "step" and step_row is None:
        out.append(("step-missing", "no step row"))
    if kind == "track" and not (track_set and r["track_state"] == 5):
        state = r["track_state"]
        out.append(("track-incomplete",
                    "never set" if not track_set else f"state {state}"))
    if not quiet:
        out.append(("no-quiet-window", "nothing to judge the rest by"))
    return out


def render(r):
    name = r["log"].rsplit("/", 1)[-1]
    head = f"{name}: joint {r['joint']}, {r['motion']}, {r['rows']} rows"
    if not r["released"]:
        return head + "\nno release marker: the PD never engaged"
    lines = [head + f", release at {r['release_t']:.2f} s, last row at "
             f"{r['end_t']:.2f} s"]
    if r["step_t"] is not None:
        lines.append(f"step row at {r['step_t']:.2f} s "
                     f"({r['step_t'] - r['release_t']:.2f} s after the "
                     "marker)")
    lines.append("span      +s  len s | ref deg | swing cnt | mean err deg "
                 "| rev | |tau| max | tau rms | capped | quiet")
    for w in r["windows"]:
        lines.append(
            f"{w['span']:<8} {w['from_span_s']:3.0f}  {w['length_s']:5.2f} "
            f"| {w['ref_deg']:7.2f} | {w['swing_counts']:9.1f} "
            f"| {w['mean_error_deg']:+12.2f} | {w['reversals']:3d} "
            f"| {w['tau_max_nm']:9.3f} | {w['tau_rms_nm']:7.3f} "
            f"| {w['capped_rows']:6d} | {'yes' if w['quiet'] else ''}")
    if r["largest_speed_rad_s"]:
        limit = r["speed_limit_rad_s"]
        lines.append(
            "largest 50 ms speed per arm joint (the program's own) [rad/s]: "
            + " ".join(f"{v:.2f}" for v in r["largest_speed_rad_s"])
            + (f" (stop at {limit:g})" if limit else ""))
    else:
        lines.append("largest 50 ms speed: not recorded in this log")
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
