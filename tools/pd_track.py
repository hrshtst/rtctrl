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

Contact is not recorded: this reports the rows, not whether the hands were
off.

Refused (nothing reported, exit status 1): a file that cannot be read, a
log without rows, not an x7_pd log, a log whose motion is not track, a
track log without its "# track:" or "# track_summary:" line, a column, key
or cell the report needs missing or not a number.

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
    return header, rows, joint, track, fields, stop


def columns_of(path, header, rows, joint):
    col = {name: i for i, name in enumerate(header)}
    names = (list(VALUE_COLUMNS) + list(FLAG_COLUMNS) + ["feedback_time"]
             + [f"q{j}" for j in range(DOF)])
    missing = [n for n in names if n not in col]
    if missing:
        raise Refused(f"{path}: no column {', '.join(missing)}")
    try:
        c = {n: [float(r[col[n]]) for r in rows]
             for n in VALUE_COLUMNS + tuple(f"q{j}" for j in range(DOF))}
        c.update({n: [int(r[col[n]]) for r in rows] for n in FLAG_COLUMNS})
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


def outcome_of(n, marker, fields, stop, states, name="elbow"):
    """(outcome, its detail phrase); name: the joint's (JOINT_NAMES)."""
    if marker is None:
        return "NO RELEASE MARKER", "released never goes from 0 to 1"
    stopped = stop.get("stopped") == "1"
    state = fields["state"]
    if stopped:
        # The stop is the headline whatever the track had reached: the run
        # ended on it, arm limp. Where the track stood is the detail.
        if not fields["set"]:
            where = (f"with the track never set (the {name} held at the "
                     "anchor)")
        elif state == T_DONE:
            where = (f"after the motion (followed from "
                     f"t={fields['motion_t0']:.3f} s to its end"
                     + (" on a bad sample" if fields["bad_sample"] else "")
                     + "), in the hold that follows it")
        elif state == T_NOT_ARRIVED:
            where = (f"in the hold after NOT ARRIVED (the arrival watch "
                     f"broke at t={fields['arrival_t']:.3f} s)")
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
        why = {1: f"the anchor outside the {name}'s soft limits",
               2: "the track does not fit the evaluation window from the "
                  "anchor"}.get(fields["refused"], "the controller did not "
                                "set it")
        return ("REFUSED", f"{why} (track_summary set=0 "
                f"refused={fields['refused']}); the {name} held at the "
                "anchor")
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
        return ("NOT ARRIVED", f"the arrival watch broke at "
                f"t={fields['arrival_t']:.3f} s: {what}; the {name} held at "
                "the deciding reading")
    if state == T_HELD:
        k = next((k for k in range(1, n) if states[k] == T_HELD
                  and states[k - 1] != T_HELD), None)
        during = PHASES[states[k - 1]] if k is not None else (
            PHASES[states[-1]] + " (no held row)")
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


def analyse(path):
    header, rows, joint, track, fields, stop = read_log(path)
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
        result["motion_stop"] = {"kind": stop.get("kind"),
                                 "joint": int(stop.get("joint", -1)),
                                 "value": float(stop.get("value", "nan")),
                                 "limit": float(stop.get("limit", "nan")),
                                 "t": float(stop.get("t", "nan"))}
    every = list(range(n))
    result["peaks"] = {name: signed_peak(c[name], t, every)
                       for name in PEAK_COLUMNS}
    result["bound_rows"] = {name: sum(c[name]) for name, _ in BOUNDS}
    # the residual: the log's last second
    last = [k for k in every if tn[k] >= tn[-1] - RESIDUAL_NS]
    mean = sum(err[k] for k in last) / len(last)
    result["residual"] = {
        "mean_deg": math.degrees(mean), "mean_counts": mean / LSB,
        "t_from": t[last[0]], "t_to": t[-1], "rows": len(last),
        "states": [STATES[x] for x in sorted({states[k] for k in last})]}
    if marker is None:
        return result
    # the row intervals from the marker's row on (pd_step.py's rule)
    pairs = range(marker, n - 1)
    gap, at, unknown = pd_step.row_intervals(tn, fb, pairs)
    result["intervals"] = {
        "pairs": len(pairs),
        "largest_ms": None if gap is None else gap / 1e6,
        "largest_at_t": None if at is None else t[at + 1],
        "over_2ms": sum(1 for i in pairs if i not in unknown
                        and fb[i + 1] - fb[i] > LONG_INTERVAL_NS),
        "not_given": len(unknown)}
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
    fastest = max(speeds, key=lambda x: abs(x[2]), default=None)
    per_joint = {j: max((abs(v) for _, jj, v in speeds if jj == j),
                        default=None) for j in ARM_JOINTS}
    peak10 = pd_step.peak_speed(tn, qj, list(range(engage, n)),
                                SPEED_WINDOW_NS)
    result["speed"] = {
        "fastest_50ms": None if fastest is None else {
            "joint": fastest[1], "value": fastest[2], "t": t[fastest[0]]},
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
    # the home move
    home = [k for k in every if states[k] == T_HOME]
    if home:
        e = signed_peak(err, t, home)
        result["home"] = {
            "anchor": qj[engage], "distance_rad": first - qj[engage],
            "home_T": fields["home_T"], "t_from": t[home[0]],
            "t_to": t[home[-1]], "largest_error_deg": math.degrees(e["value"]),
            "largest_error_t": e["t"]}
    # the arrival: the deciding row
    k = next((k for k in range(engage + 1, n) if states[k - 1] == T_REST
              and states[k] in (T_TRACKING, T_NOT_ARRIVED)), None)
    if k is not None:
        off = qj[k] - first
        result["arrival"] = {"t": t[k], "deg": math.degrees(off),
                             "counts": off / LSB,
                             "state": STATES[states[k]]}
    # the motion
    motion = [k for k in every if states[k] == T_TRACKING]
    if motion:
        k = max(motion, key=lambda i: abs(err[i]))
        rms = math.sqrt(sum(err[i] ** 2 for i in motion) / len(motion))
        result["motion"] = {
            "rows": len(motion), "t_from": t[motion[0]],
            "t_to": t[motion[-1]],
            "largest_deg": math.degrees(err[k]), "largest_t": t[k],
            "largest_into_s": t[k] - t[motion[0]],
            "largest_ref_rad": ref[k], "largest_reading_rad": qj[k],
            "rms_deg": math.degrees(rms),
            "ref_min_rad": min(ref[i] for i in motion),
            "ref_max_rad": max(ref[i] for i in motion)}
    return result


def deg(x):
    return f"{math.degrees(x):+.2f} deg"


def at(p, unit, fmt=".4f"):
    if p is None:
        return "not reached"
    if p["value"] == 0.0:
        return "0 on every row"
    return f"{p['value']:+{fmt}} {unit} at t={p['t']:.4f} s"


def render(r):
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
    lines.append("home move: not reached" if h is None else (
        f"home move: from the anchor {h['anchor']:.6f} rad, "
        f"{h['distance_rad']:+.6f} rad ({deg(h['distance_rad'])}) over "
        f"home_T {h['home_T']:.6f} s (rows t={h['t_from']:.4f}.."
        f"{h['t_to']:.4f} s); largest q{joint} - pd_q_ref "
        f"{h['largest_error_deg']:+.3f} deg at t={h['largest_error_t']:.4f} s"))
    a = r["arrival"]
    recorded = "" if s["arrival_joint"] < 0 else (
        "; track_summary's arrival reading: "
        + ("velocity estimate" if s["arrival_by_speed"] else "position")
        + f" {s['arrival_value']:+.6f} at t={s['arrival_t']:.3f} s")
    lines.append(("arrival: not reached" if a is None else (
        f"arrival: on the deciding row (t={a['t']:.4f} s, {a['state']}) "
        f"q{joint} - first_rad {a['deg']:+.3f} deg ({a['counts']:+.2f} "
        f"counts); the watch allows {math.degrees(tr['arrival_tol_rad']):.2f}"
        f" deg and {tr['arrival_speed_rad_s']:g} rad/s")) + recorded)
    m = r["motion"]
    lines.append("motion: not reached" if m is None else (
        f"motion: {m['rows']} rows, t={m['t_from']:.4f}..{m['t_to']:.4f} s; "
        f"q{joint} - pd_q_ref largest {m['largest_deg']:+.3f} deg at "
        f"t={m['largest_t']:.4f} s ({m['largest_into_s']:.3f} s into the "
        f"motion; reference {m['largest_ref_rad']:.6f} rad, reading "
        f"{m['largest_reading_rad']:.6f} rad), RMS {m['rms_deg']:.3f} deg; "
        f"the reference's range {m['ref_min_rad']:.6f}.."
        f"{m['ref_max_rad']:.6f} rad (the track's {tr['min_rad']:.6f}.."
        f"{tr['max_rad']:.6f})"))
    sp = r["speed"]
    if sp is None:
        lines.append("speed: not reached (no engaging row)")
    else:
        f50, e10 = sp["fastest_50ms"], sp["elbow_10ms"]
        lines.append(
            "speed: fastest 50 ms mean speed after the marker "
            + ("none (under 50 ms of rows)" if f50 is None else
               "0 (no arm joint moved)" if f50["value"] == 0.0 else
               f"{f50['value']:+.4f} rad/s on joint {f50['joint']} at "
               f"t={f50['t']:.4f} s")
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
    res = r["residual"]
    lines.append(f"residual: mean q{joint} - pd_q_ref over the last second "
                 f"(t={res['t_from']:.4f}..{res['t_to']:.4f} s, "
                 f"{res['rows']} rows, {', '.join(res['states'])}) "
                 f"{res['mean_deg']:+.3f} deg ({res['mean_counts']:+.2f} "
                 "counts)")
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
