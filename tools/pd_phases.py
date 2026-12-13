#!/usr/bin/env python3
"""Per-phase joint excursions of an x7_pd log.

For every joint and every phase of the run, the peak displacement from
the phase's first row and the displacement at its last row, in degrees. A
joint that swings out and returns shows in the peak and not in the final
figure (gate-2 review: the final drift alone misses it).

Phases, from the log's own records:

  supported  first row .. the release marker (the operator holds the arm)
  released   the marker .. the reference motion's start, or the end
  move       the reference motion (out and back)
  recovery   the motion's end .. the last row

A step run (motion=step, x7_pd --step: the reference steps once and
stays) has instead

  supported  first row .. the release marker
  released   the marker .. the row before the step row
  step       the step row .. the last row

where the step row is the first row whose pd_q_ref differs from the
anchor's (pd_q_ref on the row after the marker, where the PD engages). A
refused step (move_refused=1), a step that was not taken
(move_refused=2: the joint was not at rest on its anchor when the step's
time came) and, with x7_pd --lift-only, a step not taken as not a lift
(move_refused=3: at rest, but the step would not have lifted the arm
against gravity then) leave pd_q_ref at the anchor and give the phases of
a hold: supported and released.

A track run (motion=track, x7_pd --track: a home move to the recorded
motion's first frame, a rest, the motion, its last posture held) has its
phases from the rows' pd_track_state:

  supported  first row .. the release marker
  waiting    the marker .. the row before the home move (states 0 and 1:
             the PD engaged, the track pending until 3 s after the marker)
  home       the home move (state 2)
  rest       the rest on the first frame (state 3)
  motion     the recorded motion (state 4)
  after      its last posture held (state 5)
  held       held at a reading (states 6 and 7: NOT ARRIVED or TRACK LOST)

each the rows of its states only (the phases a run did not reach are
absent). A track that was never set (track_summary set=0: refused, or the
run ended before the engaging row) leaves the PD joint at its anchor and
gives the phases of a hold: supported and released.

The log does not record contact: the operator takes hold of the arm again
before ending a run, and may touch it in any phase. This tool says when a
joint moved, never why.

The PD joint is the header's (any arm joint's log alike: x7_pd --joint
pan, tilt, twist, elbow, forearm, flex or wrist). The first line names it
by its number, and a joint other than the elbow and the wrist by its
--joint name too ("joint 0 (pan)"; the elbow's and the wrist's logs keep
their words). When the log's "# motion_stop_summary:" line says the motion
stop ended the run (stopped=1), one more line says so (JSON key
motion_stop: its kind, joint, value, limit and time); otherwise there is no
such line or key.

A log of x7_pd --joint all (run_mode arm-pd: the "# pd:" line's joints=0-6
in place of joint, every arm joint under the PD at once, as a hold or a
track) has the phases of a hold or of a track as above, the same table,
and the PD's figures for every arm joint: one block per joint, named by
its --joint name and number ("pan (joint 0)"), each phase on a line of
the single joint's words, read from that joint's columns (q<j> and
pd_q_ref<j>, the PD cap from bit 0 of pd_flags<j>, the limiter's from
clamped<j> and gated<j>). The first line says every arm joint is under
the PD. In the JSON each phase carries the joints' figures as pd_joints
(a list, joint 0 to 6) in place of the single joint's keys, and pd_joints
(0 to 6) stands in place of pd_joint.

usage: pd_phases.py LOG.csv [--json]
"""

import csv
import json
import math
import sys

USAGE = "usage: pd_phases.py LOG.csv [--json]"
DOF = 8
MIN_LEG_S = 0.2  # JointPd::kMinMoveLegS
# x7_pd --joint's names, canonical arm joints 0..6; the elbow's and the
# wrist's are not printed (their logs keep their words).
JOINT_NAMES = ("pan", "tilt", "twist", "elbow", "forearm", "flex", "wrist")
NAMED_BY_NUMBER_ONLY = (3, 6)
# A track's phase per pd_track_state (JointPd::TrackState 0..7).
TRACK_PHASES = ("waiting", "waiting", "home", "rest", "motion", "after",
                "held", "held")
# x7_pd --joint all (run_mode arm-pd): every arm joint under the PD, its
# columns suffixed by the joint (pd_q_ref0 ..), the PD cap as bit 0 of its
# pd_flags column.
ARM_JOINTS = range(7)
CAP_BIT = 1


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
    if header is None or not rows:
        raise SystemExit(f"{path}: no rows")
    pd = [c for c in comments if c.startswith("# pd:")]
    summary = [c for c in comments if c.startswith("# pd_summary:")]
    if len(pd) != 1 or len(summary) != 1:
        raise SystemExit(f"{path}: not an x7_pd log (pd/pd_summary lines)")
    stop = [c for c in comments if c.startswith("# motion_stop_summary:")]
    track = [c for c in comments if c.startswith("# track_summary:")]
    summary = key_values(summary[0])
    if track:
        # a track's summary (motion=track): its set key, as track_set
        summary["track_set"] = key_values(track[0]).get("set")
    return (header, rows, key_values(pd[0]), summary,
            key_values(stop[0]) if stop else {})


def step_row(q_ref, engage):
    """The first row whose pd_q_ref differs from the anchor's (the
    engaging row's), or None."""
    if engage >= len(q_ref):
        return None
    return next((i for i in range(engage + 1, len(q_ref))
                 if q_ref[i] != q_ref[engage]), None)


def track_phases(marker, states, set_):
    """A track's phases after the supported one: [(name, first row, last
    row)], from the marker on, each a run of rows whose pd_track_state
    gives its name (TRACK_PHASES)."""
    last = len(states) - 1
    if not set_:
        return [("released", marker, last)]
    out = []
    for i in range(marker, last + 1):
        name = TRACK_PHASES[states[i]] if 0 <= states[i] < len(
            TRACK_PHASES) else f"state {states[i]}"
        if out and out[-1][0] == name and out[-1][2] == i - 1:
            out[-1] = (name, out[-1][1], i)
        else:
            out.append((name, i, i))
    return out


def phases_of(t, released, q_ref, pd, summary, states=None):
    """[(name, first row, last row)], rows inclusive. states: a track's
    pd_track_state per row."""
    last = len(t) - 1
    marker = next((i for i, r in enumerate(released) if r == 1), None)
    if marker is None:
        return [("supported", 0, last)]
    out = [("supported", 0, marker)]
    if pd.get("motion") == "track":
        return out + track_phases(marker, states,
                                  summary.get("track_set") == "1")
    if pd.get("motion") == "step":
        step = step_row(q_ref, marker + 1)
        if step is None:
            out.append(("released", marker, last))
        else:
            out.append(("released", marker, step - 1))
            out.append(("step", step, last))
        return out
    if summary.get("move_started") != "1":
        out.append(("released", marker, last))
        return out
    t0 = float(summary["move_t0"])
    amplitude = abs(float(summary.get("move_amplitude", pd["amplitude_rad"])))
    leg = max(MIN_LEG_S, 15.0 / 8.0 * amplitude / float(pd["peak_speed_rad_s"]))
    t1 = t0 + 2.0 * leg
    start = next((i for i, x in enumerate(t) if x >= t0), last)
    end = next((i for i, x in enumerate(t) if x >= t1), last)
    out.append(("released", marker, start))
    out.append(("move", start, end))
    if end < last:
        out.append(("recovery", end, last))
    return out


def is_arm(pd):
    """An x7_pd --joint all log (run_mode arm-pd): its "# pd:" line names
    the joints (joints=0-6) in place of the joint."""
    return "joints" in pd


def pd_figures(rows, col, q, q_ref, joint, a, b, cap):
    """The PD joint's figures over rows a..b (inclusive): its largest
    |q - q_ref| and the rows with its PD cap (cap(row): 1 or 0) and with
    the limiter's current clamp and position gate."""
    span = range(a, b + 1)
    error = max(abs(q[joint][i] - q_ref[i]) for i in span)
    return {"pd_max_error_deg": math.degrees(error),
            "pd_cap_rows": sum(cap(rows[i]) for i in span),
            "limiter_clamped_rows": sum(int(rows[i][col[f"clamped{joint}"]])
                                        for i in span),
            "limiter_gated_rows": sum(int(rows[i][col[f"gated{joint}"]])
                                      for i in span)}


def analyse(path):
    header, rows, pd, summary, stop = read_log(path)
    col = {name: i for i, name in enumerate(header)}
    t = [float(r[col["t"]]) for r in rows]
    released = [int(r[col["released"]]) for r in rows]
    q = [[float(r[col[f"q{j}"]]) for r in rows] for j in range(DOF)]
    if is_arm(pd):
        return analyse_arm(path, rows, col, pd, summary, stop, t, released,
                           q)
    pd_joint = int(pd["joint"])
    q_ref = [float(r[col["pd_q_ref"]]) for r in rows]
    states = track_states(path, rows, col, pd, summary)
    result = {"log": path, "pd_joint": pd_joint, "phases": []}
    for name, a, b in phases_of(t, released, q_ref, pd, summary, states):
        result["phases"].append({
            "phase": name, "t_start": t[a], "t_end": t[b],
            "joints": displacements(q, a, b),
            **pd_figures(rows, col, q, q_ref, pd_joint, a, b,
                         lambda r: int(r[col["pd_clamped"]])),
        })
    add_motion_stop(result, stop)
    return result


def track_states(path, rows, col, pd, summary):
    """A track's pd_track_state per row (motion=track), else None."""
    if pd.get("motion") != "track":
        return None
    if "pd_track_state" not in col or "track_set" not in summary:
        raise SystemExit(f"{path}: a track log (motion=track) without "
                         "its pd_track_state column or its "
                         "track_summary line")
    return [int(r[col["pd_track_state"]]) for r in rows]


def displacements(q, a, b):
    """Every joint's peak and final displacement over rows a..b from its
    reading on row a [deg]."""
    joints = []
    for j in range(DOF):
        seg = q[j][a:b + 1]
        peak = max(seg, key=lambda x: abs(x - seg[0])) - seg[0]
        joints.append({"joint": j,
                       "peak_deg": math.degrees(peak),
                       "final_deg": math.degrees(seg[-1] - seg[0])})
    return joints


def add_motion_stop(result, stop):
    if stop.get("stopped") == "1":
        result["motion_stop"] = {
            "kind": stop["kind"], "joint": int(stop["joint"]),
            "value": float(stop["value"]), "limit": float(stop["limit"]),
            "t": float(stop["t"])}


def analyse_arm(path, rows, col, pd, summary, stop, t, released, q):
    """analyse's account of an x7_pd --joint all log: the same phases and
    displacements, and the PD's figures per arm joint from its own
    columns (pd_q_ref<j>, the cap bit of pd_flags<j>, clamped<j>,
    gated<j>)."""
    q_ref = {j: [float(r[col[f"pd_q_ref{j}"]]) for r in rows]
             for j in ARM_JOINTS}
    states = track_states(path, rows, col, pd, summary)
    result = {"log": path, "pd_joints": list(ARM_JOINTS), "phases": []}

    def cap_of(j):
        return lambda r: int(r[col[f"pd_flags{j}"]]) & CAP_BIT
    for name, a, b in phases_of(t, released, q_ref[0], pd, summary, states):
        result["phases"].append({
            "phase": name, "t_start": t[a], "t_end": t[b],
            "joints": displacements(q, a, b),
            "pd_joints": [{"joint": j, "name": JOINT_NAMES[j],
                           **pd_figures(rows, col, q, q_ref[j], j, a, b,
                                        cap_of(j))}
                          for j in ARM_JOINTS]})
    add_motion_stop(result, stop)
    return result


def joint_label(joint):
    """"joint N", with the --joint name after it on a joint other than the
    elbow and the wrist."""
    if joint in NAMED_BY_NUMBER_ONLY or not 0 <= joint < len(JOINT_NAMES):
        return f"joint {joint}"
    return f"joint {joint} ({JOINT_NAMES[joint]})"


def pd_text(x):
    """A PD joint's figures over a phase, in words."""
    return (f"largest |q - q_ref| {x['pd_max_error_deg']:.2f} deg; rows with "
            f"the PD cap {x['pd_cap_rows']}, current clamp "
            f"{x['limiter_clamped_rows']}, position gate "
            f"{x['limiter_gated_rows']}")


def render(result):
    arm = "pd_joints" in result
    lines = [f"{result['log']}: PD on "
             + ("every arm joint (joints 0-6, x7_pd --joint all)" if arm
                else joint_label(result['pd_joint']))
             + "; peak / final displacement per phase [deg]"]
    lines.append("  phase      t [s]            " + "  ".join(
        f"      j{j}      " for j in range(DOF)))
    for ph in result["phases"]:
        cells = "  ".join(f"{x['peak_deg']:+7.2f}/{x['final_deg']:+7.2f}"
                          for x in ph["joints"])
        lines.append(f"  {ph['phase']:<9}  {ph['t_start']:6.2f}..{ph['t_end']:6.2f}"
                     f"  {cells}")
    if arm:
        # one block per arm joint, a line per phase in the single joint's
        # words
        for j in result["pd_joints"]:
            lines.append(f"  {JOINT_NAMES[j]} (joint {j})")
            for ph in result["phases"]:
                lines.append(f"    {ph['phase']:<9}  "
                             + pd_text(ph["pd_joints"][j]))
    else:
        for ph in result["phases"]:
            lines.append(f"  {ph['phase']:<9}  PD joint: " + pd_text(ph))
    stop = result.get("motion_stop")
    if stop is not None:
        if stop["kind"] == "displacement":
            what = (f"moved {math.degrees(abs(stop['value'])):.1f} deg from "
                    f"the release posture (limit "
                    f"{math.degrees(stop['limit']):.0f} deg)")
        else:
            what = (f"moved at {abs(stop['value']):.2f} rad/s (limit "
                    f"{stop['limit']:g} rad/s)")
        lines.append(f"  MOTION STOP ended the run at t={stop['t']:.2f} s: "
                     f"joint {stop['joint']} {what}")
    lines.append("  contact is not recorded: this says when a joint moved, "
                 "not why")
    return "\n".join(lines)


def main(argv):
    args = [a for a in argv[1:] if a != "--json"]
    if len(args) != 1:
        print(USAGE, file=sys.stderr)
        return 2
    result = analyse(args[0])
    print(json.dumps(result, indent=1) if "--json" in argv else render(result))
    return 0


if __name__ == "__main__":
    sys.exit(main(sys.argv))
