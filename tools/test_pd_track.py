#!/usr/bin/env python3
"""Regressions for pd_track.py, run under ctest.

Synthetic x7_pd --track logs (candidate A on the elbow, motion=track), one
row per millisecond (row k at t = k ms, its feedback_time stamp
1000 s + k ms), written to a temporary directory: the release marker on
row 2000, the engaging row 2001 (the elbow's anchor -1.4 rad), pending to
row 5000, the home move on rows 5001..5500 (the reference straight from
-1.4 to first_rad -1.5), the rest on 5501..6500, the motion on 6501..9000
(the reference a triangle up to -1.4 at row 7751 and back), its last
frame held on 9001..10000. The elbow trails the home move by 0.002 rad
(0.005 on row 5250), reads first_rad + 3 counts at rest and on the
deciding row 6501, leads the motion's reference by 0.01 rad (-0.03 on row
8000) and the held last frame by 0.002 rad. Joint 4 steps 0.05 rad up on
row 7000 and comes back at 0.5 mrad per row from row 7101; joint 1 dips
0.02 rad on row 3000; the gripper (joint 7) swings 0.5 rad (no arm joint:
never reported). Rows 9500..9502 are missing (a 4 ms interval) and row
9700 (exactly 2 ms: not over 2 ms).

Checked, each figure against its hand computation: the outcome line and
its detail for every outcome (COMPLETED; NOT ARRIVED; TRACK LOST during
the motion and during the home move; MOTION STOP during the rest, and a
motion stop after a completed track, which is MOTION STOP with the
completed motion in its detail, on a bad sample too; BAD SAMPLE; REFUSED with refused=1, 2 and 0; ENDED BEFORE THE MOTION pending,
in the home move and on the marker's row; ENDED DURING THE MOTION; NO
RELEASE MARKER); the home move's distance, home_T and largest error; the
arrival's deciding row in degrees and counts (and the summary's arrival
reading); the motion's largest error with where and when, its RMS and the
reference's range; the fastest 50 ms mean speed as motion_envelope.hpp
takes it (a step of joint 4 over exactly 50 ms by the stamps; one right
after the engagement first seen 50 ms after the engaging row, against its
sample; a still arm), the stop limit, the elbow's peak
10 ms encoder speed; the peaks of pd_tau, pd_tau_ff, its three terms and
pd_tau_applied; the rows each bound acted in; the largest change of
pd_tau_applied and its changes at the two hand-overs; the other arm
joints' largest displacements from the marker's row; the residual over
the last second (its first row included); the row intervals (the largest,
how many over 2 ms); the JSON output; another joint (the flex, joint 5,
carrying the elbow's motion on q5 with q3 still: every figure the
elbow's, read from q5, the texts naming "the flex", its NOT ARRIVED,
TRACK LOST and REFUSED details too; the pan and the wrist named alike); a
log of x7_pd --gains on the pan (gains=own, its own kp, cap, friction level
and effort limit): every figure and line the table's log's;
and the refusals (exit 1: a hold
log, not an x7_pd log, no "# track:" line, no pd_track_state column, a
summary value that is not a number, no rows, a missing file; exit 2:
wrong arguments).

Logs of x7_pd --joint all --track (run_mode arm-pd), on the same rows and
states: every arm joint j on its own column, its first frame
-1.5 + 0.1 j and its anchor 0.1 above it, the home move straight down to
it, reading first_rad + j + 1 counts at rest and on the deciding row, its
reference a triangle up 0.1 rad at row 7751 in the motion (pd_dq_ref
+-0.08 rad/s, 0 on the motion's first row and the apex) but the twist's,
which rests on its first frame (no moving row); the joint trails the home
move by 0.002 rad (0.005 on row 5250), leads the motion by 0.01 rad
(-0.03 - 0.001 j on row 8000 + 10 j) and its last frame by 0.002 rad.
The pan's cap acts on rows 5300..5309 (pd_tau0 -0.7, its reading coming
0.2 mrad a row closer: a 9 ms watch in the home move), the wrist's
feedforward bound on rows 7300..7302 and its effort limit on row 8500.
Checked: a completed run (COMPLETED; every joint's block named, its home
move's largest error and its two stall figures, the deciding row's counts, the
motion's largest error with where and when, its RMS over every row and
over the moving rows, the mean, the end error, the time standing, the
time on the stall watch and the
fastest 50 ms speed on the motion's rows, the reference's range, the
bounds from the flag bits, the residual; the run's fastest 50 ms speed,
the watches naming no joint); a stalled run (the tilt at its cap with
pd_tau1 +1 from row 7000 and its reading still, held from row 8001: TRACK
STALLED naming it, its time on the stall watch the watch's 1 s, the flex
at its cap from row 7200 coming 0.01 rad closer every 0.3 s: 0.299 s, the
others 0; the time standing a different figure, 0.81 s for the tilt and
0.2 s for the flex; standing_time itself on made rows,
the watches line with the stall's figures); a run the loss watch held,
the tilt capped as in the stalled run (TRACK LOST naming the forearm, the
tilt's time on the stall watch ending a row before the hold: the loss watch decides
first); NOT ARRIVED naming the elbow; and the refusals of an all-joint log
(a hold, a missing "# pd_joint:" line, a missing pd_flags column, a
summary without its stall keys).
"""

import json
import math
import pathlib
import subprocess
import sys
import tempfile

import pd_track

TOOL = "tools/pd_track.py"
LSB = 2.0 * math.pi / 4096.0
FIRST = -1.5
ANCHOR = -1.4
MARKER, ENGAGE = 2000, 2001
HOME = (5001, 5500)
REST = (5501, 6500)
MOTION = (6501, 9000)
AFTER = (9001, 10000)
MISSING = {9500, 9501, 9502, 9700}
COLUMNS = (["t", "feedback_time", "released"]
           + [f"q{j}" for j in range(8)]
           + ["pd_q_ref", "pd_dq_ref", "pd_v", "pd_tau", "pd_clamped",
              "pd_ddq_ref", "pd_ff_model", "pd_ff_rotor", "pd_ff_friction",
              "pd_tau_ff", "pd_ff_clamped", "pd_tau_applied",
              "pd_effort_clamped", "pd_track_state"])
SUMMARY_DEFAULTS = {
    "set": "1", "refused": "0", "state": "5", "t_start": "5.000000",
    "home_T": "0.500000", "motion_t0": "6.501000", "arrival_joint": "-1",
    "arrival_by_speed": "0", "arrival_value": "0.000000", "arrival_t": "-1",
    "loss_joint": "-1", "loss_error": "0.000000", "loss_since": "-1",
    "loss_t": "-1", "bad_sample": "0", "ff_clamped_updates": "3",
    "effort_clamped_updates": "1"}
STOP_NONE = ("stopped=0 kind=none joint=-1 value=0.000000 limit=0.000000 "
             "t=-1")


def within(k, span):
    return span[0] <= k <= span[1]


def default_state(k):
    if k <= ENGAGE:
        return 0
    for s, span in ((1, (ENGAGE + 1, 5000)), (2, HOME), (3, REST),
                    (4, MOTION), (5, AFTER)):
        if within(k, span):
            return s
    return 5


def reference(k, state):
    if state in (0, 1):
        return ANCHOR
    if state == 2:
        return ANCHOR + (FIRST - ANCHOR) * (k - HOME[0] + 1) / 500.0
    if state == 4:
        return FIRST + 0.1 * (1.0 - abs(k - 7751) / 1250.0)
    if state == 6:
        return FIRST + 3 * LSB  # not arrived: the deciding row's reading
    return FIRST  # rest, after (last_rad = first_rad here), held (7)


def elbow(k, state, ref):
    if state in (0, 1):
        return ANCHOR
    if state == 2:
        return ref + (0.005 if k == 5250 else 0.002)
    if state == 3 or (state == 4 and k == MOTION[0]):
        return FIRST + 3 * LSB
    if state == 4:
        return ref + (-0.03 if k == 8000 else 0.01)
    if state == 5:
        return ref + 0.002
    return ref  # held: on its reference


def torques(k, state):
    """pd_tau, the three terms, pd_tau_ff, pd_tau_applied and the three
    flags of row k."""
    tau = {2: 0.2, 3: 0.0, 4: 0.3, 5: 0.1}.get(state, 0.0)
    if k == 5300:
        tau = -0.7
    moving = state in (2, 4)
    model = 0.05 if k == 7000 else (0.01 if moving else 0.0)
    rotor = -0.02 if k == 7100 else (0.005 if moving else 0.0)
    friction = 0.5 if k == 7200 else (0.3 if moving else 0.0)
    ff = 0.6 if k == 7300 else (0.31 if moving else 0.0)
    applied = {2: 0.5, 3: 0.2, 4: 0.6, 5: 0.1}.get(state, 0.0)
    if k == MOTION[0]:
        applied = 0.25
    applied = {8500: 1.5, 8501: 1.0}.get(k, applied)
    flags = (int(5300 <= k <= 5309), int(7300 <= k <= 7302), int(k == 8500))
    return tau, model, rotor, friction, ff, applied, flags


JOINT_NAMES = ("pan", "tilt", "twist", "elbow", "forearm", "flex", "wrist")


def write_log(d, name, *, end=10000, state=default_state, summary=None,
              marker=True, motion="track", track_line=True, pd_line=True,
              columns=COLUMNS, stop=STOP_NONE, rows=True, j4_step=7000,
              joint=3, setting="kp=8 kd=0.25 cap_nm=1", gains=None,
              track_figures=""):
    """joint: the PD joint (the elbow's motion on its column, the
    "# pd:" line's joint and the run mode its own; the elbow's column then
    reads 0); joints 1, 4 and 7 keep their motions, so it is 0, 2, 3, 5 or
    6. setting: the "# pd:" line's kp, kd and cap_nm; gains: the text of a
    gains key ending that line (x7_pd --gains: own); track_figures: keys
    added to the "# track:" line (its friction level and effort limit)."""
    assert joint in (0, 2, 3, 5, 6), joint
    lines = [f"# run_mode: {JOINT_NAMES[joint]}-pd", "# loop: reply"]
    if pd_line:
        lines.append(f"# pd: joint={joint} level=A {setting} "
                     "vel_tau_s=0.003 vel_hyst_rad=0 vel_res_tau_s=0 "
                     f"ramp_s=0.5 motion={motion} amplitude_rad=0.1 "
                     "peak_speed_rad_s=0.08 move_delay_s=3 anchor=release"
                     + ("" if gains is None else f" gains={gains}"))
    if track_line:
        lines.append("# track: file_sha256=" + "0" * 64 + " frames=251 "
                     "frame_dt_s=0.01 duration_s=2.5 speed=1 "
                     f"first_rad={FIRST} last_rad={FIRST} min_rad={FIRST} "
                     "max_rad=-1.4 peak_speed_rad_s=0.08 arrival_tol_rad="
                     "0.0872664626 arrival_speed_rad_s=0.5 loss_error_rad="
                     "0.34906585 loss_time_s=0.5 speed_stop_rad_s=4"
                     + track_figures)
    lines.append("# motion_stop: displacement_rad=none speed_rad_s=4 "
                 "speed_window_s=0.05 joints=0-6 from=release")
    lines.append(",".join(columns))
    for k in range(end + 1 if rows else 0):
        if k in MISSING:
            continue
        s = state(k)
        ref = reference(k, s)
        q = [0.0] * 8
        q[1] = -0.02 if k == 3000 else 0.0
        q[joint] = elbow(k, s, ref)
        q[4] = 0.1 if k < j4_step else (
            0.15 if k <= j4_step + 100
            else max(0.1, 0.15 - 0.0005 * (k - j4_step - 100)))
        q[7] = 0.5 * math.sin(k / 300.0)
        tau, model, rotor, friction, ff, applied, flags = torques(k, s)
        cell = {"t": f"{k / 1000:.4f}",
                "feedback_time": f"{1000 + k / 1000:.6f}",
                "released": str(int(marker and k >= MARKER)),
                "pd_q_ref": f"{ref:.6f}", "pd_dq_ref": "0.000000",
                "pd_v": "0.000000", "pd_tau": f"{tau:.9f}",
                "pd_clamped": str(flags[0]), "pd_ddq_ref": "0.000000000",
                "pd_ff_model": f"{model:.9f}", "pd_ff_rotor": f"{rotor:.9f}",
                "pd_ff_friction": f"{friction:.9f}",
                "pd_tau_ff": f"{ff:.9f}", "pd_ff_clamped": str(flags[1]),
                "pd_tau_applied": f"{applied:.9f}",
                "pd_effort_clamped": str(flags[2]),
                "pd_track_state": str(s)}
        cell.update({f"q{j}": f"{q[j]:.6f}" for j in range(8)})
        lines.append(",".join(cell[c] for c in columns))
    lines.append("# pd_summary: clamped_updates=10 move_started=0 "
                 "move_t0=-1 engaged=1 engage_t=2.001000 move_amplitude=0 "
                 "move_refused=0 limiter_clamped_rows=0 limiter_gated_rows=0")
    fields = dict(SUMMARY_DEFAULTS, **(summary or {}))
    lines.append("# track_summary: " + " ".join(
        f"{k}={v}" for k, v in fields.items()))
    lines.append(f"# motion_stop_summary: {stop} armed=1 "
                 "max_displacement_rad=0,0,0,0,0,0,0 "
                 "max_speed_rad_s=0,0,0,0,0,0,0")
    path = pathlib.Path(d) / name
    path.write_text("\n".join(lines) + "\n")
    return str(path)


def run(*args):
    return subprocess.run([sys.executable, TOOL, *args], capture_output=True,
                          text=True)


def report(path):
    r = run(path, "--json")
    assert r.returncode == 0, r.stderr
    return json.loads(r.stdout)


def text(path):
    r = run(path)
    assert r.returncode == 0, r.stderr
    return r.stdout


def near(a, b, tol=1e-9):
    assert abs(a - b) <= tol, (a, b)


def has(out, line):
    assert line in out.splitlines(), (line, out)


def states_until(last_state_row, then):
    """default_state up to last_state_row, then the state `then`."""
    return lambda k: default_state(k) if k <= last_state_row else then


with tempfile.TemporaryDirectory() as d:
    # COMPLETED: every figure.
    path = write_log(d, "completed.csv")
    r = report(path)
    out = text(path)
    assert r["outcome"] == "COMPLETED", r["outcome"]
    lines = out.splitlines()
    assert lines[1] == "outcome: COMPLETED", lines[:3]
    assert lines[2] == ("  the motion followed from t=6.501 s to its end, "
                        "its last frame held"), lines[2]
    # the home move: -0.1 rad from the anchor, home_T 0.5 s, the elbow 0.005
    # rad off on row 5250 (0.002 elsewhere)
    h = r["home"]
    near(h["anchor"], ANCHOR)
    near(h["distance_rad"], FIRST - ANCHOR, 1e-12)
    near(h["home_T"], 0.5)
    near(h["largest_error_deg"], math.degrees(0.005), 1e-4)
    near(h["largest_error_t"], 5.25)
    has(out, "home move: from the anchor -1.400000 rad, -0.100000 rad "
             "(-5.73 deg) over home_T 0.500000 s (rows t=5.0010..5.5000 s); "
             "largest q3 - pd_q_ref +0.286 deg at t=5.2500 s")
    # the arrival: the deciding row (6501) reads first_rad + 3 counts
    a = r["arrival"]
    near(a["t"], 6.501)
    near(a["counts"], 3.0, 1e-3)  # (the reading printed to 1e-6 rad)
    near(a["deg"], 3 * 360.0 / 4096.0, 1e-4)
    assert a["state"] == "tracking", a
    has(out, "arrival: on the deciding row (t=6.5010 s, tracking) q3 - "
             "first_rad +0.264 deg (+3.00 counts); the watch allows 5.00 deg "
             "and 0.5 rad/s")
    # the motion: 2500 rows; the largest error -0.03 rad on row 8000, 1.499 s
    # into it, the reference there -1.5 + 0.1 (1 - 249/1250); the RMS over
    # 3 counts once, 0.03 once and 0.01 on the other 2498 rows; the
    # reference's range [-1.5, -1.4]
    m = r["motion"]
    assert m["rows"] == 2500, m["rows"]
    near(m["largest_deg"], math.degrees(-0.03), 1e-4)
    near(m["largest_t"], 8.0)
    near(m["largest_into_s"], 1.499, 1e-9)
    near(m["largest_ref_rad"], -1.5 + 0.1 * (1 - 249 / 1250), 1e-6)
    near(m["largest_reading_rad"], -1.5 + 0.1 * (1 - 249 / 1250) - 0.03, 1e-6)
    rms = math.sqrt(((3 * LSB - 0.0) ** 2 + 0.03 ** 2 + 2498 * 0.01 ** 2)
                    / 2500)
    near(m["rms_deg"], math.degrees(rms), 1e-4)
    near(m["ref_min_rad"], -1.5)
    near(m["ref_max_rad"], -1.4)
    has(out, "motion: 2500 rows, t=6.5010..9.0000 s; q3 - pd_q_ref largest "
             "-1.719 deg at t=8.0000 s (1.499 s into the motion; reference "
             "-1.419920 rad, reading -1.449920 rad), RMS 0.574 deg; the "
             "reference's range -1.500000..-1.400000 rad (the track's "
             "-1.500000..-1.400000)")
    # the speeds: joint 4 0.05 rad up on row 7000, so 1.0 rad/s over the
    # 50 ms to rows 7000..7049 (each against the row exactly 50 ms before);
    # the elbow's 10 ms peak: rows 7990 -> 8000, the reference 0.0008 rad
    # down and the error 0.04 rad down: 4.08 rad/s
    sp = r["speed"]
    f50 = sp["fastest_50ms"]
    assert f50["joint"] == 4, f50
    near(f50["value"], 1.0, 1e-6)
    near(f50["t"], 7.0)
    near(sp["per_joint_50ms"]["4"], 1.0, 1e-6)
    near(sp["stop_limit"], 4.0)
    near(sp["elbow_10ms"]["value"], 4.08, 2e-4)
    near(sp["elbow_10ms"]["t"], 7.99)
    has(out, "speed: fastest 50 ms mean speed after the marker +1.0000 "
             "rad/s on joint 4 at t=7.0000 s, the stop limit 4 rad/s; the "
             "elbow's peak 10 ms encoder speed 4.0800 rad/s at t=7.9900 s")
    # the torques' peaks (signed, the first row of each)
    peaks = {k: (p["value"], p["t"]) for k, p in r["peaks"].items()}
    assert peaks == {"pd_tau": (-0.7, 5.3), "pd_tau_ff": (0.6, 7.3),
                     "pd_ff_model": (0.05, 7.0), "pd_ff_rotor": (-0.02, 7.1),
                     "pd_ff_friction": (0.5, 7.2),
                     "pd_tau_applied": (1.5, 8.5)}, peaks
    has(out, "torques (largest |x|): pd_tau -0.7000 Nm at t=5.3000 s; "
             "pd_tau_ff +0.6000 Nm at t=7.3000 s; pd_ff_model +0.0500 Nm at "
             "t=7.0000 s; pd_ff_rotor -0.0200 Nm at t=7.1000 s; "
             "pd_ff_friction +0.5000 Nm at t=7.2000 s; pd_tau_applied "
             "+1.5000 Nm at t=8.5000 s")
    # the bounds: 10, 3 and 1 rows
    assert r["bound_rows"] == {"pd_clamped": 10, "pd_ff_clamped": 3,
                               "pd_effort_clamped": 1}, r["bound_rows"]
    has(out, "bounds acted: the PD's cap (pd_clamped) on 10 rows, the "
             "feedforward's bound (pd_ff_clamped) on 3 rows, the effort "
             "limit (pd_effort_clamped) on 1 rows")
    # pd_tau_applied: 0.6 -> 1.5 on row 8500 the largest change (the pending
    # -> home step is 0.5, the way back 0.5 and 0.4); home 0.5 -> rest 0.2;
    # rest 0.2 -> the motion's first row 0.25
    st = r["applied_steps"]
    near(st["largest"]["delta"], 0.9, 1e-9)
    near(st["largest"]["t"], 8.5)
    near(st["home_to_rest"]["delta"], -0.3, 1e-9)
    near(st["home_to_rest"]["t"], 5.501)
    near(st["rest_to_motion"]["delta"], 0.05, 1e-9)
    near(st["rest_to_motion"]["t"], 6.501)
    has(out, "pd_tau_applied steps: largest +0.900000 Nm at t=8.5000 s; "
             "home -> rest -0.300000 Nm at t=5.5010 s; rest -> motion "
             "+0.050000 Nm at t=6.5010 s")
    # the other joints from the marker's row: joint 1 -0.02 rad (row 3000),
    # joint 4 +0.05 rad (row 7000), the gripper never listed
    oj = {int(j): x for j, x in r["other_joints"].items()}
    assert sorted(oj) == [0, 1, 2, 4, 5, 6], sorted(oj)
    near(oj[1]["deg"], math.degrees(-0.02), 1e-6)
    near(oj[1]["t"], 3.0)
    near(oj[4]["deg"], math.degrees(0.05), 1e-6)
    near(oj[4]["t"], 7.0)
    for j in (0, 2, 5, 6):
        near(oj[j]["deg"], 0.0)
    has(out, "other joints from the marker (largest): j0 +0.00 deg, j1 -1.15 "
             "deg, j2 +0.00 deg, j4 +2.86 deg, j5 +0.00 deg, j6 +0.00 deg")
    # the residual: rows 9000 (the motion's last: 0.01) to 10000 (0.002),
    # less the four missing: 997 rows
    res = r["residual"]
    assert res["rows"] == 997 and res["states"] == ["tracking", "done"], res
    mean = (0.01 + 996 * 0.002) / 997
    near(res["mean_deg"], math.degrees(mean), 1e-5)
    near(res["mean_counts"], mean / LSB, 1e-3)
    has(out, "residual: mean q3 - pd_q_ref over the last second "
             "(t=9.0000..10.0000 s, 997 rows, tracking, done) +0.115 deg "
             "(+1.31 counts)")
    # the row intervals from the marker's row: 4 ms once (rows 9499 ->
    # 9503), exactly 2 ms once (not over)
    iv = r["intervals"]
    near(iv["largest_ms"], 4.0)
    near(iv["largest_at_t"], 9.503)
    assert iv["over_2ms"] == 1 and iv["not_given"] == 0, iv
    assert iv["pairs"] == 10000 - MARKER - len(MISSING), iv
    has(out, "row intervals (feedback_time stamps, from the marker's row): "
             "largest 4.000 ms ending at t=9.5030 s, 1 over 2 ms of 7996")
    has(out, "motion stop: did not fire")
    assert r["motion_stop"] is None
    assert lines[-1] == ("contact is not recorded: this reports the rows, "
                         "not whether the hands were off"), lines[-1]

    # The envelope is armed on the engaging row (2001) and gives no speed
    # before a sample 50 ms older exists: joint 4 stepping 0.05 rad on row
    # 2010 is first seen on row 2051, against the engaging row's sample
    # (1.0 rad/s), never against the rows before the engagement (which
    # would show it from row 2010).
    path = write_log(d, "early.csv", end=2100, j4_step=2010)
    r = report(path)
    f50 = r["speed"]["fastest_50ms"]
    assert f50["joint"] == 4, f50
    near(f50["value"], 1.0, 1e-6)
    near(f50["t"], 2.051)
    has(text(path), "speed: fastest 50 ms mean speed after the marker "
        "+1.0000 rad/s on joint 4 at t=2.0510 s, the stop limit 4 rad/s; "
        "the elbow's peak 10 ms encoder speed 0 (it never moved)")
    path = write_log(d, "still.csv", end=2100)
    near(report(path)["speed"]["fastest_50ms"]["value"], 0.0)
    assert "speed: fastest 50 ms mean speed after the marker 0 (no arm " \
        "joint moved)" in text(path)
    path = write_log(d, "tiny.csv", end=2040)
    r = report(path)
    assert r["speed"]["fastest_50ms"] is None, r["speed"]
    assert "speed: fastest 50 ms mean speed after the marker none (under 50 " \
        "ms of rows)" in text(path)

    # NOT ARRIVED: the rest broke the watch; held from the deciding row.
    path = write_log(d, "not_arrived.csv", state=states_until(REST[1], 6),
                     summary={"state": "6", "motion_t0": "-1",
                              "arrival_joint": "3", "arrival_value":
                              "0.100000", "arrival_t": "6.000000"})
    r, out = report(path), text(path)
    assert r["outcome"] == "NOT ARRIVED"
    has(out, "outcome: NOT ARRIVED")
    has(out, "  the arrival watch broke at t=6.000 s: position +0.100000 rad "
             "(+5.73 deg) off the first frame; the elbow held at the deciding "
             "reading")
    assert r["arrival"]["state"] == "not arrived" and r["motion"] is None
    assert "arrival: on the deciding row (t=6.5010 s, not arrived) q3 - " \
        "first_rad +0.264 deg (+3.00 counts); the watch allows 5.00 deg and " \
        "0.5 rad/s; track_summary's arrival reading: position +0.100000 at " \
        "t=6.000 s" in out, out
    has(out, "motion: not reached")
    near(r["applied_steps"]["home_to_rest"]["delta"], -0.3, 1e-9)
    assert r["applied_steps"]["rest_to_motion"] is None
    # by the velocity estimate
    path = write_log(d, "not_arrived_speed.csv",
                     state=states_until(REST[1], 6),
                     summary={"state": "6", "motion_t0": "-1",
                              "arrival_joint": "3", "arrival_by_speed": "1",
                              "arrival_value": "-0.600000",
                              "arrival_t": "6.200000"})
    has(text(path), "  the arrival watch broke at t=6.200 s: velocity "
                    "estimate -0.600000 rad/s; the elbow held at the deciding "
                    "reading")

    # TRACK LOST during the motion (held from row 8001) and during the home
    # move (held from row 5301).
    lost = {"state": "7", "loss_joint": "3", "loss_error": "-0.400000",
            "loss_since": "7.500000", "loss_t": "8.001000"}
    path = write_log(d, "lost.csv", state=states_until(8000, 7),
                     summary=lost)
    r, out = report(path), text(path)
    assert r["outcome"] == "TRACK LOST"
    has(out, "outcome: TRACK LOST")
    has(out, "  the elbow -0.4000 rad (-22.92 deg) off its reference since "
             "t=7.500 s, held at t=8.001 s during the motion")
    assert r["motion"]["rows"] == 8000 - MOTION[0] + 1, r["motion"]["rows"]
    path = write_log(d, "lost_home.csv", state=states_until(5300, 7),
                     summary=dict(lost, motion_t0="-1",
                                  loss_error="0.360000", loss_since="4.800000",
                                  loss_t="5.301000"))
    r, out = report(path), text(path)
    assert r["outcome"] == "TRACK LOST"
    has(out, "  the elbow +0.3600 rad (+20.63 deg) off its reference since "
             "t=4.800 s, held at t=5.301 s during the home move")
    assert r["arrival"] is None and r["motion"] is None
    has(out, "arrival: not reached")
    assert r["applied_steps"]["home_to_rest"] is None

    # MOTION STOP during the rest: the run ends on row 6000.
    stop = ("stopped=1 kind=speed joint=3 value=2.500000 limit=2.000000 "
            "t=6.0000")
    path = write_log(d, "stop.csv", end=6000, stop=stop,
                     summary={"state": "3", "motion_t0": "-1"})
    r, out = report(path), text(path)
    assert r["outcome"] == "MOTION STOP"
    has(out, "outcome: MOTION STOP")
    has(out, "  the motion stop ended the run at t=6.000 s during the rest "
             "(track_summary state=3, rest)")
    has(out, "motion stop: fired at t=6.0000 s, joint 3 speed +2.5000 against "
             "2")
    assert r["motion_stop"] == {"kind": "speed", "joint": 3, "value": 2.5,
                                "limit": 2.0, "t": 6.0}, r["motion_stop"]
    # a motion stop after the track completed (a floating joint in the
    # final hold): the stop is the outcome, the completed motion its detail
    late = stop.replace("t=6.0000", "t=10.0000")
    path = write_log(d, "stop_after.csv", stop=late)
    r, out = report(path), text(path)
    assert r["outcome"] == "MOTION STOP", r["outcome"]
    lines = out.splitlines()
    assert lines[1] == "outcome: MOTION STOP", lines[:3]
    assert "outcome: COMPLETED" not in out
    has(out, "  the motion stop ended the run at t=10.000 s after the motion "
             "(followed from t=6.501 s to its end), in the hold that "
             "follows it (track_summary state=5, done)")
    has(out, "motion stop: fired at t=10.0000 s, joint 3 speed +2.5000 "
             "against 2")
    # ... and on a bad sample as well: still the stop
    path = write_log(d, "stop_after_bad.csv", stop=late,
                     summary={"bad_sample": "1"})
    out = text(path)
    assert out.splitlines()[1] == "outcome: MOTION STOP", out.splitlines()[:3]
    assert "to its end on a bad sample), in the hold" in out, out

    # BAD SAMPLE: the motion ended on a value that is not a number; never
    # COMPLETED.
    path = write_log(d, "bad.csv", summary={"bad_sample": "1"})
    r, out = report(path), text(path)
    assert r["outcome"] == "BAD SAMPLE", r["outcome"]
    assert out.splitlines()[1] == "outcome: BAD SAMPLE", out.splitlines()[:3]
    assert "COMPLETED" not in out
    has(out, "  the motion gave a value that is not a number: followed from "
             "t=6.501 s until then, the last tracking row's reference held "
             "(track_summary bad_sample=1)")

    # REFUSED: every row in state 0, the reference the anchor.
    for refused, why in (
            ("1", "the anchor outside the elbow's soft limits"),
            ("2", "the track does not fit the evaluation window from the "
                  "anchor"),
            ("0", "the controller did not set it")):
        path = write_log(d, f"refused{refused}.csv", end=6000,
                         state=lambda k: 0,
                         summary={"set": "0", "refused": refused,
                                  "state": "0", "t_start": "-1",
                                  "home_T": "-1", "motion_t0": "-1"})
        r, out = report(path), text(path)
        assert r["outcome"] == "REFUSED", (refused, r["outcome"])
        has(out, f"  {why} (track_summary set=0 refused={refused}); the elbow "
                 "held at the anchor")
        has(out, "home move: not reached")

    # ENDED BEFORE THE MOTION: pending, in the home move, on the marker's
    # row (no engaging row: the track never decided).
    path = write_log(d, "pending.csv", end=4000, summary={"state": "1"})
    r, out = report(path), text(path)
    assert r["outcome"] == "ENDED BEFORE THE MOTION"
    has(out, "  the run ended in the wait for the home move (track_summary "
             "state=1, pending)")
    path = write_log(d, "in_home.csv", end=5200, summary={"state": "2"})
    out = text(path)
    has(out, "outcome: ENDED BEFORE THE MOTION")
    has(out, "  the run ended in the home move (track_summary state=2, home)")
    path = write_log(d, "marker_row.csv", end=MARKER,
                     summary={"set": "0", "state": "0"})
    r, out = report(path), text(path)
    assert r["outcome"] == "ENDED BEFORE THE MOTION" and r["speed"] is None
    has(out, "  the run ended on the release marker's row, before the PD "
             "engaged (track_summary set=0)")
    has(out, "speed: not reached (no engaging row)")

    # ENDED DURING THE MOTION: the run ends on row 7000.
    path = write_log(d, "during.csv", end=7000, summary={"state": "4"})
    out = text(path)
    has(out, "outcome: ENDED DURING THE MOTION")
    has(out, "  the run ended in the motion (from t=6.501 s)")

    # Another joint: the flex (joint 5) with the elbow's motion on q5 and
    # q3 still. Every figure as the elbow's (the same rows), read from q5
    # and named "the flex"; the other joints now list joint 3 and not 5.
    path = write_log(d, "flex.csv", joint=5)
    r, out = report(path), text(path)
    elbow_r = report(str(pathlib.Path(d) / "completed.csv"))
    assert r["joint"] == 5 and r["outcome"] == "COMPLETED", r["outcome"]
    for key in ("home", "arrival", "motion", "peaks", "bound_rows",
                "applied_steps", "residual", "intervals", "motion_stop"):
        assert r[key] == elbow_r[key], (key, r[key], elbow_r[key])
    swapped = dict(elbow_r["speed"]["per_joint_50ms"])
    swapped["3"], swapped["5"] = swapped["5"], swapped["3"]
    assert r["speed"] == dict(elbow_r["speed"], per_joint_50ms=swapped), \
        (r["speed"], elbow_r["speed"])
    oj = {int(j): x for j, x in r["other_joints"].items()}
    assert sorted(oj) == [0, 1, 2, 3, 4, 6], sorted(oj)
    near(oj[3]["deg"], 0.0)
    lines = out.splitlines()
    assert lines[0].startswith(f"{path}: x7_pd --track on the flex (q5); "), \
        lines[0]
    assert "elbow" not in out and "q3 -" not in out, out
    has(out, "home move: from the anchor -1.400000 rad, -0.100000 rad "
             "(-5.73 deg) over home_T 0.500000 s (rows t=5.0010..5.5000 s); "
             "largest q5 - pd_q_ref +0.286 deg at t=5.2500 s")
    has(out, "speed: fastest 50 ms mean speed after the marker +1.0000 "
             "rad/s on joint 4 at t=7.0000 s, the stop limit 4 rad/s; the "
             "flex's peak 10 ms encoder speed 4.0800 rad/s at t=7.9900 s")
    has(out, "other joints from the marker (largest): j0 +0.00 deg, j1 -1.15 "
             "deg, j2 +0.00 deg, j3 +0.00 deg, j4 +2.86 deg, j6 +0.00 deg")
    # ... its outcomes name it: NOT ARRIVED, TRACK LOST, REFUSED
    path = write_log(d, "flex_not_arrived.csv", joint=5,
                     state=states_until(REST[1], 6),
                     summary={"state": "6", "motion_t0": "-1",
                              "arrival_joint": "5", "arrival_value":
                              "0.100000", "arrival_t": "6.000000"})
    r, out = report(path), text(path)
    assert r["outcome"] == "NOT ARRIVED"
    has(out, "  the arrival watch broke at t=6.000 s: position +0.100000 rad "
             "(+5.73 deg) off the first frame; the flex held at the deciding "
             "reading")
    assert "arrival: on the deciding row (t=6.5010 s, not arrived) q5 - " \
        "first_rad +0.264 deg (+3.00 counts)" in out, out
    path = write_log(d, "flex_lost.csv", joint=5,
                     state=states_until(8000, 7),
                     summary=dict(lost, loss_joint="5"))
    has(text(path), "  the flex -0.4000 rad (-22.92 deg) off its reference "
                    "since t=7.500 s, held at t=8.001 s during the motion")
    path = write_log(d, "flex_refused.csv", joint=5, end=6000,
                     state=lambda k: 0,
                     summary={"set": "0", "refused": "1", "state": "0",
                              "t_start": "-1", "home_T": "-1",
                              "motion_t0": "-1"})
    has(text(path), "  the anchor outside the flex's soft limits "
                    "(track_summary set=0 refused=1); the flex held at the "
                    "anchor")
    # the pan (joint 0) and the wrist (joint 6) are named alike
    for j, word in ((0, "pan"), (6, "wrist")):
        out = text(write_log(d, f"joint{j}.csv", joint=j))
        assert out.splitlines()[0].endswith(
            f"x7_pd --track on the {word} (q{j}); a plain report, no "
            "verdict"), out.splitlines()[0]
        assert f"the {word}'s peak 10 ms encoder speed 4.0800 rad/s" in out

    # x7_pd --gains (gains=own ending the "# pd:" line, the run's own
    # friction level and effort limit on the "# track:" line): read as any
    # track log, on the pan; every figure and line the same as the table's
    # log but the log's name
    figures = " ff_friction_nm=0.1 effort_limit_nm=1.5"
    table = write_log(d, "table_pan.csv", joint=0, track_figures=figures)
    own = write_log(d, "own_pan.csv", joint=0,
                    setting="kp=16 kd=0.25 cap_nm=2", gains="own",
                    track_figures=" ff_friction_nm=0.4 effort_limit_nm=3")
    r_table, r_own = report(table), report(own)
    assert r_own["outcome"] == "COMPLETED", r_own["outcome"]
    assert {k: v for k, v in r_own.items() if k != "log"} == \
        {k: v for k, v in r_table.items() if k != "log"}, (r_own, r_table)
    assert text(own).replace(own, table) == text(table)

    # NO RELEASE MARKER: released never 1.
    path = write_log(d, "no_marker.csv", end=4000, marker=False,
                     state=lambda k: 0,
                     summary={"set": "0", "state": "0"})
    r, out = report(path), text(path)
    assert r["outcome"] == "NO RELEASE MARKER" and r["intervals"] is None
    has(out, "outcome: NO RELEASE MARKER")
    has(out, "  released never goes from 0 to 1")

    # Refused logs (exit 1) and wrong arguments (exit 2).
    def refused(path, words):
        r = run(path)
        assert r.returncode == 1 and words in r.stderr, (path, r.stderr)
        assert r.stdout == "", r.stdout

    refused(write_log(d, "hold.csv", motion="hold"),
            "motion=hold, not a track run (x7_pd --track)")
    refused(write_log(d, "float.csv", pd_line=False),
            "not an x7_pd log (pd/pd_summary lines)")
    refused(write_log(d, "no_track.csv", track_line=False),
            "a track log (motion=track) without one \"# track:\" and one "
            "\"# track_summary:\" line")
    refused(write_log(d, "no_state.csv", columns=COLUMNS[:-1]),
            "no column pd_track_state")
    refused(write_log(d, "bad_summary.csv", summary={"home_T": "x"}),
            "the \"# track_summary:\" line has a value that is not a number")
    refused(write_log(d, "empty.csv", rows=False), "no rows")
    refused(str(pathlib.Path(d) / "missing.csv"), "No such file")
    r = run()
    assert r.returncode == 2 and "usage" in r.stderr, r.stderr
    r = run("a.csv", "b.csv")
    assert r.returncode == 2 and "usage" in r.stderr, r.stderr


# x7_pd --joint all --track: every arm joint on its own column (the
# docstring's all-joint logs).
ARM_FIRST = [round(-1.5 + 0.1 * j, 6) for j in range(7)]
STILL = 2  # the twist: its column rests on its first frame
ARM_PD = ("pd_q_ref", "pd_dq_ref", "pd_v", "pd_tau", "pd_ddq_ref",
          "pd_ff_model", "pd_tau_ff", "pd_tau_applied", "pd_flags")
ARM_COLUMNS = (["t", "feedback_time", "released"]
               + [f"q{j}" for j in range(8)]
               + [f"{c}{j}" for j in range(7) for c in ARM_PD]
               + ["pd_track_state"])
ARM_SUMMARY = {
    "set": "1", "refused": "0", "state": "5", "t_start": "5.000000",
    "home_T": "0.500000", "motion_t0": "6.501000", "arrival_joint": "-1",
    "arrival_by_speed": "0", "arrival_value": "0.000000", "arrival_t": "-1",
    "loss_joint": "-1", "loss_error": "0.000000", "loss_since": "-1",
    "loss_t": "-1", "stall_joint": "-1", "stall_progress": "0.000000",
    "stall_error": "0.000000", "stall_since": "-1", "stall_t": "-1",
    "bad_sample": "0"}
PAN_CAP = {0: (range(5300, 5310), -0.7)}


def arm_reference(j, k, state):
    first = ARM_FIRST[j]
    if state in (0, 1):
        return first + 0.1
    if state == 2:
        return first + 0.1 - 0.1 * (k - HOME[0] + 1) / 500.0
    if state == 4 and j != STILL:
        return first + 0.1 * (1.0 - abs(k - 7751) / 1250.0)
    return first  # rest, the twist's motion, after (last_rad = first_rad)


def arm_dq_ref(j, k, state):
    if state != 4 or j == STILL or k in (MOTION[0], 7751):
        return 0.0
    return 0.08 if k < 7751 else -0.08


def arm_reading(j, k, state, ref):
    first = ARM_FIRST[j]
    if state in (0, 1):
        return first + 0.1  # the anchor
    if state == 2:
        return ref + (0.005 if k == 5250 else 0.002)
    if state == 3 or (state == 4 and k == MOTION[0]):
        return first + (j + 1) * LSB
    if state == 4:
        return ref + (-0.03 - 0.001 * j if k == 8000 + 10 * j else 0.01)
    return ref + 0.002  # after the motion


def write_arm_log(d, name, *, state=default_state, summary=None,
                  motion="track", readings=None, capped=PAN_CAP,
                  pd_lines=range(7), columns=ARM_COLUMNS, end=10000):
    """An x7_pd --joint all log (run_mode arm-pd) on the rows above. A held
    row (state 6 or 7) reads, and is referenced at, each joint's reading
    of the row before the first; readings: {joint: f(k, q) -> its reading
    on row k, q the pattern's}; capped: {joint: (rows, pd_tau there)}, its
    cap's rows (pd_tau 0 elsewhere); pd_lines: the joints given a
    "# pd_joint:" line; summary: track_summary keys over ARM_SUMMARY's (a
    None value drops the key)."""
    readings = readings or {}
    lines = ["# run_mode: arm-pd", "# loop: reply",
             "# pd: joints=0-6 level=A vel_tau_s=0.003 vel_hyst_rad=0 "
             f"vel_res_tau_s=0 ramp_s=0.5 motion={motion} move_delay_s=3 "
             "anchor=release"]
    for j in pd_lines:
        first = ARM_FIRST[j]
        top = first if j == STILL else round(first + 0.1, 6)
        lines.append(f"# pd_joint: joint={j} name={JOINT_NAMES[j]} kp=8 "
                     f"kd=0.25 cap_nm=1 gains=table first_rad={first:.9g} "
                     f"last_rad={first:.9g} min_rad={first:.9g} "
                     f"max_rad={top:.9g} peak_speed_rad_s=0.08 "
                     "peak_accel_rad_s2=0 ff_rotor_kgm2=0.02 "
                     "ff_friction_nm=0.1 ff_limit_nm=1 effort_limit_nm=1.5")
    lines.append("# track: file_sha256=" + "0" * 64 + " frames=251 "
                 "frame_dt_s=0.01 duration_s=2.5 speed=1 smooth_window=5 "
                 "smooth_passes=3 rest_frames=20 start_delay_s=3 "
                 "home_peak_speed_rad_s=0.25 home_peak_accel_rad_s2=1 "
                 "home_rest_s=1 arrival_tol_rad=0.0872664626 "
                 "arrival_dwell_s=0.5 arrival_speed_rad_s=0.5 "
                 "loss_error_rad=0.34906585 loss_time_s=0.5 stall_time_s=1 "
                 "stall_progress_rad=0.00872664626 ff_model=1 "
                 "ff_blend_rad_s=0.02 speed_stop_rad_s=4 tail_s=1")
    lines.append("# motion_stop: displacement_rad=none speed_rad_s=4 "
                 "speed_window_s=0.05 joints=0-6 from=release")
    lines.append(",".join(columns))
    held, last = None, [0.0] * 7
    for k in range(end + 1):
        s = state(k)
        q = [0.0] * 8
        q[7] = 0.5 * math.sin(k / 300.0)
        cell = {"t": f"{k / 1000:.4f}",
                "feedback_time": f"{1000 + k / 1000:.6f}",
                "released": str(int(k >= MARKER)),
                "pd_track_state": str(s)}
        if s in (6, 7) and held is None:
            held = list(last)
        for j in range(7):
            if held is not None:
                ref = q[j] = held[j]
            else:
                ref = arm_reference(j, k, s)
                q[j] = arm_reading(j, k, s, ref)
                if j in readings:
                    q[j] = readings[j](k, q[j])
            last[j] = q[j]
            rows_capped, tau_capped = capped.get(j, ((), 0.0))
            cap = k in rows_capped
            flags = (int(cap) | (2 if j == 6 and 7300 <= k <= 7302 else 0)
                     | (4 if j == 6 and k == 8500 else 0))
            cell.update({
                f"pd_q_ref{j}": f"{ref:.6f}",
                f"pd_dq_ref{j}": "0.000000" if held is not None
                else f"{arm_dq_ref(j, k, s):.6f}",
                f"pd_v{j}": "0.000000",
                f"pd_tau{j}": f"{tau_capped if cap else 0.0:.9f}",
                f"pd_ddq_ref{j}": "0.000000000",
                f"pd_ff_model{j}": "0.000000000",
                f"pd_tau_ff{j}": "0.000000000",
                f"pd_tau_applied{j}": "0.000000000",
                f"pd_flags{j}": str(flags)})
        cell.update({f"q{j}": f"{q[j]:.6f}" for j in range(8)})
        if k not in MISSING:
            lines.append(",".join(cell[c] for c in columns))
    lines.append("# reply_paced: end=observer_veto rows=9997")
    lines.append("# pd_summary: engaged=1 engage_t=2.001000")
    for j in range(7):
        lines.append(f"# pd_joint_summary: joint={j} clamped_updates=0 "
                     "ff_clamped_updates=0 effort_clamped_updates=0 "
                     "limiter_clamped_rows=0 limiter_gated_rows=0")
    fields = dict(ARM_SUMMARY, **(summary or {}))
    lines.append("# track_summary: " + " ".join(
        f"{k}={v}" for k, v in fields.items() if v is not None))
    lines.append(f"# motion_stop_summary: {STOP_NONE} armed=1 "
                 "max_displacement_rad=0,0,0,0,0,0,0 "
                 "max_speed_rad_s=0,0,0,0,0,0,0")
    path = pathlib.Path(d) / name
    path.write_text("\n".join(lines) + "\n")
    return str(path)


def motion_figures(j):
    """The hand figures of joint j's motion in the completed run: its
    errors on rows 6501..9000 are (j + 1) counts on the first, the dip on
    row 8000 + 10 j and 0.01 rad elsewhere; the moving rows leave out the
    first and the apex (7751)."""
    dip = -0.03 - 0.001 * j
    first = (j + 1) * LSB
    rms = math.sqrt((first ** 2 + dip ** 2 + 2498 * 0.01 ** 2) / 2500)
    moving = math.sqrt((dip ** 2 + 2497 * 0.01 ** 2) / 2498)
    mean = (first + dip + 2498 * 0.01) / 2500
    # the fastest 50 ms: the dip's row against the row 50 ms before (the
    # reference 4 mrad lower on a moving column)
    fast = ((0.0 if j == STILL else -0.004) + dip - 0.01) / 0.05
    return dip, rms, moving, mean, fast


with tempfile.TemporaryDirectory() as d:
    # COMPLETED: every joint's block.
    path = write_arm_log(d, "arm_completed.csv")
    r, out = report(path), text(path)
    lines = out.splitlines()
    assert lines[0] == (f"{path}: x7_pd --joint all --track on every arm "
                        "joint (q0 to q6); a plain report, no verdict"), \
        lines[0]
    assert lines[1:3] == ["outcome: COMPLETED", "  the motion followed from "
                          "t=6.501 s to its end, its last frame held"], \
        lines[1:3]
    assert r["outcome"] == "COMPLETED" and "joint" not in r, r["outcome"]
    has(out, "home move: one for every arm joint over home_T 0.500000 s "
             "(rows t=5.0010..5.5000 s)")
    has(out, "motion: 2500 rows, t=6.5010..9.0000 s")
    has(out, "watches (track_summary state=5, done):")
    has(out, "  arrival  within 5.00 deg and 0.5 rad/s: no joint named")
    has(out, "  loss     20.00 deg for 0.5 s: no joint named")
    has(out, "  stall    0.50 deg the way it is pushed in 1 s: no joint named")
    # the run's fastest 50 ms: the wrist's dip (row 8060), 1.0 rad/s down
    f50 = r["speed"]["fastest_50ms"]
    assert f50["joint"] == 6, f50
    near(f50["value"], -1.0, 1e-6)
    near(f50["t"], 8.06)
    has(out, "speed: fastest 50 ms mean speed after the marker -1.0000 rad/s "
             "on joint 6 at t=8.0600 s, the stop limit 4 rad/s")
    has(out, "residual (each joint's below): the log's last second, "
             "t=9.0000..10.0000 s, 997 rows, tracking, done")
    assert [x["joint"] for x in r["joints"]] == list(range(7))
    for x in r["joints"]:
        j = x["joint"]
        assert x["name"] == JOINT_NAMES[j], x["name"]
        assert f"{JOINT_NAMES[j]} (joint {j}): first frame " in out, j
        h = x["home"]
        near(h["anchor"], ARM_FIRST[j] + 0.1, 1e-9)
        near(h["distance_rad"], -0.1, 1e-9)
        near(h["largest_error_deg"], math.degrees(0.005), 1e-4)
        near(h["largest_error_t"], 5.25)
        # the pan's cap: rows 5300..5309 push down, the watch from row 5301
        # to 5310 (its reading 1.8 mrad closer: never 0.5 deg)
        near(h["stall_watch_s"], 0.009 if j == 0 else 0.0, 1e-9)
        # every reading follows its reference: none stands
        near(h["standing_s"], 0.0)
        a = x["arrival"]
        near(a["t"], 6.501)
        near(a["counts"], j + 1, 2e-3)
        assert a["state"] == "tracking", a
        m = x["motion"]
        dip, rms, moving, mean, fast = motion_figures(j)
        assert m["rows"] == 2500, m["rows"]
        near(m["largest_deg"], math.degrees(dip), 1e-4)
        near(m["largest_t"], 8.0 + 0.01 * j)
        near(m["rms_deg"], math.degrees(rms), 1e-4)
        if j == STILL:
            assert m["moving_rows"] == 0 and m["rms_moving_deg"] is None, m
        else:
            assert m["moving_rows"] == 2498, m["moving_rows"]
            near(m["rms_moving_deg"], math.degrees(moving), 1e-4)
        near(m["mean_deg"], math.degrees(mean), 1e-4)
        near(m["end_deg"], math.degrees(0.01), 1e-4)
        near(m["end_t"], 9.0)
        near(m["stall_watch_s"], 0.0)
        # The time standing: the made motion's reference leaves at 0.08
        # rad/s on its second row with the rest's readings still behind
        # it, so that row (1 ms) counts by the definition. The rest's
        # reading is j + 1 counts off, the motion's 0.01 rad (6.5 counts):
        # the forearm's step between them is under two counts and the
        # flex's and the wrist's under one, so their readings stay within
        # a rounded count for some more rows (the reference goes a count
        # in 19 rows). Nothing later counts.
        near(m["standing_s"], (0.001, 0.001, 0.0, 0.001, 0.002, 0.017,
                               0.033)[j], 1e-9)
        near(m["fastest_50ms"]["value"], fast, 1e-6)
        near(m["fastest_50ms"]["t"], 8.0 + 0.01 * j)
        near(m["ref_min_rad"], ARM_FIRST[j], 1e-9)
        near(m["ref_max_rad"], ARM_FIRST[j] + (0 if j == STILL else 0.1),
             1e-6)
        assert x["bound_rows"] == {
            "pd_clamped": 10 if j == 0 else 0,
            "pd_ff_clamped": 3 if j == 6 else 0,
            "pd_effort_clamped": 1 if j == 6 else 0}, (j, x["bound_rows"])
        res = x["residual"]
        assert res["rows"] == 997, res
        near(res["mean_deg"], math.degrees((0.01 + 996 * 0.002) / 997), 1e-5)
    # the pan's block, line by line (its motion's RMS, mean and fastest 50 ms
    # those of motion_figures(0))
    i = lines.index("pan (joint 0): first frame -1.500000 rad (-85.94 deg), "
                    "last -1.500000 rad, range -1.500000..-1.400000 rad")
    assert lines[i + 1:i + 7] == [
        "  home move: from the anchor -1.400000 rad, -0.100000 rad (-5.73 "
        "deg); largest q0 - pd_q_ref0 +0.286 deg at t=5.2500 s; standing 0 "
        "s; on the stall watch 0.0090 s",
        "  arrival: on the deciding row (t=6.5010 s, tracking) q0 - "
        "first_rad +0.088 deg (+1.00 counts)",
        "  motion: q0 - pd_q_ref0 largest -1.719 deg at t=8.0000 s (1.499 s "
        "into the motion; reference -1.419920 rad, reading -1.449920 rad); "
        "RMS 0.574 deg over its 2500 rows, 0.574 deg over the 2498 moving "
        "(pd_dq_ref0 not 0); mean +0.572 deg; at its end (t=9.0000 s) "
        "+0.573 deg",
        "  motion: standing 0.0010 s; on the stall watch 0 s; fastest 50 ms mean "
        "speed -0.8800 rad/s at t=8.0000 s; the reference's range -1.500000..-1.400000 rad (its "
        "column's -1.500000..-1.400000)",
        "  bounds acted: the PD's cap (pd_flags0 bit 0) on 10 rows, the "
        "feedforward's bound (pd_flags0 bit 1) on 0 rows, the effort limit "
        "(pd_flags0 bit 2) on 0 rows",
        "  residual: mean q0 - pd_q_ref0 over the last second +0.115 deg "
        "(+1.31 counts)"], lines[i + 1:i + 7]
    assert lines[i + 7].startswith("tilt (joint 1): first frame -1.400000 "), \
        lines[i + 7]
    # the twist's still column: no moving row
    assert any(line.startswith("  motion: q2 - pd_q_ref2 largest ")
               and "; RMS 0.574 deg over its 2500 rows, no moving row "
               "(pd_dq_ref2 not 0); " in line for line in lines), out
    has(out, "  bounds acted: the PD's cap (pd_flags6 bit 0) on 0 rows, the "
             "feedforward's bound (pd_flags6 bit 1) on 3 rows, the effort "
             "limit (pd_flags6 bit 2) on 1 rows")
    assert lines[-3:] == [
        "row intervals (feedback_time stamps, from the marker's row): "
        "largest 4.000 ms ending at t=9.5030 s, 1 over 2 ms of 7996",
        "motion stop: did not fire",
        "contact is not recorded: this reports the rows, not whether the "
        "hands were off"], lines[-3:]

    # TRACK STALLED: the tilt at its cap pushing up from row 7000, its
    # reading still; held from row 8001 (its error there -0.03016 rad).
    # The flex at its cap pushing down from row 7200, its reading 0.01 rad
    # lower on rows 7500 and 7800 (the watch starts again each time).
    tilt_still = ARM_FIRST[1] + 0.1 * (1.0 - abs(6999 - 7751) / 1250.0) + 0.01
    flex_base = ARM_FIRST[5] + 0.1 * (1.0 - abs(7199 - 7751) / 1250.0) + 0.01

    def tilt(k, q):
        return tilt_still if k >= 7000 else q

    def flex(k, q):
        return flex_base - 0.01 * ((k - 7200) // 300) if k >= 7200 else q
    caps = {**PAN_CAP, 1: (range(7000, 8001), 1.0),
            5: (range(7200, 8000), -0.5)}
    stall = {"state": "7", "stall_joint": "1", "stall_progress": "0.000000",
             "stall_error": "-0.030160", "stall_since": "7.001000",
             "stall_t": "8.001000"}
    path = write_arm_log(d, "arm_stall.csv", state=states_until(8000, 7),
                         summary=stall, readings={1: tilt, 5: flex},
                         capped=caps)
    r, out = report(path), text(path)
    assert r["outcome"] == "TRACK STALLED", r["outcome"]
    assert out.splitlines()[1:3] == [
        "outcome: TRACK STALLED",
        "  the tilt (joint 1) at its feedback cap from t=7.001 s without "
        "moving the way it was pushed: +0.000000 rad (+0.00 deg) that way, "
        "-0.0302 rad "
        "(-1.73 deg) off its reference; every arm joint held at t=8.001 s "
        "during the motion"], out.splitlines()[1:3]
    has(out, "watches (track_summary state=7, held):")
    has(out, "  stall    0.50 deg the way it is pushed in 1 s: the tilt (joint 1), "
             "progress "
             "+0.000000 rad (+0.00 deg), error -0.030160 rad (-1.73 deg), "
             "since t=7.001 s, at t=8.001 s")
    has(out, "motion: 1500 rows, t=6.5010..8.0000 s")
    stalled = {x["joint"]: x["motion"]["stall_watch_s"] for x in r["joints"]}
    near(stalled.pop(1), 1.0, 1e-9)   # rows 7001..8001
    near(stalled.pop(5), 0.299, 1e-9)  # rows 7500..7799
    assert all(v == 0.0 for v in stalled.values()), stalled
    # The time standing is another figure (the encoder's, the reference at
    # 0.08 rad/s). The tilt's reading is still from row 7000, so the 0.2 s
    # before a row are still from row 7200 to the motion's last row, 8000:
    # 801 rows. The flex's reading is still for 0.3 s at a time between
    # steps of 0.01 rad (6.5 counts): rows 7400..7500 and 7700..7800 and
    # row 8000, 203 rows. To each: the completed run's rows at the motion's
    # start (1 ms the tilt, 17 ms the flex), and, the made readings not
    # being on the encoder's grid, the 19 to 38 rows in which the moving
    # reading before the first still row stays within one rounded count
    # (the stretch begins that much earlier). The exact figures are
    # standing_time's on made rows below.
    standing = {x["joint"]: x["motion"]["standing_s"] for x in r["joints"]}
    tilt_standing, flex_standing = standing.pop(1), standing.pop(5)
    assert 0.802 + 0.018 <= tilt_standing <= 0.802 + 0.039, tilt_standing
    assert 0.220 + 0.018 <= flex_standing <= 0.220 + 0.039, flex_standing
    for joint, v in standing.items():
        near(v, (0.001, None, 0.0, 0.001, 0.002, None, 0.033)[joint], 1e-9)

    # standing_time on made rows (1 ms apart; a count is 1.534 mrad): a
    # still reading under a reference at 0.1 rad/s stands from the row 0.2 s
    # after the first; a reference at exactly 0.05 rad/s gives none; one
    # count of flicker changes nothing; a step of two counts on row 500
    # ends it for the rows whose 0.2 s hold both levels, rows 501..699
    # (500 looks back on the old level alone, 700 on the new).
    tt = [0.001 * k for k in range(1001)]
    every = range(1, 1001)
    still, fast, slow = [0.3] * 1001, [0.1] * 1001, [0.05] * 1001
    near(pd_track.standing_time(tt, still, fast, every), 0.801, 1.5e-3)
    near(pd_track.standing_time(tt, still, slow, every), 0.0)
    near(pd_track.standing_time(tt, still, [-0.1] * 1001, every), 0.801,
         1.5e-3)
    count = 2.0 * math.pi / 4096.0
    flicker = [0.3 + count * (k % 2) for k in range(1001)]
    near(pd_track.standing_time(tt, flicker, fast, every), 0.801, 1.5e-3)
    step = [0.3 + (2.0 * count if k >= 500 else 0.0) for k in range(1001)]
    near(pd_track.standing_time(tt, step, fast, every), 0.602, 1.5e-3)
    near(pd_track.standing_time(tt, still, fast, range(300, 400)), 0.1,
         1e-9)
    tilt_r = r["joints"][1]
    near(tilt_r["motion"]["end_deg"], math.degrees(
        tilt_still - (ARM_FIRST[1] + 0.1 * (1.0 - 249 / 1250.0))), 1e-4)
    assert tilt_r["bound_rows"]["pd_clamped"] == 1001, tilt_r["bound_rows"]
    assert r["joints"][5]["bound_rows"]["pd_clamped"] == 800
    assert any(line.startswith(
        f"  motion: standing {tilt_r['motion']['standing_s']:.4f} s; on the "
        "stall watch 1.0000 s; fastest ") for line in out.splitlines()), out
    assert any("; on the stall watch 0.2990 s; " in line
               for line in out.splitlines()), out
    # every joint held on its reading of row 8000: no residual
    for x in r["joints"]:
        near(x["residual"]["mean_deg"], 0.0, 1e-9)

    # TRACK LOST (the loss watch on the forearm, the tilt capped as above):
    # the loss watch decides first, so the hold row did not run the stall
    # watch: the tilt's time stalled ends on row 8000
    path = write_arm_log(d, "arm_lost.csv", state=states_until(8000, 7),
                         summary={"state": "7", "loss_joint": "4",
                                  "loss_error": "-0.400000",
                                  "loss_since": "7.500000",
                                  "loss_t": "8.001000"},
                         readings={1: tilt}, capped=caps)
    r, out = report(path), text(path)
    assert r["outcome"] == "TRACK LOST", r["outcome"]
    has(out, "  the forearm (joint 4) -0.4000 rad (-22.92 deg) off its "
             "reference since t=7.500 s, every arm joint held at t=8.001 s "
             "during the motion")
    has(out, "  loss     20.00 deg for 0.5 s: the forearm (joint 4), error "
             "-0.400000 rad (-22.92 deg) since t=7.500 s, at t=8.001 s")
    near(r["joints"][1]["motion"]["stall_watch_s"], 0.999, 1e-9)

    # NOT ARRIVED on the elbow: every joint held at its deciding reading
    path = write_arm_log(d, "arm_not_arrived.csv",
                         state=states_until(REST[1], 6),
                         summary={"state": "6", "motion_t0": "-1",
                                  "arrival_joint": "3",
                                  "arrival_value": "0.100000",
                                  "arrival_t": "6.000000"})
    r, out = report(path), text(path)
    assert r["outcome"] == "NOT ARRIVED", r["outcome"]
    has(out, "  the arrival watch broke at t=6.000 s on the elbow (joint 3): "
             "position +0.100000 rad (+5.73 deg) off the first frame; every "
             "arm joint held at its deciding reading")
    has(out, "  arrival  within 5.00 deg and 0.5 rad/s: the elbow (joint 3), "
             "position +0.100000 rad (+5.73 deg) off its first frame at "
             "t=6.000 s")
    has(out, "motion: not reached")
    for x in r["joints"]:
        assert x["motion"] is None and x["arrival"]["state"] == \
            "not arrived", x
        near(x["arrival"]["counts"], x["joint"] + 1, 2e-3)

    # the refusals of an all-joint log (exit 1, nothing on stdout)
    for path, words in (
            (write_arm_log(d, "arm_hold.csv", motion="hold"),
             "motion=hold, not a track run (x7_pd --track)"),
            (write_arm_log(d, "arm_no_wrist.csv", pd_lines=range(6)),
             "no \"# pd_joint:\" line for joint 6"),
            (write_arm_log(d, "arm_no_flags.csv", columns=[
                c for c in ARM_COLUMNS if c != "pd_flags3"]),
             "no column pd_flags3"),
            (write_arm_log(d, "arm_no_stall.csv",
                           summary={"stall_joint": None}),
             "the \"# track_summary:\" line has no stall_joint")):
        r = run(path)
        assert r.returncode == 1 and words in r.stderr, (path, r.stderr)
        assert r.stdout == "", r.stdout

print("pd track regressions OK")
