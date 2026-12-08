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
"""

import json
import math
import pathlib
import subprocess
import sys
import tempfile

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

print("pd track regressions OK")
