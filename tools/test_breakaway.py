#!/usr/bin/env python3
"""Regressions for breakaway.py, run under ctest.

Synthetic breakaway-probe logs with a known history: the elbow comes to
rest at its still position from 20 counts below (or above, or from nowhere
further than 9 counts), stays still for the window, and the staircase
climbs until a sustained displacement is detected in level 5 (or level 7);
the current counts follow the level. Checked:
  * the parsing and the review's wording (finding 1): "sustained
    displacement first detected at", "none detected through", the dwell and
    the detection threshold from the "# probe:" line and the still posture
    on every outcome line; the still posture of joints 1..5 in degrees, the
    gravity term, the approach (from below, from above, none; 9 counts is
    no approach), the current medians over the last level with none
    detected and over the detection's level, the ceiling and a capped
    request;
  * a ceiling (none detected through the ceiling, not a lower bound, listed
    as no detection) and a run that never became still;
  * an inconclusive run (finding 2): never a detection, excluded pending
    review;
  * a run the motion stop ended (finding 3): the banner first, the travel
    after the end from the rows through the last one (the tripping sample)
    against the still position and the release posture, excluded pending
    review by default and included, marked, with --include-stopped;
  * a run the control loop itself ended (a read the arm refused, the
    sitting of 2026-12-01): the "LOOP STOP" banner first, the detection
    before it kept, excluded pending review alone or among others, and not
    put back by --include-stopped; a log without the loop's footer refused;
  * pair matching against the first log: a still posture 4 degrees off on
    the elbow or the shoulder tilt, or a gravity term 0.06 Nm off, is
    unmatched (which quantity, and excluded); within the tolerance it is
    matched;
  * the summary per direction and the pair line (mean and half-difference
    of the directions' median detected biases), and the JSON;
  * both directions in one launch (synthetic legs=2 logs, write_log2): two
    entries labelled "[leg 1]" and "[leg 2]" with leg and legs in the JSON,
    each from its own summary and its own rows (the currents: both legs
    hold a level of the same size), leg 1's travel only up to the row where
    leg 2's staircase began (through the last row when it never began),
    leg 2's excursion and approach, the within-launch pair line (both
    first directions) and every "no pair" in the outcome's own words (a
    ceiling, posture_changed with the gate's finding, not_still, a leg 2
    never run, a motion stop and a loop stop: their banner once per log,
    both entries excluded), the cross-launch matching over entries, no
    within-launch section without a two-direction log, a one-direction log
    of the newest form read exactly as the earlier form, and the refusal of
    a log whose legs, second summary and probe_leg column disagree;
  * the per-level shift and the count-rule replay (the sitting of
    2026-12-02; write_log's elbow and still_half, write_log2's elbow1 and
    half1, both generators' compare): a two-direction log without the
    compare key whose leg 1 has a half-count still position and stands
    exactly 2.5 counts along the bias from level 3 on, logged as detected
    in level 11 (the replay names level 3, the first sustained level and
    the table from level 1 through 11, the pair's figures unchanged and the
    note under the pair); the same rows marked compare=counts (no replay,
    no note, the same shifts) and a count-rule run detecting at level 3
    (no replay); an isolated one-count flicker (single rows: never the
    first sustained level); a shifted plateau and continued travel (their
    tables); a staircase with no sustained count (no table, the largest
    sustained shift); legs whose staircase never began (nothing new);
    positions off the half-count grid (the refusal, no table, no replay);
    an unknown compare key refused;
  * the reviewer's requests of 2026-12-02 (write_log's band, moved,
    joints_at, gravity_at, lag_at, twist, temps and the other_moved
    outcome; write_log2's twist): the still band 0, 1 and 2 counts wide
    (whole, half, whole; threshold 3, 2.5, 3), the radians note for a log
    from before compare=counts, a band whose middle is not the logged still
    position, rows off the grid or a half count apart; a detection that
    begins at 2.5 counts and is confirmed at 3.5 (both directions) or at
    2.5; the rest before the staircase after a 3-count step at 1.5 s, from
    the log's first row ("at least"), and in a second leg (back to its
    first row, or since leg 1's slip); the other joints' largest distances
    in a log from before the twist keys, and the row of an other_moved end
    counted for them; the upper-arm twist's limit: 12 counts passed in the
    middle of a staircase (the before/after block's figures), 12 never
    passed, 6, and 12 passed before an other_moved end; a jump beyond both
    limits in the sample that ended the staircase (the reviewer's finding
    of 2026-12-03), recorded as the fixed probe does (the same sample
    named, no staircase row from it on) and unrecorded as a log from
    before the fix has it (the record and the rows disagree); the servo
    temperatures present, "not recorded", absent from an older log, once
    in a two-direction log; and the refusal of malformed twist keys and
    temperature lines;
  * the refusals (an x7_pd PD log, a summary of the earlier format, no
    rows, wrong arguments).

Leg 2's onset in write_log2 holds its displacement on two rows (the row
before the one that ends the leg, and that row), as the probe's 5 ms
sustain needs at 100 Hz: the replay of a log is only as faithful as its
rows.
"""

import json
import math
import pathlib
import re
import subprocess
import sys
import tempfile

TOOL = "tools/breakaway.py"
DT = 0.01
COUNT = 2.0 * math.pi / 4096.0
STEP = 0.025
T_RAMP = 5.0  # the staircase begins; the still window is 3.0 .. 5.0 s
REST = (0.1, -0.2, 0.3, -1.2, 0.4, 0.5, -0.6)
STOP_LIMIT = math.radians(5.0)


# The command sequence numbers and the applied record's limiter flags, as
# x7_pd logs them: row i submits command i + 1 and carries the applied
# record of command i (the one the row before submitted).
SEQ_COLUMNS = ["submitted_seq", "applied_valid", "applied_seq", "clamped3",
               "gated3"]


def seq_cells(i):
    return [str(i + 1), str(int(i > 0)), str(i), "0", "0"]


def flag_limiter(path, name, *, bias_sign, which="last", column="clamped3"):
    """A copy of the log at `path` with the limiter's flag `column` set on
    the applied record of one biased command: the last ("last") or the
    first ("first") command whose probe_bias has the sign bias_sign. The
    record is on the row after the command's."""
    lines = pathlib.Path(path).read_text().splitlines()
    h = next(i for i, ln in enumerate(lines) if not ln.startswith("#"))
    header = lines[h].split(",")
    end = next(i for i in range(h + 1, len(lines))
               if lines[i].startswith("#"))
    rows = [ln.split(",") for ln in lines[h + 1:end]]
    b = header.index("probe_bias")
    biased = [k for k, r in enumerate(rows) if bias_sign * float(r[b]) > 0.0]
    k = biased[-1] if which == "last" else biased[0]
    assert rows[k + 1][header.index("applied_seq")] == rows[k][
        header.index("submitted_seq")]
    rows[k + 1][header.index(column)] = "1"
    out = pathlib.Path(path).with_name(name)
    out.write_text("\n".join(lines[:h + 1] + [",".join(r) for r in rows]
                             + lines[end:]) + "\n")
    return str(out)


def time_level(t):
    """The staircase level of time t (level k from (k-1) to k steps after
    T_RAMP), as the probe logs it."""
    return 1 + int((t - T_RAMP) / 0.5 + 1e-9)


def write_log(d, name, *, sign=1, approach_counts=-20, outcome="onset",
              onset_level=5, ceiling="0.6", requested=None, q_rest=REST,
              gravity=0.837, stop_deg=None, run_mode="elbow-breakaway",
              rows=True, old_format=False, loop_end="observer_veto",
              loop_stop="none", loop_footer=True, t_cut=None,
              still_half=False, elbow=None, compare=False, onset_offset=0.2,
              band=0, moved=None, joints_at=None, gravity_at=None,
              lag_at=None, twist=None, temps=None):
    """One synthetic probe log at 100 Hz from t = 0 to 12 s. The elbow
    rests approach_counts counts from its still position until 2 s, then
    moves to it by 2.5 s; the release marker is at 3.0 s (the release
    posture is the rest). outcome is onset (detected in onset_level),
    ceiling, inconclusive, not_still (the forearm twist keeps turning) or
    other_moved (the staircase ends at the onset's time, joints_at moving
    the joint other_joint=2 names).
    stop_deg: after the onset the elbow is carried on, along the bias, to
    that many degrees from its release posture on the last row, where the
    motion stop trips. loop_end and loop_stop are the reply-paced loop's
    footer (loop_footer=False: no footer at all); t_cut ends the rows there
    (a loop stop's last sample). still_half: the still position is half a
    count along the bias from the rest (a band of one count: the elbow at
    the rest is -0.5 count from it). elbow(t, level): from the staircase's
    start on, the elbow's shift along the bias from the still position in
    counts (level: the time's level), in place of the onset's 6 counts.
    compare: the "# probe:" line ends with compare=counts. onset_offset:
    the onset's time into its level (0.5: the first row of the next
    level's time, a sample that came while onset_level was held).
    band: the elbow's band over the still window (3.0 to 5.0 s) in counts,
    0, 1 (alternating between the rest and a count along the bias: the
    still position half a count along it) or 2 (a count either side of
    the rest). moved (t, counts): before t the elbow is that many counts
    from the rest (a step; with approach_counts=0). joints_at(t): a dict of
    whole counts added to those joints at t. gravity_at(t) and lag_at(t):
    the probe_gravity column and present minus goal counts (0.837... and
    -2 otherwise). twist (limit, t_old, level_old): the upper-arm twist's
    keys on the "# probe:" line (after compare) and at the end of the
    summary. temps (start, end): a "# servo_temperature_c:" line."""
    twist_probe = (" twist_joint=2 twist_counts=12 twist_range_rad=0.174533"
                   if twist is not None else "")
    lines = [f"# run_mode: {run_mode}",
             "# pd: joint=3 level=0 kp=0 kd=0 cap_nm=0.5",
             f"# probe: joint=3 sign={sign:+d} step_nm=0.025 step_s=0.5 "
             f"ceiling_nm={ceiling} "
             f"ceiling_requested_nm={ceiling if requested is None else requested} "
             "still_window_s=2 still_counts=2 still_deadline_s=8 "
             "onset_counts=3 onset_sustain_s=0.005 other_counts=6"
             + (" compare=counts" if compare else "") + twist_probe]
    q_still = list(q_rest)
    if still_half or band == 1:
        q_still[3] += sign * 0.5 * COUNT
    cols = (["t", "released"] + [f"q{j}" for j in range(8)]
            + ["goal_cnt3", "present_cnt3", "pd_q_ref", "pd_tau",
               "probe_gravity", "probe_bias", "probe_level", "probe_state"]
            + SEQ_COLUMNS)
    lines.append(",".join(cols))
    n = int(round(12.0 / DT)) + 1
    levels = round(float(ceiling) / STEP)
    t_onset = T_RAMP + (onset_level - 1) * 0.5 + onset_offset
    t_end = {"onset": t_onset + 0.005, "not_still": 11.0,
             "other_moved": t_onset}.get(outcome, 99.0)
    t_last = (n - 1) * DT
    for i in range(n if rows else 0):
        t = i * DT
        if t_cut is not None and t > t_cut + 1e-9:
            break
        q = list(q_rest) + [0.0]
        # the elbow's approach, from approach_counts counts away
        if t < 2.0:
            q[3] += approach_counts * COUNT
        elif t < 2.5:
            q[3] += approach_counts * COUNT * (2.5 - t) / 0.5
        if moved is not None and t < moved[0] - 1e-9:
            q[3] += moved[1] * COUNT
        # the still window's band, in whole counts from the rest
        if band and 3.0 - 1e-9 <= t < T_RAMP - 1e-9:
            q[3] += sign * ((0, 1)[i % 2] if band == 1
                            else (0, 1, -1)[i % 3]) * COUNT
        for j, c in (joints_at(t) if joints_at else {}).items():
            q[j] += c * COUNT
        if outcome == "not_still":
            q[4] += 0.01 * t
        level, state = 0, 0
        if t >= 3.0:
            state = 1
        if outcome != "not_still" and t >= T_RAMP - 1e-9:
            state, level = 2, time_level(t)
            if elbow is not None:
                q[3] = q_still[3] + sign * elbow(t, level) * COUNT
            elif outcome == "onset" and t >= t_onset - 1e-9:
                # 6 counts along the bias, and with a stop carried on to
                # stop_deg from the release posture on the last row
                q[3] += sign * 6 * COUNT
                if stop_deg is not None and t >= t_end:
                    u = (t - t_end) / (t_last - t_end)
                    q[3] = q_rest[3] + sign * (
                        6 * COUNT + u * (math.radians(stop_deg)
                                         - 6 * COUNT))
            if t >= t_end - 1e-9:
                state, level = (7 if outcome == "other_moved" else 3), 0
        if outcome == "not_still" and t >= t_end - 1e-9:
            state = 5
        bias = sign * level * STEP
        goal = 100 + 10 * level
        present = goal + (lag_at(t) if lag_at else -2)
        g = gravity_at(t) if gravity_at else gravity
        cells = [f"{t:.4f}", str(int(t >= 3.0))]
        cells += [f"{x:.6f}" for x in q]
        cells += [str(goal), str(present), f"{q[3]:.6f}", "0.0000",
                  f"{g:.6f}", f"{bias:.6f}", str(level), str(state)]
        cells += seq_cells(i)
        lines.append(",".join(cells))
    still = ",".join(f"{x:.6f}" for x in q_still)
    zeros = ",".join(["0.000000"] * 7)
    peak = 6 * COUNT if stop_deg is None else math.radians(stop_deg)
    fields = {
        "onset": (f"state=onset sign={sign:+d} t_start=3.010000 "
                  f"t_ramp={T_RAMP:.6f} t_end={t_end:.6f} "
                  f"steps_held={onset_level - 1} "
                  f"undetected_nm={(onset_level - 1) * STEP:.6f} "
                  f"detected_nm={onset_level * STEP:.6f} "
                  f"t_onset={t_onset:.6f} pending=0 t_pending=-1 "
                  f"other_joint=-1 peak_after_rad={peak:.6f}"),
        "ceiling": (f"state=ceiling sign={sign:+d} t_start=3.010000 "
                    f"t_ramp={T_RAMP:.6f} t_end=25.000000 "
                    f"steps_held={levels} "
                    f"undetected_nm={levels * STEP:.6f} detected_nm=0.000000 "
                    "t_onset=-1 pending=0 t_pending=-1 other_joint=-1 "
                    "peak_after_rad=0.000000"),
        "inconclusive": (f"state=inconclusive sign={sign:+d} "
                         f"t_start=3.010000 t_ramp={T_RAMP:.6f} "
                         f"t_end=17.000000 steps_held={levels - 1} "
                         f"undetected_nm={(levels - 1) * STEP:.6f} "
                         "detected_nm=0.000000 t_onset=-1 pending=1 "
                         "t_pending=16.998000 other_joint=-1 "
                         "peak_after_rad=0.004602"),
        "not_still": (f"state=not_still sign={sign:+d} t_start=3.010000 "
                      "t_ramp=-1 t_end=11.000000 steps_held=0 "
                      "undetected_nm=0.000000 detected_nm=0.000000 "
                      "t_onset=-1 pending=0 t_pending=-1 other_joint=-1 "
                      "peak_after_rad=0.000000"),
        "other_moved": (f"state=other_moved sign={sign:+d} t_start=3.010000 "
                        f"t_ramp={T_RAMP:.6f} t_end={t_end:.6f} "
                        f"steps_held={onset_level - 1} "
                        f"undetected_nm={(onset_level - 1) * STEP:.6f} "
                        "detected_nm=0.000000 t_onset=-1 pending=0 "
                        "t_pending=-1 other_joint=2 peak_after_rad=0.000000"),
    }[outcome]
    release = ",".join(f"{x:.6f}" for x in q_rest)
    summary = (f"# probe_summary: {fields} gravity_at_ramp_nm="
               f"{gravity if outcome != 'not_still' else 0.0:.6f} "
               f"q_still={still if outcome != 'not_still' else zeros} "
               f"q_release={release}" + twist_keys(twist))
    if old_format:
        summary = (summary.replace("undetected_nm=", "last_still_nm=")
                   .replace("detected_nm=", "onset_nm=")
                   .split(" q_release=")[0])
    lines.append("# pd_summary: clamped_updates=0 move_started=0 move_t0=-1")
    lines.append(summary)
    if stop_deg is not None:
        lines.append(f"# motion_stop_summary: stopped=1 kind=displacement "
                     f"joint=3 value={sign * math.radians(stop_deg):.6f} "
                     f"limit={STOP_LIMIT:.6f} t={t_last:.4f} armed=1")
    else:
        lines.append("# motion_stop_summary: stopped=0 kind=none joint=-1 "
                     "value=0.000000 limit=0.000000 t=-1 armed=1")
    if temps is not None:
        lines.append("# servo_temperature_c: start="
                     + ",".join(f"{x:g}" for x in temps[0]) + " end="
                     + ",".join(f"{x:g}" for x in temps[1]))
    if loop_footer:
        # the loop's footer, on two lines as x7_pd writes it
        lines.append(f"# reply_paced: cycles=1201 read_failures=0 "
                     f"write_failures=0 max_write_to_read_s=0.011724632 "
                     f"stop={loop_stop}")
        lines.append(f"# reply_paced: end={loop_end} end_cycle=1201 "
                     "window_complete=0 marker_timeout=0 operator_end=1")
    path = pathlib.Path(d) / name
    path.write_text("\n".join(lines) + "\n")
    return str(path)


def twist_keys(twist):
    """The upper-arm twist's keys at the end of a summary line: (limit,
    t_old, level_old), or nothing (None)."""
    if twist is None:
        return ""
    limit, t_old, level = twist
    return (f" twist_limit_counts={limit} old_limit_t="
            f"{'-1' if t_old < 0.0 else f'{t_old:.6f}'} "
            f"old_limit_level={level}")


def summary_fields(state, sign, t_start, t_ramp, t_end, steps_held,
                   undetected, detected, t_onset, peak, gravity, q_still,
                   q_release):
    """A "# probe_summary:" line's keys as the app writes them."""
    def time(x):
        return "-1" if x < 0.0 else f"{x:.6f}"
    return (f"state={state} sign={sign:+d} t_start={time(t_start)} "
            f"t_ramp={time(t_ramp)} t_end={time(t_end)} "
            f"steps_held={steps_held} undetected_nm={undetected:.6f} "
            f"detected_nm={detected:.6f} t_onset={time(t_onset)} pending=0 "
            f"t_pending=-1 other_joint=-1 peak_after_rad={peak:.6f} "
            f"gravity_at_ramp_nm={gravity:.6f} "
            f"q_still={','.join(f'{x:.6f}' for x in q_still)} "
            f"q_release={','.join(f'{x:.6f}' for x in q_release)}")


def write_log2(d, name, *, sign=1, outcome1="onset", outcome2="onset",
               level1=5, level2=3, ceiling="0.6", gravity=0.837,
               gravity2=0.847, loop_end="observer_veto", loop_stop="none",
               legs_key="2", leg_column=True, summary2=True,
               slip_counts=9, half1=False, elbow1=None, compare=False,
               twist=None):
    """One synthetic two-direction probe log (legs=2) at 100 Hz from t = 0
    to 20 s, the release marker at 3.0 s. Leg 1 (direction sign): the
    staircase from 5.0 s; onset in level1 (the elbow 6 counts along the
    bias, then slip_counts counts (9) 0.2 s after the end, where it rests),
    ceiling, or
    reverse (6 counts against the bias: no leg 2). half1: leg 1's still
    position is half a count along its bias from the rest. elbow1(t,
    level): through the row that ends leg 1's staircase, the elbow's shift
    along leg 1's bias from its still position in counts (level: the time's
    level), in place of the 6 counts. compare: the "# probe:" line ends
    with compare=counts. Leg 2 (the other
    direction) settles from the row after leg 1's end, its staircase 2 s
    after the elbow rests; onset in level2 (the elbow 20 counts along its
    bias from the row before the one that ends leg 2: two rows 10 ms
    apart, as the probe's 5 ms sustain needs; far beyond leg 1's travel),
    ceiling, posture_changed (the forearm
    twist rolls 4.02 degrees 0.5 s after leg 1's end), not_still (the
    forearm twist keeps turning) or aborted (the motion stop ends the run
    on the last row, leg 2 settling, the elbow carried from 0.5 s after leg
    1's end to 5.01 degrees from the release posture there). The goal counts
    follow the level:
    100 + 10 level in leg 1, -(200 + 10 level) in leg 2, so a leg's
    medians come from its own rows only. twist: the upper-arm twist's keys
    on the "# probe:" line and, per leg, (limit, t_old, level_old) at the
    end of its summary line, or None there (a malformed log)."""
    levels = round(float(ceiling) / STEP)
    t_onset1 = T_RAMP + (level1 - 1) * 0.5 + 0.2
    t_end1 = (t_onset1 + 0.005 if outcome1 in ("onset", "reverse")
              else T_RAMP + levels * 0.5)
    rest1 = t_end1 + 0.2 if outcome1 == "onset" else t_end1
    second = outcome1 in ("onset", "ceiling")
    stop = outcome2 == "aborted"
    t_ramp2 = rest1 + 2.0 if outcome2 in ("onset", "ceiling") else -1.0
    t_onset2 = t_ramp2 + (level2 - 1) * 0.5 + 0.2
    t_end2 = {"onset": t_onset2 + 0.005, "ceiling": t_ramp2 + levels * 0.5,
              "posture_changed": t_end1 + 0.5 + 2.0,
              "not_still": t_end1 + 8.0}.get(outcome2, -1.0)
    lines = ["# run_mode: elbow-breakaway",
             "# pd: joint=3 level=0 kp=0 kd=0 cap_nm=0.5",
             f"# probe: joint=3 sign={sign:+d} step_nm=0.025 step_s=0.5 "
             f"ceiling_nm={ceiling} ceiling_requested_nm={ceiling} "
             "still_window_s=2 still_counts=2 still_deadline_s=8 "
             "onset_counts=3 onset_sustain_s=0.005 other_counts=6"
             + (f" legs={legs_key}" if legs_key else "")
             + (" match_posture_rad=0.052360 match_gravity_nm=0.05 "
                "match_joints=1-5" if legs_key == "2" else "")
             + (" compare=counts" if compare else "")
             + (" twist_joint=2 twist_counts=12 twist_range_rad=0.174533"
                if twist is not None else "")]
    cols = (["t", "released"] + [f"q{j}" for j in range(8)]
            + ["goal_cnt3", "present_cnt3", "pd_q_ref", "pd_tau",
               "probe_gravity", "probe_bias", "probe_level", "probe_state"]
            + SEQ_COLUMNS + (["probe_leg"] if leg_column else []))
    lines.append(",".join(cols))
    n = int(round(20.0 / DT)) + 1
    k_end1 = None
    last_q = None
    still1 = list(REST)
    if half1:
        still1[3] += sign * 0.5 * COUNT
    # the row that ends leg 2's staircase (its onset's confirming sample)
    k_end2 = next((i for i in range(n) if i * DT >= t_end2 - 1e-9), n)
    for i in range(n):
        t = i * DT
        q = list(REST) + [0.0]
        if t < 2.0:
            q[3] -= 20 * COUNT
        elif t < 2.5:
            q[3] -= 20 * COUNT * (2.5 - t) / 0.5
        leg, state, level, bias, goal = 0, 0, 0, 0.0, 100
        g = gravity
        if t >= 3.0:
            leg, state = 1, 1
        if t >= T_RAMP - 1e-9:
            state, level = 2, 1 + int((t - T_RAMP) / 0.5 + 1e-9)
        if outcome1 in ("onset", "reverse") and t >= t_onset1 - 1e-9:
            along = 1 if outcome1 == "onset" else -1
            q[3] += along * sign * (
                (slip_counts if along > 0 else 9) if t >= rest1 - 1e-9
                else 6) * COUNT
        if t >= t_end1 - 1e-9:
            state, level = {"onset": 3, "ceiling": 4,
                            "reverse": 6}[outcome1], 0
            if k_end1 is None:
                k_end1 = i
        if (elbow1 is not None and t >= T_RAMP - 1e-9
                and (k_end1 is None or i == k_end1)):
            q[3] = still1[3] + sign * elbow1(t, time_level(t)) * COUNT
        if leg == 1 and state == 2:
            bias, goal = sign * level * STEP, 100 + 10 * level
        if second and k_end1 is not None and i > k_end1:
            leg, state, level = 2, 1, 0
            if outcome2 == "posture_changed" and t >= t_end1 + 0.5 - 1e-9:
                q[4] += math.radians(4.02)
            if outcome2 == "not_still":
                q[4] += 0.01 * (t - t_end1)
            if stop and t >= t_end1 + 0.5:
                u = (t - t_end1 - 0.5) / (20.0 - t_end1 - 0.5)
                q[3] = q[3] + u * (REST[3] + math.radians(5.01) * sign
                                   - q[3])
            if t_ramp2 >= 0.0 and t >= t_ramp2 - 1e-9:
                g = gravity2
                state, level = 2, 1 + int((t - t_ramp2) / 0.5 + 1e-9)
                if outcome2 == "onset" and i >= k_end2 - 1:
                    q[3] -= sign * 20 * COUNT
            if t_end2 >= 0.0 and t >= t_end2 - 1e-9:
                state, level = {"onset": 3, "ceiling": 4,
                                "posture_changed": 10,
                                "not_still": 5}[outcome2], 0
            if state == 2:
                bias, goal = -sign * level * STEP, -(200 + 10 * level)
            if stop and i == n - 1:
                state = 8
        cells = [f"{t:.4f}", str(int(t >= 3.0))]
        cells += [f"{x:.6f}" for x in q]
        cells += [str(goal), str(goal - 2), f"{q[3]:.6f}", "0.0000",
                  f"{g:.6f}", f"{bias:.6f}", str(level), str(state)]
        cells += seq_cells(i)
        if leg_column:
            cells.append(str(leg))
        lines.append(",".join(cells))
        last_q = q
    zeros = [0.0] * 7
    still2 = list(REST)
    if outcome1 == "onset":
        still2[3] += sign * slip_counts * COUNT
    if outcome2 == "posture_changed":
        still2[4] += math.radians(4.02)
    peak1 = {"onset": slip_counts * COUNT,
             "reverse": -6 * COUNT}.get(outcome1, 0.0)
    if outcome1 == "onset":
        s1 = summary_fields("onset", sign, 3.01, T_RAMP, t_end1, level1 - 1,
                            (level1 - 1) * STEP, level1 * STEP, t_onset1,
                            peak1, gravity, still1, REST)
    elif outcome1 == "ceiling":
        s1 = summary_fields("ceiling", sign, 3.01, T_RAMP, t_end1, levels,
                            levels * STEP, 0.0, -1.0, 0.0, gravity, still1,
                            REST)
    else:
        s1 = summary_fields("reverse", sign, 3.01, T_RAMP, t_end1,
                            level1 - 1, (level1 - 1) * STEP, 0.0, -1.0,
                            peak1, gravity, still1, REST)
    if not second:
        s2 = summary_fields("idle", -sign, -1.0, -1.0, -1.0, 0, 0.0, 0.0,
                            -1.0, 0.0, 0.0, zeros, zeros)
        extra = "excursion_rad=nan gate_joint=-1 gate_diff=0.000000"
    elif outcome2 in ("onset", "ceiling"):
        s2 = summary_fields(
            outcome2, -sign, t_end1, t_ramp2, t_end2,
            level2 - 1 if outcome2 == "onset" else levels,
            (level2 - 1 if outcome2 == "onset" else levels) * STEP,
            level2 * STEP if outcome2 == "onset" else 0.0,
            t_onset2 if outcome2 == "onset" else -1.0,
            20 * COUNT if outcome2 == "onset" else 0.0, gravity2, still2,
            REST)
        extra = (f"excursion_rad={still2[3] - still1[3]:.6f} gate_joint=-1 "
                 "gate_diff=0.000000")
    elif outcome2 == "posture_changed":
        s2 = summary_fields("posture_changed", -sign, t_end1, -1.0, t_end2,
                            0, 0.0, 0.0, -1.0, 0.0, 0.0, still2, REST)
        extra = (f"excursion_rad={still2[3] - still1[3]:.6f} gate_joint=4 "
                 f"gate_diff={math.radians(4.02):.6f}")
    else:
        s2 = summary_fields(outcome2, -sign, t_end1, -1.0,
                            20.0 if stop else t_end2, 0, 0.0, 0.0, -1.0,
                            0.0, 0.0, zeros, REST)
        extra = "excursion_rad=nan gate_joint=-1 gate_diff=0.000000"
    lines.append("# pd_summary: clamped_updates=0 move_started=0 move_t0=-1")
    twist1, twist2 = twist if twist is not None else (None, None)
    lines.append(f"# probe_summary: {s1}" + twist_keys(twist1))
    if summary2:
        lines.append(f"# probe_summary2: {s2} {extra}" + twist_keys(twist2))
    if stop:
        lines.append(f"# motion_stop_summary: stopped=1 kind=displacement "
                     f"joint=3 value={last_q[3] - REST[3]:.6f} "
                     f"limit={STOP_LIMIT:.6f} t=20.0000 armed=1")
    else:
        lines.append("# motion_stop_summary: stopped=0 kind=none joint=-1 "
                     "value=0.000000 limit=0.000000 t=-1 armed=1")
    lines.append(f"# reply_paced: cycles=2001 read_failures=0 "
                 f"write_failures=0 max_write_to_read_s=0.000100 "
                 f"stop={loop_stop}")
    lines.append(f"# reply_paced: end={loop_end} end_cycle=2001 "
                 "window_complete=0 marker_timeout=0 operator_end=1")
    path = pathlib.Path(d) / name
    path.write_text("\n".join(lines) + "\n")
    return str(path)


def run(*args):
    return subprocess.run([sys.executable, TOOL, *args], capture_output=True,
                          text=True)


def result(*args):
    r = run(*args, "--json")
    assert r.returncode == 0, r.stderr
    return json.loads(r.stdout)


def near(a, b, tol=1e-6):
    assert abs(a - b) <= tol, (a, b)


def rest_with(j, deg):
    q = list(REST)
    q[j] += math.radians(deg)
    return tuple(q)


def flat(text):
    """The text with its whitespace collapsed (wrapped paragraphs)."""
    return " ".join(text.split())


def entry_of(text, log):
    """One entry's lines (from its own line to the next unindented one)."""
    lines = text.splitlines()
    k = next(i for i, ln in enumerate(lines) if ln.startswith(log + ": "))
    out = [lines[k]]
    for ln in lines[k + 1:]:
        if not ln.startswith("  "):
            break
        out.append(ln)
    return out


def table_of(text, log):
    """The per-level table of one entry, each row split into its cells;
    [] when the entry has none."""
    out, inside = [], False
    for ln in entry_of(text, log):
        if ln.startswith("    level  bias [Nm]"):
            inside = True
        elif inside and re.match(r"^ {4} *\d+ ", ln):
            out.append(ln.split())
        elif inside:
            break
    return out


def shift_block(text, log):
    """One entry's added shift lines (the per-level header through the
    table), [] when it has none."""
    lines = entry_of(text, log)
    k = next((i for i, ln in enumerate(lines)
              if ln.startswith("  per-level shift")), None)
    if k is None:
        return []
    out = [lines[k]]
    for ln in lines[k + 1:]:
        if not ln.startswith("    "):
            break
        out.append(ln)
    return out


def added_line(text, log, prefix):
    """One entry's line that starts with `prefix` (two spaces in) with its
    wrapped continuation lines, whitespace collapsed; None when it has
    none."""
    lines = entry_of(text, log)
    k = next((i for i, ln in enumerate(lines)
              if ln.startswith("  " + prefix)), None)
    if k is None:
        return None
    out = [lines[k]]
    for ln in lines[k + 1:]:
        if not ln.startswith("    ") or ln.startswith("    level"):
            break
        out.append(ln)
    return flat("\n".join(out))


def edited(path, name, old, new):
    """A copy of the log at `path` with the one occurrence of `old`
    replaced by `new`."""
    text = pathlib.Path(path).read_text()
    assert text.count(old) == 1, (old, path)
    out = pathlib.Path(path).with_name(name)
    out.write_text(text.replace(old, new))
    return str(out)


with tempfile.TemporaryDirectory() as d:
    # A detection in level 5, positive, approached from below.
    up = write_log(d, "up.csv")
    out = result(up)
    assert out["reference"] == up, out["reference"]
    r = out["runs"][0]
    assert r["direction"] == "positive" and r["joint"] == 3, r
    assert r["ceiling_nm"] == 0.6 and not r["ceiling_capped"], r
    assert r["outcome"] == "onset" and r["detection"], r
    assert (r["undetected_nm"], r["detected_nm"]) == (0.1, 0.125), r
    assert r["dwell_s"] == 0.5 and r["detection_counts"] == 3, r
    near(r["detection_sustain_s"], 0.005)
    near(r["still_deg"]["shoulder_tilt"], math.degrees(-0.2), 1e-4)
    near(r["still_deg"]["elbow"], math.degrees(-1.2), 1e-4)
    near(r["still_deg"]["wrist_bend"], math.degrees(0.5), 1e-4)
    near(r["settled_deg"], 0.0, 1e-4)
    near(r["gravity_at_ramp_nm"], 0.837)
    near(r["t_onset"], T_RAMP + 4 * 0.5 + 0.2)
    assert r["approach"] == "from below", r["approach"]
    held, det = r["held"], r["detected_level"]
    assert held["level"] == 4 and det["level"] == 5, (held, det)
    assert (held["goal_cnt"], held["present_cnt"]) == (140, 138), held
    assert (det["goal_cnt"], det["present_cnt"]) == (150, 148), det
    assert held["rows"] == 50 and det["rows"] == 21, (held, det)
    # the travel after the end, from the rows: 6 counts along the bias
    near(r["travel"]["from_still_deg_along_bias"], math.degrees(6 * COUNT),
         1e-3)
    near(r["travel"]["from_release_deg"], math.degrees(6 * COUNT), 1e-3)
    assert r["motion_stop"] is None and r["included"], r
    assert r["match"]["reference"], r["match"]

    # A release posture of exact zeros (the emulator's) is a posture: the
    # probe started, so the travel from it and the settling are reported.
    r = result(write_log(d, "zeros.csv", q_rest=(0.0,) * 7,
                         approach_counts=0))["runs"][0]
    assert r["release_deg"] is not None and r["settled_deg"] == 0.0, r
    near(r["travel"]["from_release_deg"], math.degrees(6 * COUNT), 1e-3)

    # Approached from above, and a 9-count displacement is no approach.
    r = result(write_log(d, "down.csv", approach_counts=20))["runs"][0]
    assert r["approach"] == "from above", r["approach"]
    r = result(write_log(d, "near.csv", approach_counts=-9))["runs"][0]
    assert r["approach"] == "none", r["approach"]

    # The text form: the review's words, the dwell, the threshold and the
    # posture on the outcome line.
    t = run(up)
    assert t.returncode == 0, t.stderr
    for words in ("positive direction, ceiling 0.600 Nm: sustained "
                  "displacement first detected at 0.125 Nm of commanded "
                  "bias, none detected through 0.100 Nm, at t=7.200 s "
                  "(dwell 0.5 s per level; detection 3 counts for 5 ms; "
                  "still posture shoulder tilt -11.46, upper-arm twist "
                  "+17.19, elbow -68.75, forearm twist +22.92, wrist bend "
                  "+28.65 deg)",
                  "elbow settled +0.00 deg from its release posture; "
                  "approached from below",
                  "last level with none detected 4 (0.100 Nm, 50 rows): goal "
                  "140, present 138", "detection level 5 (0.125 Nm, 21 "
                  "rows): goal 150, present 148",
                  "observed travel after the end",
                  "match: the reference (first log)"):
        assert words in t.stdout, (words, t.stdout)
    for word in ("first motion", "lower bound only", "MOTION STOP"):
        assert word not in t.stdout, (word, t.stdout)

    # A ceiling: none detected through it, not a lower bound, no detection.
    ceiling = write_log(d, "ceiling.csv", outcome="ceiling")
    out = result(up, ceiling)
    r = out["runs"][1]
    assert r["outcome"] == "ceiling" and not r["detection"], r
    assert r["undetected_nm"] == 0.6 and r["detected_nm"] is None, r
    assert not r["included"] and r["excluded"]["list"] == "no detection", r
    t = run(up, ceiling).stdout
    assert ("ceiling 0.600 Nm: none detected through 0.600 Nm, the ceiling "
            "(not a lower bound)") in t, t
    assert "no detection:\n" in t and "the ceiling" in t, t

    # A capped request: 2.5 asked for, the maximum 2.0 used.
    r = result(write_log(d, "capped.csv", outcome="ceiling", ceiling="2",
                         requested="2.5"))["runs"][0]
    assert r["ceiling_nm"] == 2.0 and r["ceiling_requested_nm"] == 2.5, r
    assert r["ceiling_capped"], r
    assert "ceiling 2.000 Nm (capped from 2.500 Nm): none detected through " \
        "2.000 Nm" in run(str(pathlib.Path(d) / "capped.csv")).stdout

    # Never still: no posture, no travel, no result.
    moving = write_log(d, "moving.csv", outcome="not_still")
    r = result(moving)["runs"][0]
    assert r["outcome"] == "not_still" and r["still_deg"] is None, r
    assert r["travel"] is None and r["held"] is None, r
    t = run(moving).stdout
    assert "never still" in t and "not_still: no result" in t, t

    # Inconclusive (finding 2): no detection, excluded pending review, and
    # never worded as "none detected through the ceiling".
    inconclusive = write_log(d, "inconclusive.csv", outcome="inconclusive")
    out = result(up, inconclusive)
    r = out["runs"][1]
    assert r["outcome"] == "inconclusive" and not r["detection"], r
    assert r["pending"] == "along" and r["undetected_nm"] == 0.575, r
    assert not r["included"], r
    assert r["excluded"]["list"] == "excluded pending review", r
    assert "inconclusive" in r["excluded"]["reason"], r
    t = run(up, inconclusive).stdout
    assert ("INCONCLUSIVE at the ceiling 0.600 Nm: a displacement along the "
            "bias pending since t=16.998 s, none detected through 0.575 Nm; "
            "not a \"none detected\" result") in t, t
    assert "excluded pending review:\n" in t, t

    # Finding 3: a run the motion stop ended. The banner comes first; the
    # travel is from the rows through the last one (5.01 degrees from the
    # release posture there); excluded by default, back in (marked) with
    # --include-stopped.
    stopped = write_log(d, "stopped.csv", stop_deg=5.01)
    out = result(up, stopped)
    r = out["runs"][1]
    assert r["motion_stop"]["joint"] == 3, r["motion_stop"]
    near(r["travel"]["from_release_deg"], 5.01, 1e-3)
    near(r["travel"]["from_still_deg_along_bias"], 5.01, 1e-3)
    assert not r["included"], r
    assert r["excluded"]["reason"] == "ended by the motion stop", r
    t = run(up, stopped).stdout.splitlines()
    k = next(i for i, ln in enumerate(t) if ln.startswith(stopped + ":"))
    assert t[k - 1] == ("*** MOTION STOP: joint 3 at 5.01 degrees from the "
                        "release posture (limit 5.00): this run ended by the "
                        "stop; review it before using its result ***"), t
    assert any("5.01 deg from the release posture" in ln for ln in t), t
    assert not any(ln.startswith("  included: " + stopped) for ln in t), t
    out = result(up, stopped, "--include-stopped")
    assert out["include_stopped"] and out["runs"][1]["included"], out
    t = run(up, stopped, "--include-stopped").stdout
    assert ("included: " + stopped + " (positive, detected at 0.125 Nm; "
            "gravity term +0.000 Nm from the reference's) "
            "(ended by the motion stop)") in t, t
    # The combined runs keep their actual gravity difference (the tolerance
    # is two staircase steps wide), and the reference says it is one.
    assert ("included: " + up + " (positive, detected at 0.125 Nm; gravity "
            "term: the reference's)") in t, t
    assert "read a difference between detected levels against the " \
        "gravity differences above" in t, t
    # A run the control loop itself ended (the sitting of 2026-12-01: a
    # read the arm refused 1.2 s after the detection, end read_failed, arm
    # stop feedback_gap). The detection is kept and shown; the banner comes
    # first; alone or with others it is never combined, and
    # --include-stopped (the motion stop's option) does not put it back.
    gap = write_log(d, "gap.csv", loop_end="read_failed",
                    loop_stop="feedback_gap", t_cut=8.4)
    for args in ((gap,), (gap, "--include-stopped")):
        r = result(*args)["runs"][0]
        assert r["outcome"] == "onset" and r["detected_nm"] == 0.125, r
        assert r["loop_stop"]["end"] == "read_failed", r
        assert r["loop_stop"]["stop"] == "feedback_gap", r
        near(r["loop_stop"]["t"], 8.4)
        near(r["loop_stop"]["after_probe_end_s"], 8.4 - 7.205)
        assert not r["included"], r
        assert r["excluded"] == {
            "list": "excluded pending review",
            "reason": "ended by a loop stop (end read_failed, arm stop "
                      "feedback_gap)"}, r
        t = run(*args).stdout.splitlines()
        assert t[0] == ("*** LOOP STOP: the control loop ended this run at "
                        "t=8.40 s, 1.20 s after the probe ended (end "
                        "read_failed, arm stop feedback_gap) and released "
                        "the arm; what the probe recorded before it is "
                        "kept; review the run before using its result "
                        "***"), t
        assert "first detected at 0.125 Nm" in t[1], t
        assert not any(ln.startswith("  included:") for ln in t), t
        assert "  none" in t and "excluded pending review:" in t, t
    out = result(up, gap)
    assert [x["included"] for x in out["runs"]] == [True, False], out
    assert out["runs"][0]["loop_stop"] is None, out
    # A loop stop while the staircase was still climbing: no result, and
    # the banner says it came before the probe's end. An arm stop under an
    # ordinary end word is a loop stop too.
    r = result(write_log(d, "gap_early.csv", outcome="ceiling",
                         loop_end="read_failed", loop_stop="late_feedback",
                         t_cut=6.0))["runs"][0]
    assert r["loop_stop"]["after_probe_end_s"] < 0.0, r
    assert ", before the probe ended (end read_failed, arm stop " \
        "late_feedback)" in r["loop_stop"]["banner"], r
    assert not r["included"], r
    r = result(write_log(d, "odd.csv", loop_stop="escalated"))["runs"][0]
    assert r["loop_stop"] is not None and not r["included"], r
    # The outer deadline is an ordinary end.
    r = result(write_log(d, "deadline.csv", loop_end="completed"))["runs"][0]
    assert r["loop_stop"] is None and r["included"], r

    two = write_log(d, "up_again.csv")
    out = result(up, stopped, two, "--include-stopped")
    assert out["summary"]["directions"]["positive"]["stopped_included"] == 1
    assert "(1 ended by the motion stop, included by --include-stopped)" in \
        run(up, stopped, two, "--include-stopped").stdout

    # Pair matching against the first log: 4 degrees off on the elbow or on
    # the shoulder tilt, or 0.06 Nm off in gravity, is unmatched; 2 degrees
    # and 0.04 Nm are matched.
    for name, kwargs, out_word in (
            ("elbow4.csv", {"q_rest": rest_with(3, 4.0)}, "elbow +4.00 deg"),
            ("tilt4.csv", {"q_rest": rest_with(1, -4.0)},
             "shoulder tilt -4.00 deg"),
            ("gravity.csv", {"gravity": 0.837 + 0.06}, "gravity +0.060 Nm")):
        path = write_log(d, name, **kwargs)
        r = result(up, path)["runs"][1]
        assert not r["match"]["matched"] and not r["included"], r
        assert r["match"]["out"] == [out_word], r["match"]
        assert r["excluded"]["reason"] == "unmatched: " + out_word, r
        assert "UNMATCHED" in run(up, path).stdout
    close = write_log(d, "close.csv", q_rest=rest_with(3, 2.0),
                      gravity=0.837 + 0.04, onset_level=7)
    r = result(up, close)["runs"][1]
    assert r["match"]["matched"] and r["included"], r

    # The summary per direction and the pair line: positive detections at
    # 0.125 and 0.175 Nm (median 0.150), negative at 0.125 Nm.
    neg = write_log(d, "neg.csv", sign=-1, approach_counts=20)
    out = result(up, close, neg, ceiling, stopped, inconclusive)
    s = out["summary"]
    assert s["directions"] == {"positive": {
        "runs": 2, "stopped_included": 0, "undetected_nm": [0.1, 0.15],
        "detected_nm": [0.125, 0.175]}}, s["directions"]
    p = s["pair"]
    near(p["mean_nm"], 0.1375)
    near(p["half_difference_nm"], 0.0125)
    assert p["positive_runs"] == 2 and p["negative_runs"] == 1, p
    t = run(up, close, neg, ceiling, stopped, inconclusive).stdout
    assert ("  mean and half-difference of the detected biases (not a "
            "friction or gravity-error measurement by themselves): mean "
            "0.1375 Nm, half-difference +0.0125 Nm") in t, t
    assert ("positive: 2 detections, undetected_nm 0.100..0.150 Nm, "
            "detected_nm 0.125..0.175 Nm") in t, t
    # no pair line with one direction only
    assert result(up, close)["summary"]["pair"] is None

    # Both directions in one launch (legs=2): two entries, labelled by leg,
    # each from its own summary and its own rows.
    both = write_log2(d, "both.csv")
    out = result(both)
    assert out["reference"] == both + " [leg 1]", out["reference"]
    r1, r2 = out["runs"]
    assert (r1["log"], r1["leg"], r1["legs"]) == (both + " [leg 1]", 1, 2)
    assert (r2["log"], r2["leg"], r2["legs"]) == (both + " [leg 2]", 2, 2)
    assert (r1["direction"], r2["direction"]) == ("positive", "negative")
    assert (r1["undetected_nm"], r1["detected_nm"]) == (0.1, 0.125), r1
    assert (r2["undetected_nm"], r2["detected_nm"]) == (0.05, 0.075), r2
    near(r2["gravity_at_ramp_nm"], 0.847)
    # the currents from each leg's own rows (both legs held level 2)
    assert (r1["held"]["goal_cnt"], r1["detected_level"]["goal_cnt"]) == (
        140, 150), (r1["held"], r1["detected_level"])
    assert (r2["held"]["goal_cnt"], r2["detected_level"]["goal_cnt"]) == (
        -220, -230), (r2["held"], r2["detected_level"])
    assert r2["held"]["rows"] == 50, r2["held"]
    # leg 1's travel: up to the row where leg 2's staircase began (9 counts
    # along its bias), never leg 2's own 20 counts back; leg 2's through the
    # last row, along its bias from its own still position
    near(r1["travel"]["from_still_deg_along_bias"], math.degrees(9 * COUNT),
         1e-3)
    assert not r1["travel"]["through_last_row"], r1["travel"]
    near(r2["travel"]["from_still_deg_along_bias"], math.degrees(20 * COUNT),
         1e-3)
    assert r2["travel"]["through_last_row"], r2["travel"]
    # the excursion: leg 2's still position 9 counts from leg 1's
    near(r2["excursion_deg"], math.degrees(9 * COUNT), 1e-3)
    assert "excursion_deg" not in r1 and r2["gate"] is None, (r1, r2)
    # leg 2's approach: the elbow came 9 counts from leg 1's still position
    # (the slip), under the 10 counts an approach needs, and the placement
    # 20 counts below before leg 1 is not leg 2's approach: unresolved
    assert r2["approach"] == "unresolved", r2["approach"]
    assert r1["approach"] == "from below", r1["approach"]
    assert r1["limiter"] is None and r2["limiter"] is None, (r1, r2)
    # leg 2 matches leg 1 (the reference): both detections are combined
    assert r2["match"]["matched"] and r1["included"] and r2["included"]
    # the within-launch pair
    (p,) = out["pairs"]
    assert p["log"] == both and p["first"] == "positive" and p["paired"], p
    near(p["mean_nm"], 0.1)
    near(p["half_difference_nm"], 0.025)
    near(p["gravity_diff_nm"], 0.01)
    t = run(both).stdout
    for words in (
            both + " [leg 1]: joint 3, positive direction, ceiling 0.600 "
            "Nm: sustained displacement first detected at 0.125 Nm",
            both + " [leg 2]: joint 3, negative direction, ceiling 0.600 "
            "Nm: sustained displacement first detected at 0.075 Nm",
            "  observed inter-leg displacement: leg 2's still position "
            "+0.79 deg (+9.0 counts) from leg 1's",
            "approach unresolved (never 10 counts or more away since the "
            "first leg's staircase began)",
            "rows up to the second leg's staircase): +0.79 deg along the "
            "bias",
            "within-launch pairs (both directions in one launch):\n  " + both
            + ": positive first: positive detected at 0.125 Nm, negative "
            "detected at 0.075 Nm; mean 0.1000 Nm, half-difference +0.0250 Nm "
            "(not a friction or gravity-error measurement by themselves); "
            "inter-leg displacement +0.79 deg, gravity term +0.010 Nm\n"
            "detections combined"):
        assert words in t, (words, t)
    # negative first: the pair still names positive, then negative
    p = result(write_log2(d, "both_neg.csv", sign=-1))["pairs"][0]
    assert p["first"] == "negative" and p["paired"], p
    near(p["positive_detected_nm"], 0.075)
    near(p["negative_detected_nm"], 0.125)
    assert ": negative first: positive detected at 0.075 Nm, negative " \
        "detected at 0.125 Nm; mean 0.1000 Nm, half-difference -0.0250 Nm" \
        in run(str(pathlib.Path(d) / "both_neg.csv")).stdout
    # no pair: a ceiling in one leg, in the outcome's own words
    path = write_log2(d, "ceil_onset.csv", outcome1="ceiling",
                      ceiling="0.1")
    out = result(path)
    assert not out["pairs"][0]["paired"], out["pairs"]
    assert out["pairs"][0]["line"] == (
        path + ": positive first: positive none detected through 0.100 Nm "
        "(not a lower bound), negative detected at 0.075 Nm: no pair")
    assert out["runs"][0]["outcome"] == "ceiling", out["runs"][0]
    # leg 1's travel through the last row when leg 2's staircase never
    # began; posture_changed in its own words, in the entry and the pair
    path = write_log2(d, "rolled.csv", outcome2="posture_changed")
    out = result(path)
    r1, r2 = out["runs"]
    assert r1["travel"]["through_last_row"], r1["travel"]
    assert r2["outcome"] == "posture_changed", r2
    assert r2["gate"] == "forearm twist +4.02 deg", r2["gate"]
    assert not r2["included"], r2
    assert out["pairs"][0]["line"] == (
        path + ": positive first: positive detected at 0.125 Nm; second "
        "direction: posture_changed (forearm twist +4.02 deg): no pair")
    t = run(path).stdout
    assert ("[leg 2]: joint 3, negative direction, ceiling 0.600 Nm: "
            "posture_changed (forearm twist +4.02 deg): no result") in t, t
    assert "  no staircase: the posture changed between the two " \
        "directions" in t, t
    # leg 2 never still: no excursion
    out = result(write_log2(d, "turning.csv", outcome2="not_still"))
    assert out["runs"][1]["excursion_deg"] is None, out["runs"][1]
    assert out["pairs"][0]["reason"] == (
        "positive detected at 0.125 Nm, negative not_still: no result: "
        "no pair"), out["pairs"]
    # leg 1 without a completed observation: leg 2 idle, not run
    path = write_log2(d, "reversed.csv", outcome1="reverse")
    out = result(path)
    assert out["runs"][1]["outcome"] == "idle", out["runs"][1]
    assert out["pairs"][0]["line"] == (
        path + ": positive first: positive reverse: no result; second "
        "direction not run (the first ended without a completed "
        "observation): no pair")
    assert "  second direction not run" in run(path).stdout
    # the motion stop while leg 2 settled: the banner once, both entries
    # excluded pending review, no pair; leg 1's travel through the stop
    path = write_log2(d, "stopped2.csv", outcome2="aborted")
    out = result(path)
    r1, r2 = out["runs"]
    assert r1["motion_stop"] is not None and r2["motion_stop"] is not None
    assert not r1["included"] and not r2["included"], (r1, r2)
    assert "ended by the motion stop" in r1["excluded"]["reason"], r1
    assert "ended by the motion stop" in r2["excluded"]["reason"], r2
    near(r1["travel"]["from_release_deg"], 5.01, 1e-3)
    assert out["pairs"][0]["line"] == (
        path + ": ended by a stop: excluded pending review")
    t = run(path).stdout.splitlines()
    banners = [k for k, ln in enumerate(t) if ln.startswith("*** MOTION STOP")]
    assert len(banners) == 1, t
    assert t[banners[0] + 1].startswith(path + " [leg 1]: "), t
    # a loop stop: its banner once, both entries excluded, no pair
    path = write_log2(d, "loop2.csv", loop_end="read_failed",
                      loop_stop="feedback_gap")
    out = result(path)
    assert all(not r["included"] for r in out["runs"]), out["runs"]
    assert out["pairs"][0]["reason"] == \
        "ended by a stop: excluded pending review", out["pairs"]
    t = run(path).stdout.splitlines()
    assert sum(ln.startswith("*** LOOP STOP") for ln in t) == 1, t
    # a one-direction log among them: one entry as ever, no pair; the
    # cross-launch matching runs over the entries (the first log's first
    # entry is the reference)
    out = result(up, both)
    assert [r["log"] for r in out["runs"]] == [
        up, both + " [leg 1]", both + " [leg 2]"], out["runs"]
    assert (out["runs"][0]["leg"], out["runs"][0]["legs"]) == (1, 1)
    assert len(out["pairs"]) == 1, out["pairs"]
    near(out["runs"][2]["match"]["posture_diff_deg"]["elbow"],
         out["runs"][2]["excursion_deg"], 1e-9)
    # The limiter on a leg's LAST biased command: the app sees that flag
    # only after the leg's end, so the result stands in the log. The leg is
    # flagged, kept and shown, and excluded from every combination; the
    # launch gives no pair; --include-stopped does not put it back.
    for name, bias_sign, column, leg in (
            ("both_clamp2.csv", -1, "clamped3", 2),
            ("both_gate1.csv", 1, "gated3", 1)):
        flagged = flag_limiter(both, name, bias_sign=bias_sign,
                               column=column)
        for args in ((flagged,), (flagged, "--include-stopped")):
            out = result(*args)
            hit, clean = out["runs"][leg - 1], out["runs"][2 - leg]
            lim = hit["limiter"]
            assert lim is not None and clean["limiter"] is None, out["runs"]
            assert (lim["clamped"], lim["gated"]) == (
                (1, 0) if column == "clamped3" else (0, 1)), lim
            assert lim["last_command_flagged"], lim
            assert hit["outcome"] == "onset" and hit["detection"], hit
            assert not hit["included"] and "limiter acted" in hit[
                "excluded"]["reason"], hit["excluded"]
            assert clean["included"], clean
            (p,) = out["pairs"]
            assert not p["paired"] and p["mean_nm"] is None, p
            assert p["reason"] == (f"limiter event on a biased command (leg "
                                   f"{leg}): excluded pending review"), p
            assert out["summary"]["pair"] is None, out["summary"]
        t = run(flagged).stdout
        assert t.count("*** LIMITER: the current limiter clamped") == 1, t
        assert "its last biased command among them, a flag the app sees " \
            "only after the leg's end" in t, t
        assert f"  {flagged}: limiter event on a biased command (leg " \
            f"{leg}): excluded pending review\n" in t, t
        assert "half-difference" not in t, t
    # a flag on an earlier biased command (the app ends the leg on it) is
    # reported the same way, without the last-command words
    out = result(flag_limiter(both, "both_clamp_first.csv", bias_sign=1,
                              which="first"))
    assert not out["runs"][0]["limiter"]["last_command_flagged"], out["runs"]
    assert not out["pairs"][0]["paired"], out["pairs"]
    # a one-direction log: a detection and a ceiling with the flag are both
    # excluded pending review (a flagged ceiling is not a "no detection")
    out = result(flag_limiter(up, "up_clamp.csv", bias_sign=1))
    r = out["runs"][0]
    assert r["limiter"]["clamped"] == 1 and not r["included"], r
    assert r["excluded"]["list"] == "excluded pending review", r["excluded"]
    assert "*** LIMITER" in run(str(pathlib.Path(d) / "up_clamp.csv")).stdout
    out = result(up, flag_limiter(ceiling, "ceiling_clamp.csv", bias_sign=1,
                                  which="first"))
    assert out["runs"][1]["excluded"]["list"] == "excluded pending review", (
        out["runs"][1]["excluded"])
    # a log without the applied-record columns is not read
    stripped = pathlib.Path(d) / "noseq.csv"
    text = pathlib.Path(up).read_text().splitlines()
    stripped.write_text("\n".join(
        ln if ln.startswith("#") else ",".join(ln.split(",")[:-5])
        for ln in text) + "\n")
    r = run(str(stripped))
    assert r.returncode == 1 and "not a breakaway-probe log" in r.stderr, r

    # Leg 2's approach when leg 1's slip is large enough to resolve it: the
    # elbow was 12 counts below leg 2's still position during leg 1's
    # staircase, so leg 2 was approached from below (positive first) or
    # from above (negative first).
    for sign, side in ((1, "from below"), (-1, "from above")):
        r2 = result(write_log2(d, f"slip12_{sign}.csv", sign=sign,
                               slip_counts=12))["runs"][1]
        assert r2["approach"] == side, (sign, r2["approach"])
        near(r2["excursion_deg"], sign * math.degrees(12 * COUNT), 1e-3)

    # one-direction logs only: no within-launch section, an empty pairs list
    assert result(up, close)["pairs"] == []
    assert "within-launch pairs" not in run(up, close).stdout
    # a one-direction log of the newest form (legs=1, the probe_leg column)
    # reads exactly as the earlier form
    one = write_log2(d, "one.csv", outcome1="reverse", legs_key="1",
                     summary2=False)
    old = write_log2(d, "one_old.csv", outcome1="reverse", legs_key=None,
                     leg_column=False, summary2=False)
    a, b = result(one), result(old)
    for x in a["runs"] + b["runs"]:
        x["log"] = "LOG"
    assert a["runs"] == b["runs"] and a["pairs"] == b["pairs"] == [], (a, b)
    # refusals: legs, the second summary and probe_leg must agree
    for name, kwargs in (
            ("no_summary2.csv", {"summary2": False}),
            ("summary2_legs1.csv", {"legs_key": "1"}),
            ("summary2_no_legs.csv", {"legs_key": None}),
            ("no_leg_column.csv", {"leg_column": False}),
            ("legs3.csv", {"legs_key": "3"})):
        r = run(write_log2(d, name, **kwargs))
        assert r.returncode == 1 and "do not agree" in r.stderr, (name, r)

    # The per-level shift and the count-rule replay (the sitting of
    # 2026-12-02: the elbow stood exactly 2.5 counts from a half-count
    # still position from an early level on, and the comparison in
    # radians detected it eleven levels later).
    def tie_elbow(t, level):
        # half a count against the bias until 0.2 s into level 3, then
        # exactly 2.5 counts along it, then 3.5 from leg 1's onset (10.2 s:
        # level 11)
        if t >= 10.2 - 1e-9:
            return 3.5
        return 2.5 if t >= 6.2 - 1e-9 else -0.5

    tie = write_log2(d, "tie.csv", level1=11, half1=True, elbow1=tie_elbow)
    out = result(tie)
    r1, r2 = out["runs"]
    assert r1["compare"] is None and r1["outcome"] == "onset", r1
    near(r1["detected_nm"], 0.275)
    rp = r1["replay"]
    assert (rp["level"], rp["logged_level"], rp["differs"]) == (3, 11, True)
    near(rp["detected_nm"], 0.075)
    near(rp["t_onset"], 6.2)
    # leg 2's replay agrees with its log
    assert r2["replay"]["level"] == 3 and not r2["replay"]["differs"], r2
    s = r1["shift"]
    assert s["on_grid"] and s["first_sustained_level"] == 3, s
    lv = {x["level"]: x for x in s["levels"]}
    assert sorted(lv) == list(range(1, 12)), sorted(lv)
    assert (lv[1]["rows"], lv[1]["mean_counts"], lv[1]["sustained_counts"],
            lv[1]["longest_at_one_count_ms"]) == (50, -0.5, -0.5, None), lv[1]
    near(lv[3]["mean_counts"], 1.3)
    assert lv[3]["sustained_counts"] == 2.5, lv[3]
    near(lv[3]["longest_at_one_count_ms"], 290.0, 1e-6)
    # the last level: its ramping rows and the row that ended it (the
    # onset's confirming sample)
    assert lv[11]["rows"] == 22 and lv[11]["sustained_counts"] == 3.5, lv[11]
    near(lv[11]["mean_counts"], (20 * 2.5 + 2 * 3.5) / 22)
    # the pair's figures are the logged ones, unchanged
    (p,) = out["pairs"]
    assert p["paired"] and p["tie_sensitive_legs"] == [1], p
    near(p["positive_detected_nm"], 0.275)
    near(p["negative_detected_nm"], 0.075)
    near(p["mean_nm"], 0.175)
    near(p["half_difference_nm"], 0.1)
    t = run(tie).stdout
    assert ("  " + tie + ": positive first: positive detected at 0.275 Nm, "
            "negative detected at 0.075 Nm; mean 0.1750 Nm, half-difference "
            "+0.1000 Nm (not a friction or gravity-error measurement by "
            "themselves); inter-leg displacement +0.75 deg, gravity term "
            "+0.010 Nm\n    the pair is sensitive to the tie (count-rule "
            "replay of leg 1 differs): do not read it as a pair\n"
            "detections combined") in t, t
    # and the combined detections say it too: on the included run, and
    # under the combined mean and half-difference
    assert ("(positive, detected at 0.275 Nm; gravity term: the "
            "reference's; count-rule replay differs: sensitive to the tie)"
            ) in t, t
    assert ("    these figures are sensitive to the tie (a combined run's "
            "count-rule replay differs): do not read them as a pair") in t, t
    # the first sustained level beside the logged detection, then the
    # replay, in leg 1's entry only
    block = shift_block(t, tie + " [leg 1]")
    assert block[:2] == [
        "  per-level shift, in counts along the bias from the still position "
        "(the detector's reference):",
        "    1 count or more first sustained (5 ms) in level 3 (0.075 Nm); "
        "logged: detected at 0.275 Nm"], block
    assert ("count-rule replay (this log has no compare=counts): in the "
            "same rows, 2.5 counts or more along the bias (tie included) for "
            "5 ms is first met in level 3 (0.075 Nm); logged: detected at "
            "0.275 Nm. The logged result is what the run did: it compared in "
            "floating-point radians then. The replay is the first level that "
            "qualifies under the count rule in the same rows. The bias would "
            "have been removed there, so the rows after it are not what a "
            "count-rule run would have recorded, and the replayed level must "
            "not replace the logged one in any pair.") in flat(
                "\n".join(block)), block
    assert t.count("count-rule replay (") == 1, t
    assert all(len(ln) <= 100 for ln in block), block
    # the table from level 1 (two before 3) through leg 1's last level
    rows = table_of(t, tie + " [leg 1]")
    assert [x[0] for x in rows] == [str(k) for k in range(1, 12)], rows
    assert rows[0] == ["1", "0.025", "50", "-0.50", "-0.5", "-"], rows
    assert rows[2] == ["3", "0.075", "50", "+1.30", "+2.5", "290.0"], rows
    assert rows[3] == ["4", "0.100", "50", "+2.50", "+2.5", "490.0"], rows
    assert rows[10] == ["11", "0.275", "22", "+2.59", "+3.5", "210.0"], rows
    # A leg logged as a ceiling whose rows meet the count rule: the replay
    # beside "none detected", and the launch (no pair) noted as sensitive.
    path = write_log2(d, "tie_ceiling.csv", outcome1="ceiling",
                      ceiling="0.1", half1=True, elbow1=tie_elbow)
    out2 = result(path)
    assert out2["runs"][0]["replay"]["level"] == 3, out2["runs"][0]
    assert out2["runs"][0]["replay"]["logged_level"] is None, out2["runs"][0]
    assert not out2["pairs"][0]["paired"], out2["pairs"]
    t = run(path).stdout
    assert (": positive first: positive none detected through 0.100 Nm (not "
            "a lower bound), negative detected at 0.075 Nm: no pair\n    the "
            "launch's result is sensitive to the tie (count-rule replay of "
            "leg 1 differs)\n") in t, t
    assert ("is first met in level 3 (0.075 Nm); logged: none detected "
            "through 0.100 Nm. The logged result is what the run did") in \
        flat(t), t
    # The same rows, the log marked compare=counts: no replay, no note on
    # the pair, the same shifts.
    marked = write_log2(d, "tie_marked.csv", level1=11, half1=True,
                        elbow1=tie_elbow, compare=True)
    out2 = result(marked)
    assert [x["compare"] for x in out2["runs"]] == ["counts", "counts"]
    assert [x["replay"] for x in out2["runs"]] == [None, None], out2["runs"]
    assert [x["shift"] for x in out2["runs"]] == [
        x["shift"] for x in out["runs"]]
    assert out2["pairs"][0]["tie_sensitive_legs"] == [], out2["pairs"]
    assert out2["pairs"][0]["tie_line"] is None, out2["pairs"]
    t = run(marked).stdout
    assert "count-rule replay" not in t and "sensitive to the tie" not in t
    # A count-rule run of the same elbow: the detection logged at the early
    # level (the bias removed there), no replay line.
    early = write_log2(d, "tie_counts.csv", level1=3, half1=True,
                       elbow1=tie_elbow, compare=True)
    out2 = result(early)
    near(out2["runs"][0]["detected_nm"], 0.075)
    assert out2["runs"][0]["replay"] is None, out2["runs"][0]
    t = run(early).stdout
    assert "count-rule replay" not in t and "sensitive to the tie" not in t
    assert shift_block(t, early + " [leg 1]")[1] == (
        "    1 count or more first sustained (5 ms) in level 3 (0.075 Nm); "
        "logged: detected at 0.075 Nm"), t
    assert table_of(t, early + " [leg 1]")[-1] == [
        "3", "0.075", "22", "-0.23", "+2.5", "10.0"], t

    # An isolated one-count flicker (single rows in levels 2 to 4) is not a
    # sustained shift: the first sustained level is the detection's, the
    # replay agrees with the log (no line), and the flicker shows as
    # single rows (0.0 ms) in the table.
    def flicker(t, level):
        if t >= T_RAMP + 4 * 0.5 + 0.2 - 1e-9:
            return 6
        return 1 if 2 <= level <= 4 and round(t / DT) % 10 == 3 else 0

    path = write_log(d, "flicker.csv", elbow=flicker)
    r = result(path)["runs"][0]
    assert r["shift"]["first_sustained_level"] == 5, r["shift"]
    rp = r["replay"]
    assert (rp["level"], rp["logged_level"], rp["differs"]) == (5, 5, False)
    near(rp["detected_nm"], 0.125)
    near(rp["t_onset"], 7.2)
    lv = {x["level"]: x for x in r["shift"]["levels"]}
    for k in (2, 3, 4):
        assert (lv[k]["sustained_counts"], lv[k]["longest_at_one_count_ms"]
                ) == (0.0, 0.0), lv[k]
        near(lv[k]["mean_counts"], 0.1)
    t = run(path).stdout
    assert "count-rule replay" not in t, t
    assert shift_block(t, path)[1] == (
        "    1 count or more first sustained (5 ms) in level 5 (0.125 Nm); "
        "logged: detected at 0.125 Nm"), t
    assert table_of(t, path) == [
        ["3", "0.075", "50", "+0.10", "+0.0", "0.0"],
        ["4", "0.100", "50", "+0.10", "+0.0", "0.0"],
        ["5", "0.125", "22", "+0.55", "+6.0", "10.0"]], t

    # A detection whose first sample is the first row of a level's time
    # (7.00 s, probe_level 5) came while the probe held level 4, and the
    # probe gives it level 4: the replay agrees with that log (no line).
    # The table keeps the rows' own levels, so its first sustained level
    # is 5 there.
    path = write_log(d, "boundary.csv", onset_level=4, onset_offset=0.5,
                     elbow=lambda t, level: 3 if t >= 7.0 - 1e-9 else 0)
    r = result(path)["runs"][0]
    rp = r["replay"]
    assert (rp["level"], rp["logged_level"], rp["differs"]) == (4, 4, False)
    near(rp["t_onset"], 7.0)
    assert r["shift"]["first_sustained_level"] == 5, r["shift"]
    assert "count-rule replay (" not in run(path).stdout

    # A shifted plateau (one count from 0.2 s into level 3 on) and continued
    # travel (a count more 0.2 s into each level from level 3), both from a
    # count-rule run: the same first sustained level, told apart by the
    # sustained shift (flat, or climbing a count per level).
    def plateau(t, level):
        if t >= T_RAMP + 5 * 0.5 + 0.2 - 1e-9:
            return 6
        return 1 if t >= 6.2 - 1e-9 else 0

    def travel(t, level):
        return max(0, time_level(t - 0.2) - 2)

    path = write_log(d, "plateau.csv", elbow=plateau, onset_level=6,
                     compare=True)
    r = result(path)["runs"][0]
    assert r["replay"] is None and r["shift"]["first_sustained_level"] == 3
    t = run(path).stdout
    assert shift_block(t, path)[1] == (
        "    1 count or more first sustained (5 ms) in level 3 (0.075 Nm); "
        "logged: detected at 0.150 Nm"), t
    assert table_of(t, path) == [
        ["1", "0.025", "50", "+0.00", "+0.0", "-"],
        ["2", "0.050", "50", "+0.00", "+0.0", "-"],
        ["3", "0.075", "50", "+0.60", "+1.0", "290.0"],
        ["4", "0.100", "50", "+1.00", "+1.0", "490.0"],
        ["5", "0.125", "50", "+1.00", "+1.0", "490.0"],
        ["6", "0.150", "22", "+1.45", "+6.0", "210.0"]], t
    path = write_log(d, "travel.csv", elbow=travel, compare=True)
    r = result(path)["runs"][0]
    assert r["shift"]["first_sustained_level"] == 3, r["shift"]
    t = run(path).stdout
    assert shift_block(t, path)[1] == (
        "    1 count or more first sustained (5 ms) in level 3 (0.075 Nm); "
        "logged: detected at 0.125 Nm"), t
    assert table_of(t, path) == [
        ["1", "0.025", "50", "+0.00", "+0.0", "-"],
        ["2", "0.050", "50", "+0.00", "+0.0", "-"],
        ["3", "0.075", "50", "+0.60", "+1.0", "290.0"],
        ["4", "0.100", "50", "+1.60", "+2.0", "490.0"],
        ["5", "0.125", "22", "+2.09", "+3.0", "210.0"]], t
    assert all(len(ln) <= 100 for ln in shift_block(t, path)), t

    # No level with a sustained count: no table, only the largest sustained
    # shift over the staircase.
    t = run(ceiling).stdout
    assert shift_block(t, ceiling) == [
        "  per-level shift, in counts along the bias from the still position "
        "(the detector's reference):",
        "    1 count or more never sustained (5 ms); logged: none detected "
        "through 0.600 Nm",
        "    largest sustained shift over the staircase: +0.0 counts"], t
    assert table_of(t, ceiling) == [], t

    # A leg whose staircase never began gets nothing new: never still, the
    # posture changed or never still in leg 2 (leg 1 has its shift), and a
    # loop stop before the first level's rows.
    for path, legs in ((moving, [None]),
                       (str(pathlib.Path(d) / "rolled.csv"), [1, None]),
                       (str(pathlib.Path(d) / "turning.csv"), [1, None]),
                       (write_log(d, "cut_early.csv", outcome="ceiling",
                                  loop_end="read_failed",
                                  loop_stop="feedback_gap", t_cut=4.0),
                        [None])):
        runs = result(path)["runs"]
        assert [None if x["shift"] is None else x["leg"]
                for x in runs] == legs, (path, runs)
        assert all(x["replay"] is None for x in runs if x["shift"] is None)
        t = run(path).stdout
        assert t.count("per-level shift") == sum(x is not None
                                                 for x in legs), t

    # Positions not on half counts: the refusal, no table, no replay.
    def off_grid(t, level):
        if t >= T_RAMP + 4 * 0.5 + 0.2 - 1e-9:
            return 6
        return 0.3 if level == 2 else 0

    for compare, tail in ((False, " and no count-rule replay"), (True, "")):
        path = write_log(d, f"offgrid_{int(compare)}.csv", elbow=off_grid,
                         compare=compare)
        r = result(path)["runs"][0]
        assert r["replay"] is None, r["replay"]
        assert (r["shift"]["on_grid"], r["shift"]["off_grid_rows"],
                r["shift"]["rows"]) == (False, 50, 222), r["shift"]
        near(r["shift"]["largest_off_counts"], 0.2, 1e-3)
        t = run(path).stdout
        block = shift_block(t, path)
        assert flat("\n".join(block)) == (
            "per-level shift: not shown: 50 of the staircase's 222 rows lie "
            "more than 0.05 count from a half count of the still position "
            "(up to 0.200 count); the positions are not on the encoder's "
            "grid, so there is no per-level table" + tail), block
        assert all(len(ln) <= 100 for ln in block), block
        assert table_of(t, path) == [] and "count-rule replay (" not in t, t

    # A compare key other than counts is refused.
    text = pathlib.Path(up).read_text().replace(
        "other_counts=6", "other_counts=6 compare=radians", 1)
    bad = pathlib.Path(d) / "compare_radians.csv"
    bad.write_text(text)
    r = run(str(bad))
    assert r.returncode == 1 and "unknown compare=radians" in r.stderr, r

    # The still band beside the detection (the reviewer's requests of
    # 2026-12-02): 0, 1 and 2 counts wide over the 201 rows of the window
    # (3.00 to 5.00 s), a whole, a half and a whole count, the threshold 3,
    # 2.5 and 3 counts from it.
    for width, kind, threshold in ((0, "whole", 3.0), (1, "half", 2.5),
                                   (2, "whole", 3.0)):
        path = write_log(d, f"band{width}.csv", band=width, compare=True)
        b = result(path)["runs"][0]["still_band"]
        assert (b["on_grid"], b["width_counts"], b["still_on"],
                b["threshold_counts"], b["middle_counts"], b["rows"],
                b["partial"]) == (True, width, kind, threshold, 0.0, 201,
                                  False), b
        near(b["t_first"], 3.0)
        lines = entry_of(run(path).stdout, path)
        assert lines[2] == (
            f"  still band {width} count{'' if width == 1 else 's'} wide (2 s "
            f"window): a {kind}-count still position, threshold "
            f"{threshold:g} counts from it"), lines
    # a log from before compare=counts: the half-count case says the run
    # compared in radians; a whole-count one does not
    t = run(write_log(d, "band1_old.csv", band=1)).stdout
    assert ("still band 1 count wide (2 s window): a half-count still "
            "position, threshold 2.5 counts from it (this log compared in "
            "radians, where a sample exactly there fell on either side)") in \
        flat(t), t
    assert "radians" not in run(write_log(d, "band2_old.csv", band=2)).stdout
    # a logged still position that is not the band's middle is named (the
    # synthetic still_half: every window row half a count from it)
    path = write_log(d, "band_mid.csv", still_half=True, compare=True)
    assert added_line(run(path).stdout, path, "still band") == (
        "still band 0 counts wide (2 s window): a half-count still position, "
        "threshold 2.5 counts from it; the band's middle is -0.5 counts from "
        "the logged still position"), run(path).stdout
    # rows off the grid (0.3 count) or a half count apart: no width
    for name, step in (("band_off.csv", 0.3), ("band_mixed.csv", 0.5)):
        path = write_log(d, name, approach_counts=0, moved=(4.0, step),
                         compare=True)
        b = result(path)["runs"][0]["still_band"]
        assert not b["on_grid"] and b["width_counts"] is None, b
        assert added_line(run(path).stdout, path, "still band") == (
            "still band (2 s window): its 201 rows are not on whole counts "
            "(within 0.05 count), so no width is given"), path

    # The detection's first sample (7.20 s) and the one that confirmed it
    # (7.21 s, the end row), from a half-count still position: 2.5 then 3.5
    # counts along the bias (both directions), and 2.5 on both.
    def detection(confirm):
        def elbow(t, level):
            if t >= 7.21 - 1e-9:
                return confirm
            return 2.5 if t >= 7.2 - 1e-9 else -0.5
        return elbow

    for name, sign, confirm in (("det35.csv", 1, 3.5),
                                ("det35_neg.csv", -1, 3.5),
                                ("det25.csv", 1, 2.5)):
        path = write_log(d, name, sign=sign, approach_counts=-20 * sign,
                         band=1, compare=True, elbow=detection(confirm))
        r = result(path)["runs"][0]
        assert r["detection_shift"] == {
            "t_onset": 7.2, "began_counts": 2.5, "t_confirmed": 7.21,
            "confirmed_counts": confirm}, r["detection_shift"]
        lines = entry_of(run(path).stdout, path)
        assert lines[3] == (f"  detection: began at +2.5 counts, confirmed at "
                            f"+{confirm:.1f} counts (along the bias from the "
                            "still position)"), lines
    # no detection, no line (a ceiling)
    r = result(ceiling)["runs"][0]
    assert r["detection_shift"] is None and r["still_band"] is not None, r
    assert added_line(run(ceiling).stdout, ceiling, "detection:") is None

    # The rest before the staircase: the elbow 3 counts away until 1.5 s
    # (3.50 s of rest), or at its rest from the log's first row (at least
    # 5.00 s); in a second leg, at least back to the leg's first row when
    # leg 1's slip was within 2 counts of leg 2's still position, else since
    # the slip.
    for name, kwargs, rest, line in (
            ("rest3.csv", {"approach_counts": 0, "moved": (1.5, -3)},
             {"band_counts": 2, "seconds": 3.5, "since_t": 1.5,
              "at_least": False, "first_row_of": "log"},
             "rest before the staircase: the elbow within 2 counts for 3.50 "
             "s (since t=1.500 s)"),
            ("rest_all.csv", {"approach_counts": 0},
             {"band_counts": 2, "seconds": 5.0, "since_t": 0.0,
              "at_least": True, "first_row_of": "log"},
             "rest before the staircase: the elbow within 2 counts for at "
             "least 5.00 s: the log begins there")):
        path = write_log(d, name, **kwargs)
        r = result(path)["runs"][0]
        assert r["rest"] == rest, r["rest"]
        lines = entry_of(run(path).stdout, path)
        assert lines[4] == "  " + line, lines
    r = result(write_log2(d, "rest_leg2.csv", slip_counts=7))["runs"][1]
    near(r["rest"]["seconds"], 9.41 - 7.22)
    assert r["rest"]["at_least"] and r["rest"]["first_row_of"] == "leg 2", r
    t = run(str(pathlib.Path(d) / "rest_leg2.csv")).stdout
    assert "the elbow within 2 counts for at least 2.19 s: leg 2 begins " \
        "there" in t, t
    r = result(both)["runs"][1]
    near(r["rest"]["seconds"], 2.0)
    near(r["rest"]["since_t"], 7.41)
    assert not r["rest"]["at_least"], r["rest"]
    # a leg whose staircase never began: none of these
    r = result(moving)["runs"][0]
    assert (r["still_band"], r["rest"], r["detection_shift"],
            r["other_joints_counts"]) == (None, None, None, None), r
    lines = entry_of(run(moving).stdout, moving)
    for word in ("still band", "rest before", "detection:", "other joints"):
        assert not any(ln.startswith("  " + word) for ln in lines), (word,
                                                                      lines)

    # The other joints' largest distances, in every log (here one from
    # before compare=counts and the twist keys): the base pan a count, the
    # upper-arm twist 3 and the wrist roll 2 from 6.0 s on.
    path = write_log(d, "others_old.csv", joints_at=lambda t: (
        {0: 1, 2: 3, 6: -2} if t >= 6.0 - 1e-9 else {}))
    r = result(path)["runs"][0]
    assert r["other_joints_counts"] == {
        "base_pan": 1.0, "shoulder_tilt": 0.0, "upper_arm_twist": 3.0,
        "forearm_twist": 0.0, "wrist_bend": 0.0, "wrist_roll": 2.0}, r
    assert r["twist"] is None and r["servo_temperature"] is None, r
    t = run(path).stdout
    lines = entry_of(t, path)
    k = next(i for i, ln in enumerate(lines) if ln.startswith("  other"))
    assert lines[k:k + 2] == [
        "  other joints' largest distance from their still positions in the "
        "staircase [counts]: base pan 1.0,",
        "    shoulder tilt 0.0, upper-arm twist 3.0, forearm twist 0.0, wrist "
        "bend 0.0, wrist roll 2.0"], lines
    assert "twist limit" not in t and "servo temperature" not in t, t
    # the added lines (still band, detection, rest, other joints) within 100
    # columns
    assert all(len(ln) <= 100 for ln in lines[2:5] + lines[k:k + 2]), lines

    # The upper-arm twist's own limit (a log with the twist keys). Its still
    # position 2.86 degrees from zero, the 12-count limit applied, and from
    # 6.30 s (level 3) the twist 7 counts away (8 from 7.00 s): the earlier
    # limit would have ended the staircase there. From then on the elbow
    # is a count along the bias (6 from the onset at 7.20 s), the gravity
    # term alternates 0.8371 and 0.8373 Nm and present minus goal is -5.
    twist_rest = (0.1, -0.2, 0.05, -1.2, 0.4, 0.5, -0.6)

    def twist_creep(t):
        return {2: 8 if t >= 7.0 - 1e-9 else 7 if t >= 6.3 - 1e-9 else 0}

    def twist_block(text, log):
        lines = entry_of(text, log)
        k = next(i for i, ln in enumerate(lines)
                 if ln.startswith("  upper-arm twist limit"))
        end = next(i for i, ln in enumerate(lines)
                   if ln.startswith("  other joints"))
        return lines[k:end]

    mid = write_log(
        d, "twist_mid.csv", q_rest=twist_rest, compare=True,
        twist=(12, 6.3, 3), joints_at=twist_creep,
        elbow=lambda t, level: (6 if t >= 7.2 - 1e-9
                                else 1 if t >= 6.3 - 1e-9 else 0),
        gravity_at=lambda t: (0.837 if t < 6.3 - 1e-9 else
                              0.8371 if round(t / DT) % 2 else 0.8373),
        lag_at=lambda t: -2 if t < 6.3 - 1e-9 else -5)
    r = result(mid)["runs"][0]
    tw = r["twist"]
    assert (tw["joint"], tw["limit_counts"], tw["other_counts"],
            tw["twist_counts"], tw["within_range"], tw["old_limit_level"]) \
        == (2, 12, 6, 12, True, 3), tw
    near(tw["still_deg"], math.degrees(0.05), 1e-4)
    near(tw["range_deg"], 10.0, 1e-4)
    near(tw["old_limit_t"], 6.3)
    before, after = tw["before"], tw["from"]
    # the staircase's 222 rows (5.00 to 7.21 s): 130 before 6.30 s, 92 on
    assert (before["rows"], after["rows"]) == (130, 92), tw
    assert (before["mean_counts"], before["sustained_counts"],
            before["present_minus_goal_cnt"],
            before["twist_largest_counts"]) == (0.0, 0.0, -2, 0.0), before
    near(before["gravity_mean_nm"], 0.837)
    near(before["gravity_range_nm"], 0.0)
    near(after["mean_counts"], (90 * 1 + 2 * 6) / 92)
    assert (after["sustained_counts"], after["present_minus_goal_cnt"],
            after["twist_largest_counts"]) == (6.0, -5, 8.0), after
    near(after["gravity_mean_nm"], 0.8372)
    near(after["gravity_range_nm"], 0.0002)
    assert r["other_joints_counts"]["upper_arm_twist"] == 8.0, r
    block = twist_block(run(mid).stdout, mid)
    assert block[:3] == [
        "  upper-arm twist limit: 12 counts (its still position +2.86 deg, "
        "within 10 deg of zero)",
        "    the earlier limit of 6 counts would have ended the staircase in "
        "level 3 at t=6.300 s:",
        "                rows  elbow mean  sustained 5 ms  gravity [Nm]  range "
        "[mNm]  present-goal  twist"], block
    assert block[3].split() == ["before", "130", "+0.00", "+0.0", "0.8370",
                                "0.00", "-2", "0.0"], block
    assert block[4].split() == ["from", "it", "on", "92", "+1.11", "+6.0",
                                "0.8372", "0.20", "-5", "8.0"], block
    assert flat("\n".join(block[5:])) == (
        "(the elbow's shift along the bias and the twist's distance in "
        "counts from their still positions; present-goal: the elbow's "
        "median current counts; observations of the encoder and the model, "
        "not a friction value or a gravity error)"), block
    assert all(len(ln) <= 100 for ln in block), block
    # the 12-count limit and no crossing: one line, no block
    path = write_log(d, "twist_none.csv", q_rest=twist_rest, compare=True,
                     twist=(12, -1.0, 0), joints_at=lambda t: (
                         {2: 5} if t >= 6.3 - 1e-9 else {}))
    tw = result(path)["runs"][0]["twist"]
    assert (tw["limit_counts"], tw["old_limit_t"], tw["old_limit_level"],
            tw["before"], tw["from"]) == (12, None, None, None, None), tw
    # the rows agree with the record (5 counts at most): nothing unrecorded
    assert tw["unrecorded_crossing"] is None and not tw["same_sample"], tw
    block = twist_block(run(path).stdout, path)
    assert flat("\n".join(block[1:])) == (
        "the earlier limit of 6 counts would not have ended the staircase "
        "(the twist never more than 6.5 counts from its still position)"), \
        block
    # the 6-count limit (the twist's still position 17.19 degrees from zero)
    path = write_log(d, "twist6.csv", compare=True, twist=(6, -1.0, 0))
    tw = result(path)["runs"][0]["twist"]
    assert (tw["limit_counts"], tw["within_range"]) == (6, False), tw
    block = twist_block(run(path).stdout, path)
    assert flat("\n".join(block)) == (
        "upper-arm twist limit: 6 counts, as the other joints (its still "
        "position +17.19 deg, not within 10 deg of zero)"), block
    # the 12-count limit passed at 6.30 s and the staircase ended by the
    # twist 13 counts away at 7.20 s (other_moved): that row is no staircase
    # row (220 rows, 90 from 6.30 s on), but the other joints were judged on
    # it, so the twist's largest distance is 13 counts
    path = write_log(d, "twist_moved.csv", q_rest=twist_rest, compare=True,
                     outcome="other_moved", twist=(12, 6.3, 3),
                     joints_at=lambda t: {2: 13 if t >= 7.2 - 1e-9
                                          else 7 if t >= 6.3 - 1e-9 else 0})
    r = result(path)["runs"][0]
    assert r["outcome"] == "other_moved" and r["shift"]["rows"] == 220, r
    assert (r["twist"]["before"]["rows"], r["twist"]["from"]["rows"]) == (
        130, 90), r["twist"]
    assert r["twist"]["from"]["twist_largest_counts"] == 13.0, r["twist"]
    assert r["other_joints_counts"]["upper_arm_twist"] == 13.0, r
    t = run(path).stdout
    assert "other_moved: no result" in t and "upper-arm twist 13.0" in t, t
    # the crossing an earlier sample than the end: the block as before the
    # same-sample wording of 2026-12-03 (no "same sample" clause)
    assert not r["twist"]["same_sample"], r["twist"]
    assert r["twist"]["unrecorded_crossing"] is None, r["twist"]
    block = twist_block(t, path)
    assert block[1:5] == [
        "    the earlier limit of 6 counts would have ended the staircase in "
        "level 3 at t=6.300 s:",
        "                rows  elbow mean  sustained 5 ms  gravity [Nm]  range "
        "[mNm]  present-goal  twist",
        "    before       130       +0.00            +0.0        0.8370       "
        "  0.00            -2    0.0",
        "    from it on    90       +0.00            +0.0        0.8370       "
        "  0.00            -2   13.0"], block
    assert "same sample" not in t, t
    # A jump beyond both limits in one sample (the reviewer's finding of
    # 2026-12-03): the twist 6 counts away from 6.30 s (the earlier limit
    # itself, not beyond it), then 13 at 7.20 s, the sample that ended the
    # staircase (other_moved on the twist). The fixed probe records that
    # sample as the earlier limit's crossing too (old_limit_t the end's
    # time, old_limit_level its level, 5): the line says so and that the
    # same sample ended the staircase. That row is no staircase row, so
    # from it on there are none: "-" for every figure but the twist's 13.
    def twist_jump(t):
        return {2: 13 if t >= 7.2 - 1e-9 else 6 if t >= 6.3 - 1e-9 else 0}

    jump = write_log(d, "twist_jump.csv", q_rest=twist_rest, compare=True,
                     outcome="other_moved", twist=(12, 7.2, 5),
                     joints_at=twist_jump)
    r = result(jump)["runs"][0]
    tw = r["twist"]
    assert r["outcome"] == "other_moved" and r["shift"]["rows"] == 220, r
    assert (tw["limit_counts"], tw["old_limit_level"], tw["same_sample"],
            tw["unrecorded_crossing"]) == (12, 5, True, None), tw
    near(tw["old_limit_t"], 7.2)
    assert (tw["before"]["rows"], tw["before"]["twist_largest_counts"]) == (
        220, 6.0), tw
    assert tw["from"] == {
        "rows": 0, "mean_counts": None, "sustained_counts": None,
        "gravity_mean_nm": None, "gravity_range_nm": None,
        "present_minus_goal_cnt": None, "twist_largest_counts": 13.0}, tw
    t = run(jump)
    assert t.returncode == 0, t.stderr
    block = twist_block(t.stdout, jump)
    assert block[1:6] == [
        "    the earlier limit of 6 counts would have ended the staircase in "
        "level 5 at t=7.200 s; the same",
        "      sample was also beyond the limit of 12 counts and ended the "
        "staircase (from it on, no",
        "      staircase row: the twist's distance is that sample's):",
        "                rows  elbow mean  sustained 5 ms  gravity [Nm]  range "
        "[mNm]  present-goal  twist",
        "    before       220       +0.00            +0.0        0.8370       "
        "  0.00            -2    6.0"], block
    assert block[6] == (
        "    from it on     0           -               -             -       "
        "     -             -   13.0"), block
    assert all(len(ln) <= 100 for ln in block), block
    assert "never more than" not in t.stdout, t.stdout
    # The same rows with a log's record from before that fix (old_limit_t=-1
    # old_limit_level=0): the rows show the twist beyond the earlier limit,
    # so no "never more than" from the key alone; the line says the record
    # and the rows disagree (the first such row the end's, at 7.20 s: the 6
    # counts before it are not beyond the earlier limit).
    prefix = write_log(d, "twist_jump_prefix.csv", q_rest=twist_rest,
                       compare=True, outcome="other_moved",
                       twist=(12, -1.0, 0), joints_at=twist_jump)
    tw = result(prefix)["runs"][0]["twist"]
    assert (tw["old_limit_t"], tw["old_limit_level"], tw["same_sample"],
            tw["before"], tw["from"]) == (None, None, False, None, None), tw
    assert tw["unrecorded_crossing"]["twist_largest_counts"] == 13.0, tw
    near(tw["unrecorded_crossing"]["t_first"], 7.2)
    t = run(prefix)
    assert t.returncode == 0, t.stderr
    block = twist_block(t.stdout, prefix)
    assert block[1:] == [
        "    the log records no crossing of the earlier limit of 6 counts "
        "(old_limit_t=-1) although its rows",
        "      show the twist up to 13.0 counts from its still position (the "
        "first row more than 6.5 counts",
        "      from it at t=7.200 s): the log's record and its rows disagree; "
        "a log written before the fix of",
        "      2026-12-03 does this when the twist jumped beyond both limits "
        "in one sample"], block
    assert "never more than" not in t.stdout, t.stdout
    assert "would have ended" not in t.stdout, t.stdout
    # the same rows in a log from before the twist keys: the other joints'
    # line only
    path = write_log(d, "twist_moved_old.csv", q_rest=twist_rest,
                     compare=True, outcome="other_moved",
                     joints_at=lambda t: {2: 7 if t >= 7.2 - 1e-9 else 0})
    r = result(path)["runs"][0]
    assert r["twist"] is None, r
    assert r["other_joints_counts"]["upper_arm_twist"] == 7.0, r
    assert "twist limit" not in run(path).stdout

    # The servo temperatures: the line in a log with the twist keys (the
    # elbow 41 then 43 C), absent from one ("not recorded"), and nothing for
    # an older log (above: others_old.csv). Once per log, in leg 1's entry.
    temps = ([30, 31, 32, 41, 33, 34, 35, 36], [30, 31, 33, 43, 34, 35, 36, 37])
    path = write_log(d, "temps.csv", q_rest=twist_rest, compare=True,
                     twist=(12, -1.0, 0), temps=temps)
    st = result(path)["runs"][0]["servo_temperature"]
    assert st == {"recorded": True, "start_c": temps[0], "end_c": temps[1],
                  "probed_start_c": 41, "probed_end_c": 43,
                  "all_start_c": [30, 41], "all_end_c": [30, 43]}, st
    assert added_line(run(path).stdout, path, "servo temperature") == (
        "servo temperature [C]: elbow 41 before the run, 43 after it; all "
        "joints 30..41 before, 30..43 after")
    path = write_log(d, "temps_none.csv", q_rest=twist_rest, compare=True,
                     twist=(12, -1.0, 0))
    assert result(path)["runs"][0]["servo_temperature"] == {
        "recorded": False}
    assert "  servo temperature: not recorded" in entry_of(
        run(path).stdout, path)
    # a two-direction log: the temperature once, in leg 1's entry; each
    # leg its own limit line (the twist 17.19 degrees from zero: 6 counts)
    path = write_log2(d, "temps_two.csv", compare=True,
                      twist=[(6, -1.0, 0), (6, -1.0, 0)])
    t = run(path).stdout
    assert t.count("  servo temperature: not recorded") == 1, t
    assert "  servo temperature: not recorded" in entry_of(
        t, path + " [leg 1]"), t
    for leg in (1, 2):
        assert sum(ln.startswith("  upper-arm twist limit: 6 counts, as the "
                                 "other joints")
                   for ln in entry_of(t, f"{path} [leg {leg}]")) == 1, t
    assert [x["twist"]["limit_counts"] for x in result(path)["runs"]] == [
        6, 6]

    # Malformed twist keys and temperature lines are refused.
    good = write_log(d, "twist_good.csv", q_rest=twist_rest, compare=True,
                     twist=(12, -1.0, 0), temps=temps)
    assert run(good).returncode == 0
    old_counts = write_log(d, "twist_old_counts.csv", compare=True)
    for path, words in (
            (write_log(d, "twist_nocompare.csv", twist=(12, -1.0, 0)),
             "with the twist keys on its probe line but no compare=counts"),
            (edited(good, "twist_two_keys.csv", " twist_range_rad=0.174533",
                    ""),
             "whose probe line does not give twist_joint, twist_counts and "
             "twist_range_rad once each"),
            (edited(good, "twist_twice.csv", "twist_counts=12",
                    "twist_counts=12 twist_counts=12"),
             "whose probe line does not give twist_joint, twist_counts and "
             "twist_range_rad once each"),
            (edited(good, "twist_no_summary.csv",
                    " twist_limit_counts=12 old_limit_t=-1 old_limit_level=0",
                    ""),
             "whose probe_summary line does not give twist_limit_counts, "
             "old_limit_t and old_limit_level once each"),
            (edited(good, "twist_summary_two.csv", " old_limit_level=0", ""),
             "whose probe_summary line does not give"),
            (edited(old_counts, "twist_summary_only.csv", " q_release=",
                    " twist_limit_counts=6 old_limit_t=-1 old_limit_level=0 "
                    "q_release="),
             "whose probe_summary line gives twist keys (twist_limit_counts, "
             "old_limit_t, old_limit_level) that its probe line does not"),
            (write_log2(d, "twist_no_summary2.csv", compare=True,
                        twist=[(12, -1.0, 0), None]),
             "whose probe_summary2 line does not give"),
            (edited(write_log2(d, "twist_base2.csv", compare=True),
                    "twist_summary2_only.csv", " gate_joint=-1",
                    " twist_limit_counts=6 gate_joint=-1"),
             "whose probe_summary2 line gives twist keys"),
            (edited(good, "twist_limit7.csv", "twist_limit_counts=12",
                    "twist_limit_counts=7"), "have malformed values"),
            (write_log(d, "twist_old_under6.csv", compare=True,
                       twist=(6, 6.3, 3)), "have malformed values"),
            (edited(good, "twist_level_x.csv", "old_limit_level=0",
                    "old_limit_level=x"), "have malformed values"),
            (edited(good, "temps7.csv", "start=30,", "start="),
             "servo_temperature_c line is malformed"),
            (edited(good, "temps_noend.csv", " end=30,", " finish=30,"),
             "servo_temperature_c line is malformed")):
        r = run(path)
        assert r.returncode == 1 and words in r.stderr, (path, r.stderr)

    # Refusals.
    r = run(write_log(d, "pd.csv", run_mode="elbow-pd"))
    assert r.returncode == 1 and "not a breakaway-probe log" in r.stderr, r
    r = run(write_log(d, "old.csv", old_format=True))
    assert r.returncode == 1 and "earlier format" in r.stderr, r.stderr
    r = run(write_log(d, "empty.csv", rows=False))
    assert r.returncode == 1 and "no rows" in r.stderr, r.stderr
    # A log that does not say how its control loop ended is not read.
    r = run(write_log(d, "nofooter.csv", loop_footer=False))
    assert r.returncode == 1 and "reply_paced lines" in r.stderr, r.stderr
    r = run()
    assert r.returncode == 2 and "usage" in r.stderr, r.stderr
    r = run(up, "--bogus")
    assert r.returncode == 2 and "usage" in r.stderr, r.stderr

print("breakaway regressions OK")
