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
  * the refusals (an x7_pd PD log, a summary of the earlier format, no
    rows, wrong arguments).
"""

import json
import math
import pathlib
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


def write_log(d, name, *, sign=1, approach_counts=-20, outcome="onset",
              onset_level=5, ceiling="0.6", requested=None, q_rest=REST,
              gravity=0.837, stop_deg=None, run_mode="elbow-breakaway",
              rows=True, old_format=False, loop_end="observer_veto",
              loop_stop="none", loop_footer=True, t_cut=None):
    """One synthetic probe log at 100 Hz from t = 0 to 12 s. The elbow
    rests approach_counts counts from its still position until 2 s, then
    moves to it by 2.5 s; the release marker is at 3.0 s (the release
    posture is the rest). outcome is onset (detected in onset_level),
    ceiling, inconclusive or not_still (the forearm twist keeps turning).
    stop_deg: after the onset the elbow is carried on, along the bias, to
    that many degrees from its release posture on the last row, where the
    motion stop trips. loop_end and loop_stop are the reply-paced loop's
    footer (loop_footer=False: no footer at all); t_cut ends the rows there
    (a loop stop's last sample)."""
    lines = [f"# run_mode: {run_mode}",
             "# pd: joint=3 level=0 kp=0 kd=0 cap_nm=0.5",
             f"# probe: joint=3 sign={sign:+d} step_nm=0.025 step_s=0.5 "
             f"ceiling_nm={ceiling} "
             f"ceiling_requested_nm={ceiling if requested is None else requested} "
             "still_window_s=2 still_counts=2 still_deadline_s=8 "
             "onset_counts=3 onset_sustain_s=0.005 other_counts=6"]
    cols = (["t", "released"] + [f"q{j}" for j in range(8)]
            + ["goal_cnt3", "present_cnt3", "pd_q_ref", "pd_tau",
               "probe_gravity", "probe_bias", "probe_level", "probe_state"])
    lines.append(",".join(cols))
    n = int(round(12.0 / DT)) + 1
    levels = round(float(ceiling) / STEP)
    t_onset = T_RAMP + (onset_level - 1) * 0.5 + 0.2
    t_end = {"onset": t_onset + 0.005, "not_still": 11.0}.get(outcome, 99.0)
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
        if outcome == "not_still":
            q[4] += 0.01 * t
        level, state = 0, 0
        if t >= 3.0:
            state = 1
        if outcome != "not_still" and t >= T_RAMP - 1e-9:
            state, level = 2, 1 + int((t - T_RAMP) / 0.5 + 1e-9)
            if outcome == "onset" and t >= t_onset - 1e-9:
                # 6 counts along the bias, and with a stop carried on to
                # stop_deg from the release posture on the last row
                q[3] += sign * 6 * COUNT
                if stop_deg is not None and t >= t_end:
                    u = (t - t_end) / (t_last - t_end)
                    q[3] = q_rest[3] + sign * (
                        6 * COUNT + u * (math.radians(stop_deg)
                                         - 6 * COUNT))
            if t >= t_end - 1e-9:
                state, level = 3, 0
        if outcome == "not_still" and t >= t_end - 1e-9:
            state = 5
        bias = sign * level * STEP
        goal = 100 + 10 * level
        cells = [f"{t:.4f}", str(int(t >= 3.0))]
        cells += [f"{x:.6f}" for x in q]
        cells += [str(goal), str(goal - 2), f"{q[3]:.6f}", "0.0000",
                  f"{gravity:.6f}", f"{bias:.6f}", str(level), str(state)]
        lines.append(",".join(cells))
    still = ",".join(f"{x:.6f}" for x in q_rest)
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
    }[outcome]
    summary = (f"# probe_summary: {fields} gravity_at_ramp_nm="
               f"{gravity if outcome != 'not_still' else 0.0:.6f} "
               f"q_still={still if outcome != 'not_still' else zeros} "
               f"q_release={still}")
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
