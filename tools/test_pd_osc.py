#!/usr/bin/env python3
"""Regressions for pd_osc.py, run under ctest.

Synthetic x7_pd logs at 1 kHz with a known history of the PD joint
(joint 5), the marker at 3 s. Checked: the reversal count itself; a quiet
hold (no flag, exit 0, the ripple column's label); a hold that swings 20
counts at 5 Hz with its feedback capped (capped-at-rest and
swinging-at-rest, exit 1); the same swing only from 13 s on, where the
operator's hand is expected (no flag); a step that overshoots once and
rests (the step row's time, no flag); a step that rings for 0.8 s and
rests (rings alone); a step that keeps swinging at the cap (rings,
at-the-cap, capped-at-rest and swinging-at-rest); a step the joint does
not follow (off-reference); a step run without a step row
(step-missing); a complete track (its spans from pd_track_state, no
flag), one capped for 0.6 s of a second of its motion (at-the-cap), one
in catches at 4 reversals a second (no flag) and at 16 (rings), one that
ended in TRACK LOST and one never set (track-incomplete). The reviewer's
cases of 2026-12-05: a track whose log ends 0.2 s after its motion and a
step whose log ends 0.25 s or 2.5 s after it (no-quiet-window, although
a quiet second came before the motion), the same runs with a full quiet
second after (no flag); a half-second 13 Hz burst and 0.6 s of capping
laid across a boundary of the table's windows (rings and at-the-cap from
the rolling windows, the table's own windows each under the count); 510
capped rows within one second laid so that each window sampled every
0.1 s holds 460 (at-the-cap: the capped rows are counted from every
row); the sampled windows of a stretch of exactly one second, of half a
second and of 1.25 s (none reaching outside the stretch);
capped rows in a last piece the table leaves out (capped-at-rest); a
track that ended on a bad sample in state 5 (track-incomplete). Then the
program's largest speed at 1.7 of 2 rad/s (near-the-stop) and a run the
motion stop ended (motion-stop); the reviewer's two cases of 2026-12-07
for another joint's travel: a hold in which the floating joint 4 rolls
at 5 degrees per second, every row but the last under 30 degrees and
the last, the motion stop's, beyond (passive-travel with motion-stop:
the last row counts), and a completed track in which joint 4 passes 30
degrees in the home move, reaches 74.6 and comes back to its release
reading (passive-travel alone, with the time and the span of the first
row beyond and the largest displacement; neither the last row nor the
motion's rows alone would show it); joint 4 at 29.9 degrees (no flag)
and at -31 (the direction); a hold too short for a quiet stretch
(no-quiet-window); the JSON output with its stretches; a log of x7_pd
--gains (gains=own, its own kp, kd and cap_nm): the swinging hold's flags,
and the quiet hold's JSON equal to the table's but for the header's cap; a
log without a marker (exit 3); and the refusals (not an x7_pd log, wrong
arguments: exit 2).

Logs of x7_pd --joint all (run_mode arm-pd, every arm joint under the PD,
its columns q<j>, pd_q_ref<j>, pd_tau<j>, pd_flags<j>): a quiet hold of
every joint (no flag, one block per joint named with its cap, each with
its ten quiet windows); the tilt swinging and capped (capped-at-rest and
swinging-at-rest naming the tilt alone, the flex's feedforward and effort
bits on every row no cap); the elbow and the wrist capped (one
capped-at-rest line naming both); the forearm reading 40 degrees off its
reference (off-reference for it, and no passive-travel: no arm joint is
outside the PD); a completed track (no flag, the spans in every block); a
stalled one, the tilt at its cap for a second of the motion and held
(at-the-cap naming the tilt, track-incomplete); the JSON (a list of
joints, each with its stretches and windows); a log without a marker
(exit 3) and one without a joint's pd_flags column (exit 2).
"""

import json
import math
import pathlib
import subprocess
import sys
import tempfile

sys.path.insert(0, str(pathlib.Path(__file__).parent))
import pd_osc  # noqa: E402

TOOL = "tools/pd_osc.py"
DT = 0.001
LSB = 2.0 * math.pi / 4096.0
MARKER = 3.0
STEP = 0.0872664626
JOINT = 5


def write_log(d, name, *, kind="hold", t_end=20.0,
              marker: float | None = MARKER,
              error=None, capped=None, step_t=None, follow=True,
              states=None, track_set=1, final_state=5, bad_sample=0,
              speed=0.03, stopped=0, pd_line=True, others=None,
              setting="kp=5 kd=0.25 cap_nm=0.5", gains=None):
    """error(t) -> the joint's error [counts] added to its reference;
    capped(t) -> bool; step_t: the reference steps by STEP on the first
    row after it; states(t) -> pd_track_state of a track run; others:
    {joint: f(t) -> that joint's displacement [deg] from its reading on
    the marker's row}, each a q column of its own; setting: the "# pd:"
    line's kp, kd and cap_nm; gains: the text of a gains key ending that
    line (x7_pd --gains: own)."""
    lines = ["# run_mode: elbow-pd"]
    if pd_line:
        lines.append(f"# pd: joint={JOINT} level=A {setting} "
                     f"motion={kind} amplitude_rad=0 anchor=release"
                     + ("" if gains is None else f" gains={gains}"))
    lines.append("# motion_stop: displacement_rad=0.523599 speed_rad_s=2 "
                 "speed_window_s=0.05 joints=0-6 from=release")
    columns = ["t", "released", f"q{JOINT}", "pd_q_ref", "pd_tau",
               "pd_clamped"]
    if kind == "track":
        columns.append("pd_track_state")
    others = others or {}
    columns += [f"q{j}" for j in sorted(others)]
    lines.append(",".join(columns))
    n = int(round(t_end / DT)) + 1
    for i in range(n):
        t = i * DT
        released = int(marker is not None and t >= marker - 1e-9)
        ref = 0.5
        if step_t is not None and t > step_t + 1e-9:
            ref += STEP
        e = error(t) if error and released else 0.0
        q = ref + e * LSB
        if step_t is not None and not follow:
            q = 0.5
        cap = int(bool(capped and released and capped(t)))
        cells = [f"{t:.4f}", str(released), f"{q:.6f}", f"{ref:.6f}",
                 f"{0.5 if cap else 0.05:.4f}", str(cap)]
        if kind == "track":
            cells.append(str(states(t) if states and released else 0))
        for j in sorted(others):
            away = others[j](t) if released else 0.0
            cells.append(f"{0.1 + math.radians(away):.6f}")
        lines.append(",".join(cells))
    lines.append("# pd_summary: clamped_updates=0 engaged=1")
    if kind == "track":
        lines.append(f"# track_summary: set={track_set} refused=0 "
                     f"state={final_state} bad_sample={bad_sample}")
    speeds = ",".join(["0.0307"] * JOINT + [f"{speed:.4f}"]
                      + ["0.0307"] * (6 - JOINT))
    lines.append(f"# motion_stop_summary: stopped={stopped} kind=none "
                 f"armed=1 max_speed_rad_s={speeds}")
    path = pathlib.Path(d) / name
    path.write_text("\n".join(lines) + "\n")
    return str(path)


def run(*args):
    p = subprocess.run([sys.executable, TOOL, *args], capture_output=True,
                       text=True)
    return p.returncode, p.stdout, p.stderr


def flags(out):
    return [line.split()[1].rstrip(":") for line in out.splitlines()
            if line.startswith("FLAG ")]


def swing(amplitude, hz, t0, t1=1e9):
    def f(t):
        if not t0 <= t < t1:
            return 0.0
        return amplitude * math.sin(2.0 * math.pi * hz * (t - t0))
    return f


def track_states(t):
    s = t - MARKER
    # waiting 3 s, home 2 s, rest 1 s, motion 6 s, after
    return 1 if s < 3 else 2 if s < 5 else 3 if s < 6 else 4 if s < 12 else 5


def check(cond, what):
    if not cond:
        print(f"FAIL: {what}")
        sys.exit(1)


def main():
    # the reversal count
    check(pd_osc.reversals([0, 1, 2, 5, 9, 9, 9], 3) == 0, "monotone")
    check(pd_osc.reversals([0, 5, 9, 6, 5, 5], 3) == 1, "one overshoot")
    check(pd_osc.reversals([0, 1, 0, 1, 0, 1, 0], 3) == 0, "flicker")
    sine = [10.0 * math.sin(2.0 * math.pi * 5.0 * i * DT)
            for i in range(1000)]
    check(pd_osc.reversals(sine, 3) in (9, 10), "5 Hz for a second")

    # the sampled windows stay inside their stretch: a stretch of exactly
    # one second on the 1 kHz grid is its own single window (the
    # reviewer's case: the last window started one row early)
    grid = [i * DT for i in range(3000)]
    check(pd_osc.rolling(grid, 1000, 2000) == [(1000, 2000)],
          f"exact second: {pd_osc.rolling(grid, 1000, 2000)}")
    check(pd_osc.rolling(grid, 1000, 1500) == [(1000, 1500)], "half second")
    spans = pd_osc.rolling(grid, 1000, 2250)
    check(min(i for i, _ in spans) == 1000
          and max(j for _, j in spans) == 2250
          and spans[-1] == (1250, 2250)
          and all(j - i == 1000 for i, j in spans),
          f"a stretch of 1.25 s: {spans}")

    with tempfile.TemporaryDirectory() as d:
        flicker = swing(0.6, 37.0, 0.0)

        code, out, _ = run(write_log(d, "hold.csv", error=flicker))
        check(code == 0 and "no flag" in out and "tau ripple rms" in out,
              f"quiet hold: {code}\n{out}")
        check(out.count("| yes") == 10, f"a hold's ten quiet windows\n{out}")

        code, out, _ = run(write_log(
            d, "hold-swing.csv", error=swing(10.0, 5.0, 7.0),
            capped=lambda t: 7.0 <= t < 9.0 and int(t * 1000) % 10 == 0))
        check(code == 1 and flags(out) == ["capped-at-rest",
                                           "swinging-at-rest"],
              f"swinging hold: {code}\n{out}")

        code, out, _ = run(write_log(d, "hold-hand.csv",
                                     error=swing(40.0, 3.0, 16.0)))
        check(code == 0, f"a hand after the quiet windows: {code}\n{out}")

        def settle(t0, cycles_hz=0.0, ring_s=0.0, sustain=0.0):
            def f(t):
                s = t - t0
                if s <= 0:
                    return 0.0
                # the joint starts one step behind its new reference
                e = -STEP / LSB * math.exp(-s / 0.05) * math.cos(
                    2.0 * math.pi * 3.0 * min(s, 0.25))
                if cycles_hz and s < ring_s:
                    e += 8.0 * math.sin(2.0 * math.pi * cycles_hz * s)
                if sustain:
                    e += sustain * math.sin(2.0 * math.pi * 4.0 * s)
                return e
            return f

        step_t = MARKER + 8.0
        code, out, _ = run(write_log(d, "step.csv", kind="step",
                                     step_t=step_t, error=settle(step_t)))
        check(code == 0 and "step row at 11.00 s (8.00 s after the marker)"
              in out, f"settling step: {code}\n{out}")

        code, out, _ = run(write_log(
            d, "step-ring.csv", kind="step", step_t=step_t,
            error=settle(step_t, cycles_hz=8.0, ring_s=0.8)))
        check(code == 1 and flags(out) == ["rings"],
              f"ringing step: {code}\n{out}")

        code, out, _ = run(write_log(
            d, "step-cycle.csv", kind="step", step_t=step_t,
            error=settle(step_t, sustain=27.0),
            capped=lambda t: t > step_t and int(t * 1000) % 5 < 3))
        check(code == 1 and flags(out) == [
            "capped-at-rest", "swinging-at-rest", "rings", "at-the-cap"],
            f"limit cycle after a step: {code}\n{out}")

        code, out, _ = run(write_log(d, "step-stuck.csv", kind="step",
                                     step_t=step_t, follow=False))
        check(code == 1 and flags(out) == ["off-reference"],
              f"step not followed: {code}\n{out}")

        code, out, _ = run(write_log(d, "step-none.csv", kind="step"))
        check(code == 1 and flags(out) == ["step-missing"],
              f"step run without a step: {code}\n{out}")

        code, out, _ = run(write_log(d, "track.csv", kind="track",
                                     states=track_states, error=flicker))
        check(code == 0 and all(
            f"\n{name} " in out for name in
            ("waiting", "home", "rest", "motion", "after")),
            f"complete track: {code}\n{out}")

        code, out, _ = run(write_log(
            d, "track-cap.csv", kind="track", states=track_states,
            capped=lambda t: 10.0 <= t < 10.6))
        check(code == 1 and flags(out) == ["at-the-cap"],
              f"track at the cap: {code}\n{out}")

        code, out, _ = run(write_log(
            d, "track-catches.csv", kind="track", states=track_states,
            error=swing(8.0, 2.0, 9.0, 15.0)))
        check(code == 0, f"track in catches: {code}\n{out}")

        code, out, _ = run(write_log(
            d, "track-ring.csv", kind="track", states=track_states,
            error=swing(8.0, 8.0, 9.0, 15.0)))
        check(code == 1 and flags(out) == ["rings"],
              f"track ringing: {code}\n{out}")

        code, out, _ = run(write_log(
            d, "track-lost.csv", kind="track", final_state=7,
            states=lambda t: 7 if t > 12.0 else track_states(t)))
        check(code == 1 and "track-incomplete" in flags(out),
              f"track lost: {code}\n{out}")

        code, out, _ = run(write_log(
            d, "track-unset.csv", kind="track", track_set=0,
            states=lambda _t: 0))
        check(code == 1 and flags(out) == ["track-incomplete"],
              f"track never set: {code}\n{out}")

        # the reviewer's cases of 2026-12-05: a log that ends before a
        # full quiet second after the motion is not evidence of its end
        code, out, _ = run(write_log(d, "track-short.csv", kind="track",
                                     states=track_states, t_end=15.2))
        check(code == 1 and flags(out) == ["no-quiet-window"]
              and "after the motion" in out,
              f"track ending 0.2 s after its motion: {code}\n{out}")
        code, out, _ = run(write_log(d, "track-2s.csv", kind="track",
                                     states=track_states, t_end=17.05))
        check(code == 0, f"track ending 2 s after its motion: {code}\n{out}")

        code, out, _ = run(write_log(d, "step-short.csv", kind="step",
                                     step_t=step_t, error=settle(step_t),
                                     t_end=step_t + 0.25))
        check(code == 1 and flags(out) == ["no-quiet-window"]
              and "after the step" in out,
              f"step ending 0.25 s after it: {code}\n{out}")
        code, out, _ = run(write_log(d, "step-2s5.csv", kind="step",
                                     step_t=step_t, error=settle(step_t),
                                     t_end=step_t + 2.5))
        check(code == 1 and flags(out) == ["no-quiet-window"],
              f"step ending 2.5 s after it: {code}\n{out}")
        code, out, _ = run(write_log(d, "step-3s.csv", kind="step",
                                     step_t=step_t, error=settle(step_t),
                                     t_end=step_t + 3.05))
        check(code == 0, f"step ending 3 s after it: {code}\n{out}")

        # a half-second 13 Hz burst of 50 counts across a table boundary
        # (the motion's windows start at 9 s): 7 reversals in each table
        # window, 13 in a rolling one
        code, out, _ = run(write_log(
            d, "track-burst.csv", kind="track", states=track_states,
            error=swing(25.0, 13.0, 10.75, 11.25)))
        check(code == 1 and flags(out) == ["rings"],
              f"burst across a boundary: {code}\n{out}")
        r = json.loads(run(str(pathlib.Path(d) / "track-burst.csv"),
                           "--json")[1])
        split = [w["reversals"] for w in r["windows"]
                 if w["span"] == "motion"][1:3]
        check(max(split) < 12 and sum(split) >= 12,
              f"the burst is split by the table: {split}")

        code, out, _ = run(write_log(
            d, "track-cap-split.csv", kind="track", states=track_states,
            capped=lambda t: 10.6 <= t < 11.2))
        check(code == 1 and flags(out) == ["at-the-cap"],
              f"capping across a boundary: {code}\n{out}")

        # the reviewer's case: 510 capped rows within the second from
        # 9.05 s, laid so that every window sampled each 0.1 s holds 460.
        # The capped rows are counted from every row: any one second.
        code, out, _ = run(write_log(
            d, "track-cap-510.csv", kind="track", states=track_states,
            capped=lambda t: (9.05 - 1e-9 <= t < 9.305 - 1e-9
                              or 9.795 - 1e-9 <= t < 10.05 - 1e-9)))
        r = json.loads(run(str(pathlib.Path(d) / "track-cap-510.csv"),
                           "--json")[1])
        moving = [s for s in r["stretches"] if s["class"] == "moving"][0]
        check(code == 1 and flags(out) == ["at-the-cap"]
              and moving["capped_rows"][0] == 510
              and moving["capped_rows_total"] == 510,
              f"510 capped rows in one second: {code}\n{out}")

        # rows the table leaves out (a last piece under 0.5 s) are judged
        code, out, _ = run(write_log(
            d, "step-tail.csv", kind="step", step_t=step_t,
            error=settle(step_t), t_end=step_t + 3.3,
            capped=lambda t: step_t + 3.1 <= t < step_t + 3.2))
        check(code == 1 and flags(out) == ["capped-at-rest"],
              f"capped rows in the last piece: {code}\n{out}")

        code, out, _ = run(write_log(d, "track-bad.csv", kind="track",
                                     states=track_states, bad_sample=1))
        check(code == 1 and flags(out) == ["track-incomplete"]
              and "bad sample" in out,
              f"track ended on a bad sample: {code}\n{out}")

        code, out, _ = run(write_log(d, "fast.csv", speed=1.7))
        check(code == 1 and flags(out) == ["near-the-stop"]
              and "joint 5: 1.70 rad/s of 2" in out,
              f"near the stop: {code}\n{out}")

        code, out, _ = run(write_log(d, "stopped.csv", stopped=1))
        check(code == 1 and flags(out) == ["motion-stop"],
              f"motion stop: {code}\n{out}")

        # another joint's travel (the reviewer's cases of 2026-12-07).
        # A hold: joint 4 rolls at 5 deg/s from 2 s after the marker;
        # the log's last row, the one the motion stop tripped on, is the
        # only one beyond 30 degrees.
        def roll(t):
            return max(0.0, 5.0 * (t - MARKER - 2.0))

        def away(degrees):
            return lambda t: degrees if t > MARKER + 1.0 else 0.0
        t_trip = MARKER + 2.0 + 6.001
        code, out, _ = run(write_log(
            d, "roll-stop.csv", t_end=t_trip, stopped=1,
            others={4: roll, 2: away(3.0)}))
        check(code == 1
              and flags(out) == ["passive-travel", "motion-stop"]
              and "joint 4: +30.0 deg from its release reading at "
                  "t=11.00 s, first beyond 30 deg at t=11.00 s (8.00 s "
                  "after the marker, in released)" in out
              and "j2 +3.0 j4 +30.0" in out,
              f"the tripping row: {code}\n{out}")
        code, out, _ = run(write_log(
            d, "roll-under.csv", t_end=t_trip - 0.002,
            others={4: roll}))
        check("passive-travel" not in flags(out),
              f"every row under 30 degrees: {code}\n{out}")

        # A completed track: joint 4 passes 30 degrees in the home move
        # (4.5 s after the marker), reaches 74.6 and is back on its
        # release reading at the end.
        def excursion(t):
            s = t - MARKER
            if s < 3.0:
                return 0.0
            if s < 8.0:
                return min(74.6, 20.0 * (s - 3.0))
            return max(0.0, 74.6 - 20.0 * (s - 8.0))
        code, out, _ = run(write_log(d, "roll-back.csv", kind="track",
                                     states=track_states,
                                     others={4: excursion}))
        check(code == 1 and flags(out) == ["passive-travel"]
              and "joint 4: +74.6 deg from its release reading" in out
              and "first beyond 30 deg at t=7.50 s (4.50 s after the "
                  "marker, in home)" in out,
              f"out and back in a track: {code}\n{out}")
        code, out, _ = run(write_log(d, "roll-back.csv", kind="track",
                                     states=track_states,
                                     others={4: excursion}), "--json")
        r = json.loads(out)
        check(r["passive_travel"] == [
            {"joint": 4, "largest_deg": r["passive_travel"][0]["largest_deg"],
             "largest_t": r["passive_travel"][0]["largest_t"],
             "first_beyond_t": r["passive_travel"][0]["first_beyond_t"],
             "first_beyond_span": "home"}]
              and abs(r["passive_travel"][0]["largest_deg"] - 74.6) < 0.01
              and abs(r["passive_travel"][0]["first_beyond_t"] - 7.5) < 0.002,
              f"json passive travel: {r['passive_travel']}")

        code, out, _ = run(write_log(d, "near.csv",
                                     others={4: away(29.9)}))
        check(code == 0 and flags(out) == [] and "j4 +29.9" in out,
              f"29.9 degrees: {code}\n{out}")
        code, out, _ = run(write_log(d, "negative.csv",
                                     others={1: away(-31.0)}))
        check(code == 1 and flags(out) == ["passive-travel"]
              and "joint 1: -31.0 deg" in out,
              f"-31 degrees: {code}\n{out}")

        code, out, _ = run(write_log(d, "short.csv", t_end=4.5))
        check(code == 1 and flags(out) == ["no-quiet-window"],
              f"short hold: {code}\n{out}")

        code, out, _ = run(write_log(d, "hold.csv", error=flicker),
                           "--json")
        r = json.loads(out)
        check(code == 0 and r["joint"] == JOINT and r["flags"] == []
              and len(r["windows"]) == 17 and r["windows"][2]["quiet"]
              and "tau_ripple_rms_nm" in r["windows"][0]
              and [s["class"] for s in r["stretches"]] == ["quiet"],
              f"json: {code}")

        # x7_pd --gains (gains=own ending the "# pd:" line): read as any
        # candidate A log, the cap the header's own (0.8 Nm, not the
        # table's 0.5); the swinging hold's flags and the quiet hold's
        # result are the same as without the key
        swinging = {"error": swing(10.0, 5.0, 7.0),
                    "capped": lambda t: 7.0 <= t < 9.0
                    and int(t * 1000) % 10 == 0}
        own = "kp=12 kd=0.125 cap_nm=0.8"
        code, out, _ = run(write_log(d, "own-swing.csv", setting=own,
                                     gains="own", **swinging))
        check(code == 1 and flags(out) == ["capped-at-rest",
                                           "swinging-at-rest"],
              f"own gains, swinging hold: {code}\n{out}")
        code, out, _ = run(write_log(d, "own-hold.csv", error=flicker,
                                     setting=own, gains="own"), "--json")
        r = json.loads(out)
        code_t, out_t, _ = run(write_log(d, "table-hold.csv", error=flicker),
                               "--json")
        rt = json.loads(out_t)
        check(code == 0 and code_t == 0 and r["cap_nm"] == 0.8
              and rt["cap_nm"] == 0.5 and r["flags"] == rt["flags"] == []
              and r["windows"] == rt["windows"]
              and r["stretches"] == rt["stretches"],
              f"own gains, quiet hold json: {code} {code_t}")

        code, out, _ = run(write_log(d, "nomarker.csv", marker=None))
        check(code == 3 and "no release marker" in out,
              f"no marker: {code}\n{out}")

        code, _, err = run(write_log(d, "nopd.csv", pd_line=False))
        check(code == 2 and "not an x7_pd log" in err, f"not x7_pd: {code}")
        code, _, err = run()
        check(code == 2 and "usage" in err, f"no arguments: {code}")
        code, _, err = run("a.csv", "b.csv")
        check(code == 2 and "usage" in err, f"two logs: {code}")
        code, _, err = run(str(pathlib.Path(d) / "absent.csv"))
        check(code == 2, f"absent log: {code}")

    with tempfile.TemporaryDirectory() as d:
        arm_cases(d)

    print("pd osc regressions OK")


ARM_NAMES = ("pan", "tilt", "twist", "elbow", "forearm", "flex", "wrist")
ARM_CAPS = (1, 1, 1, 1, 0.5, 0.5, 0.5)


def write_arm_log(d, name, *, kind="hold", t_end=20.0, errors=None,
                  capped=None, bits=None, states=None, final_state=5,
                  columns_out=(), dwell=False):
    """An x7_pd --joint all log (run_mode arm-pd), every arm joint j under
    the PD on its reference 0.1 j rad. errors: {joint: f(t) -> its error
    [counts]} after the marker; capped: {joint: f(t) -> bool}, the rows
    its cap acted in (pd_flags bit 0, its pd_tau then 0.5, else 0.05);
    bits: {joint: f(t) -> pd_flags' other bits}; states(t): a track's
    pd_track_state; columns_out: columns left out of the log; dwell: a
    track whose motion asks nothing (every pd_dq_ref 0 on its rows:
    otherwise the pan's is 0.1 rad/s there)."""
    errors, capped, bits = errors or {}, capped or {}, bits or {}
    lines = ["# run_mode: arm-pd",
             "# pd: joints=0-6 level=A vel_tau_s=0.003 vel_hyst_rad=0 "
             f"vel_res_tau_s=0 ramp_s=0.5 motion={kind} move_delay_s=3 "
             "anchor=release"]
    for j in range(7):
        lines.append(f"# pd_joint: joint={j} name={ARM_NAMES[j]} kp=5 "
                     f"kd=0.25 cap_nm={ARM_CAPS[j]:g} gains=table")
    lines.append("# motion_stop: displacement_rad=0.523599 speed_rad_s=2 "
                 "speed_window_s=0.05 joints=0-6 from=release")
    columns = (["t", "released"] + [f"q{j}" for j in range(7)]
               + [f"{c}{j}" for j in range(7)
                  for c in ("pd_q_ref", "pd_dq_ref", "pd_v", "pd_tau",
                            "pd_flags")]
               + (["pd_track_state"] if kind == "track" else []))
    keep = [c not in columns_out for c in columns]
    lines.append(",".join(c for c, k in zip(columns, keep) if k))
    for i in range(int(round(t_end / DT)) + 1):
        t = i * DT
        released = int(t >= MARKER - 1e-9)
        q, pd = [], []
        for j in range(7):
            ref = 0.1 * j
            e = errors[j](t) if j in errors and released else 0.0
            cap = int(bool(j in capped and released and capped[j](t)))
            flags = cap | (bits[j](t) if j in bits and released else 0)
            q.append(f"{ref + e * LSB:.6f}")
            rate = (0.1 if kind == "track" and not dwell and j == 0
                    and released and states(t) == 4 else 0.0)
            pd += [f"{ref:.6f}", f"{rate:.6f}", "0.000000",
                   f"{0.5 if cap else 0.05:.4f}", str(flags)]
        cells = [f"{t:.4f}", str(released)] + q + pd
        if kind == "track":
            cells.append(str(states(t) if released else 0))
        lines.append(",".join(c for c, k in zip(cells, keep) if k))
    lines.append("# pd_summary: engaged=1 engage_t=3.001000")
    for j in range(7):
        lines.append(f"# pd_joint_summary: joint={j} clamped_updates=0 "
                     "ff_clamped_updates=0 effort_clamped_updates=0 "
                     "limiter_clamped_rows=0 limiter_gated_rows=0")
    if kind == "track":
        lines.append(f"# track_summary: set=1 refused=0 state={final_state} "
                     f"stall_joint={1 if final_state == 7 else -1} "
                     "bad_sample=0")
    lines.append("# motion_stop_summary: stopped=0 kind=none armed=1 "
                 "max_speed_rad_s=" + ",".join(["0.0307"] * 7))
    path = pathlib.Path(d) / name
    path.write_text("\n".join(lines) + "\n")
    return str(path)


def arm_cases(d):
    flicker = swing(0.6, 37.0, 0.0)
    quiet = {j: flicker for j in range(7)}
    code, out, _ = run(write_arm_log(d, "arm-hold.csv", errors=quiet))
    lines = out.splitlines()
    check(code == 0 and "no flag" in out and lines[0] == (
        "arm-hold.csv: joints 0-6 (x7_pd --joint all), hold, 20001 rows, "
        "release at 3.00 s, last row at 20.00 s"),
        f"quiet hold of every joint: {code}\n{out}")
    titles = [line for line in lines if " (joint " in line]
    check(titles == [f"{n} (joint {j}), cap {ARM_CAPS[j]:g} Nm"
                     for j, n in enumerate(ARM_NAMES)],
          f"a block per joint: {titles}")
    check(out.count("| yes") == 70, f"each joint's ten quiet windows\n{out}")

    # the tilt swings at the cap; the flex's other bounds act on every row
    code, out, _ = run(write_arm_log(
        d, "arm-swing.csv", errors={**quiet, 1: swing(10.0, 5.0, 7.0)},
        capped={1: lambda t: 7.0 - 1e-9 <= t < 9.0 - 1e-9
                and round(t * 1000) % 10 == 0},
        bits={5: lambda t: 6}))
    found = [line for line in out.splitlines() if line.startswith("FLAG ")]
    check(code == 1 and flags(out) == ["capped-at-rest", "swinging-at-rest"]
          and all(line.split(": ", 1)[1].startswith("tilt (joint 1): ")
                  and "; " not in line for line in found)
          and "FLAG capped-at-rest: tilt (joint 1): released: 200 rows"
          in found,
          f"the tilt swinging: {code}\n{found}")

    # two joints capped: one line names both
    code, out, _ = run(write_arm_log(
        d, "arm-two.csv", errors=quiet,
        capped={3: lambda t: 5.0 - 1e-9 <= t < 5.003 - 1e-9,
                6: lambda t: 8.0 - 1e-9 <= t < 8.01 - 1e-9}))
    check(code == 1 and flags(out) == ["capped-at-rest"]
          and "FLAG capped-at-rest: elbow (joint 3): released: 3 rows; wrist "
          "(joint 6): released: 10 rows" in out.splitlines(),
          f"two joints capped: {code}\n{out}")

    # the forearm 40 degrees off its reference: off-reference for it, and
    # no passive-travel (every arm joint is a PD joint)
    off = math.radians(40.0) / LSB
    code, out, _ = run(write_arm_log(
        d, "arm-off.csv", errors={**quiet, 4: lambda t: off}))
    check(code == 1 and flags(out) == ["off-reference"]
          and "FLAG off-reference: forearm (joint 4): released: +40.00 deg "
          "in the second from t=5.00 s" in out.splitlines()
          and "largest travel" not in out,
          f"the forearm off its reference: {code}\n{out}")

    # a completed track, and a stalled one (the tilt at its cap for a
    # second of the motion, then held)
    code, out, _ = run(write_arm_log(d, "arm-track.csv", kind="track",
                                     states=track_states, errors=quiet))
    check(code == 0 and all(out.count(f"\n{name} ") == 7 * n for name, n in
                            (("waiting", 3), ("home", 2), ("rest", 1),
                             ("motion", 6))),
          f"a completed track of every joint: {code}\n{out}")

    def stalled(t):
        return 7 if t >= MARKER + 10.0 else track_states(t)
    code, out, _ = run(write_arm_log(
        d, "arm-stall.csv", kind="track", states=stalled, final_state=7,
        errors=quiet, capped={1: lambda t: MARKER + 9.0 <= t
                              < MARKER + 10.0}))
    check(code == 1 and flags(out) == ["at-the-cap", "track-incomplete"]
          and "FLAG at-the-cap: tilt (joint 1): moving: 1000 rows in the "
          "second from t=12.00 s" in out.splitlines()
          and "FLAG track-incomplete: state 7" in out.splitlines(),
          f"a stalled track: {code}\n{out}")
    # A dwell: a track whose motion asks nothing of any joint (every
    # pd_dq_ref 0 on its rows) is judged as rest from its first row to a
    # second after its end. The tilt swings at 5 Hz for 3 s of the dwell
    # and is quiet from then on, after the motion too: swinging-at-rest in
    # the dwell (the reviewer's case on the all-joint sheet, 2026-12-10).
    # The same swing in a motion that moves raises nothing: ten reversals
    # a second, and a moving stretch asks for twelve.
    in_dwell = swing(10.0, 5.0, MARKER + 7.0, MARKER + 10.0)
    code, out, _ = run(write_arm_log(
        d, "arm-dwell-swing.csv", kind="track", states=track_states,
        errors={**quiet, 1: in_dwell}, dwell=True))
    found = [x for x in out.splitlines() if x.startswith("FLAG ")]
    check(code == 1 and flags(out) == ["swinging-at-rest"]
          and found[0].startswith("FLAG swinging-at-rest: tilt (joint 1): "
                                  "dwell: ")
          and " reversals in the second from t=" in found[0]
          and "after" not in found[0],
          f"a swing in the dwell alone: {code}\n{found}")
    code, out, _ = run(write_arm_log(
        d, "arm-motion-swing.csv", kind="track", states=track_states,
        errors={**quiet, 1: in_dwell}))
    check(code == 0 and flags(out) == [],
          f"the same swing while the motion moves: {code}\n{out}")
    code, out, _ = run(write_arm_log(d, "arm-dwell.csv", kind="track",
                                     states=track_states, errors=quiet,
                                     dwell=True))
    check(code == 0 and flags(out) == [] and "\n  quiet  dwell " in out,
          f"a quiet dwell: {code}\n{out}")
    code, out, _ = run(str(pathlib.Path(d) / "arm-dwell.csv"), "--json")
    r = json.loads(out)
    spans = [(x["class"], x["span"]) for x in r["joints"][1]["stretches"]]
    check(spans == [("quiet", "waiting"), ("moving", "moving"),
                    ("quiet", "dwell"), ("quiet", "after")]
          and r["joints"][1]["stretches"][1]["to_t"] < MARKER + 6.0
          and abs(r["joints"][1]["stretches"][2]["from_t"]
                  - (MARKER + 6.0)) < 2 * DT
          and abs(r["joints"][1]["stretches"][2]["to_t"]
                  - (MARKER + 13.0)) < 2 * DT,
          f"a dwell's stretches: {spans}")
    # a joint at rest off its reference in the dwell and after it: both
    # stretches named, the dwell first
    code, out, _ = run(write_arm_log(
        d, "arm-dwell-off.csv", kind="track", states=track_states,
        errors={**quiet, 1: lambda t: 3.0 / math.degrees(LSB)
                if t >= MARKER + 4.0 else 0.0}, dwell=True))
    found = [x for x in out.splitlines() if x.startswith("FLAG ")]
    check(code == 1 and flags(out) == ["off-reference"]
          and found[0].startswith("FLAG off-reference: tilt (joint 1): "
                                  "dwell: +3.00 deg in the second from t=")
          and ", after: +3.00 deg in the second from t=" in found[0],
          f"off its reference in the dwell and after: {code}\n{found}")
    # the same cap as the stalled track's, in a dwell: at rest, so one
    # capped row is a flag (not five hundred in a second)
    code, out, _ = run(write_arm_log(
        d, "arm-dwell-cap.csv", kind="track", states=track_states,
        errors=quiet, dwell=True,
        capped={1: lambda t: abs(t - (MARKER + 9.0)) < 0.5 * DT}))
    check(code == 1 and flags(out) == ["capped-at-rest"]
          and "FLAG capped-at-rest: tilt (joint 1): dwell: 1 rows"
          in out.splitlines(),
          f"one capped row in the dwell: {code}\n{out}")
    code, out, _ = run(str(pathlib.Path(d) / "arm-stall.csv"), "--json")
    r = json.loads(out)
    check("joint" not in r and [x["joint"] for x in r["joints"]]
          == list(range(7))
          and [x["cap_nm"] for x in r["joints"]] == list(ARM_CAPS)
          and all(x["stretches"] and x["windows"] for x in r["joints"])
          and r["joints"][1]["stretches"][1]["capped_rows_total"] == 1000
          and r["passive_travel"] == []
          and [f for f, _ in r["flags"]] == ["at-the-cap",
                                              "track-incomplete"],
          f"json of every joint: {code}")

    code, out, _ = run(write_arm_log(d, "arm-nomarker.csv", t_end=2.0))
    check(code == 3 and "no release marker" in out
          and out.startswith("arm-nomarker.csv: joints 0-6 (x7_pd --joint "
                             "all), hold, 2001 rows\n"),
          f"no marker: {code}\n{out}")
    code, _, err = run(write_arm_log(d, "arm-noflags.csv", t_end=4.0,
                                     columns_out=("pd_flags3",)))
    check(code == 2 and "columns missing: pd_flags3" in err,
          f"no pd_flags3: {code} {err}")


if __name__ == "__main__":
    main()
