#!/usr/bin/env python3
"""Regressions for pd_hold.py, run under ctest.

Synthetic x7_pd hold logs, one row per millisecond, written to a temporary
directory: the release marker at t = 2.000 s, the engaging row at 2.001 s,
the gain ramp 0.5 s, so the window is [3.001, 9.001) s (rows 3001 to 9000)
with its first 2 s on rows 3001 to 5000 and its last 2 s on rows 7001 to
9000. Every joint but the PD's reads 3 counts from the reference, so a
tool reading the wrong joint misses H1.

Checked: a quiet hold (PASS, RMS 0 and 0); a one-count toggle with a
constant-level answer (PASS, text pinned); a reading two counts from the
reference (MISS H1 only); one pd_tau sample of 0.121 Nm (MISS H2 only) and
of exactly 0.12 Nm (met); the last 2 s RMS exactly 1.5 times the first
(met) and just above (MISS H3 only); a quiet first 2 s and a nonzero last
(MISS H3 with the note, text pinned); two criteria missed, both named; a
run over 11 counts (the text shortened, the JSON whole); the run ending before the window's end, no release marker, a 5 ms gap in the
window (a 2 ms one is fine), a motion stop before the window's end (each
INDETERMINATE, exit 2); samples outside the window that would miss every
criterion (from the engaging row to just before the window, from the
window's end on, a gap after it) change nothing; the reference's count
taken from pd_q_ref, not from the first reading; the wrist (joint 6)
scored from q6 and tau_meas6; an anchor-at-start log noted; the JSON's
figures equal to the text's; and the refusals (motion=move, a breakaway
probe log, not an x7_pd log, no rows, wrong arguments: exit 3).

Step runs (motion=step, the reference stepping 10 degrees on the first row
after the marker plus 8 s, row 10001): the window before the step scored
as a hold's (PASS, while the joint swings and the PD answers 1 Nm after
the step), the output naming the step run and the window's 1 s margin
before the step; a step inside the window (INDETERMINATE); a refused step
(the reference constant) scored as a hold, and said so; a step that was
not taken (move_refused=2, the elbow off the anchor just before the
step's time) scored as a hold, said so, with the figures of the same rows
in a hold log; a reference that changes again after the step (said so); a
hold log's JSON without the step key.

The row gap rule from the feedback_time stamps (logs with the column; the
fixtures above have none): 1.584 ms by the stamps where t shows 1.5 ms
(scored, printed to the microsecond with its source); 2.0 ms by t and
2.049 ms by the stamps (INDETERMINATE); 2.1 ms by t and 1.960 ms by the
stamps (scored; INDETERMINATE by t without the column); exactly 2 ms by
the stamps (scored); a stamp in the window equal to the previous row's,
before it, not a number or missing (INDETERMINATE, the rows named); such
stamps outside the window (nothing), and next to its edges
(INDETERMINATE); a log with and without the column, the stamps on t's
grid or realistic (t their rounding): the same verdict and figures, the
gap line and fields apart.
"""

import json
import math
import pathlib
import subprocess
import sys
import tempfile

TOOL = "tools/pd_hold.py"
LSB = 2.0 * math.pi / 4096.0
REF = -814        # the reference's count in every log
MARKER = 2000     # the release marker's row (t = 2.000 s)
ENGAGE = MARKER + 1
W0, W1 = 3001, 9001           # the window's rows: [W0, W1)
FIRST_END, LAST_START = 5001, 7001

STEP = 0.174532925  # a step run's amplitude_rad
STEP_ROW = 10001     # the first row after the marker plus 8 s

COLUMNS = (["t", "released", "operator_event"]
           + [f"{n}{j}" for j in range(8)
              for n in ("q", "tau_meas", "tau_request")]
           + ["pd_q_ref", "pd_dq_ref", "pd_v", "pd_tau", "pd_clamped"])


def zero(k):
    return 0


def write_log(d, name, *, joint=3, setting="level=A kp=8 kd=0.25 cap_nm=1",
              motion="hold", marker=True, end=12000, offset=zero, tau=zero,
              meas=lambda k: 0.5, pd_v=zero, clamped=zero, drop=(),
              stop=None, probe=False, anchor=True, rows=True, step=None,
              refused=False, not_taken=False, ref_extra=None, stamps=None,
              t_cell=None):
    """Rows 0..end (t = k / 1000 s). offset(k): the PD joint's reading in
    counts from REF; tau(k): pd_tau from the engaging row on (0 before);
    meas(k): its tau_meas; drop: the rows left out; stop (kind, value,
    limit, row): the motion stop ended the run on that row. motion="step":
    pd_q_ref steps by STEP on row `step` (none when refused, the summary
    then says move_refused=1, or when not_taken, move_refused=2);
    ref_extra(k): added to the engaged rows' pd_q_ref. stamps(k): the
    feedback_time cell (the column, right after t as in x7_pd's logs, is
    there only when stamps is given); t_cell(k): the t cell's text instead
    of k / 1000 when it returns one."""
    refused_code = 2 if not_taken else int(refused)
    refused = refused or not_taken
    mode = "elbow-breakaway" if probe else (
        "elbow-pd" if joint == 3 else "wrist-pd")
    lines = [f"# run_mode: {mode}", "# loop: reply"]
    stepping = motion == "step"
    if setting is not None:
        lines.append(f"# pd: joint={joint} {setting} vel_tau_s=0.003 "
                     "vel_hyst_rad=0 vel_res_tau_s=0 ramp_s=0.5 "
                     f"motion={motion} amplitude_rad="
                     f"{STEP if stepping else 0} peak_speed_rad_s=0.3 "
                     f"move_delay_s={8 if stepping else 2}"
                     + (" anchor=release" if anchor else ""))
        lines.append("# motion_stop: displacement_rad=0.523599 speed_rad_s=2 "
                     "speed_window_s=0.05 joints=0-6 from=release")
    if probe:
        lines.append("# probe: joint=3 sign=+1 ceiling_nm=0.6 legs=1")
    lines.append(",".join(COLUMNS if stamps is None else
                          COLUMNS[:1] + ["feedback_time"] + COLUMNS[1:]))
    last = end if stop is None else stop[3]
    for k in range(last + 1 if rows else 0):
        if k in drop:
            continue
        released = int(marker and k >= MARKER)
        engaged = marker and k >= ENGAGE
        cells = [(t_cell(k) if t_cell else None) or f"{k / 1000:.4f}"]
        cells += [] if stamps is None else [stamps(k)]
        cells += [str(released), "0"]
        for j in range(8):
            if j == joint:
                q, m = (REF + offset(k)) * LSB, meas(k)
            else:
                q, m = (REF + 3) * LSB, 0.9
            cells += [f"{q:.6f}", f"{m:.4f}", f"{m:.4f}"]
        q_ref = REF * LSB if engaged else (REF + offset(k)) * LSB
        if engaged and step is not None and not refused and k >= step:
            q_ref += STEP
        if engaged and ref_extra is not None:
            q_ref += ref_extra(k)
        cells += [f"{q_ref:.6f}", "0.000000", f"{pd_v(k):.6f}",
                  f"{tau(k) if engaged else 0:.6f}", str(clamped(k))]
        lines.append(",".join(cells))
    started = stepping and step is not None and not refused
    lines.append(f"# pd_summary: clamped_updates=0 move_started={int(started)} "
                 f"move_t0={'10.000000' if started else -1} "
                 f"engaged={int(marker)} engage_t=2.001000 move_amplitude="
                 f"{STEP if started else 0} move_refused={refused_code} "
                 "limiter_clamped_rows=0 limiter_gated_rows=0")
    if stop is None:
        lines.append("# motion_stop_summary: stopped=0 kind=none joint=-1 "
                     "value=0.000000 limit=0.000000 t=-1 armed=1")
    else:
        kind, value, limit, row = stop
        lines.append(f"# motion_stop_summary: stopped=1 kind={kind} "
                     f"joint={joint} value={value:.6f} limit={limit:.6f} "
                     f"t={row / 1000:.4f} armed=1")
    path = pathlib.Path(d) / name
    path.write_text("\n".join(lines) + "\n")
    return str(path)


def run(*args):
    return subprocess.run([sys.executable, TOOL, *args], capture_output=True,
                          text=True)


def scored(path):
    """(exit status, JSON result)"""
    r = run(path, "--json")
    assert r.returncode in (0, 1, 2), (r.returncode, r.stderr)
    return r.returncode, json.loads(r.stdout)


def met(result):
    return [result["criteria"][h]["met"] for h in ("H1", "H2", "H3")]


def near(a, b, tol=1e-9):
    assert abs(a - b) <= tol, (a, b)


def toggle(k):
    """+1 on every other 50 ms block, 0 on the others."""
    return (k // 50) % 2


def toggle_tau(k):
    return -8.0 * LSB * toggle(k)


BASE_US = 68458295551   # the stamps' origin [us] (68458.295551 s, as on the arm)


def stamp(us):
    """A feedback_time cell us microseconds after BASE_US (6 decimals)."""
    us += BASE_US
    return f"{us // 1000000}.{us % 1000000:06d}"


def stamps_with(cells=None):
    """Stamps on t's grid (row k at k ms after BASE_US) but for the rows in
    cells {k: microseconds added to that, or the cell's text}."""
    cells = cells or {}

    def f(k):
        x = cells.get(k, 0)
        return x if isinstance(x, str) else stamp(k * 1000 + x)
    return f


def jitter(k):
    """-45 to +45 us off t's grid: realistic stamps, whose 0.1 ms rounding
    is t (as in x7_pd's logs); consecutive ones 1.037 or 0.946 ms apart."""
    return (k * 37) % 91 - 45


def realistic(k):
    return stamp(k * 1000 + jitter(k))


PINNED_PASS = """\
{log}: PD hold on joint 3, level=A kp=8 kd=0.25 cap_nm=1 ramp_s=0.5
  engaging row t=2.0010 s; reference pd_q_ref -1.248660 rad = count -814, \
constant from the engaging row on
  window [3.0010, 9.0010) s: 6000 rows, largest interval between rows 1.0 ms
verdict: PASS
  H1 encoder: largest |reading - reference's count| 1 count \
(figure: at most 1 count): met
  H2 answer:  largest |pd_tau| 0.0123 Nm (figure: at most 0.12 Nm): met
  H3 ripple:  RMS of pd_tau, last 2 s 0.00868 Nm, first 2 s 0.00868 Nm, \
ratio 1.0000 (figure: last at most 1.5 x first = 0.01302 Nm): met
  encoder readings, counts from the reference's count (samples): \
+0 (3000), +1 (3000)
  120 reading changes, 0 by two counts or more
  largest |pd_tau| at t=3.0500 s: pd_tau -0.0123 Nm
  beside, with no criterion on them:
    tau_meas3: mean +0.5050 Nm; RMS about each span's mean, first 2 s \
0.00500 Nm, last 2 s 0.00500 Nm; peak-to-peak 0.0100 Nm
    largest |pd_v| 0.0307 rad/s; rows with pd_clamped = 1: 0
  contact is not recorded: this scores the rows, not whether the hands \
were off
"""

PINNED_MISS = """\
{log}: PD hold on joint 3, level=A kp=8 kd=0.25 cap_nm=1 ramp_s=0.5
  engaging row t=2.0010 s; reference pd_q_ref -1.248660 rad = count -814, \
constant from the engaging row on
  window [3.0010, 9.0010) s: 6000 rows, largest interval between rows 1.0 ms
verdict: MISS (H3 ripple last 2 s RMS 0.01000 Nm, figure 1.5 x first = \
0.00000 Nm)
  H1 encoder: largest |reading - reference's count| 0 counts \
(figure: at most 1 count): met
  H2 answer:  largest |pd_tau| 0.0100 Nm (figure: at most 0.12 Nm): met
  H3 ripple:  RMS of pd_tau, last 2 s 0.01000 Nm, first 2 s 0.00000 Nm, \
ratio n/a (figure: last at most 1.5 x first = 0.00000 Nm): NOT MET
  note: H3's miss comes from a quiet first window: RMS 0 over the first \
2 s, 0.01000 Nm over the last 2 s
  encoder readings, counts from the reference's count (samples): +0 (6000)
  0 reading changes, 0 by two counts or more
  largest |pd_tau| at t=7.0010 s: pd_tau +0.0100 Nm
  beside, with no criterion on them:
    tau_meas3: mean +0.5000 Nm; RMS about each span's mean, first 2 s \
0.00000 Nm, last 2 s 0.00000 Nm; peak-to-peak 0.0000 Nm
    largest |pd_v| 0.0000 rad/s; rows with pd_clamped = 1: 0
  contact is not recorded: this scores the rows, not whether the hands \
were off
"""


with tempfile.TemporaryDirectory() as d:
    # a quiet hold: on the reference's count, no answer at all; RMS 0 and 0
    status, res = scored(write_log(d, "quiet.csv"))
    assert status == 0 and res["verdict"] == "PASS", res
    assert met(res) == [True, True, True]
    assert res["criteria"]["H3"]["rms_first"] == 0.0
    assert res["criteria"]["H3"]["rms_last"] == 0.0
    near(res["t_engage"], 2.001)
    near(res["window"]["start"], 3.001)
    near(res["window"]["end"], 9.001)
    assert res["window"]["rows"] == 6000
    assert res["reference"]["count"] == REF and res["reference"]["constant"]
    assert res["notes"] == [], res["notes"]

    # a one-count toggle with a constant-level answer: PASS, text pinned
    path = write_log(d, "toggle.csv", offset=toggle, tau=toggle_tau,
                     meas=lambda k: 0.5 + 0.01 * toggle(k),
                     pd_v=lambda k: 0.0307 if k % 50 == 0 else 0.0)
    r = run(path)
    assert r.returncode == 0, (r.returncode, r.stderr)
    assert r.stdout == PINNED_PASS.format(log=path), r.stdout
    status, res = scored(path)
    assert status == 0 and met(res) == [True, True, True]
    assert res["encoder"]["readings"] == [{"offset": 0, "samples": 3000},
                                          {"offset": 1, "samples": 3000}]
    assert res["encoder"]["changes"] == 120
    assert res["encoder"]["steps_two_or_more"] == 0
    near(res["criteria"]["H3"]["ratio"], 1.0)
    # the JSON's figures are the text's
    c, e, b = res["criteria"], res["encoder"], res["beside"]
    for figure in (f"{c['H1']['value']} count ",
                   f"|pd_tau| {c['H2']['value']:.4f} Nm",
                   f"last 2 s {c['H3']['rms_last']:.5f} Nm",
                   f"first 2 s {c['H3']['rms_first']:.5f} Nm",
                   f"ratio {c['H3']['ratio']:.4f}",
                   f"t={e['max_abs_pd_tau_t']:.4f} s: pd_tau "
                   f"{e['pd_tau_at_max']:+.4f} Nm",
                   f"{e['changes']} reading changes",
                   f"{e['steps_two_or_more']} by two counts",
                   f"mean {b['tau_meas']['mean']:+.4f} Nm",
                   f"first 2 s {b['tau_meas']['rms_first']:.5f} Nm, last 2 s "
                   f"{b['tau_meas']['rms_last']:.5f} Nm",
                   f"peak-to-peak {b['tau_meas']['peak_to_peak']:.4f} Nm",
                   f"|pd_v| {b['max_abs_pd_v']:.4f} rad/s",
                   f"pd_clamped = 1: {b['pd_clamped_rows']}",
                   f"t={res['t_engage']:.4f} s",
                   f"[{res['window']['start']:.4f}, "
                   f"{res['window']['end']:.4f}) s: "
                   f"{res['window']['rows']} rows",
                   f"count {res['reference']['count']:+d}",
                   res["contact"]):
        assert figure in r.stdout, figure

    # a reading two counts from the reference: MISS on H1 alone, and both
    # of its steps counted as two-count changes
    path = write_log(d, "two_counts.csv",
                     offset=lambda k: 2 if k == 6000 else 0)
    status, res = scored(path)
    assert status == 1 and res["verdict"] == "MISS", res
    assert met(res) == [False, True, True]
    assert res["criteria"]["H1"]["value"] == 2
    assert res["encoder"]["changes"] == 2
    assert res["encoder"]["steps_two_or_more"] == 2
    near(res["encoder"]["first_two_count_step_t"], 6.0)
    assert "verdict: MISS (H1 encoder 2 counts, figure 1 count)" in \
        run(path).stdout

    # one pd_tau sample of 0.121 Nm misses H2 alone; exactly 0.12 meets it
    status, res = scored(write_log(d, "h2_miss.csv",
                                   tau=lambda k: 0.121 if k == 6000 else 0))
    assert status == 1 and met(res) == [True, False, True], res
    near(res["criteria"]["H2"]["value"], 0.121)
    near(res["encoder"]["max_abs_pd_tau_t"], 6.0)
    status, res = scored(write_log(d, "h2_met.csv",
                                   tau=lambda k: -0.12 if k == 6000 else 0))
    assert status == 0 and met(res) == [True, True, True], res
    assert res["criteria"]["H2"]["value"] == 0.12

    # the last 2 s RMS exactly 1.5 times the first meets H3; just above
    # misses it alone
    status, res = scored(write_log(
        d, "h3_met.csv", tau=lambda k: 0.0625 if k < LAST_START else 0.09375))
    assert status == 0 and met(res) == [True, True, True], res
    assert res["criteria"]["H3"]["rms_first"] == 0.0625
    assert res["criteria"]["H3"]["rms_last"] == 0.09375
    status, res = scored(write_log(
        d, "h3_miss.csv", tau=lambda k: 0.0625 if k < LAST_START else 0.0938))
    assert status == 1 and met(res) == [True, True, False], res
    assert res["notes"] == [], res["notes"]

    # a quiet first 2 s and a nonzero last: MISS on H3 with the note, text
    # pinned
    path = write_log(d, "h3_quiet_first.csv",
                     tau=lambda k: 0.01 if k >= LAST_START else 0)
    r = run(path)
    assert r.returncode == 1, (r.returncode, r.stderr)
    assert r.stdout == PINNED_MISS.format(log=path), r.stdout
    status, res = scored(path)
    assert met(res) == [True, True, False]
    assert res["criteria"]["H3"]["ratio"] is None
    assert len(res["notes"]) == 1 and "quiet first window" in res["notes"][0]

    # two criteria missed: the verdict names both
    path = write_log(d, "h1_h2.csv", offset=lambda k: 2 if k == 6000 else 0,
                     tau=lambda k: -0.13 if k == 6000 else 0)
    r = run(path)
    assert r.returncode == 1, r
    assert ("verdict: MISS (H1 encoder 2 counts, figure 1 count; H2 answer "
            "0.1300 Nm, figure 0.12 Nm)") in r.stdout, r.stdout

    # a run that moved over 11 counts: the text gives their range and the
    # five most visited, the JSON every one
    path = write_log(d, "moved.csv", offset=lambda k: 0 if k < 6001 or
                     k >= W1 else 1 + (k - 6001) // 300)
    status, res = scored(path)
    assert status == 1 and res["criteria"]["H1"]["value"] == 10, res
    assert [x["offset"] for x in res["encoder"]["readings"]] == \
        list(range(11))
    assert ("encoder readings, counts from the reference's count (samples): "
            "11 distinct counts between +0 and +10 (every one in --json), "
            "the five most visited +0 (3000), +1 (300), +2 (300), +3 (300), "
            "+4 (300)\n") \
        in run(path).stdout

    # INDETERMINATE (exit 2, earns nothing): the run ending before the
    # window's end ...
    path = write_log(d, "short.csv", end=6000)
    status, res = scored(path)
    assert status == 2 and res["verdict"] == "INDETERMINATE", res
    assert not res["scored"] and met(res) == [None, None, None]
    assert res["indeterminate"] == [
        "the window is not fully inside the run: its last row is at "
        "t=6.0000 s, 2.999 s of the window's 6 s available"], res
    r = run(path)
    assert "verdict: INDETERMINATE (earns nothing)" in r.stdout, r.stdout
    assert "not scored" in r.stdout and "NOT MET" not in r.stdout
    # ... no release marker ...
    status, res = scored(write_log(d, "no_marker.csv", marker=False))
    assert status == 2 and res["window"] is None and res["criteria"] is None
    assert res["indeterminate"] == [
        "no release marker: released never goes from 0 to 1"], res
    # ... a 5 ms gap in the window (a 2 ms one is not more than 2 ms) ...
    status, res = scored(write_log(d, "gap5.csv", drop=range(6001, 6005)))
    assert status == 2, res
    assert res["indeterminate"] == [
        "rows missing in the window: 5.0 ms between the rows at t=6.0000 "
        "and 6.0050 s (more than 2 ms)"], res
    status, res = scored(write_log(d, "gap2.csv", drop=(6001,)))
    assert status == 0, res
    near(res["window"]["largest_gap_s"], 0.002)
    # ... and a motion stop before the window's end
    status, res = scored(write_log(d, "stopped.csv",
                                   stop=("speed", 2.1, 2.0, 5500)))
    assert status == 2, res
    assert ("the motion stop ended the run at t=5.5000 s (speed, joint 3), "
            "before the window's end") in res["indeterminate"], res
    # a motion stop after the window is noted, and the window is scored
    status, res = scored(write_log(d, "stopped_late.csv",
                                   stop=("displacement", 0.53, 0.52, 11000)))
    assert status == 0 and res["indeterminate"] == [], res
    assert res["notes"] == ["the motion stop ended the run at t=11.0000 s "
                            "(displacement, joint 3), after the window"]

    # samples outside the window that would miss every criterion (3 counts
    # off, 0.5 Nm, large velocity, the cap, a 5 ms gap) change nothing:
    # from the engaging row to the row before the window, and from the row
    # at the window's end on
    def outside(k):
        return k < W0 or k >= W1

    path = write_log(d, "outside.csv",
                     offset=lambda k: 3 if ENGAGE < k and outside(k) else 0,
                     tau=lambda k: 0.5 if outside(k) else 0,
                     pd_v=lambda k: 5.0 if outside(k) else 0.0,
                     clamped=lambda k: int(outside(k)),
                     meas=lambda k: 2.0 if outside(k) else 0.5,
                     drop=range(10001, 10005))
    status, res = scored(path)
    assert status == 0 and met(res) == [True, True, True], res
    assert res["encoder"]["readings"] == [{"offset": 0, "samples": 6000}]
    assert res["encoder"]["changes"] == 0
    assert res["beside"]["max_abs_pd_v"] == 0.0
    assert res["beside"]["pd_clamped_rows"] == 0
    assert res["beside"]["tau_meas"]["peak_to_peak"] == 0.0
    near(res["window"]["largest_gap_s"], 0.001)
    # ... while in the window the same columns are counted
    status, res = scored(write_log(
        d, "inside.csv", pd_v=lambda k: -0.25 if k == 4000 else 0.0,
        clamped=lambda k: int(k in (4000, 4001, 8999))))
    assert status == 0, res
    assert res["beside"]["max_abs_pd_v"] == 0.25
    assert res["beside"]["pd_clamped_rows"] == 3

    # the reference's count is pd_q_ref's, not the first reading's: the
    # readings sit one and two counts above it, the first in the window on
    # +1 (against the first reading this would be a 0/+1 PASS)
    status, res = scored(write_log(
        d, "ref_from_q_ref.csv",
        offset=lambda k: 0 if k <= ENGAGE else 1 + toggle(k)))
    assert status == 1 and met(res) == [False, True, True], res
    assert res["criteria"]["H1"]["value"] == 2
    assert [x["offset"] for x in res["encoder"]["readings"]] == [1, 2]
    assert res["reference"]["count"] == REF

    # the wrist: the PD on joint 6 is scored from q6 and tau_meas6 (q3 sits
    # 3 counts off and tau_meas3 at 0.9 Nm)
    status, res = scored(write_log(
        d, "wrist.csv", joint=6, setting="level=1 kp=1.2 kd=0.1 cap_nm=0.5",
        offset=toggle, tau=lambda k: -1.2 * LSB * toggle(k),
        meas=lambda k: 0.05))
    assert status == 0 and met(res) == [True, True, True], res
    assert res["joint"] == 6 and res["setting"]["level"] == "1"
    assert res["criteria"]["H1"]["value"] == 1
    assert res["beside"]["tau_meas"]["column"] == "tau_meas6"
    near(res["beside"]["tau_meas"]["mean"], 0.05)

    # an earlier log anchored at start (no anchor=release): noted, scored
    # from the release marker all the same
    status, res = scored(write_log(d, "anchor_start.csv", anchor=False))
    assert status == 0 and res["anchor"] == "start", res
    assert len(res["notes"]) == 1 and "anchor at start" in res["notes"][0]

    # a hold log's JSON has no step key
    status, res = scored(write_log(d, "hold_no_step_key.csv"))
    assert status == 0 and "step" not in res, res

    # a step run: the window before the step is scored as a hold's; after
    # the step the joint swings 100 counts with the cap's answer, a gap and
    # the clamp, which change nothing; the output says it is a step run and
    # by how much the window ends before the step
    def after_step(k):
        return k >= STEP_ROW

    path = write_log(d, "step_run.csv", motion="step", step=STEP_ROW,
                     offset=lambda k: 100 if after_step(k) else toggle(k),
                     tau=lambda k: 1.0 if after_step(k) else toggle_tau(k),
                     pd_v=lambda k: 0.8 if after_step(k) else 0.0,
                     clamped=lambda k: int(after_step(k)),
                     drop=range(10101, 10106))
    status, res = scored(path)
    assert status == 0 and met(res) == [True, True, True], res
    assert res["criteria"]["H1"]["value"] == 1
    assert res["beside"]["pd_clamped_rows"] == 0
    assert res["step"]["refused"] is False
    near(res["step"]["t"], 10.001)
    near(res["step"]["signed_rad"], STEP, 1e-6)
    near(res["step"]["window_end_before_step_s"], 1.0)
    assert res["reference"]["constant"], res["reference"]
    r = run(path)
    assert r.returncode == 0, r
    assert ("reference pd_q_ref -1.248660 rad = count -814, constant from "
            "the engaging row to the step and from the step on\n") in r.stdout
    assert ("  window [3.0010, 9.0010) s: 6000 rows, largest interval between "
            "rows 1.0 ms\n  step run: pd_q_ref steps by +10.0000 deg at "
            "t=10.0010 s; the window lies before the step: it ends 1.0000 s "
            "before the step row\nverdict: PASS\n") in r.stdout, r.stdout
    # a step row inside the window: INDETERMINATE (the window scores rows
    # before the step only)
    path = write_log(d, "step_inside.csv", motion="step", step=8000)
    status, res = scored(path)
    assert status == 2 and met(res) == [None, None, None], res
    assert res["indeterminate"] == [
        "the reference steps at t=8.0000 s, before the window's end at "
        "t=9.0010 s (a step run's window must end at or before its "
        "step)"], res
    near(res["step"]["window_end_before_step_s"], -1.001)
    assert ("step run: pd_q_ref steps by +10.0000 deg at t=8.0000 s; the "
            "window does NOT lie before the step: it ends 1.0010 s after the "
            "step row") in run(path).stdout
    # a refused step: the reference never steps, scored as a hold
    path = write_log(d, "step_refused.csv", motion="step", step=STEP_ROW,
                     refused=True, offset=toggle, tau=toggle_tau)
    status, res = scored(path)
    assert status == 0 and met(res) == [True, True, True], res
    assert res["step"] == {"t": None, "signed_rad": None,
                           "window_end_before_step_s": None, "refused": True,
                           "move_started": "0", "move_refused": "1"}, \
        res["step"]
    r = run(path)
    assert ("  step run: the step was refused (move_refused=1); scored as a "
            "hold\n") in r.stdout, r.stdout
    assert "constant from the engaging row on\n" in r.stdout
    # a step that was not taken (move_refused=2: the elbow 2 counts off
    # the anchor in the 0.5 s before the step's time, after the window):
    # the reference never steps, scored as a hold, and said so; the same
    # figures as the same rows in a hold log
    path = write_log(d, "step_not_taken.csv", motion="step", step=STEP_ROW,
                     not_taken=True, tau=toggle_tau,
                     offset=lambda k: 2 if 9600 <= k < 9700 else toggle(k))
    status, res = scored(path)
    assert status == 0 and met(res) == [True, True, True], res
    assert res["criteria"]["H1"]["value"] == 1
    assert res["reference"]["constant"], res["reference"]
    assert res["step"] == {"t": None, "signed_rad": None,
                           "window_end_before_step_s": None, "refused": False,
                           "move_started": "0", "move_refused": "2"}, \
        res["step"]
    r = run(path)
    assert r.returncode == 0, r
    assert ("  window [3.0010, 9.0010) s: 6000 rows, largest interval between "
            "rows 1.0 ms\n  step run: the step was not taken (move_refused=2: "
            "not at rest when its time came); scored as a hold\nverdict: "
            "PASS\n") in r.stdout, r.stdout
    assert "constant from the engaging row on\n" in r.stdout
    hold = scored(write_log(d, "hold_not_taken_rows.csv", tau=toggle_tau,
                            offset=lambda k: 2 if 9600 <= k < 9700
                            else toggle(k)))[1]
    assert res["criteria"] == hold["criteria"], (res, hold)
    assert res["encoder"] == hold["encoder"] and res["beside"] == \
        hold["beside"]
    # a reference that changes again after the step: said so
    status, res = scored(write_log(
        d, "step_again.csv", motion="step", step=STEP_ROW,
        ref_extra=lambda k: 0.01 if k >= 11000 else 0.0))
    assert status == 0 and not res["reference"]["constant"], res
    near(res["reference"]["first_change_t"], 11.0)
    near(res["step"]["t"], 10.001)

    # The row gap rule from the feedback_time stamps when the log has them
    # (the reviewer's finding of 2026-12-03: t's 0.1 ms rounding showed the
    # hardware hold's 1.584 ms interval as 1.5 ms); which intervals count
    # is still decided by t. That interval, 1.584 ms by the stamps where t
    # shows 1.5 ms: scored, printed to the microsecond with its source
    # (without the column, the same rows give 1.5 ms)
    at_6_0015 = {"t_cell": lambda k: "6.0015" if k == 6001 else None}
    path = write_log(d, "fb_1584.csv", stamps=stamps_with({6001: 584}),
                     **at_6_0015)
    status, res = scored(path)
    assert status == 0 and met(res) == [True, True, True], res
    w = res["window"]
    assert w["gap_source"] == "feedback_time" and w["rows"] == 6000, w
    near(w["largest_gap_s"], 0.001584)
    near(w["largest_gap_from_t"], 6.0)
    near(w["largest_gap_to_t"], 6.0015)
    assert ("  window [3.0010, 9.0010) s: 6000 rows, largest interval between "
            "rows 1.584 ms (feedback_time)\nverdict: PASS\n") in \
        run(path).stdout
    status, res = scored(write_log(d, "fb_1584_t.csv", **at_6_0015))
    assert status == 0 and res["window"]["gap_source"] == "t", res
    near(res["window"]["largest_gap_s"], 0.0015)
    # 2.0 ms apart by t (not more than 2 ms: gap2.csv above) but 2.049 ms
    # by the stamps: INDETERMINATE
    status, res = scored(write_log(d, "fb_2049.csv", drop=(6001,),
                                   stamps=stamps_with({6002: 49})))
    assert status == 2 and met(res) == [None, None, None], res
    assert res["indeterminate"] == [
        "rows missing in the window: 2.049 ms between the rows at t=6.0000 "
        "and 6.0020 s by their feedback_time stamps (more than 2 ms)"], res
    near(res["window"]["largest_gap_s"], 0.002049)
    # 2.1 ms apart by t but 1.960 ms by the stamps: scored (without the
    # column the same rows are INDETERMINATE, by t)
    at_6_0021 = {"drop": (6001,),
                 "t_cell": lambda k: "6.0021" if k == 6002 else None}
    status, res = scored(write_log(d, "fb_1960.csv",
                                   stamps=stamps_with({6002: -40}),
                                   **at_6_0021))
    assert status == 0 and met(res) == [True, True, True], res
    near(res["window"]["largest_gap_s"], 0.00196)
    status, res = scored(write_log(d, "fb_1960_t.csv", **at_6_0021))
    assert status == 2 and res["indeterminate"] == [
        "rows missing in the window: 2.1 ms between the rows at t=6.0000 and "
        "6.0021 s (more than 2 ms)"], res
    # exactly 2.000000 ms by the stamps: scored (the rule is more than 2 ms)
    path = write_log(d, "fb_2000.csv", drop=(6001,), stamps=stamps_with())
    status, res = scored(path)
    assert status == 0 and res["indeterminate"] == [], res
    assert res["window"]["largest_gap_s"] == 0.002
    assert "largest interval between rows 2.000 ms (feedback_time)\n" in \
        run(path).stdout
    # an interval in the window that the stamps cannot give: INDETERMINATE,
    # the rows named. A stamp equal to the previous row's, one before it,
    # one that is not a number (text, NaN) and one missing
    not_given = ("interval between rows not established in the window: no "
                 "feedback_time interval between the rows at t={a} and {b} "
                 "s ({why})")
    nan_6001 = ("the row at t=6.0010 s has the stamp \"{}\", not a number; 2 "
                "such intervals in the window")
    for name, cells, why in (
            ("fb_repeat.csv", {6001: -1000},
             "the stamps 68464.295551 and 68464.295551 s do not increase"),
            ("fb_back.csv", {6000: 500, 6001: -600},
             "the stamps 68464.296051 and 68464.295951 s do not increase"),
            ("fb_text.csv", {6001: "abc"}, nan_6001.format("abc")),
            ("fb_nan.csv", {6001: "nan"}, nan_6001.format("nan")),
            ("fb_empty.csv", {6001: ""},
             "the row at t=6.0010 s has no stamp; 2 such intervals in the "
             "window")):
        status, res = scored(write_log(d, name, stamps=stamps_with(cells)))
        assert status == 2 and met(res) == [None, None, None], (name, res)
        assert res["indeterminate"] == [not_given.format(
            a="6.0000", b="6.0010", why=why)], (name, res)
        assert res["window"]["largest_gap_s"] <= 0.002, (name, res)
    # ... while the stamps outside the window do not count: one that is not
    # a number on the last row whose intervals both lie before the window
    # (t=3.0000 s) and on the first whose intervals both lie after it
    # (t=9.0020 s), a repeat on the engaging row and a backward stamp after
    # the window: PASS. On the rows next to the window's edges (t=3.0010
    # and 9.0010 s) one interval lies in the window: INDETERMINATE
    status, res = scored(write_log(d, "fb_outside.csv", stamps=stamps_with(
        {3000: "abc", 9002: "abc", ENGAGE: -1000, 10500: -1500})))
    assert status == 0 and met(res) == [True, True, True], res
    assert res["indeterminate"] == [], res
    near(res["window"]["largest_gap_s"], 0.001)
    for name, k, a, b in (("fb_edge_first.csv", W0, "3.0010", "3.0020"),
                          ("fb_edge_last.csv", W1, "9.0000", "9.0010")):
        status, res = scored(write_log(d, name,
                                       stamps=stamps_with({k: "abc"})))
        assert status == 2 and res["indeterminate"] == [not_given.format(
            a=a, b=b, why=f"the row at t={k / 1000:.4f} s has the stamp "
            "\"abc\", not a number")], (name, res)
    # with and without the column, the stamps regular (on t's grid, or
    # realistic: off it by up to 45 us, t their rounding): the same verdict
    # and figures, the gap line and fields apart (the toggle's pinned
    # text). The realistic stamps put the window's first row 28 us early
    # and the engaging row 9 us late, so a window timed by the stamps
    # would leave that row out
    assert jitter(W0) == -28 and jitter(ENGAGE) == 9
    toggled = {"offset": toggle, "tau": toggle_tau,
               "meas": lambda k: 0.5 + 0.01 * toggle(k),
               "pd_v": lambda k: 0.0307 if k % 50 == 0 else 0.0}
    plain = scored(write_log(d, "leak_t.csv", **toggled))[1]
    gap_fields = ("largest_gap_s", "largest_gap_from_t", "largest_gap_to_t",
                  "gap_source")
    for name, stamps, interval in (("leak_regular.csv", stamps_with(), 1.0),
                                   ("leak_realistic.csv", realistic, 1.037)):
        path = write_log(d, name, stamps=stamps, **toggled)
        r = run(path)
        assert r.returncode == 0, (name, r)
        assert r.stdout == PINNED_PASS.format(log=path).replace(
            "between rows 1.0 ms\n",
            f"between rows {interval:.3f} ms (feedback_time)\n"), r.stdout
        status, res = scored(path)
        assert res["window"]["gap_source"] == "feedback_time", res["window"]
        near(res["window"]["largest_gap_s"], interval / 1e3)
        for x in (res, plain):
            x["log"] = None
        assert {k: v for k, v in res["window"].items() if k not in
                gap_fields} == {k: v for k, v in plain["window"].items()
                                if k not in gap_fields}, (name, res)
        assert {k: v for k, v in res.items() if k != "window"} == \
            {k: v for k, v in plain.items() if k != "window"}, (name, res)

    # refusals: exit 3, nothing scored
    for name, kwargs, word in (
            ("move.csv", {"motion": "move"}, "motion=move, not a hold"),
            ("probe.csv", {"probe": True,
                           "setting": "level=0 kp=0 kd=0 cap_nm=0.5"},
             "a breakaway probe log (level=0)"),
            ("float.csv", {"setting": None}, "not an x7_pd log"),
            ("empty.csv", {"rows": False}, "no rows")):
        r = run(write_log(d, name, **kwargs))
        assert r.returncode == 3 and word in r.stderr, (name, r)
        assert r.stdout == "", r.stdout
    r = run()
    assert r.returncode == 3 and "usage" in r.stderr, r
    assert "3 refused" in r.stderr, r.stderr

print("pd hold regressions OK")
