#!/usr/bin/env python3
"""Regressions for pd_hold.py, run under ctest.

Synthetic x7_pd hold logs, one row per millisecond, written to a temporary
directory: the release marker at t = 2.000 s, the engaging row at 2.001 s,
the gain ramp 0.5 s, so the window is [3.001, 9.001) s (rows 3001 to 9000)
with its first 2 s on rows 3001 to 5000 and its last 2 s on rows 7001 to
9000. Every joint but the PD's reads 3 counts from the reference, so a
tool reading the wrong joint misses H1.

The two rules (--rule): every case runs under the default, 2026-12-04
(H1 and H2 decide, H3 recorded), but those about H3 deciding, which run
under 2026-12-03 (H1, H2 and H3 decide) with their expectations from
before the rules. Every JSON result is checked for its rule: "rule"
named, H3's "decides" true and its "met" equal to
"would_meet_2026_12_03" under 2026-12-03 only, "met" null otherwise. The
H3 entry of met() below is "would_meet_2026_12_03" (the 2026-12-03
figure's outcome, scored under either rule).

Checked: a quiet hold (PASS, RMS 0 and 0); a one-count toggle with a
constant-level answer (PASS, text pinned); a reading two counts from the
reference (MISS H1 only); one pd_tau sample of 0.121 Nm (MISS H2 only) and
of exactly 0.12 Nm (met); under 2026-12-03, the last 2 s RMS exactly 1.5
times the first (met) and just above (MISS H3 only), and a quiet first
2 s and a nonzero last (MISS H3 with the note, text pinned; PASS without
the note under the default); two criteria missed, both named; a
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

The rules side by side: a hold that misses H3 alone (isolated one-count
excursions, 7 in the first 2 s and 16 in the last, each answered with
0.1 Nm: ratio 1.5119) is a MISS under 2026-12-03 and a PASS under the
default, both texts pinned, with "decides" false and
"would_meet_2026_12_03" false in the default's JSON; H1 or H2 missed
together with H3's figure is a MISS under the default naming only H1 or
H2 (under 2026-12-03 H3 too); the toggle that passes all three gives the
same text under both rules but for the rule line and the H3 line, and
the same JSON but for "rule" and H3's "met" and "decides"; --rule
2026-12-04 given is the default; --json and --rule in any position; an
unknown rule, a missing value and --rule twice are refused (exit 3,
naming the two rules). The readings off the reference's count, exact: on
a log with readings off on both sides of each 2 s span's edges (one
+1, one -1, one +2; a row left out of the first span), on one whose
reference moves with the reading (none off: each row against its own
pd_q_ref), and on the readings above pd_q_ref's count (all off).

A joint without pass figures (x7_pd --joint pan, tilt, twist, forearm or
flex; the fixtures' run_mode and joint): exit 4, the verdict NONE naming
the joint, H1 to H3 measured with no figure (JSON: figures, met and H3's
would_meet_2026_12_03 null, "decides" false), never PASS, MISS or
INDETERMINATE in the text: the pan's quiet hold read from q0 and tau_meas0
(first line, rule line, verdict and criteria lines pinned; under
--rule 2026-12-03 the same text but for the rule), the forearm's reading
two counts off with a 0.2 Nm answer (the elbow's MISS), and the flex's
5 ms gap in the window (the elbow's INDETERMINATE: listed as what the
measures lack).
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
              t_cell=None, run_mode=None):
    """Rows 0..end (t = k / 1000 s). offset(k): the PD joint's reading in
    counts from REF; tau(k): pd_tau from the engaging row on (0 before);
    meas(k): its tau_meas; drop: the rows left out; stop (kind, value,
    limit, row): the motion stop ended the run on that row. motion="step":
    pd_q_ref steps by STEP on row `step` (none when refused, the summary
    then says move_refused=1, or when not_taken, move_refused=2);
    ref_extra(k): added to the engaged rows' pd_q_ref. stamps(k): the
    feedback_time cell (the column, right after t as in x7_pd's logs, is
    there only when stamps is given); t_cell(k): the t cell's text instead
    of k / 1000 when it returns one. run_mode: the "# run_mode:" line's
    value (by default the elbow's or the wrist's, by the joint)."""
    refused_code = 2 if not_taken else int(refused)
    refused = refused or not_taken
    mode = run_mode or ("elbow-breakaway" if probe else (
        "elbow-pd" if joint == 3 else "wrist-pd"))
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


DEFAULT_RULE = "2026-12-04"
RULE_03 = "  rule 2026-12-03: H1, H2 and H3 decide\n"
RULE_04 = ("  rule 2026-12-04: H1 and H2 decide; H3 is recorded, with no "
           "figure\n")


def scored(path, rule=None):
    """(exit status, JSON result) under the rule given (--rule), else the
    default; the result's rule checked on the way (see the docstring)."""
    r = run(path, "--json", *(() if rule is None else ("--rule", rule)))
    assert r.returncode in (0, 1, 2), (r.returncode, r.stderr)
    res = json.loads(r.stdout)
    assert res["rule"] == (rule or DEFAULT_RULE), res["rule"]
    if res["criteria"] is not None:
        h3 = res["criteria"]["H3"]
        decides = res["rule"] == "2026-12-03"
        assert h3["decides"] is decides, h3
        assert h3["met"] is (h3["would_meet_2026_12_03"] if decides
                             else None), h3
    return r.returncode, res


def met(result):
    """H1's and H2's met, and H3's 2026-12-03 outcome (its met where H3
    decides)."""
    cr = result["criteria"]
    return [cr["H1"]["met"], cr["H2"]["met"],
            cr["H3"]["would_meet_2026_12_03"]]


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
  rule 2026-12-04: H1 and H2 decide; H3 is recorded, with no figure
verdict: PASS
  H1 encoder: largest |reading - reference's count| 1 count \
(figure: at most 1 count): met
  H2 answer:  largest |pd_tau| 0.0123 Nm (figure: at most 0.12 Nm): met
  H3 ripple:  RMS of pd_tau, last 2 s 0.00868 Nm, first 2 s 0.00868 Nm, \
ratio 1.0000 (recorded, no figure; the 2026-12-03 rule's figure, last at \
most 1.5 x first = 0.01302 Nm, would be met)
  encoder readings, counts from the reference's count (samples): \
+0 (3000), +1 (3000)
  readings off the reference's count: first 2 s 1000 of 2000 (50.00 %), \
last 2 s 1000 of 2000 (50.00 %)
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
  rule 2026-12-03: H1, H2 and H3 decide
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
  readings off the reference's count: first 2 s 0 of 2000 (0.00 %), \
last 2 s 0 of 2000 (0.00 %)
  0 reading changes, 0 by two counts or more
  largest |pd_tau| at t=7.0010 s: pd_tau +0.0100 Nm
  beside, with no criterion on them:
    tau_meas3: mean +0.5000 Nm; RMS about each span's mean, first 2 s \
0.00000 Nm, last 2 s 0.00000 Nm; peak-to-peak 0.0000 Nm
    largest |pd_v| 0.0000 rad/s; rows with pd_clamped = 1: 0
  contact is not recorded: this scores the rows, not whether the hands \
were off
"""

H3_ONLY_RECORDED = ("(recorded, no figure; the 2026-12-03 rule's figure, "
                    "last at most 1.5 x first = 0.00887 Nm, would be NOT "
                    "MET)")
PINNED_H3_ONLY = """\
{log}: PD hold on joint 3, level=A kp=8 kd=0.25 cap_nm=1 ramp_s=0.5
  engaging row t=2.0010 s; reference pd_q_ref -1.248660 rad = count -814, \
constant from the engaging row on
  window [3.0010, 9.0010) s: 6000 rows, largest interval between rows 1.0 ms
  rule 2026-12-04: H1 and H2 decide; H3 is recorded, with no figure
verdict: PASS
  H1 encoder: largest |reading - reference's count| 1 count \
(figure: at most 1 count): met
  H2 answer:  largest |pd_tau| 0.1000 Nm (figure: at most 0.12 Nm): met
  H3 ripple:  RMS of pd_tau, last 2 s 0.00894 Nm, first 2 s 0.00592 Nm, \
ratio 1.5119 (recorded, no figure; the 2026-12-03 rule's figure, last at \
most 1.5 x first = 0.00887 Nm, would be NOT MET)
  encoder readings, counts from the reference's count (samples): \
+0 (5977), +1 (23)
  readings off the reference's count: first 2 s 7 of 2000 (0.35 %), \
last 2 s 16 of 2000 (0.80 %)
  46 reading changes, 0 by two counts or more
  largest |pd_tau| at t=3.2000 s: pd_tau -0.1000 Nm
  beside, with no criterion on them:
    tau_meas3: mean +0.5000 Nm; RMS about each span's mean, first 2 s \
0.00000 Nm, last 2 s 0.00000 Nm; peak-to-peak 0.0000 Nm
    largest |pd_v| 0.0000 rad/s; rows with pd_clamped = 1: 0
  contact is not recorded: this scores the rows, not whether the hands \
were off
"""
# the same log under 2026-12-03: these three lines differ
PINNED_H3_ONLY_03 = (
    (RULE_04, RULE_03),
    ("verdict: PASS\n", "verdict: MISS (H3 ripple last 2 s RMS 0.00894 Nm, "
     "figure 1.5 x first = 0.00887 Nm)\n"),
    (H3_ONLY_RECORDED, "(figure: last at most 1.5 x first = 0.00887 Nm): "
     "NOT MET"))


def replaced(text, pairs):
    """text with each (old, new) of pairs replaced, each old found once."""
    for old, new in pairs:
        assert text.count(old) == 1, (old, text)
        text = text.replace(old, new)
    return text


# isolated one-count excursions, each answered with 0.1 Nm: 7 in the
# window's first 2 s, none in its middle 2 s, 16 in its last 2 s
FLICKER = ({3200 + 250 * i for i in range(7)}
           | {7100 + 120 * i for i in range(16)})


def flicker(k):
    return int(k in FLICKER)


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

    # under 2026-12-03 (H3 decides): the last 2 s RMS exactly 1.5 times the
    # first meets H3; just above misses it alone
    status, res = scored(write_log(
        d, "h3_met.csv", tau=lambda k: 0.0625 if k < LAST_START else 0.09375),
        "2026-12-03")
    assert status == 0 and met(res) == [True, True, True], res
    assert res["criteria"]["H3"]["rms_first"] == 0.0625
    assert res["criteria"]["H3"]["rms_last"] == 0.09375
    status, res = scored(write_log(
        d, "h3_miss.csv", tau=lambda k: 0.0625 if k < LAST_START else 0.0938),
        "2026-12-03")
    assert status == 1 and met(res) == [True, True, False], res
    assert res["notes"] == [], res["notes"]

    # under 2026-12-03: a quiet first 2 s and a nonzero last: MISS on H3
    # with the note, text pinned
    path = write_log(d, "h3_quiet_first.csv",
                     tau=lambda k: 0.01 if k >= LAST_START else 0)
    r = run(path, "--rule", "2026-12-03")
    assert r.returncode == 1, (r.returncode, r.stderr)
    assert r.stdout == PINNED_MISS.format(log=path), r.stdout
    status, res = scored(path, "2026-12-03")
    assert met(res) == [True, True, False]
    assert res["criteria"]["H3"]["ratio"] is None
    assert len(res["notes"]) == 1 and "quiet first window" in res["notes"][0]
    # ... under the default H3 is recorded: PASS, without the note (it
    # comes only where H3 decides), the 2026-12-03 figure's NOT MET said
    r = run(path)
    assert r.returncode == 0, (r.returncode, r.stderr)
    assert ("  H3 ripple:  RMS of pd_tau, last 2 s 0.01000 Nm, first 2 s "
            "0.00000 Nm, ratio n/a (recorded, no figure; the 2026-12-03 "
            "rule's figure, last at most 1.5 x first = 0.00000 Nm, would be "
            "NOT MET)\n") in r.stdout, r.stdout
    assert RULE_04 + "verdict: PASS\n" in r.stdout and "note:" not in \
        r.stdout, r.stdout
    status, res = scored(path)
    assert status == 0 and res["verdict"] == "PASS", res
    assert met(res) == [True, True, False] and res["notes"] == [], res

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
    # ... the same with an answer in the first 2 s and no row in the last
    # 2 s: the ratio is not defined (this raised a TypeError until
    # 2026-12-04, and a traceback's exit status 1 reads as a MISS), under
    # either rule, in text and JSON ...
    path = write_log(d, "short_answer.csv", end=6000, offset=toggle,
                     tau=toggle_tau)
    for rule in (None, "2026-12-03"):
        status, res = scored(path, rule)
        assert status == 2 and res["verdict"] == "INDETERMINATE", res
        h3 = res["criteria"]["H3"]
        assert h3["rms_first"] > 0 and h3["rms_last"] is None, h3
        assert h3["ratio"] is None and h3["met"] is None, h3
        assert res["encoder"]["off_reference"]["last"] == {
            "rows": 0, "off": 0}, res
        r = run(path, *(["--rule", rule] if rule else []))
        assert r.returncode == 2 and r.stderr == "", r
        assert "last 2 s n/a" in r.stdout and "ratio n/a" in r.stdout, r
        assert "last 2 s 0 of 0 (n/a)" in r.stdout, r.stdout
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
    # ... and every reading off the reference's count
    assert res["encoder"]["off_reference"] == {
        "first": {"rows": 2000, "off": 2000},
        "last": {"rows": 2000, "off": 2000}}, res["encoder"]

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
            "before the step row\n" + RULE_04 + "verdict: PASS\n") in \
        r.stdout, r.stdout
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
            "not at rest when its time came); scored as a hold\n" + RULE_04
            + "verdict: PASS\n") in r.stdout, r.stdout
    assert "constant from the engaging row on\n" in r.stdout
    hold = scored(write_log(d, "hold_not_taken_rows.csv", tau=toggle_tau,
                            offset=lambda k: 2 if 9600 <= k < 9700
                            else toggle(k)))[1]
    assert res["criteria"] == hold["criteria"], (res, hold)
    assert res["encoder"] == hold["encoder"] and res["beside"] == \
        hold["beside"]
    # x7_pd --lift-only: a step not taken as not a lift (move_refused=3: at
    # rest when its time came, the step set: move_t0 and move_amplitude
    # recorded; lift_only=1 and a "# pd_lift:" line after the summary): the
    # reference never steps, scored as a hold, and said so in its own words
    # (not "not at rest"); the same figures as the refused step's rows
    text = pathlib.Path(write_log(
        d, "step_not_lift_base.csv", motion="step", step=STEP_ROW,
        refused=True, offset=toggle, tau=toggle_tau)).read_text()
    lines = []
    for line in text.splitlines(True):
        if line.startswith("# pd: "):
            line = line[:-1] + " lift_only=1\n"
        if line.startswith("# pd_summary: "):
            line = (line.replace(" move_t0=-1 ", " move_t0=10.000000 ")
                    .replace(" move_amplitude=0 ",
                             f" move_amplitude={STEP} ")
                    .replace(" move_refused=1 ", " move_refused=3 "))
            assert "move_refused=3" in line and "move_t0=10." in line, line
            lines.append(line)
            line = ("# pd_lift: engage_checked=1 engage_q_rad=-0.5 "
                    "engage_tau_g_nm=0.25 engage_lift=1 step_checked=1 "
                    "step_q_rad=-0.5 step_tau_g_nm=-0.25 step_lift=0 "
                    "sign=+1\n")
        lines.append(line)
    path = pathlib.Path(d) / "step_not_lift.csv"
    path.write_text("".join(lines))
    status, res = scored(str(path))
    assert status == 0 and met(res) == [True, True, True], res
    assert res["step"] == {"t": None, "signed_rad": None,
                           "window_end_before_step_s": None, "refused": False,
                           "move_started": "0", "move_refused": "3"}, \
        res["step"]
    refused_res = scored(str(pathlib.Path(d) / "step_not_lift_base.csv"))[1]
    assert res["criteria"] == refused_res["criteria"], (res, refused_res)
    r = run(str(path))
    assert r.returncode == 0, r
    assert ("  step run: the step was not taken (move_refused=3: with "
            "--lift-only not a lift against gravity when its time came); "
            "scored as a hold\n") in r.stdout, r.stdout
    assert "not at rest" not in r.stdout, r.stdout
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
            "rows 1.584 ms (feedback_time)\n" + RULE_04 + "verdict: PASS\n") \
        in run(path).stdout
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

    # The rules side by side. A hold that misses H3 alone (FLICKER: ratio
    # sqrt(16 / 7) = 1.5119; H1 and H2 met): PASS under the default, MISS
    # under 2026-12-03 (the rule a log scored before 2026-12-04 replays
    # under), both texts pinned
    path = write_log(d, "h3_only.csv", offset=flicker,
                     tau=lambda k: -0.1 * flicker(k))
    r = run(path)
    assert r.returncode == 0, (r.returncode, r.stderr)
    assert r.stdout == PINNED_H3_ONLY.format(log=path), r.stdout
    r = run(path, "--rule", "2026-12-03")
    assert r.returncode == 1, (r.returncode, r.stderr)
    assert r.stdout == replaced(PINNED_H3_ONLY.format(log=path),
                                PINNED_H3_ONLY_03), r.stdout
    status, res = scored(path)
    assert status == 0 and res["verdict"] == "PASS", res
    h3 = res["criteria"]["H3"]
    assert h3["decides"] is False and h3["met"] is None, h3
    assert h3["would_meet_2026_12_03"] is False and h3["figure"] == 1.5, h3
    near(h3["ratio"], math.sqrt(16 / 7))
    near(h3["rms_first"], 0.1 * math.sqrt(7 / 2000))
    near(h3["rms_last"], 0.1 * math.sqrt(16 / 2000))
    assert res["encoder"]["off_reference"] == {
        "first": {"rows": 2000, "off": 7},
        "last": {"rows": 2000, "off": 16}}, res["encoder"]
    assert res["encoder"]["changes"] == 46
    assert res["encoder"]["steps_two_or_more"] == 0
    status, old = scored(path, "2026-12-03")
    assert status == 1 and old["verdict"] == "MISS", old
    assert old["criteria"]["H3"]["decides"] is True
    assert old["criteria"]["H3"]["met"] is False
    # --rule 2026-12-04 given is the default; --json and --rule in any
    # position
    assert run(path, "--rule", "2026-12-04").stdout == \
        PINNED_H3_ONLY.format(log=path)
    for args in (("--json", "--rule", "2026-12-03", path),
                 ("--rule", "2026-12-03", path, "--json"),
                 (path, "--rule", "2026-12-03", "--json")):
        r = run(*args)
        assert r.returncode == 1 and json.loads(r.stdout) == old, args

    # H1 or H2 missed together with H3's figure: under the default a MISS
    # naming H1 or H2 alone (H3 is never in a MISS where it does not
    # decide); under 2026-12-03 H3 is named too
    def ripple(k):
        return 0.0625 if k < LAST_START else 0.0938

    for name, kwargs, named in (
            ("h1_h3.csv", {"offset": lambda k: 2 if k == 6000 else 0,
                           "tau": ripple},
             "H1 encoder 2 counts, figure 1 count"),
            ("h2_h3.csv", {"tau": lambda k: 0.121 if k == 6000
                           else ripple(k)},
             "H2 answer 0.1210 Nm, figure 0.12 Nm")):
        path = write_log(d, name, **kwargs)
        r = run(path)
        assert r.returncode == 1, (name, r)
        assert f"\nverdict: MISS ({named})\n" in r.stdout, r.stdout
        r = run(path, "--rule", "2026-12-03")
        assert r.returncode == 1, (name, r)
        assert (f"\nverdict: MISS ({named}; H3 ripple last 2 s RMS 0.09380 "
                "Nm, figure 1.5 x first = 0.09375 Nm)\n") in r.stdout, \
            r.stdout
        status, res = scored(path)
        assert status == 1 and res["verdict"] == "MISS", (name, res)
        assert res["criteria"]["H3"]["would_meet_2026_12_03"] is False

    # a hold that passes all three (the toggle): the same text under both
    # rules but for the rule line and the H3 line, the same JSON but for
    # "rule" and H3's met and decides
    path = write_log(d, "toggle_rules.csv", **toggled)
    new, old = run(path), run(path, "--rule", "2026-12-03")
    assert new.returncode == 0 and old.returncode == 0, (new, old)
    assert new.stdout == PINNED_PASS.format(log=path), new.stdout
    assert old.stdout == replaced(PINNED_PASS.format(log=path), (
        (RULE_04, RULE_03),
        ("(recorded, no figure; the 2026-12-03 rule's figure, last at most "
         "1.5 x first = 0.01302 Nm, would be met)",
         "(figure: last at most 1.5 x first = 0.01302 Nm): met"))), \
        old.stdout
    a, b = new.stdout.split("\n"), old.stdout.split("\n")
    assert len(a) == len(b) and [i for i in range(len(a)) if a[i] != b[i]] \
        == [3, 7], (a, b)
    new, old = scored(path)[1], scored(path, "2026-12-03")[1]
    assert new["criteria"]["H3"]["met"] is None, new
    assert old["criteria"]["H3"]["met"] is True, old
    for x in (new, old):
        del x["rule"], x["criteria"]["H3"]["met"], \
            x["criteria"]["H3"]["decides"]
    assert new == old, (new, old)

    # the readings off the reference's count, exact: +1 on the rows on
    # both sides of each 2 s span's edges (3000 | 3001 and 5000 | 5001 for
    # the first, 7000 | 7001 and 9000 | 9001 for the last), -1 on row 4000
    # and +2 on row 8000 (one reading off each), row 4500 left out: 3 off
    # of 1999 rows in the first 2 s, 3 of 2000 in the last
    edges = {3000, 3001, 5000, 5001, 7000, 7001, 9000, 9001}
    path = write_log(d, "off_edges.csv", drop=(4500,),
                     offset=lambda k: 1 if k in edges else -1 if k == 4000
                     else 2 if k == 8000 else 0)
    status, res = scored(path)
    assert status == 1 and met(res) == [False, True, True], res
    assert res["encoder"]["off_reference"] == {
        "first": {"rows": 1999, "off": 3},
        "last": {"rows": 2000, "off": 3}}, res["encoder"]
    assert ("  readings off the reference's count: first 2 s 3 of 1999 "
            "(0.15 %), last 2 s 3 of 2000 (0.15 %)\n") in run(path).stdout
    # each row against its own pd_q_ref: from row 8000 on the reference
    # and the reading are one count up together, none off (against the
    # anchor's count 1001 would be)
    status, res = scored(write_log(
        d, "off_own_ref.csv", offset=lambda k: int(k >= 8000),
        ref_extra=lambda k: LSB if k >= 8000 else 0.0))
    assert status == 0 and res["criteria"]["H1"]["value"] == 0, res
    assert not res["reference"]["constant"], res["reference"]
    assert res["encoder"]["off_reference"] == {
        "first": {"rows": 2000, "off": 0},
        "last": {"rows": 2000, "off": 0}}, res["encoder"]

    # --rule refused (exit 3, nothing scored, the two rules named): a rule
    # that does not exist, none given (at the end, before --json, before
    # the log is taken as the rule), and --rule twice
    path = write_log(d, "rule_refused.csv")
    unknown = ("pd_hold.py: --rule {}: no such rule; the rules are "
               "2026-12-03 and 2026-12-04 (the default)\n")
    missing = ("pd_hold.py: --rule without a value: the rules are "
               "2026-12-03 and 2026-12-04 (the default)\n")
    for args, said in (
            ((path, "--rule", "2026-12-05"), unknown.format("2026-12-05")),
            ((path, "--rule", "2026-12-4"), unknown.format("2026-12-4")),
            ((path, "--rule"), missing),
            ((path, "--rule", "--json"), missing),
            (("--rule", path), unknown.format(path)),
            ((path, "--rule", "2026-12-03", "--rule", "2026-12-04"),
             "pd_hold.py: --rule given 2 times: once at most\n")):
        r = run(*args)
        assert r.returncode == 3 and r.stdout == "", (args, r)
        assert r.stderr.startswith(said), (args, r.stderr)
        assert "usage: pd_hold.py LOG.csv [--rule 2026-12-03|2026-12-04] " \
            "[--json]\n" in r.stderr, (args, r.stderr)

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

    # A joint without pass figures (x7_pd --joint pan, tilt, twist, forearm
    # or flex): measured as the elbow's log is, never scored. Exit 4, the
    # verdict NONE naming the joint by its --joint name, H1 to H3 with
    # their values and no figure, in text and JSON, under either rule.
    def no_figures(path, *args):
        r = run(path, "--json", *args)
        assert r.returncode == 4, (r.returncode, r.stderr)
        res = json.loads(r.stdout)
        assert res["verdict"] == "NONE" and res["scored"] is False, res
        for h in ("H1", "H2"):
            assert res["criteria"][h]["figure"] is None, res["criteria"]
            assert res["criteria"][h]["met"] is None, res["criteria"]
        h3 = res["criteria"]["H3"]
        assert h3["figure"] is None and h3["met"] is None \
            and h3["decides"] is False \
            and h3["would_meet_2026_12_03"] is None, h3
        text = run(path, *args)
        assert text.returncode == 4 and text.stderr == "", text
        for word in ("PASS", "MISS", "INDETERMINATE", "figure:", ": met",
                     "NOT MET", "would be"):
            assert word not in text.stdout, (word, text.stdout)
        return res, text.stdout

    # the pan (joint 0), a quiet hold (the elbow's PASS): read from q0 and
    # tau_meas0 (every other joint 3 counts off, tau_meas 0.9 Nm)
    path = write_log(d, "pan_quiet.csv", joint=0, run_mode="pan-pd")
    res, text = no_figures(path)
    assert res["joint"] == 0 and res["indeterminate"] == [], res
    assert res["no_figures"] == (
        "no pass figures are set for the pan (joint 0): H1 to H3's figures "
        "were chosen for the elbow's candidate A and score the elbow's and "
        "the wrist's logs only; the measures are printed, not scored")
    assert res["criteria"]["H1"]["value"] == 0
    assert res["criteria"]["H2"]["value"] == 0.0
    assert res["criteria"]["H3"]["rms_first"] == 0.0
    assert res["beside"]["tau_meas"]["column"] == "tau_meas0"
    near(res["beside"]["tau_meas"]["mean"], 0.5)
    assert res["window"]["rows"] == 6000
    lines = text.splitlines()
    assert lines[0] == (f"{path}: PD hold on joint 0 (pan), level=A kp=8 "
                        "kd=0.25 cap_nm=1 ramp_s=0.5"), lines[0]
    for line in (
            "  rule 2026-12-04: decides nothing here (no pass figures on the "
            "pan)",
            f"verdict: NONE ({res['no_figures']})",
            "  H1 encoder: largest |reading - reference's count| 0 counts "
            "(no figure on the pan)",
            "  H2 answer:  largest |pd_tau| 0.0000 Nm (no figure on the pan)",
            "  H3 ripple:  RMS of pd_tau, last 2 s 0.00000 Nm, first 2 s "
            "0.00000 Nm, ratio n/a (no figure on the pan)"):
        assert line in lines, (line, text)
    # ... under --rule 2026-12-03 the same but for the rule line
    res03, text03 = no_figures(path, "--rule", "2026-12-03")
    assert res03["rule"] == "2026-12-03", res03
    assert replaced(text03, [("rule 2026-12-03: decides", "rule 2026-12-04: "
                              "decides")]) == text, text03

    # the forearm (joint 4, its candidate A kp=5 cap 0.5): a reading two
    # counts off and one pd_tau of 0.2 Nm (the elbow's MISS on H1 and H2):
    # measured, no verdict
    path = write_log(d, "forearm_two.csv", joint=4, run_mode="forearm-pd",
                     setting="level=A kp=5 kd=0.25 cap_nm=0.5",
                     offset=lambda k: 2 if k == 6000 else 0,
                     tau=lambda k: 0.2 if k == 6000 else 0.0)
    res, text = no_figures(path)
    assert res["criteria"]["H1"]["value"] == 2, res["criteria"]
    near(res["criteria"]["H2"]["value"], 0.2)
    assert res["encoder"]["steps_two_or_more"] == 2, res["encoder"]
    assert "PD hold on joint 4 (forearm), level=A kp=5 kd=0.25 cap_nm=0.5 " \
        in text, text
    assert "  H1 encoder: largest |reading - reference's count| 2 counts " \
        "(no figure on the forearm)" in text, text

    # the flex (joint 5): a 5 ms gap in the window (the elbow's
    # INDETERMINATE): measured, the gap listed as what the measures lack
    path = write_log(d, "flex_gap5.csv", joint=5, run_mode="flex-pd",
                     setting="level=A kp=5 kd=0.25 cap_nm=0.5",
                     drop=range(6001, 6005))
    res, text = no_figures(path)
    assert res["indeterminate"] == [
        "rows missing in the window: 5.0 ms between the rows at t=6.0000 "
        "and 6.0050 s (more than 2 ms)"], res
    assert ("  the measures lack: rows missing in the window: 5.0 ms "
            "between the rows at t=6.0000 and 6.0050 s (more than 2 ms)") \
        in text.splitlines(), text

print("pd hold regressions OK")
