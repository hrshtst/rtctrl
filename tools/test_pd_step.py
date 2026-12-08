#!/usr/bin/env python3
"""Regressions for pd_step.py, run under ctest.

Synthetic x7_pd step logs (motion=step, candidate A on the elbow), one row
per millisecond unless said otherwise, written to a temporary directory:
the release marker at t = 2.000 s, the engaging row at 2.001 s (the anchor
pd_q_ref on count -814), the step row at 10.001 s (the first row after the
marker plus move_delay_s = 8 s), the window [10.001, 14.001] s, the last
row at 14.500 s. Positions are functions of the time after the step: on
the encoder's count grid (the swings), or in whole micro-radians where a
figure must be met exactly (the speed and overshoot cases). The other arm
joints read 3 counts from the anchor's count and the gripper (joint 7)
swings 20 degrees after the step, so a tool reading the wrong joint misses.

Checked: a clean reference-step response in both directions (PASS, text
pinned for the positive one, its JSON figures equal to the text's); did
not start (MISS C1 with the note, C2 and C4 not applicable, text pinned);
2 counts toward the reference within 0.5 s (not started) and 3 counts
(started), 3 counts first on the row at exactly 0.5 s (started); a start
only after 0.6 s (MISS C1, the note with the start delay); settling at
exactly 2.0 s (met) and 1 ms later (MISS C2); a one-count toggle in the
last 0.5 s (met) and a two-count reading (MISS C2); the peak 10 ms encoder
speed 1.999 and 2.001 rad/s (PASS, MISS C3), and 2.5 rad/s over 10 ms with
1.3 rad/s over 50 ms (MISS C3: the criterion is the 10 ms one); a motion
stop inside the window (MISS C3, not INDETERMINATE) and one after it
(noted, PASS); the overshoot at exactly 5 degrees (met) and 5.0001 (MISS
C4); the residual short and past; the run ending before t_step + 4 s, a
5 ms gap in the window and one 0.05 s before the step, a refused step, no
release marker (each INDETERMINATE, exit 2); a 2 ms gap (fine); irregular
rows (0.9 to 1.2 ms) scored by time, not by row count; the wrist (joint 6)
measured from q6 and not scored; a step row that is not the first after the summary's
move_t0, noted; a joint without pass figures (x7_pd --joint pan, tilt,
twist, forearm or flex; the fixture's run_mode and joint): exit 4, the
verdict NONE naming the joint, C1 to C4 measured with no figure (JSON:
figures and met null, state "no figure"), never PASS, MISS or
INDETERMINATE in the text: the twist's clean swing read from q2 and
dqservo2 (the elbow's PASS; first line, verdict and criteria lines
checked), the tilt's joint that stays (the elbow's MISS on C1, no "did not
start"), the pan's step not taken (the elbow's INDETERMINATE: listed as
what the measures lack, naming the pan) and the forearm's motion stop in
the window (the elbow's MISS on C3: the stop in C3's line); and the
refusals (exit 3): the step disagreeing with the
summary's signed amplitude or the header's amplitude, a summary saying the
step did not start or was refused or not taken, two changes of the
reference, a hold log, a move log, a breakaway probe log, not an x7_pd
log, no rows, wrong arguments. A log of x7_pd --gains (gains=own ending the
"# pd:" line): the elbow's clean swing, the pan's and an elbow step on the
grid (gains=own after ref_grid_rad) are exit 4, NONE with the own-gains
reason, never scored (the elbow's PASS without the key); a gains key with
another value is refused (exit 3).

The review of 2026-12-03. The starting condition: the reviewer's trace of
an elbow resting 57 counts (5 degrees) behind the anchor (INDETERMINATE,
PASS before the fix); 2 counts off the anchor for the last 0.4 s, on one
row 0.4 s before the step, on the row exactly 0.5 s before it and on the
step row itself (INDETERMINATE), on one row 0.6 s before it and on the row
just before the 0.5 s (fine); a toggle among the anchor's count and one
either side (fine: inside the band); a step that was not taken
(move_refused=2: INDETERMINATE, the offset printed, text pinned). The gap
check over the whole 0.5 s before the step: 5 ms gaps 0.15 and 0.3 s
before it and one reaching 1 ms into the 0.5 s (INDETERMINATE), one 0.6 s
before it and one ending on the 0.5 s's first row (fine). The window's
edges: the reviewer's pair (every row inside the window the same, fast
motion right after it, and in every column) and a pair differing only
before the 0.5 s (every column but the reference): every printed figure
and the verdict equal. A recorded motion stop: with a row gap in the
window (the reviewer's case: MISS C3, C1, C2 and C4 not scored with the
gap named, text pinned), with the joint not at rest before the step and
with a gap before the step (MISS C3, the condition named); a stop after
the window on a run not at rest (INDETERMINATE, the stop noted).

The row gap rule from the feedback_time stamps (logs with the column; the
fixtures above have none): 1.584 ms by the stamps where t shows 1.5 ms
(scored, printed to the microsecond with its source); 2.0 ms by t and
2.049 ms by the stamps, in the window and before the step
(INDETERMINATE); 2.1 ms by t and 1.960 ms by the stamps, in both places
(scored; INDETERMINATE by t without the column); exactly 2 ms by the
stamps (scored); a stamp in the span equal to the previous row's, before
it, not a number or missing (INDETERMINATE, the rows named); such stamps
outside the span (nothing), and next to its edges (INDETERMINATE); a
recorded motion stop with a gap by the stamps or a stamp that repeats
(MISS C3, the condition named); a log with and without the column, the
stamps on t's grid or realistic (t their rounding): the same verdict and
figures, the gap line and fields apart.
"""

import json
import math
import pathlib
import subprocess
import sys
import tempfile

TOOL = "tools/pd_step.py"
LSB = 2.0 * math.pi / 4096.0
REF = -814                     # the anchor's count
A_TEXT = f"{REF * LSB:.6f}"    # the anchor as logged: -1.248660
STEP = 0.174532925             # the header's amplitude_rad
D_COUNTS = STEP / LSB          # 113.78 counts
MARKER_U = 20000               # times in 0.1 ms units: the marker at 2 s
DELAY_U = 80000                # move_delay_s = 8 s
END_U = 145000                 # the last row at 14.5 s
SERVO_VEL_LSB = 0.229 * 2.0 * math.pi / 60.0  # rad/s
KP, KD, CAP = 8.0, 0.25, 1.0

COLUMNS = (["t", "released", "operator_event"]
           + [f"{n}{j}" for j in range(8)
              for n in ("q", "dqservo", "tau_meas")]
           + ["pd_q_ref", "pd_dq_ref", "pd_v", "pd_tau", "pd_clamped"])


def logged(x):
    """x as the log prints it (%.6f) and the tool reads it back."""
    return float(f"{x:.6f}")


def rnd(x):
    """Half away from zero, as the tool's counts."""
    c = int(math.floor(abs(x) + 0.5))
    return c if x >= 0 else -c


def blend(u):
    u = min(1.0, max(0.0, u))
    return u * u * u * (10.0 + u * (-15.0 + 6.0 * u))


def swing(delay=40, rise=450, peak=D_COUNTS + 14, fall=500, final=108,
          start=0):
    """Counts toward the reference (unsigned) at su, the time after the
    step in 0.1 ms units: 0 before the step, `start` until `delay` ms, a
    minimum-jerk swing to `peak` in `rise` ms, back to `final` in `fall`
    ms, then at rest."""
    def f(su):
        ms = su / 10.0
        if ms < 0:
            return 0.0
        if ms < delay:
            return float(start)
        ms -= delay
        if ms < rise:
            return start + (peak - start) * blend(ms / rise)
        return peak + (final - peak) * blend((ms - rise) / fall)
    return f


def on_grid(f, sign=1, extra=None):
    """The PD joint's (position, velocity) as functions of su: f's counts
    toward the reference, signed and rounded to whole counts from the
    anchor's, plus extra(su) counts (signed by the caller)."""
    def pos(su):
        return (REF + rnd(sign * f(su)) + (extra(su) if extra else 0)) * LSB

    def vel(su):
        return sign * (f(su + 5) - f(su - 5)) * LSB * 1000.0
    return pos, vel


def urad(knots, sign=1, exact=None, anchor=A_TEXT):
    """(position, velocity) from knots [(ms, micro-radians toward the
    reference)], linear between them, in whole micro-radians from the
    logged anchor; exact {su: text} replaces single rows' cells."""
    base = round(float(anchor) * 1e6)

    def offset(ms):
        if ms <= knots[0][0]:
            return float(knots[0][1])
        for (m0, a0), (m1, a1) in zip(knots, knots[1:]):
            if ms <= m1:
                return a0 + (a1 - a0) * (ms - m0) / (m1 - m0)
        return float(knots[-1][1])

    def pos(su):
        if exact and su in exact:
            return exact[su]
        return f"{(base + sign * rnd(offset(su / 10.0))) / 1e6:.6f}"

    def vel(su):
        return sign * (offset(su / 10.0 + 0.05)
                       - offset(su / 10.0 - 0.05)) * 1e-2
    return pos, vel


def gripper(j, su):
    """The arm's other joints read 3 counts from the anchor's count; joint
    7 (the gripper, not an arm joint) swings 20 degrees after the step."""
    q = (REF + 3) * LSB
    if j == 7 and su >= 0:
        q += math.radians(20.0) * blend(su / 5000.0)
    return q


def drifting(j, su):
    """The PASS fixture's floating joints: 4, 2 and 5 drift 14, -6 and 3
    counts over the first second after the step; the gripper as above."""
    drift = {4: 14, 2: -6, 5: 3}.get(j, 0)
    q = gripper(j, su)
    if drift and su >= 0:
        q += rnd(drift * blend(su / 10000.0)) * LSB
    return q


def toggle(su, start, period_su, counts):
    """`counts` on every other block of period_su from su = start on."""
    return counts if su >= start and ((su - start) // period_su) % 2 else 0


def irregular():
    """Row times stepping 0.9 to 1.2 ms (mean 1.05 ms), in 0.1 ms units."""
    cycle, u, out, k = (9, 10, 12, 11, 10, 9, 12, 11), 0, [], 0
    while u <= END_U:
        out.append(u)
        u += cycle[k % len(cycle)]
        k += 1
    return out


def write_log(d, name, *, joint=3, sign=1, path=None, others=gripper,
              anchor=A_TEXT, times=None, end_u=END_U, marker=True,
              refused=False, not_taken=False, ref=None,
              header_amplitude="0.174532925", summary_amplitude=None,
              summary_started=None, summary_refused=None, move_t0=None,
              motion="step", setting="level=A kp=8 kd=0.25 cap_nm=1",
              pd_line=True, probe=False, rows=True, drop=(), stop=None,
              override=None, stamps=None, run_mode=None, grid=None,
              target_step=None, gains=None):
    """path: (pos, vel) of the PD joint as functions of su, the time after
    the step row in 0.1 ms units (negative before it; pos returns rad or
    the cell's text; at rest on the anchor when not given); ref(su):
    pd_q_ref on the engaged rows instead of the anchor and the step;
    refused: the step refused at the marker (move_refused=1); not_taken:
    the step dropped when its time came (move_refused=2), the reference
    staying at the anchor in both; summary_refused: the summary's
    move_refused whatever the rows; drop: the su of rows left out; stop
    (kind, value, limit, su): the motion stop ended the run on that row;
    override(su): {column: cell text} replacing that row's cells, or
    None; stamps(su): the feedback_time cell (the column, right after t as
    in x7_pd's logs, is there only when stamps is given); run_mode: the
    "# run_mode:" line's value (by default the elbow's or the wrist's, by
    the joint); grid: the text of a ref_grid_rad key ending the "# pd:"
    line (x7_pd --rest-on-grid); target_step: the stepped reference's
    distance from the anchor [rad] instead of STEP; gains: the text of a
    gains key ending the "# pd:" line, after ref_grid_rad (x7_pd --gains:
    own)."""
    pos, vel = path if path is not None else (
        lambda su: float(anchor), lambda su: 0.0)
    times = list(range(0, end_u + 1, 10)) if times is None else times
    u_marker = next(u for u in times if u >= MARKER_U)
    u_step = next(u for u in times if u > u_marker + DELAY_U)
    times = [u for u in times if u <= end_u]
    if stop is not None:
        times = [u for u in times if u - u_step <= stop[3]]
    stepped = marker and not refused and not not_taken
    target = float(f"{float(anchor) + sign * (STEP if target_step is None else target_step):.6f}")
    mode = run_mode or ("elbow-breakaway" if probe else (
        "elbow-pd" if joint == 3 else "wrist-pd"))
    lines = [f"# run_mode: {mode}", "# loop: reply"]
    if pd_line:
        amplitude = {"step": header_amplitude, "move": "0.3"}.get(motion, "0")
        delay = "8" if motion == "step" else "2"
        lines.append(f"# pd: joint={joint} {setting} vel_tau_s=0.003 "
                     "vel_hyst_rad=0 vel_res_tau_s=0 ramp_s=0.5 "
                     f"motion={motion} amplitude_rad={amplitude} "
                     f"peak_speed_rad_s=0.3 move_delay_s={delay} "
                     "anchor=release"
                     + ("" if grid is None else f" ref_grid_rad={grid}")
                     + ("" if gains is None else f" gains={gains}"))
        lines.append("# motion_stop: displacement_rad=0.523599 speed_rad_s=2 "
                     "speed_window_s=0.05 joints=0-6 from=release")
    if probe:
        lines.append("# probe: joint=3 sign=+1 ceiling_nm=0.6 legs=1")
    columns = (COLUMNS if stamps is None else
               COLUMNS[:1] + ["feedback_time"] + COLUMNS[1:])
    lines.append(",".join(columns))
    fixed = {}
    for u in times if rows else []:
        su = u - u_step
        if su in drop:
            continue
        engaged = marker and u > u_marker
        q = pos(su)
        q_text = q if isinstance(q, str) else f"{q:.6f}"
        v = vel(su)
        if not engaged:
            q_ref = float(q_text)
        elif ref is not None:
            q_ref = ref(su)
        elif stepped and su >= 0:
            q_ref = target
        else:
            q_ref = float(anchor)
        tau, clamped = 0.0, 0
        if engaged:
            raw = KP * (q_ref - float(q_text)) - KD * v
            tau = max(-CAP, min(CAP, raw))
            clamped = int(abs(raw) > CAP)
        cells = [f"{u / 10000:.4f}"]
        cells += [] if stamps is None else [stamps(su)]
        cells += [str(int(marker and u >= u_marker)), "0"]
        for j in range(8):
            if j == joint:
                dq = round(v / SERVO_VEL_LSB) * SERVO_VEL_LSB
                cells += [q_text, f"{dq:.6f}", f"{0.95 + 0.8 * tau:.4f}"]
            else:
                key = (j, max(su, -1))
                if key not in fixed:
                    fixed[key] = f"{others(j, su):.6f}"
                cells += [fixed[key], "0.000000", "0.9000"]
        cells += [f"{q_ref:.6f}", "0.000000", f"{v:.6f}", f"{tau:.4f}",
                  str(clamped)]
        for column, text in ((override(su) if override else None)
                             or {}).items():
            cells[columns.index(column)] = text
        lines.append(",".join(cells))
    started = int(stepped) if summary_started is None else summary_started
    if summary_amplitude is None:
        summary_amplitude = f"{sign * STEP:.9g}" if started else "0"
    if move_t0 is None:
        move_t0 = f"{(u_marker + DELAY_U) / 10000:.6f}" if started else "-1"
    if summary_refused is None:
        summary_refused = 2 if not_taken else int(refused)
    lines.append(f"# pd_summary: clamped_updates=0 move_started={started} "
                 f"move_t0={move_t0} engaged={int(marker)} "
                 f"engage_t=2.001000 move_amplitude={summary_amplitude} "
                 f"move_refused={summary_refused} limiter_clamped_rows=0 "
                 "limiter_gated_rows=0")
    if stop is None:
        lines.append("# motion_stop_summary: stopped=0 kind=none joint=-1 "
                     "value=0.000000 limit=0.000000 t=-1 armed=1")
    else:
        kind, value, limit, su = stop
        lines.append(f"# motion_stop_summary: stopped=1 kind={kind} "
                     f"joint={joint} value={value:.6f} limit={limit:.6f} "
                     f"t={(u_step + su) / 10000:.4f} armed=1")
    out = pathlib.Path(d) / name
    out.write_text("\n".join(lines) + "\n")
    return str(out)


def run(*args):
    return subprocess.run([sys.executable, TOOL, *args], capture_output=True,
                          text=True)


def scored(path):
    """(exit status, JSON result)"""
    r = run(path, "--json")
    assert r.returncode in (0, 1, 2), (r.returncode, r.stderr)
    return r.returncode, json.loads(r.stdout)


def states(result):
    return [result["criteria"][k]["state"] for k in ("C1", "C2", "C3", "C4")]


def near(a, b, tol=1e-9):
    assert abs(a - b) <= tol, (a, b)


MET = ["met"] * 4
NA = "not applicable"


def miss_only(result, key):
    """MISS on `key` alone, the others met."""
    want = ["met" if k != key else "not met"
            for k in ("C1", "C2", "C3", "C4")]
    assert result["verdict"] == "MISS" and states(result) == want, \
        (states(result), result["verdict"])


PINNED_PASS = """\
{log}: reference-step response of a PD step run on joint 3, level=A kp=8 \
kd=0.25 cap_nm=1 ramp_s=0.5 amplitude_rad=0.174533 move_delay_s=8
  marker row t=2.0000 s, engaging row t=2.0010 s; anchor pd_q_ref \
-1.248660 rad = count -814
  step row t=10.0010 s: 8.0000 s after the engaging row, 8.0010 s after the \
marker row; step +10.0000 deg to pd_q_ref -1.074127 rad
  reading at the step (the row before the step row) -1.248660 rad = count \
-814; largest |reading - anchor's count| over the 0.5 s before the step row \
and on the step row 0 counts (the starting condition: at most 1 count)
  window [10.0010, 14.0010] s: 4001 rows; largest interval between rows \
from 0.5 s before the step 1.0 ms
verdict: PASS
  C1 started:   largest move toward the reference within 0.5 s of the step \
128 counts (figure: more than 2 counts): met
  C2 at rest:   settling time 0.8540 s (figure: at most 2 s); last 0.5 s \
within 1 count of the final reading count -706 (figure: at most 1 count): met
  C3 speed:     peak 10 ms encoder speed 0.9204 rad/s, 0.2430 s after the \
step (figure: at most 2 rad/s); the motion stop did not fire by the window's \
end: met
  C4 overshoot: largest excursion past the reference 1.2500 deg (figure: at \
most 5 deg): met
  C5 residual:  +0.5078 deg = +5.8 counts, short (recorded, no figure)
  beside, with no criterion on them:
    peak 20 ms encoder speed 0.8437 rad/s at 0.2330 s, peak 50 ms encoder \
speed 0.8283 rad/s at 0.2370 s after the step
    largest |dqservo3| 0.8153 rad/s at 0.2450 s, largest |pd_v| 0.8167 rad/s \
at 0.2650 s after the step
    start delay (the first reading more than 2 counts toward the reference): \
0.1010 s after the step
    rows with pd_clamped = 1 from the step on: 175, the last 0.1740 s after \
the step; pd_tau on the step row +1.0000 Nm
    tau_meas3: largest magnitude 1.7500 Nm at 0.0000 s after the step, \
+1.0067 Nm at the window's end
    other arm joints, largest displacement from the reading at the step: \
joint 4 1.23 deg, joint 2 0.53 deg, joint 5 0.26 deg
  contact is not recorded: this scores the rows, not whether the hands were \
off
"""

PINNED_STUCK = """\
{log}: reference-step response of a PD step run on joint 3, level=A kp=8 \
kd=0.25 cap_nm=1 ramp_s=0.5 amplitude_rad=0.174533 move_delay_s=8
  marker row t=2.0000 s, engaging row t=2.0010 s; anchor pd_q_ref \
-1.248660 rad = count -814
  step row t=10.0010 s: 8.0000 s after the engaging row, 8.0010 s after the \
marker row; step +10.0000 deg to pd_q_ref -1.074127 rad
  reading at the step (the row before the step row) -1.248660 rad = count \
-814; largest |reading - anchor's count| over the 0.5 s before the step row \
and on the step row 0 counts (the starting condition: at most 1 count)
  window [10.0010, 14.0010] s: 4001 rows; largest interval between rows \
from 0.5 s before the step 1.0 ms
verdict: MISS (C1 started: 1 count toward the reference within 0.5 s, \
figure more than 2 counts)
  did not start: the elbow stayed where it was; the PD's answer at the end \
of the window is +1.0000 Nm (cap 1 Nm)
  C1 started:   largest move toward the reference within 0.5 s of the step \
1 count (figure: more than 2 counts): NOT MET
  C2 at rest:   settling time 0.0000 s (figure: at most 2 s); last 0.5 s \
within 1 count of the final reading count -814 (figure: at most 1 count): \
not applicable (did not start)
  C3 speed:     peak 10 ms encoder speed 0.1534 rad/s, 0.0900 s after the \
step (figure: at most 2 rad/s); the motion stop did not fire by the window's \
end: met
  C4 overshoot: largest excursion past the reference 0.0000 deg (figure: at \
most 5 deg): not applicable (did not start)
  C5 residual:  +10.0000 deg = +113.8 counts, short (recorded, no figure)
  beside, with no criterion on them:
    peak 20 ms encoder speed 0.0767 rad/s at 0.0800 s, peak 50 ms encoder \
speed 0.0307 rad/s at 0.0500 s after the step
    largest |dqservo3| 0.0000 rad/s at 0.0000 s, largest |pd_v| 0.0000 rad/s \
at 0.0000 s after the step
    start delay (the first reading more than 2 counts toward the reference): \
never
    rows with pd_clamped = 1 from the step on: 4001, the last 4.0000 s after \
the step; pd_tau on the step row +1.0000 Nm
    tau_meas3: largest magnitude 1.7500 Nm at 0.0000 s after the step, \
+1.7500 Nm at the window's end
    other arm joints, largest displacement from the reading at the step: \
joint 0 0.00 deg, joint 1 0.00 deg, joint 2 0.00 deg
  contact is not recorded: this scores the rows, not whether the hands were \
off
"""


PINNED_NOT_TAKEN = """\
{log}: reference-step response of a PD step run on joint 3, level=A kp=8 \
kd=0.25 cap_nm=1 ramp_s=0.5 amplitude_rad=0.174533 move_delay_s=8
  marker row t=2.0000 s, engaging row t=2.0010 s; anchor pd_q_ref \
-1.248660 rad = count -814
  step due at t=10.0000 s (the marker row's time plus move_delay_s), not \
taken; over the 0.5 s up to the first row after it (t=10.0010 s), that row \
included, the largest |reading - anchor's count| is 2 counts: +2 counts \
(+0.18 deg) at t=9.7010 s (the starting condition: at most 1 count)
verdict: INDETERMINATE (earns nothing)
  why: the step was not taken: the elbow was not at rest on its anchor when \
its time came (move_refused=2); the run is a plain hold (pd_hold.py scores \
it)
  contact is not recorded: this scores the rows, not whether the hands were \
off
"""

PINNED_STOP_GAP = """\
{log}: reference-step response of a PD step run on joint 3, level=A kp=8 \
kd=0.25 cap_nm=1 ramp_s=0.5 amplitude_rad=0.174533 move_delay_s=8
  marker row t=2.0000 s, engaging row t=2.0010 s; anchor pd_q_ref \
-1.248660 rad = count -814
  step row t=10.0010 s: 8.0000 s after the engaging row, 8.0010 s after the \
marker row; step +10.0000 deg to pd_q_ref -1.074127 rad
  reading at the step (the row before the step row) -1.248660 rad = count \
-814; largest |reading - anchor's count| over the 0.5 s before the step row \
and on the step row 0 counts (the starting condition: at most 1 count)
  window [10.0010, 14.0010] s: 297 rows; largest interval between rows from \
0.5 s before the step 5.0 ms
verdict: MISS (C3 speed: the motion stop fired at t=10.3010 s, 0.3000 s \
after the step (speed, joint 3, value 2.0832 rad/s, limit 2 rad/s)); the \
other figures lack evidence: C1, C2 and C4 not scored (the run ends 0.3000 s \
after the step; 5.0 ms between the rows at t=10.1010 and 10.1060 s)
  why not scored: the window is not fully inside the run: its last row is \
at t=10.3010 s, 0.3000 s of the window's 4 s after the step
  why not scored: rows missing around the step: 5.0 ms between the rows at \
t=10.1010 and 10.1060 s (more than 2 ms, from 0.5 s before the step to the \
window's end)
  C1 started:   largest move toward the reference within 0.5 s of the step \
130 counts (figure: more than 2 counts): not scored (the run ends 0.3000 s \
after the step; 5.0 ms between the rows at t=10.1010 and 10.1060 s)
  C2 at rest:   settling time 0.1500 s (figure: at most 2 s); last 0.5 s \
within n/a (the run ends first) of the final reading count -684 (figure: at \
most 1 count): not scored (the run ends 0.3000 s after the step; 5.0 ms \
between the rows at t=10.1010 and 10.1060 s)
  C3 speed:     peak 10 ms encoder speed 1.5000 rad/s, 0.0200 s after the \
step (figure: at most 2 rad/s); the motion stop fired at t=10.3010 s, \
0.3000 s after the step (speed, joint 3, value 2.0832 rad/s, limit 2 rad/s): \
NOT MET
  C4 overshoot: largest excursion past the reference 1.4305 deg (figure: at \
most 5 deg): not scored (the run ends 0.3000 s after the step; 5.0 ms \
between the rows at t=10.1010 and 10.1060 s)
  C5 residual:  -1.4305 deg = -16.3 counts, past (recorded, no figure)
  beside, with no criterion on them:
    peak 20 ms encoder speed 1.5000 rad/s at 0.0830 s, peak 50 ms encoder \
speed 1.5000 rad/s at 0.0200 s after the step
    largest |dqservo3| 1.5108 rad/s at 0.0210 s, largest |pd_v| 1.5000 rad/s \
at 0.0210 s after the step
    start delay (the first reading more than 2 counts toward the reference): \
0.0230 s after the step
    rows with pd_clamped = 1 from the step on: 22, the last 0.0210 s after \
the step; pd_tau on the step row +1.0000 Nm
    tau_meas3: largest magnitude 1.7500 Nm at 0.0000 s after the step, \
+0.7902 Nm at the window's end
    other arm joints, largest displacement from the reading at the step: \
joint 0 0.00 deg, joint 1 0.00 deg, joint 2 0.00 deg
  contact is not recorded: this scores the rows, not whether the hands were \
off
"""


def tail(su):
    """A clean response's tail: a one-count toggle (50 ms blocks) from
    3.0 s after the step on."""
    return toggle(su, 30000, 500, 1)


def sagged(su):
    """The reviewer's trace: the elbow sags 57 counts (5 degrees) behind
    the anchor, away from the reference, over the second after the
    engaging row (su = -80000) and rests there to the step; then a swing
    from there to the reference (15 degrees, under 2 rad/s)."""
    if su < 0:
        return -57 * blend((su + 80000) / 10000)
    return swing(start=-57)(su)


def wild(q3):
    """Every column the tool reads, other than t, released and pd_q_ref,
    set to values that would change a figure if the tool read the row:
    the elbow at q3 [rad], 50 rad/s, 9 Nm, the cap acting, every other arm
    joint 0.5 rad from its reading."""
    out = {"q3": f"{q3:.6f}", "dqservo3": "50.000000", "pd_v": "-50.000000",
           "tau_meas3": "9.0000", "pd_tau": "1.0000", "pd_clamped": "1"}
    for j in (0, 1, 2, 4, 5, 6):
        out[f"q{j}"] = f"{(REF + 3) * LSB + 0.5:.6f}"
    return out


def after_window(su):
    """Fast motion right after the window (whose last row is su = 40000):
    the elbow runs 3 counts per row (4.6 rad/s) from its final count to
    300 counts (26 degrees) past it, and every other column goes wild."""
    if su <= 40000:
        return None
    return wild((REF + 108 + min(300, (su - 40000) // 10 * 3)) * LSB)


def before_rest(su):
    """Every column wild (the elbow 40 counts off the anchor) on the rows
    before the 0.5 s before the step row (whose first row is su = -5000),
    the reference left alone."""
    return wild((REF + 40) * LSB) if su < -5000 else None


def same_output(paths):
    """The text (its log name aside) and the JSON (its "log" aside) of
    every log, equal; returns the first's text."""
    texts, results = [], []
    for p in paths:
        r = run(p)
        assert r.returncode in (0, 1, 2), (p, r.returncode, r.stderr)
        texts.append((r.returncode, r.stdout.replace(p, "{log}")))
        res = scored(p)[1]
        res.pop("log")
        results.append(res)
    for k in range(1, len(paths)):
        assert texts[k] == texts[0], (paths[k], texts[k], texts[0])
        assert results[k] == results[0], paths[k]
    return texts[0][1]


# a clean response in micro-radians: 1.999 rad/s out to 5377 urad past the
# reference, back to 4533 urad (2.95 counts) short of it
SLOW = [(0, 0), (20, 0), (110, 179910), (210, 170000)]
# a swing at 1.5 rad/s to 1.43 degrees past the reference, for the stops
STOPPED = [(0, 0), (20, 0), (153, 199500)]
OFF_REST = ("not a step from the tested starting condition: the reading at "
            "t={t} s ({where}) lies {off} counts ({deg} deg) from the "
            "anchor's count, more than 1 count; the program takes the step "
            "only when every reading over the 0.5 s before the step row and "
            "on it lies within 1 count of the anchor's (an older log, a "
            "tampered one, or a defect)")
GAP = ("rows missing around the step: 5.0 ms between the rows at t={where} "
       "s (more than 2 ms, from 0.5 s before the step to the window's end)")
GAP_FB = ("rows missing around the step: {ms} ms between the rows at "
          "t={where} s by their feedback_time stamps (more than 2 ms, from "
          "0.5 s before the step to the window's end)")
NOT_GIVEN = ("interval between rows not established around the step: no "
             "feedback_time interval between the rows at t={where} s ({why}; "
             "{more}from 0.5 s before the step to the window's end)")

U_STEP = 100010         # the step row's time in 0.1 ms units (10.0010 s)
BASE_US = 69519019458   # the stamps' origin [us] (69519.019458 s)


def stamp(us):
    """A feedback_time cell us microseconds after BASE_US (6 decimals)."""
    us += BASE_US
    return f"{us // 1000000}.{us % 1000000:06d}"


def stamps_with(cells=None):
    """Stamps on t's grid (the row at su, U_STEP + su in 0.1 ms units after
    BASE_US) but for the rows in cells {su: microseconds added to that, or
    the cell's text}."""
    cells = cells or {}

    def f(su):
        x = cells.get(su, 0)
        return x if isinstance(x, str) else stamp((U_STEP + su) * 100 + x)
    return f


def jitter(k):
    """-45 to +45 us off t's grid on the k-th millisecond's row: realistic
    stamps, whose 0.1 ms rounding is t (as in x7_pd's logs); consecutive
    ones 1.037 or 0.946 ms apart."""
    return (k * 37) % 91 - 45


def realistic(su):
    u = U_STEP + su
    return stamp(u * 100 + jitter(u // 10))


def retimed(moves):
    """The rows' default times (one per millisecond) with the rows in moves
    {su: the su it moves to} moved."""
    return sorted(U_STEP + moves.get(u - U_STEP, u - U_STEP)
                  for u in range(0, END_U + 1, 10))

with tempfile.TemporaryDirectory() as d:
    # a clean return, positive: PASS, text pinned, the JSON's figures
    # equal to the text's
    path = write_log(d, "clean_pos.csv", others=drifting,
                     path=on_grid(swing(), 1, tail))
    r = run(path)
    assert r.returncode == 0, (r.returncode, r.stderr)
    assert r.stdout == PINNED_PASS.format(log=path), r.stdout
    status, res = scored(path)
    assert status == 0 and res["verdict"] == "PASS" and states(res) == MET
    near(res["t_marker"], 2.0)
    near(res["t_engage"], 2.001)
    near(res["step"]["t"], 10.001)
    near(res["step"]["after_marker_s"], 8.001)
    near(res["step"]["after_engage_s"], 8.0)
    near(res["window"]["end"], 14.001)
    assert res["window"]["rows"] == 4001
    assert res["anchor"]["count"] == REF
    assert res["step"]["reading_count"] == REF
    assert res["criteria"]["C1"]["value"] == 128
    assert res["criteria"]["C2"]["final_count"] == REF + 108
    assert res["criteria"]["C2"]["tail_max_counts"] == 1
    assert res["criteria"]["C5"]["side"] == "short"
    near(res["criteria"]["C5"]["value_counts"],
         (logged(REF * LSB + STEP) - logged((REF + 108) * LSB)) / LSB)
    assert res["notes"] == [] and res["indeterminate"] == []
    assert res["lacking_evidence"] == [] and res["not_taken"] is None
    assert res["did_not_start"] is None
    assert res["step"]["rest"]["largest_counts"] == 0
    assert res["step"]["rest"]["rows"] == 501
    assert all(res["criteria"][k]["not_scored_because"] == []
               for k in ("C1", "C2", "C3", "C4"))
    # the gripper's 20 degrees are not an arm joint's
    assert [x["joint"] for x in res["beside"]["other_joints"]] == \
        [4, 2, 5, 0, 1, 6]
    near(res["beside"]["other_joints"][0]["max_deg"], math.degrees(
        logged((REF + 17) * LSB) - logged((REF + 3) * LSB)))
    c, b = res["criteria"], res["beside"]
    for figure in (f"t={res['step']['t']:.4f} s: "
                   f"{res['step']['after_engage_s']:.4f} s after the "
                   f"engaging row, {res['step']['after_marker_s']:.4f} s",
                   f"step {res['step']['signed_deg']:+.4f} deg",
                   f"pd_q_ref {res['step']['pd_q_ref']:+.6f} rad",
                   f"{res['step']['reading']:+.6f} rad = count "
                   f"{res['step']['reading_count']:+d}",
                   f"on the step row {res['step']['rest']['largest_counts']} "
                   "counts",
                   f"{res['window']['rows']} rows",
                   f"of the step {c['C1']['value']} counts",
                   f"settling time {c['C2']['settling_s']:.4f} s",
                   f"within {c['C2']['tail_max_counts']} count of the final "
                   f"reading count {c['C2']['final_count']:+d}",
                   f"peak 10 ms encoder speed {c['C3']['value']:.4f} rad/s, "
                   f"{c['C3']['after_s']:.4f} s after",
                   f"reference {c['C4']['value_deg']:.4f} deg",
                   f"{c['C5']['value_deg']:+.4f} deg = "
                   f"{c['C5']['value_counts']:+.1f} counts, short",
                   "peak 20 ms encoder speed "
                   f"{b['peak_encoder_speeds'][0]['value']:.4f} rad/s at "
                   f"{b['peak_encoder_speeds'][0]['after_s']:.4f} s",
                   "peak 50 ms encoder speed "
                   f"{b['peak_encoder_speeds'][1]['value']:.4f} rad/s at "
                   f"{b['peak_encoder_speeds'][1]['after_s']:.4f} s",
                   f"|dqservo3| {b['max_abs_dqservo']['value']:.4f} rad/s at "
                   f"{b['max_abs_dqservo']['after_s']:.4f} s",
                   f"|pd_v| {b['max_abs_pd_v']['value']:.4f} rad/s at "
                   f"{b['max_abs_pd_v']['after_s']:.4f} s",
                   f"reference): {b['start_delay_s']:.4f} s",
                   f"step on: {b['pd_clamped']['rows']}, the last "
                   f"{b['pd_clamped']['last_after_s']:.4f} s",
                   f"step row {b['pd_tau_step_row']:+.4f} Nm",
                   f"magnitude {b['tau_meas']['max_abs']:.4f} Nm at "
                   f"{b['tau_meas']['max_abs_after_s']:.4f} s",
                   f"{b['tau_meas']['end']:+.4f} Nm at the window's end",
                   ", ".join(f"joint {x['joint']} {x['max_deg']:.2f} deg"
                             for x in b["other_joints"][:3]) + "\n",
                   res["contact"]):
        assert figure in r.stdout, figure

    # the same return, negative: PASS, the signs taken from the step
    status, res = scored(write_log(d, "clean_neg.csv", sign=-1,
                                   path=on_grid(swing(), -1, lambda su:
                                                -tail(su))))
    assert status == 0 and states(res) == MET, res
    assert res["step"]["signed_deg"] < 0
    assert res["criteria"]["C1"]["value"] == 128
    assert res["criteria"]["C2"]["final_count"] == REF - 108
    assert res["criteria"]["C5"]["side"] == "short"
    near(res["criteria"]["C4"]["value_deg"],
         math.degrees(logged(REF * LSB - STEP) - logged((REF - 128) * LSB)))

    # did not start: MISS C1 with the note, C2 and C4 not applicable, the
    # answer at the window's end against the cap; text pinned
    path = write_log(d, "stuck.csv", path=on_grid(
        lambda su: 0.0, 1, lambda su: toggle(su, 0, 1000, 1)))
    r = run(path)
    assert r.returncode == 1, (r.returncode, r.stderr)
    assert r.stdout == PINNED_STUCK.format(log=path), r.stdout
    status, res = scored(path)
    assert states(res) == ["not met", NA, "met", NA], states(res)
    assert res["criteria"]["C2"]["met"] is None
    assert res["criteria"]["C4"]["met"] is None
    assert res["did_not_start"] == (
        "did not start: the elbow stayed where it was; the PD's answer at "
        "the end of the window is +1.0000 Nm (cap 1 Nm)")

    # C1: 2 counts toward the reference within 0.5 s is not a start, 3 is
    status, res = scored(write_log(d, "c1_two.csv", path=on_grid(
        lambda su: 0 if su < 3000 else 2 if su < 5200 else
        swing(delay=520, start=2)(su))))
    assert status == 1 and states(res) == ["not met", NA, "met", NA], res
    assert res["criteria"]["C1"]["value"] == 2
    assert res["did_not_start"].startswith(
        "did not start within 0.5 s: the elbow first read more than 2 "
        "counts toward the reference 0.5"), res["did_not_start"]
    status, res = scored(write_log(d, "c1_three.csv", path=on_grid(
        lambda su: 0 if su < 3000 else 3 if su < 5000 else
        swing(delay=500, start=3)(su))))
    assert status == 0 and states(res) == MET, res
    assert res["criteria"]["C1"]["value"] == 3
    near(res["beside"]["start_delay_s"], 0.3)
    # ... first on the row at exactly 0.5 s after the step: a start
    status, res = scored(write_log(d, "c1_edge.csv", path=on_grid(
        lambda su: 3 if su == 5000 else swing(delay=501, start=0)(su))))
    assert status == 0 and res["criteria"]["C1"]["value"] == 3, res
    near(res["beside"]["start_delay_s"], 0.5)
    # a start only after 0.6 s: MISS C1, the note gives the start delay
    status, res = scored(write_log(d, "c1_late.csv",
                                   path=on_grid(swing(delay=600))))
    assert status == 1 and states(res)[0] == "not met", res
    assert res["criteria"]["C1"]["value"] == 0
    assert res["beside"]["start_delay_s"] > 0.6
    assert "first read more than 2 counts toward the reference 0.6" in \
        res["did_not_start"]
    assert "verdict: MISS (C1 started: 0 counts toward the reference " \
        "within 0.5 s, figure more than 2 counts)" in run(
            write_log(d, "c1_late2.csv", path=on_grid(swing(delay=600)))
        ).stdout

    # C2: a reading 3 counts from the final one at exactly 2.0 s after the
    # step settles in 2.0 s (met); 1 ms later misses
    status, res = scored(write_log(d, "c2_settle_met.csv", path=on_grid(
        swing(), 1, lambda su: 3 if su == 20000 else 0)))
    assert status == 0 and states(res) == MET, res
    assert res["criteria"]["C2"]["settling_s"] == 2.0
    status, res = scored(write_log(d, "c2_settle_miss.csv", path=on_grid(
        swing(), 1, lambda su: 3 if su == 20010 else 0)))
    assert status == 1, res
    miss_only(res, "C2")
    near(res["criteria"]["C2"]["settling_s"], 2.001)
    # a one-count toggle in the last 0.5 s is at rest; a two-count reading
    # is not (the settling time, counting more than 2, is unchanged)
    status, res = scored(write_log(d, "c2_tail1.csv", path=on_grid(
        swing(), 1, lambda su: toggle(su, 35000, 100, 1))))
    assert status == 0 and res["criteria"]["C2"]["tail_max_counts"] == 1
    path = write_log(d, "c2_tail2.csv", path=on_grid(
        swing(), 1, lambda su: 2 if su == 37000 else 0))
    status, res = scored(path)
    assert status == 1, res
    miss_only(res, "C2")
    assert res["criteria"]["C2"]["tail_max_counts"] == 2
    assert res["criteria"]["C2"]["settling_s"] < 1.0
    assert ("verdict: MISS (C2 at rest: last 0.5 s up to 2 counts from the "
            "final reading, figure 1 count)") in run(path).stdout

    # C3: 1.999 rad/s by the 10 ms estimate meets it, 2.001 does not
    status, res = scored(write_log(d, "c3_below.csv", path=urad(SLOW)))
    assert status == 0 and states(res) == MET, res
    near(res["criteria"]["C3"]["value"], 1.999)
    path = write_log(d, "c3_above.csv", path=urad(
        [(0, 0), (20, 0), (110, 180090), (210, 170000)]))
    status, res = scored(path)
    assert status == 1, res
    miss_only(res, "C3")
    near(res["criteria"]["C3"]["value"], 2.001)
    assert res["criteria"]["C3"]["motion_stop"] is None
    assert ("verdict: MISS (C3 speed: peak 10 ms encoder speed 2.0010 "
            "rad/s, figure 2 rad/s)\n") in run(path).stdout
    # 2.5 rad/s for 10 ms inside a 1 rad/s swing: 1.3 rad/s over 50 ms,
    # under the figure, and still MISS: the criterion is the 10 ms one
    status, res = scored(write_log(d, "c3_burst.csv", path=urad(
        [(0, 0), (20, 0), (100, 80000), (110, 105000), (170, 165000),
         (200, 170000)])))
    assert status == 1, res
    miss_only(res, "C3")
    near(res["criteria"]["C3"]["value"], 2.5)
    near(res["criteria"]["C3"]["after_s"], 0.1)
    near(res["beside"]["peak_encoder_speeds"][1]["value"], 1.3)
    assert res["beside"]["peak_encoder_speeds"][1]["window_s"] == 0.05
    # the motion stop inside the window ends the run: MISS on C3 with the
    # stop (the swing itself at 1.5 rad/s), not INDETERMINATE; C1, C2 and
    # C4 are not scored, for want of the rows after the stop
    path = write_log(d, "c3_stop.csv", path=urad(
        [(0, 0), (20, 0), (220, 300000)]),
        stop=("speed", 2.083185, 2.0, 600))
    status, res = scored(path)
    assert status == 1 and res["verdict"] == "MISS", res
    assert states(res) == ["not scored", "not scored", "not met",
                           "not scored"], states(res)
    assert res["indeterminate"] == []
    assert res["criteria"]["C3"]["motion_stop"] == {
        "kind": "speed", "joint": 3, "value": 2.083185, "limit": 2.0,
        "t": 10.061, "after_step_s": 0.06}, res["criteria"]["C3"]
    assert res["lacking_evidence"] == [
        "the window is not fully inside the run: its last row is at "
        "t=10.0610 s, 0.0600 s of the window's 4 s after the step"], res
    assert [res["criteria"][k]["not_scored_because"]
            for k in ("C1", "C2", "C3", "C4")] == [
        ["the run ends 0.0600 s after the step"]] * 2 + [[]] + [
        ["the run ends 0.0600 s after the step"]], res["criteria"]
    assert ("verdict: MISS (C3 speed: the motion stop fired at t=10.0610 s, "
            "0.0600 s after the step (speed, joint 3, value 2.0832 rad/s, "
            "limit 2 rad/s)); the other figures lack evidence: C1, C2 and C4 "
            "not scored (the run ends 0.0600 s after the step)\n  why not "
            "scored: the window is not fully inside the run: its last row is "
            "at t=10.0610 s, 0.0600 s of the window's 4 s after the step\n"
            ) in run(path).stdout
    # a motion stop after the window: noted, the window scored
    status, res = scored(write_log(d, "stop_late.csv", path=urad(SLOW),
                                   stop=("displacement", 0.53, 0.523599,
                                         42000)))
    assert status == 0 and states(res) == MET, res
    assert res["notes"] == ["the motion stop ended the run at t=14.2010 s "
                            "(displacement, joint 3), after the window"]

    # C4: exactly 5 degrees past the reference meets it, 5.0001 does not
    # (the anchor -0.174533 puts the new reference on -0.000000 rad, so
    # the peak row's reading is the excursion itself)
    knots = [(0, 0), (20, 0), (282, 261799), (380, 170000)]
    for name, deg, ok in (("c4_met.csv", 5.0, True),
                          ("c4_miss.csv", 5.0001, False)):
        status, res = scored(write_log(d, name, anchor="-0.174533",
                                       path=urad(knots, 1, {
                                           2820: repr(math.radians(deg))},
                                           anchor="-0.174533")))
        assert res["criteria"]["C4"]["value_deg"] == deg, res["criteria"]
        if ok:
            assert status == 0 and states(res) == MET, res
        else:
            assert status == 1, res
            miss_only(res, "C4")

    # C5: short and past (recorded, no figure)
    status, res = scored(write_log(d, "c5_past.csv", sign=-1, path=on_grid(
        swing(final=116), -1)))
    assert status == 0, res
    c5 = res["criteria"]["C5"]
    assert c5["side"] == "past" and c5["value_deg"] < 0, c5
    near(c5["value_counts"],
         -(logged(REF * LSB - STEP) - logged((REF - 116) * LSB)) / LSB)
    assert "met" not in c5

    # INDETERMINATE (exit 2, earns nothing): the run ending before
    # t_step + 4 s ...
    path = write_log(d, "short.csv", path=on_grid(swing()), end_u=130010)
    status, res = scored(path)
    assert status == 2 and res["verdict"] == "INDETERMINATE", res
    assert res["indeterminate"] == [
        "the window is not fully inside the run: its last row is at "
        "t=13.0010 s, 3.0000 s of the window's 4 s after the step"], res
    assert states(res) == ["not scored"] * 4
    r = run(path)
    assert "verdict: INDETERMINATE (earns nothing)" in r.stdout
    assert "NOT MET" not in r.stdout and "not scored" in r.stdout
    # ... a 5 ms gap in the window, or anywhere in the 0.5 s before the
    # step (0.05, 0.15 and 0.3 s before it: the 0.15 and 0.3 s ones were
    # fine before the review), or reaching 1 ms into that 0.5 s ...
    for name, rows_out, where in (
            ("gap5.csv", range(15010, 15050, 10), "11.5010 and 11.5060"),
            ("gap5_before.csv", range(-490, -450, 10), "9.9510 and 9.9560"),
            ("gap5_early.csv", range(-1490, -1450, 10),
             "9.8510 and 9.8560"),
            ("gap5_03.csv", range(-2990, -2950, 10), "9.7010 and 9.7060"),
            ("gap5_edge.csv", range(-5030, -4990, 10),
             "9.4970 and 9.5020")):
        status, res = scored(write_log(d, name, path=on_grid(swing()),
                                       drop=set(rows_out)))
        assert status == 2, (name, res)
        assert res["indeterminate"] == [GAP.format(where=where)], res
        assert states(res) == ["not scored"] * 4, states(res)
    # ... (a 2 ms gap in the window is fine, and so is a 5 ms one 0.6 s
    # before the step or one that ends on the first row of the 0.5 s) ...
    status, res = scored(write_log(d, "gap2.csv", path=on_grid(swing()),
                                   drop={15010}))
    assert status == 0, res
    near(res["window"]["largest_gap_s"], 0.002)
    for name, rows_out in (("gap5_06.csv", range(-5990, -5950, 10)),
                           ("gap5_ends_at_05.csv", range(-5040, -5000, 10))):
        status, res = scored(write_log(d, name, path=on_grid(swing()),
                                       drop=set(rows_out)))
        assert status == 0 and states(res) == MET, (name, res)
        near(res["window"]["largest_gap_s"], 0.001)
    # ... not at rest on the anchor before the step: 2 counts off it for
    # the last 0.4 s, on one row 0.4 s before the step, on the row exactly
    # 0.5 s before it, or on the step row itself (the program decides on
    # that row's reading) ...
    for name, extra, t_at, where in (
            ("not_rest.csv", lambda su: 2 if -4000 <= su < 0 else 0,
             "9.6010", "0.4000 s before the step row"),
            ("rest_04.csv", lambda su: 2 if su == -4000 else 0,
             "9.6010", "0.4000 s before the step row"),
            ("rest_05.csv", lambda su: 2 if su == -5000 else 0,
             "9.5010", "0.5000 s before the step row"),
            ("rest_step_row.csv", lambda su: 2 if su == 0 else 0,
             "10.0010", "on the step row")):
        status, res = scored(write_log(d, name, path=on_grid(
            swing(), 1, extra)))
        assert status == 2 and res["indeterminate"] == [OFF_REST.format(
            t=t_at, where=where, off="+2", deg="+0.18")], (name, res)
        assert res["step"]["rest"]["largest_counts"] == 2, res["step"]
        assert states(res) == ["not scored"] * 4, states(res)
    # ... the reviewer's trace: the elbow resting 57 counts (5 degrees)
    # behind the anchor, its initial error 15 degrees, and its swing would
    # meet every figure (it earned a PASS before the review) ...
    path = write_log(d, "sagged.csv", path=on_grid(sagged))
    status, res = scored(path)
    assert status == 2, res
    assert res["indeterminate"] == [OFF_REST.format(
        t="9.5010", where="0.5000 s before the step row", off="-57",
        deg="-5.01")], res
    assert res["step"]["rest"] == {
        "largest_counts": 57, "signed_counts": -57,
        "signed_deg": math.degrees(-57 * LSB), "t": 9.501, "before_s": 0.5,
        "rows": 501, "span_s": 0.5, "figure_counts": 1}, res["step"]["rest"]
    assert res["step"]["reading_count"] == REF - 57
    assert math.degrees(res["step"]["pd_q_ref"] - logged((REF - 57) * LSB)) \
        > 15.0
    assert res["criteria"]["C1"]["value"] == 185  # every figure measured
    r = run(path)
    assert ("and on the step row 57 counts (the starting condition: at most "
            "1 count)\n") in r.stdout, r.stdout
    assert "NOT MET" not in r.stdout and r.stdout.count("not scored") == 4
    # (2 counts off on one row 0.6 s before the step, or on the row just
    # before the 0.5 s, are fine; so is a toggle by one count, or among the
    # anchor's count and one either side: all inside the band) ...
    for name, extra, largest in (
            ("rest_06.csv", lambda su: 2 if su == -6000 else 0, 0),
            ("rest_0501.csv", lambda su: 2 if su == -5010 else 0, 0),
            ("rest_toggle.csv",
             lambda su: toggle(su, -8000, 300, 1) if su < 0 else 0, 1),
            ("rest_toggle3.csv",
             lambda su: (su // 300) % 3 - 1 if su < 0 else 0, 1)):
        status, res = scored(write_log(d, name, path=on_grid(
            swing(), 1, extra)))
        assert status == 0 and states(res) == MET, (name, res)
        assert res["step"]["rest"]["largest_counts"] == largest, res["step"]
    assert {o for o in ((su // 300) % 3 - 1 for su in range(-5000, 0, 10))} \
        == {-1, 0, 1}
    # ... a refused step (the reference stays at the anchor) ...
    status, res = scored(write_log(d, "refused.csv", refused=True))
    assert status == 2 and res["step"] is None and res["criteria"] is None
    assert res["indeterminate"] == [
        "the step was refused (move_refused=1: no room to the joint's "
        "limit): pd_q_ref stays at the anchor; the run is a plain hold "
        "(pd_hold.py scores it)"], res
    assert res["not_taken"] is None
    # ... a step that was not taken (move_refused=2: a reading 2 counts off
    # the anchor 0.3 s before its time), the largest offset over the 0.5 s
    # up to the first row after its time printed; text pinned ...
    path = write_log(d, "not_taken.csv", not_taken=True, path=on_grid(
        lambda su: 0.0, 1, lambda su: 2 if su == -3000 else 0))
    r = run(path)
    assert r.returncode == 2, (r.returncode, r.stderr)
    assert r.stdout == PINNED_NOT_TAKEN.format(log=path), r.stdout
    status, res = scored(path)
    assert res["step"] is None and res["criteria"] is None, res
    assert res["indeterminate"] == [
        "the step was not taken: the elbow was not at rest on its anchor "
        "when its time came (move_refused=2); the run is a plain hold "
        "(pd_hold.py scores it)"], res
    nt = res["not_taken"]
    assert nt["due_from"] == "the marker row's time plus move_delay_s", nt
    near(nt["due_t"], 10.0)
    near(nt["decision_t"], 10.001)
    assert nt["rest"]["largest_counts"] == 2 and nt["rest"]["rows"] == 501
    near(nt["rest"]["t"], 9.701)
    # ... (its time from the summary's move_t0 when the summary gives one;
    # the offset on the decision row itself counted, the row before the
    # 0.5 s not) ...
    status, res = scored(write_log(
        d, "not_taken_t0.csv", not_taken=True, move_t0="10.000000",
        path=on_grid(lambda su: 0.0, 1,
                     lambda su: -3 if su == 0 else 5 if su == -5010 else 0)))
    assert status == 2, res
    nt = res["not_taken"]
    assert nt["due_from"] == "the summary's move_t0", nt
    assert nt["rest"]["signed_counts"] == -3, nt
    near(nt["rest"]["t"], 10.001)
    # ... and no release marker
    status, res = scored(write_log(d, "no_marker.csv", marker=False))
    assert status == 2 and res["criteria"] is None, res
    assert res["indeterminate"] == [
        "no release marker: released never goes from 0 to 1"], res

    # irregular rows (0.9 to 1.2 ms): scored by time. A 1 rad/s ramp
    # starting 0.45 s after the step: started, its 10 ms estimate exactly
    # 1 rad/s, about 3810 rows in the window (4000 rows would end 0.2 s
    # late, where the reading moves 2 counts)
    times = irregular()
    ramp = [(0, 0), (450, 0), (620, 170000)]

    def late_blip(pos):
        return (lambda su: f"{float(pos(su)) + 2 * LSB:.6f}"
                if 40100 <= su <= 41000 else pos(su))
    pos, vel = urad(ramp)
    path = write_log(d, "irregular.csv", times=times,
                     path=(late_blip(pos), vel))
    status, res = scored(path)
    assert status == 0 and states(res) == MET, res
    t_step = res["step"]["t"]
    in_window = [u for u in times
                 if t_step * 1e4 - 0.5 <= u <= t_step * 1e4 + 40000.5]
    assert res["window"]["rows"] == len(in_window) < 3900, \
        (res["window"]["rows"], len(in_window))
    near(res["criteria"]["C3"]["value"], 1.0)
    assert res["criteria"]["C2"]["tail_max_counts"] == 0
    near(res["window"]["largest_gap_s"], 0.0012)
    # ... the same ramp from 0.505 s: no start within 0.5 s by time (about
    # 480 rows after the step, within 500 by row count)
    status, res = scored(write_log(d, "irregular_late.csv", times=times,
                                   path=urad([(0, 0), (505, 0),
                                              (675, 170000)])))
    assert status == 1 and states(res)[0] == "not met", res
    assert 0.5 < res["beside"]["start_delay_s"] < 0.52

    # the wrist (joint 6): measured from q6, joint 3 among the others, and
    # no longer scored (the figures are the elbow's; exit status 4)
    wrist = run(write_log(d, "wrist.csv", joint=6, path=on_grid(swing())),
                "--json")
    assert wrist.returncode == 4 and wrist.stderr == "", wrist
    res = json.loads(wrist.stdout)
    assert res["verdict"] == "NONE" and res["joint"] == 6, res
    assert states(res) == ["no figure"] * 4, states(res)
    assert res["criteria"]["C1"]["value"] > 2, res["criteria"]["C1"]
    assert 3 in [x["joint"] for x in res["beside"]["other_joints"]]
    assert res["beside"]["max_abs_dqservo"]["column"] == "dqservo6"

    # a step row that is not the first row after the summary's move_t0:
    # noted, scored all the same
    status, res = scored(write_log(d, "late_t0.csv", path=on_grid(swing()),
                                   move_t0="9.990000"))
    assert status == 0 and res["notes"] == [
        "the step row (t=10.0010 s) is not the first row after the "
        "summary's move_t0, t=9.9900 s"], res

    # the window's edges (review finding 2). The reviewer's pair: every row
    # inside the window the same, fast motion right after it (the peak
    # 10 ms encoder speed went from 0.9204 to 3.07 rad/s, PASS to MISS,
    # before the fix: its second row came from after the window), here in
    # every column the tool reads; and a pair differing in every column but
    # the reference on the rows before the 0.5 s before the step. Every
    # printed figure and the verdict are equal: no measure reads a row
    # after the window, or one before the step it should not.
    base = dict(others=drifting, path=on_grid(swing(), 1, tail))
    paths = [write_log(d, "edges_base.csv", **base),
             write_log(d, "edges_after.csv", override=after_window, **base),
             write_log(d, "edges_before.csv", override=before_rest, **base),
             write_log(d, "edges_both.csv", override=lambda su: (
                 after_window(su) or before_rest(su)), **base)]
    assert same_output(paths) == PINNED_PASS, "the clean response's text"
    status, res = scored(paths[1])
    assert status == 0 and res["window"]["rows"] == 4001, res
    assert f"{res['criteria']['C3']['value']:.4f}" == "0.9204", res
    # (the fixtures do differ where they should: after the window the
    # elbow runs at 4.6 rad/s, before the 0.5 s it is 40 counts off)
    rows = {}
    for p in paths[1:3]:
        lines = pathlib.Path(p).read_text().splitlines()
        cells = [x.split(",") for x in lines if x[:1].isdigit()]
        rows[p] = {x[0]: x for x in cells}
    q3 = COLUMNS.index("q3")
    assert rows[paths[1]]["14.0030"][q3] != rows[paths[2]]["14.0030"][q3]
    assert rows[paths[2]]["9.5000"][q3] == f"{(REF + 40) * LSB:.6f}"
    assert rows[paths[2]]["9.5010"][q3] == f"{REF * LSB:.6f}"

    # a recorded motion stop keeps its C3 miss (review finding 3): the
    # reviewer's case, a speed stop with a row gap in the window, is MISS
    # on C3, C1, C2 and C4 not scored with the gap named (it was
    # INDETERMINATE with C3 not scored); text pinned
    path = write_log(d, "stop_gap.csv", path=urad(STOPPED),
                     stop=("speed", 2.083185, 2.0, 3000),
                     drop=set(range(1010, 1050, 10)))
    r = run(path)
    assert r.returncode == 1, (r.returncode, r.stderr)
    assert r.stdout == PINNED_STOP_GAP.format(log=path), r.stdout
    status, res = scored(path)
    assert res["verdict"] == "MISS" and res["scored"], res
    assert states(res) == ["not scored", "not scored", "not met",
                           "not scored"], states(res)
    assert res["indeterminate"] == [] and res["criteria"]["C3"]["met"] is False
    assert res["lacking_evidence"] == [
        "the window is not fully inside the run: its last row is at "
        "t=10.3010 s, 0.3000 s of the window's 4 s after the step",
        GAP.format(where="10.1010 and 10.1060")], res["lacking_evidence"]
    assert res["criteria"]["C1"]["not_scored_because"] == [
        "the run ends 0.3000 s after the step",
        "5.0 ms between the rows at t=10.1010 and 10.1060 s"], res
    # ... with the joint not at rest on the anchor before the step, and
    # with a gap before the step: MISS on C3, the condition named
    for name, kwargs, lacking, tag in (
            ("stop_rest.csv", {"path": urad(STOPPED, 1, {
                -1000: f"{(REF - 3) * LSB:.6f}"})},
             OFF_REST.format(t="9.9010", where="0.1000 s before the step "
                             "row", off="-3", deg="-0.26"),
             "not at rest on the anchor: -3 counts at t=9.9010 s"),
            ("stop_gap_before.csv", {"path": urad(STOPPED),
                                     "drop": set(range(-1990, -1950, 10))},
             GAP.format(where="9.8010 and 9.8060"),
             "5.0 ms between the rows at t=9.8010 and 9.8060 s")):
        path = write_log(d, name, stop=("speed", 2.083185, 2.0, 600),
                         **kwargs)
        status, res = scored(path)
        assert status == 1 and res["verdict"] == "MISS", (name, res)
        assert states(res) == ["not scored", "not scored", "not met",
                               "not scored"], (name, states(res))
        assert res["indeterminate"] == [], res
        ends = ("the window is not fully inside the run: its last row is at "
                "t=10.0610 s, 0.0600 s of the window's 4 s after the step")
        assert res["lacking_evidence"] == [ends, lacking], res
        because = ["the run ends 0.0600 s after the step", tag]
        assert all(res["criteria"][k]["not_scored_because"] == because
                   for k in ("C1", "C2", "C4")), res["criteria"]
        r = run(path)
        assert ("limit 2 rad/s)); the other figures lack evidence: C1, C2 "
                f"and C4 not scored ({'; '.join(because)})\n  why not "
                f"scored: {ends}\n  why not scored: {lacking}\n") \
            in r.stdout, r.stdout
        assert r.stdout.count(f"not scored ({'; '.join(because)})") == 4
    # ... while a stop after the window, on a run not at rest, is a note:
    # the run is INDETERMINATE as without a stop
    status, res = scored(write_log(
        d, "stop_late_rest.csv", path=urad(SLOW, 1, {
            -1000: f"{(REF - 3) * LSB:.6f}"}),
        stop=("displacement", 0.53, 0.523599, 42000)))
    assert status == 2 and states(res) == ["not scored"] * 4, res
    assert res["indeterminate"] == [OFF_REST.format(
        t="9.9010", where="0.1000 s before the step row", off="-3",
        deg="-0.26")], res
    assert res["lacking_evidence"] == [], res
    assert res["notes"] == ["the motion stop ended the run at t=14.2010 s "
                            "(displacement, joint 3), after the window"]

    # The row gap rule from the feedback_time stamps when the log has them
    # (the reviewer's finding of 2026-12-03: t's 0.1 ms rounding showed the
    # hardware hold's 1.584 ms interval as 1.5 ms), over the same span from
    # 0.5 s before the step to the window's end, chosen by t. 1.584 ms by
    # the stamps where t shows 1.5 ms: scored, printed to the microsecond
    # with its source
    swung = {"path": on_grid(swing())}
    assert scored(write_log(d, "fb_u_step.csv", **swung))[1]["step"]["t"] \
        == U_STEP / 1e4
    path = write_log(d, "fb_1584.csv", times=retimed({15010: 15015}),
                     stamps=stamps_with({15015: 84}), **swung)
    status, res = scored(path)
    assert status == 0 and states(res) == MET, res
    w = res["window"]
    assert w["gap_source"] == "feedback_time" and w["rows"] == 4001, w
    near(w["largest_gap_s"], 0.001584)
    near(w["largest_gap_from_t"], 11.501)
    near(w["largest_gap_to_t"], 11.5025)
    assert ("; largest interval between rows from 0.5 s before the step "
            "1.584 ms (feedback_time)\nverdict: PASS\n") in run(path).stdout
    # 2.0 ms apart by t (not more than 2 ms: gap2.csv above) but 2.049 ms
    # by the stamps, in the window and in the 0.5 s before the step:
    # INDETERMINATE
    for name, su, where in (("fb_2049.csv", 15000, "11.5010 and 11.5030"),
                            ("fb_2049_before.csv", -3000,
                             "9.7010 and 9.7030")):
        status, res = scored(write_log(d, name, drop={su + 10},
                                       stamps=stamps_with({su + 20: 49}),
                                       **swung))
        assert status == 2 and states(res) == ["not scored"] * 4, (name, res)
        assert res["indeterminate"] == [GAP_FB.format(ms="2.049",
                                                      where=where)], res
    # 2.1 ms apart by t but 1.960 ms by the stamps, in the window and
    # before the step: scored (without the column the same rows are
    # INDETERMINATE, by t)
    for name, su, where in (("fb_1960.csv", 15000, "11.5010 and 11.5031"),
                            ("fb_1960_before.csv", -3000,
                             "9.7010 and 9.7031")):
        rows_at = {"drop": {su + 10}, "times": retimed({su + 20: su + 21})}
        status, res = scored(write_log(d, name,
                                       stamps=stamps_with({su + 21: -140}),
                                       **rows_at, **swung))
        assert status == 0 and states(res) == MET, (name, res)
        near(res["window"]["largest_gap_s"], 0.00196)
        status, res = scored(write_log(d, "t_" + name, **rows_at, **swung))
        assert status == 2 and res["indeterminate"] == [
            f"rows missing around the step: 2.1 ms between the rows at "
            f"t={where} s (more than 2 ms, from 0.5 s before the step to the "
            "window's end)"], (name, res)
    # exactly 2.000000 ms by the stamps: scored (the rule is more than 2 ms)
    path = write_log(d, "fb_2000.csv", drop={15010}, stamps=stamps_with(),
                     **swung)
    status, res = scored(path)
    assert status == 0 and states(res) == MET, res
    assert res["window"]["largest_gap_s"] == 0.002
    assert "before the step 2.000 ms (feedback_time)\n" in run(path).stdout
    # an interval in the span that the stamps cannot give: INDETERMINATE,
    # the rows named. A stamp equal to the previous row's (before the
    # step), one before it, one that is not a number (text, NaN) and one
    # missing (in the window)
    nan_13 = "the row at t=13.0010 s has the stamp \"{}\", not a number"
    for name, cells, where, why, more in (
            ("fb_repeat.csv", {-3000: -1000}, "9.7000 and 9.7010",
             "the stamps 69528.719458 and 69528.719458 s do not increase",
             ""),
            ("fb_back.csv", {19990: 500, 20000: -600}, "12.0000 and 12.0010",
             "the stamps 69531.019958 and 69531.019858 s do not increase",
             ""),
            ("fb_text.csv", {30000: "abc"}, "13.0000 and 13.0010",
             nan_13.format("abc"), "2 such intervals "),
            ("fb_nan.csv", {30000: "nan"}, "13.0000 and 13.0010",
             nan_13.format("nan"), "2 such intervals "),
            ("fb_empty.csv", {30000: ""}, "13.0000 and 13.0010",
             "the row at t=13.0010 s has no stamp", "2 such intervals ")):
        status, res = scored(write_log(d, name, stamps=stamps_with(cells),
                                       **swung))
        assert status == 2 and states(res) == ["not scored"] * 4, (name, res)
        assert res["indeterminate"] == [NOT_GIVEN.format(
            where=where, why=why, more=more)], (name, res)
        assert res["window"]["largest_gap_s"] <= 0.002, (name, res)
    # ... while the stamps outside the span do not count: one that is not a
    # number on the last row whose intervals both end by the span's start
    # (0.501 s before the step) and on the first whose intervals both start
    # at or after the window's end (4.001 s after the step), a repeat
    # 6 s before the step and a backward stamp after the window: PASS. On
    # the rows next to them (0.5 s before the step, 4.0 s after it) one
    # interval lies in the span: INDETERMINATE
    status, res = scored(write_log(d, "fb_outside.csv", stamps=stamps_with(
        {-5010: "abc", 40010: "abc", -60000: -1000, 42000: -1500}), **swung))
    assert status == 0 and states(res) == MET, res
    assert res["indeterminate"] == [], res
    near(res["window"]["largest_gap_s"], 0.001)
    for name, su, where, row in (
            ("fb_edge_first.csv", -5000, "9.5010 and 9.5020", "9.5010"),
            ("fb_edge_last.csv", 40000, "14.0000 and 14.0010", "14.0010")):
        status, res = scored(write_log(d, name,
                                       stamps=stamps_with({su: "abc"}),
                                       **swung))
        assert status == 2 and res["indeterminate"] == [NOT_GIVEN.format(
            where=where, why=f"the row at t={row} s has the stamp \"abc\", "
            "not a number", more="")], (name, res)
    # a recorded motion stop keeps its C3 miss with a gap by the stamps
    # (2.0 ms by t, 2.049 ms by them) or an interval they cannot give: MISS
    # on C3, C1, C2 and C4 not scored, the condition named (without the
    # column, the 2.0 ms gap leaves only the run's end)
    ends = ("the window is not fully inside the run: its last row is at "
            "t=10.3010 s, 0.3000 s of the window's 4 s after the step")
    stopped = {"path": urad(STOPPED), "stop": ("speed", 2.083185, 2.0, 3000)}
    for name, kwargs, lacking, tag in (
            ("fb_stop_gap.csv",
             {"drop": {1010}, "stamps": stamps_with({1020: 49})},
             GAP_FB.format(ms="2.049", where="10.1010 and 10.1030"),
             "2.049 ms between the rows at t=10.1010 and 10.1030 s by their "
             "feedback_time stamps"),
            ("fb_stop_repeat.csv", {"stamps": stamps_with({1020: -1000})},
             NOT_GIVEN.format(where="10.1020 and 10.1030", why="the stamps "
                              "69529.121458 and 69529.121458 s do not "
                              "increase", more=""),
             "no feedback_time interval between the rows at t=10.1020 and "
             "10.1030 s")):
        path = write_log(d, name, **kwargs, **stopped)
        status, res = scored(path)
        assert status == 1 and res["verdict"] == "MISS", (name, res)
        assert states(res) == ["not scored", "not scored", "not met",
                               "not scored"], (name, states(res))
        assert res["indeterminate"] == [], res
        assert res["lacking_evidence"] == [ends, lacking], res
        because = ["the run ends 0.3000 s after the step", tag]
        assert all(res["criteria"][k]["not_scored_because"] == because
                   for k in ("C1", "C2", "C4")), res["criteria"]
        r = run(path)
        assert ("limit 2 rad/s)); the other figures lack evidence: C1, C2 "
                f"and C4 not scored ({'; '.join(because)})\n  why not "
                f"scored: {ends}\n  why not scored: {lacking}\n") \
            in r.stdout, r.stdout
    status, res = scored(write_log(d, "t_stop_gap.csv", drop={1010},
                                   **stopped))
    assert status == 1 and res["lacking_evidence"] == [ends], res
    # with and without the column, the stamps regular (on t's grid, or
    # realistic: off it by up to 45 us, t their rounding): the same verdict
    # and figures, the gap line and fields apart (the clean response's
    # pinned text). The realistic stamps put the window's last row 20 us
    # late and the step row 14 us early, so a window timed by the stamps
    # would end before its last row
    assert jitter((U_STEP + 40000) // 10) == 20 and jitter(U_STEP // 10) == -14
    clean = {"others": drifting, "path": on_grid(swing(), 1, tail)}
    plain = scored(write_log(d, "leak_t.csv", **clean))[1]
    gap_fields = ("largest_gap_s", "largest_gap_from_t", "largest_gap_to_t",
                  "gap_source")
    for name, stamps, interval in (("leak_regular.csv", stamps_with(), 1.0),
                                   ("leak_realistic.csv", realistic, 1.037)):
        path = write_log(d, name, stamps=stamps, **clean)
        r = run(path)
        assert r.returncode == 0, (name, r)
        assert r.stdout == PINNED_PASS.format(log=path).replace(
            "before the step 1.0 ms\n",
            f"before the step {interval:.3f} ms (feedback_time)\n"), r.stdout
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
            ("summary_sign.csv", {"summary_amplitude": "-0.174532925"},
             "disagrees with the summary's move_amplitude=-0.174532925"),
            ("summary_size.csv", {"summary_amplitude": "0.174535"},
             "disagrees with the summary's move_amplitude=0.174535"),
            ("header_size.csv", {"header_amplitude": "0.2"},
             "disagrees with the header's amplitude_rad=0.2"),
            ("summary_started.csv", {"summary_started": 0},
             "the summary says move_started=0"),
            ("summary_refused.csv", {"summary_refused": 1},
             "the summary says move_refused=1"),
            ("summary_not_taken.csv", {"summary_refused": 2},
             "the summary says move_refused=2"),
            ("two_changes.csv", {"ref": lambda su: float(A_TEXT) if su < 0
                                 else float(A_TEXT) + STEP if su < 10000
                                 else float(A_TEXT) + STEP + 0.01},
             "pd_q_ref changes 2 times from the engaging row on "
             "(t=10.0010, t=11.0010 s): a step run changes it once"),
            ("hold.csv", {"motion": "hold"}, "motion=hold, not a step run"),
            ("move.csv", {"motion": "move"}, "motion=move, not a step run"),
            ("probe.csv", {"probe": True,
                           "setting": "level=0 kp=0 kd=0 cap_nm=0.5"},
             "a breakaway probe log (level=0)"),
            ("float.csv", {"pd_line": False}, "not an x7_pd log"),
            ("empty.csv", {"rows": False}, "no rows")):
        r = run(write_log(d, name, path=on_grid(swing()), **kwargs))
        assert r.returncode == 3 and word in r.stderr, (name, r)
        assert r.stdout == "", r.stdout
    # x7_pd --rest-on-grid: the stepped reference is 114 counts from the
    # anchor where the header asks 10 degrees (113.78 counts). Measured and
    # scored against the reference in force; the same log without the key,
    # the plain step with the key, and a key that is no grid are refused.
    grid_text = "0.00153398079"
    grid_step = 114 * LSB
    r = run(write_log(d, "grid.csv", path=on_grid(swing()), grid=grid_text,
                      target_step=grid_step), "--json")
    assert r.returncode in (0, 1), (r.returncode, r.stderr)
    res = json.loads(r.stdout)
    assert abs(res["step"]["signed_rad"] - grid_step) <= 1e-6, res["step"]
    assert abs(res["step"]["signed_rad"] - STEP) > 1e-4, res["step"]
    r = run(write_log(d, "grid_neg.csv", sign=-1,
                      path=on_grid(swing(), sign=-1), grid=grid_text,
                      target_step=grid_step), "--json")
    assert r.returncode in (0, 1), (r.returncode, r.stderr)
    assert abs(json.loads(r.stdout)["step"]["signed_rad"] + grid_step) \
        <= 1e-6, r.stdout
    for name, kwargs, word in (
            ("grid_key_removed.csv", {"target_step": grid_step},
             "disagrees with the header's amplitude_rad=0.174532925 (by"),
            ("grid_key_added.csv", {"grid": grid_text},
             "disagrees with the header's amplitude_rad=0.174532925 on the "
             "grid of 0.00153398079 (by"),
            ("grid_zero.csv", {"grid": "0", "target_step": grid_step},
             "ref_grid_rad=0 is not a positive number"),
            ("grid_text.csv", {"grid": "one", "target_step": grid_step},
             "ref_grid_rad=one is not a positive number")):
        r = run(write_log(d, name, path=on_grid(swing()), **kwargs))
        assert r.returncode == 3 and word in r.stderr, (name, r)
        assert r.stdout == "", r.stdout

    r = run()
    assert r.returncode == 3 and "usage" in r.stderr, r
    assert "3 refused" in r.stderr, r.stderr
    r = run("--json")
    assert r.returncode == 3 and "usage" in r.stderr, r

    # A joint without pass figures (x7_pd --joint pan, tilt, twist, forearm
    # or flex): measured as the elbow's step run is, never scored. Exit 4,
    # the verdict NONE naming the joint by its --joint name, C1 to C4 with
    # their values and no figure, C5 as ever, in text and JSON.
    def no_figures(path):
        r = run(path, "--json")
        assert r.returncode == 4, (r.returncode, r.stderr)
        res = json.loads(r.stdout)
        assert res["verdict"] == "NONE" and res["scored"] is False, res
        assert res["did_not_start"] is None, res
        assert res["lacking_evidence"] == [], res
        cr = res["criteria"]
        if cr is not None:
            assert states(res) == ["no figure"] * 4, states(res)
            for k, key in (("C1", "figure"), ("C2", "figure_s"),
                           ("C2", "tail_figure"), ("C3", "figure"),
                           ("C4", "figure_deg")):
                assert cr[k][key] is None and cr[k]["met"] is None, cr[k]
        text = run(path)
        assert text.returncode == 4 and text.stderr == "", text
        for word in ("PASS", "MISS", "INDETERMINATE", "figure:", ": met",
                     "NOT MET", "not applicable", "did not start"):
            assert word not in text.stdout, (word, text.stdout)
        return res, text.stdout

    # the twist (joint 2), the clean swing (the elbow's PASS): read from q2
    # and dqservo2 (the other joints 3 counts off, the gripper swinging)
    path = write_log(d, "twist_swing.csv", joint=2, run_mode="twist-pd",
                     path=on_grid(swing()))
    res, text = no_figures(path)
    assert res["joint"] == 2 and res["indeterminate"] == [], res
    assert res["no_figures"] == (
        "no pass figures are set for the twist (joint 2): C1 to C4's figures "
        "were chosen for the elbow's candidate A and score the elbow's step "
        "runs only; the measures are printed, not scored")
    assert res["criteria"]["C1"]["value"] > 2, res["criteria"]["C1"]
    assert res["beside"]["max_abs_dqservo"]["column"] == "dqservo2"
    assert 3 in [x["joint"] for x in res["beside"]["other_joints"]]
    lines = text.splitlines()
    assert lines[0].startswith(f"{path}: reference-step response of a PD "
                               "step run on joint 2 (twist), level=A kp=8 "), \
        lines[0]
    assert f"verdict: NONE ({res['no_figures']})" in lines, text
    c1 = res["criteria"]["C1"]["value"]
    assert ("  C1 started:   largest move toward the reference within 0.5 s "
            f"of the step {c1} counts (no figure on the twist)") in lines, \
        text
    assert any(x.startswith("  C2 at rest:   settling time ")
               and x.endswith(" (no figure on the twist)") for x in lines), \
        text
    assert any(x.startswith("  C3 speed:     peak 10 ms encoder speed ")
               and x.endswith("; the motion stop did not fire by the "
                              "window's end (no figure on the twist)")
               for x in lines), text
    assert any(x.startswith("  C5 residual:  ")
               and x.endswith("(recorded, no figure)") for x in lines), text

    # the tilt (joint 1), a joint that stays (the elbow's MISS on C1): the
    # measures, no "did not start"
    res, text = no_figures(write_log(
        d, "tilt_stuck.csv", joint=1, run_mode="tilt-pd",
        path=on_grid(lambda su: 0.0, 1,
                     lambda su: toggle(su, 0, 1000, 1))))
    assert res["criteria"]["C1"]["value"] <= 1, res["criteria"]["C1"]
    assert res["indeterminate"] == [], res

    # the pan (joint 0), a step that was not taken (the elbow's
    # INDETERMINATE): the reason listed as what the measures lack, naming
    # the pan
    res, text = no_figures(write_log(
        d, "pan_not_taken.csv", joint=0, run_mode="pan-pd", not_taken=True,
        path=on_grid(lambda su: 0.0, 1, lambda su: 2 if su == -3000 else 0)))
    assert res["criteria"] is None and res["step"] is None, res
    reason = ("the step was not taken: the pan was not at rest on its "
              "anchor when its time came (move_refused=2); the run is a "
              "plain hold (pd_hold.py scores it)")
    assert res["indeterminate"] == [reason], res
    assert f"  the measures lack: {reason}" in text.splitlines(), text
    assert res["not_taken"]["rest"]["largest_counts"] == 2, res

    # x7_pd --lift-only (the "# pd:" line ends with lift_only=1): a tilt
    # step refused at the engagement (move_refused=1) names both reasons,
    # the room or the lift (the log does not say which); the same log
    # without the key keeps the room's words
    path = write_log(d, "tilt_refused.csv", joint=1, run_mode="tilt-pd",
                     refused=True)
    res, text = no_figures(path)
    room = ("the step was refused (move_refused=1: no room to the joint's "
            "limit): pd_q_ref stays at the anchor; the run is a plain hold "
            "(pd_hold.py scores it)")
    assert res["indeterminate"] == [room], res
    lift_path = pathlib.Path(d) / "tilt_refused_lift.csv"
    lift_path.write_text("".join(
        line[:-1] + " lift_only=1\n" if line.startswith("# pd: ") else line
        for line in pathlib.Path(path).read_text().splitlines(True)))
    res, text = no_figures(str(lift_path))
    assert res["criteria"] is None and res["step"] is None, res
    reason = ("the step was refused (move_refused=1: no room to the joint's "
              "limit, or with --lift-only not a lift against gravity): "
              "pd_q_ref stays at the anchor; the run is a plain hold "
              "(pd_hold.py scores it)")
    assert res["indeterminate"] == [reason], res
    assert f"  the measures lack: {reason}" in text.splitlines(), text

    # ... and a tilt step dropped when its time came as not a lift
    # (move_refused=3, x7_pd --lift-only: set, the joint at rest, the
    # reference at the anchor), a "# pd_lift:" line after the summary: not
    # taken, in words that say why (not "not at rest")
    path = write_log(d, "tilt_not_lift.csv", joint=1, run_mode="tilt-pd",
                     not_taken=True, summary_refused=3,
                     move_t0=f"{(MARKER_U + DELAY_U) / 10000:.6f}",
                     summary_amplitude=f"{STEP:.9g}")
    lift_path = pathlib.Path(d) / "tilt_not_lift_lift.csv"
    lift_lines = []
    for line in pathlib.Path(path).read_text().splitlines(True):
        if line.startswith("# pd: "):
            line = line[:-1] + " lift_only=1\n"
        lift_lines.append(line)
        if line.startswith("# pd_summary: "):
            lift_lines.append(
                "# pd_lift: engage_checked=1 engage_q_rad=-0.5 "
                "engage_tau_g_nm=0.25 engage_lift=1 step_checked=1 "
                "step_q_rad=-0.5 step_tau_g_nm=-0.25 step_lift=0 sign=+1\n")
    lift_path.write_text("".join(lift_lines))
    res, text = no_figures(str(lift_path))
    assert res["criteria"] is None and res["step"] is None, res
    reason = ("the step was not taken: with --lift-only it would not have "
              "lifted the arm against gravity when its time came, the tilt "
              "at rest on its anchor (move_refused=3); the run is a plain "
              "hold (pd_hold.py scores it)")
    assert res["indeterminate"] == [reason], res
    assert f"  the measures lack: {reason}" in text.splitlines(), text
    assert "not at rest" not in text, text

    # the forearm (joint 4, kp=5 cap 0.5), the motion stop inside the window
    # (the elbow's MISS on C3): the stop in C3's line, the run's end listed
    # as what the measures lack
    path = write_log(d, "forearm_stop.csv", joint=4, run_mode="forearm-pd",
                     setting="level=A kp=5 kd=0.25 cap_nm=0.5",
                     path=urad([(0, 0), (20, 0), (220, 300000)]),
                     stop=("speed", 2.083185, 2.0, 600))
    res, text = no_figures(path)
    assert res["criteria"]["C3"]["motion_stop"] == {
        "kind": "speed", "joint": 4, "value": 2.083185, "limit": 2.0,
        "t": 10.061, "after_step_s": 0.06}, res["criteria"]["C3"]
    assert res["indeterminate"] == [
        "the window is not fully inside the run: its last row is at "
        "t=10.0610 s, 0.0600 s of the window's 4 s after the step"], res
    assert any(x.startswith("  C3 speed:     ") and x.endswith(
        "; the motion stop fired at t=10.0610 s, 0.0600 s after the step "
        "(speed, joint 4, value 2.0832 rad/s, limit 2 rad/s) (no figure on "
        "the forearm)") for x in text.splitlines()), text

    # x7_pd --gains (the "# pd:" line ends with gains=own): the joint ran
    # with its own gains, so no joint is scored, the elbow included. The
    # elbow's clean swing (the PASS above) is NONE, exit 4, the reason
    # naming the run's own gains, the first line ending with gains=own and
    # each criterion "no figure with its own gains"; so is the pan's, and
    # an elbow step on the grid with both keys (gains=own after
    # ref_grid_rad). A gains key with another value is refused.
    own_setting = "level=A kp=12 kd=0.3 cap_nm=1.5"
    for name, joint, joint_word, kwargs in (
            ("own_elbow.csv", 3, "elbow", {}),
            ("own_pan.csv", 0, "pan", {"run_mode": "pan-pd"}),
            ("own_grid.csv", 3, "elbow", {"grid": grid_text,
                                          "target_step": grid_step})):
        path = write_log(d, name, joint=joint, path=on_grid(swing()),
                         setting=own_setting, gains="own", **kwargs)
        res, text = no_figures(path)
        assert res["joint"] == joint and res["own_gains"] is True, (name, res)
        assert res["indeterminate"] == [], (name, res)
        assert res["no_figures"] == (
            "no pass figures are set for a run with its own gains (x7_pd "
            f"--gains, gains=own) on the {joint_word} (joint {joint}): C1 to "
            "C4's figures were chosen for candidate A's gains on the elbow "
            "and score its step runs only; the measures are printed, not "
            "scored"), (name, res["no_figures"])
        assert res["setting"]["kp"] == 12 and res["setting"]["kd"] == 0.3 \
            and res["setting"]["cap_nm"] == 1.5, (name, res["setting"])
        lines = text.splitlines()
        assert lines[0].startswith(
            f"{path}: reference-step response of a PD step run on joint "
            f"{joint} ({joint_word}), level=A kp=12 kd=0.3 cap_nm=1.5 "), \
            (name, lines[0])
        assert lines[0].endswith(" gains=own"), (name, lines[0])
        assert f"verdict: NONE ({res['no_figures']})" in lines, (name, text)
        for label in ("C1 started:", "C2 at rest:", "C3 speed:",
                      "C4 overshoot:"):
            assert any(x.startswith(f"  {label}") and x.endswith(
                " (no figure with its own gains)") for x in lines), \
                (name, label, text)
        assert "no figure on the" not in text, (name, text)
    # the step on the grid is still measured against the reference in force
    r = run(write_log(d, "own_grid_json.csv", path=on_grid(swing()),
                      setting=own_setting, gains="own", grid=grid_text,
                      target_step=grid_step), "--json")
    assert r.returncode == 4, (r.returncode, r.stderr)
    assert abs(json.loads(r.stdout)["step"]["signed_rad"] - grid_step) \
        <= 1e-6, r.stdout
    # the same elbow log without the key is scored (PASS), own_gains false
    status, res = scored(write_log(d, "own_removed.csv", path=on_grid(swing()),
                                   setting=own_setting))
    assert status == 0 and res["verdict"] == "PASS", res
    assert res["own_gains"] is False, res
    # a gains key with another value: refused, nothing scored
    for name, value in (("gains_other.csv", "mine"), ("gains_a.csv", "A")):
        r = run(write_log(d, name, path=on_grid(swing()), gains=value))
        assert r.returncode == 3 and r.stdout == "", (name, r)
        assert f"gains={value} is not gains=own" in r.stderr, (name, r.stderr)

print("pd step regressions OK")
