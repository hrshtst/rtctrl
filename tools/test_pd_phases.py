#!/usr/bin/env python3
"""Regressions for pd_phases.py, run under ctest.

A synthetic x7_pd log with a known history: joint 4 is carried 30 degrees
during the supported phase, swings 5 degrees out and back while released
(peak 5, final 0: the case a final-drift figure misses), and steps
3 degrees during the move and stays; the PD joint follows a 0.3 rad
out-and-back reference with a known error. Checked: the phase boundaries
from the marker and the summary's move_t0, peak against final, the PD
joint's largest error and the limiter counts per phase, a hold log (two
phases), a log without a marker (one phase), the signed amplitude taken
from the summary when it is there, the JSON output, an elbow log whose
motion stop ended the run (its line and JSON key, absent when the summary
says stopped=0), x7_pd --breakaway logs of the newest form (one direction
and both in one launch: the probe's columns with probe_leg, a second
summary line) read as the hold log of the same rows, and the refusals (no
rows, not an x7_pd log, wrong arguments). A step run (motion=step, the
reference stepping 10 degrees after 11 s and staying): three phases,
released ending on the row before the step row and step from it to the
end, the PD joint's 10 degree error at the step row in the step phase,
the limits counted in released; a refused step and a step that was not
taken (move_refused=2, or 3 with lift_only=1 and a "# pd_lift:" line):
the phases of a hold. A track run (motion=track):
the phases from pd_track_state (waiting, home, rest, motion, after; held
after NOT ARRIVED or TRACK LOST), each its states' rows only, the elbow's
error and the bounds counted per phase, a joint's swing during the motion
as a peak; a refused track (set=0) the phases of a hold; a track log
without its pd_track_state column or its track_summary line refused.
Another joint's track log (the twist, joint 2, with the elbow's motion on
q2): the same phases, errors and limits, its columns read, the first line
naming it by number and --joint name ("joint 2 (twist)"; the elbow's by
number only); a refused track of the pan and of the flex named alike. Logs
of x7_pd --gains (gains=own, the run's own gains, friction level and effort
limit): the twist's track and a refused track of the pan read as the
table's logs, every phase and figure the same.
"""

import json
import math
import pathlib
import subprocess
import sys
import tempfile

TOOL = "tools/pd_phases.py"
DT = 0.01
LEG = 15.0 / 8.0 * 0.3 / 0.5  # 1.125 s
STEP = 0.174532925  # a step run's amplitude_rad

COLUMNS = (["t", "released"]
           + [f"{n}{j}" for j in range(8) for n in ("q", "clamped", "gated")]
           + ["pd_q_ref", "pd_dq_ref", "pd_v", "pd_tau", "pd_clamped"])


def blend(u):
    return u * u * u * (10.0 + u * (-15.0 + 6.0 * u))


def write_log(d, name, *, marker: float | None = 3.0,
              move_t0: float | None = 5.0, t_end=10.0,
              summary_amplitude=None, pd_line=True, rows=True,
              elbow=False, motion_stop=None, probe_legs=None,
              step_t: float | None = None, refused=False, not_taken=False):
    """probe_legs 1 or 2: an x7_pd --breakaway log of the newest form (the
    probe's five columns, probe_leg last, and its summary lines between the
    PD's and the motion stop's: two with probe_legs 2). step_t: a step run
    (pass move_t0=None) whose reference steps by STEP on the first row
    after step_t, the PD joint following it in 0.5 s to 0.005 rad short;
    refused: a step run whose step was refused (no step_t); not_taken: one
    whose step was not taken (move_refused=2, no step_t)."""
    refused_code = 2 if not_taken else int(refused)
    refused = refused or not_taken
    mode = "elbow-breakaway" if probe_legs else (
        f"{'elbow' if elbow else 'wrist'}-pd")
    lines = [f"# run_mode: {mode}"]
    stepping = step_t is not None or refused
    if pd_line and stepping:
        lines.append(f"# pd: joint={3 if elbow else 6} level=1 kp=1.2 "
                     "kd=0.1 cap_nm=0.5 vel_tau_s=0.003 ramp_s=0.5 "
                     f"motion=step amplitude_rad={STEP} "
                     "peak_speed_rad_s=0.5 move_delay_s=8")
    elif pd_line:
        lines.append(f"# pd: joint={3 if elbow else 6} level=1 kp=1.2 "
                     "kd=0.1 cap_nm=0.5 "
                     "vel_tau_s=0.003 ramp_s=0.5 motion="
                     f"{'move' if move_t0 is not None else 'hold'} "
                     f"amplitude_rad={0.3 if move_t0 is not None else 0} "
                     "peak_speed_rad_s=0.5 move_delay_s=2")
    if probe_legs:
        lines.append(f"# probe: joint=3 sign=+1 ceiling_nm=0.1 "
                     f"legs={probe_legs}")
    probe_columns = ["probe_gravity", "probe_bias", "probe_level",
                     "probe_state", "probe_leg"] if probe_legs else []
    lines.append(",".join(list(COLUMNS) + probe_columns))
    n = int(round(t_end / DT)) + 1
    for i in range(n if rows else 0):
        t = i * DT
        released = int(marker is not None and t >= marker - 1e-9)
        q = [0.0] * 8
        # joint 4: carried 30 deg in the supported phase...
        q[4] = math.radians(30.0) * min(1.0, t / 2.0)
        # ...swings 5 deg out and back between 3.5 and 4.5 s...
        if 3.5 <= t <= 4.5:
            q[4] += math.radians(5.0) * math.sin(math.pi * (t - 3.5))
        # ...and steps 3 deg at 5.5 s and stays
        if t >= 5.5:
            q[4] += math.radians(3.0)
        q_ref = 0.0
        if move_t0 is not None and marker is not None:
            s = t - move_t0
            if 0.0 < s < LEG:
                q_ref = 0.3 * blend(s / LEG)
            elif LEG <= s < 2.0 * LEG:
                q_ref = 0.3 * (1.0 - blend((s - LEG) / LEG))
        # the PD joint lags its reference by 0.02 rad while it moves, and
        # rests 0.005 rad short afterwards
        moving = move_t0 is not None and move_t0 < t < move_t0 + 2.0 * LEG
        after = move_t0 is not None and t >= move_t0 + 2.0 * LEG
        q[6] = q_ref - (0.02 if moving else 0.005 if after else 0.0)
        if step_t is not None and t > step_t + 1e-9:
            q_ref = float(f"{STEP:.6f}")
            q[6] = (STEP - 0.005) * min(1.0, (t - step_t - DT) / 0.5)
        cells = [f"{t:.4f}", str(released)]
        for j in range(8):
            clamped = int(j == 6 and 6.0 <= t < 6.05)   # 5 rows, in the move
            gated = int(j == 6 and 9.0 <= t < 9.02)     # 2 rows, recovery
            cells += [f"{q[j]:.6f}", str(clamped), str(gated)]
        pd_clamped = int(4.0 <= t < 4.03)               # 3 rows, released
        cells += [f"{q_ref:.6f}", "0.000000", "0.000000", "0.0000",
                  str(pd_clamped)]
        if probe_legs:
            # leg 2 reported from 6 s on in a two-direction log
            leg = 0 if not released else (
                2 if probe_legs == 2 and t >= 6.0 else 1)
            cells += ["-0.012334", "0.000000", "0", "1" if leg else "0",
                      str(leg)]
        lines.append(",".join(cells))
    started = int(move_t0 is not None and marker is not None)
    summary = (f"# pd_summary: clamped_updates=3 move_started={started} "
               f"move_t0={move_t0 if started else -1}")
    if summary_amplitude is not None:
        summary += f" move_amplitude={summary_amplitude}"
    if stepping:
        summary = (f"# pd_summary: clamped_updates=3 move_started="
                   f"{int(not refused)} move_t0="
                   f"{-1 if refused else f'{step_t:.6f}'} engaged=1 "
                   f"engage_t=3.010000 move_amplitude="
                   f"{0 if refused else STEP} move_refused={refused_code}")
    lines.append(summary)
    if probe_legs:
        lines.append("# probe_summary: state=ceiling sign=+1 t_start=3.01")
        if probe_legs == 2:
            lines.append("# probe_summary2: state=ceiling sign=-1 "
                         "t_start=6.0 excursion_rad=0.000000 gate_joint=-1 "
                         "gate_diff=0.000000")
    if motion_stop is not None:
        lines.append(f"# motion_stop_summary: {motion_stop} armed=1 "
                     "max_displacement_rad=0,0,0,0,0,0,0 "
                     "max_speed_rad_s=0,0,0,0,0,0,0")
    path = pathlib.Path(d) / name
    path.write_text("\n".join(lines) + "\n")
    return str(path)


JOINT_NAMES = ("pan", "tilt", "twist", "elbow", "forearm", "flex", "wrist")


def write_track_log(d, name, *, states, t_end=12.0, set_=1,
                    state_column=True, track_summary=True, joint=3,
                    setting="kp=8 kd=0.25 cap_nm=1", gains=None,
                    track_figures=""):
    """An x7_pd --track log (elbow, level=A, motion=track): the marker at
    3 s, the engaging row 3.01 s; states: [(from t, pd_track_state)], the
    state of every row from that t on (0 before the first). The elbow (q3)
    trails its reference by 0.01 rad in states 2 and 4 and rests on it
    elsewhere; joint 4 swings 2 degrees out and back between 8 and 9 s;
    pd_clamped on 4 rows from 6.2 s, pd_effort_clamped on 3 from 8.5 s.
    joint: the PD joint instead of the elbow (its run mode and "# pd:"
    line, the elbow's motion on its column, q3 then 0; not joint 4).
    setting: the "# pd:" line's kp, kd and cap_nm; gains: the text of a
    gains key ending that line (x7_pd --gains: own); track_figures: keys
    added to the "# track:" line (its friction level and effort limit)."""
    assert joint != 4, joint
    lines = [f"# run_mode: {JOINT_NAMES[joint]}-pd",
             f"# pd: joint={joint} level=A {setting} "
             "vel_tau_s=0.003 "
             "vel_hyst_rad=0 vel_res_tau_s=0 ramp_s=0.5 motion=track "
             "amplitude_rad=0.1 peak_speed_rad_s=0.2 move_delay_s=3 "
             "anchor=release" + ("" if gains is None else f" gains={gains}"),
             "# track: first_rad=-1.5 last_rad=-1.5 min_rad=-1.5 "
             "max_rad=-1.4" + track_figures]
    columns = list(COLUMNS) + ["pd_effort_clamped"] + (
        ["pd_track_state"] if state_column else [])
    lines.append(",".join(columns))
    for i in range(int(round(t_end / DT)) + 1):
        t = i * DT
        state = 0
        for t_from, s in states:
            if t >= t_from - 1e-9:
                state = s
        q = [0.0] * 8
        q_ref = -1.5
        q[joint] = q_ref - (0.01 if state in (2, 4) else 0.0)
        if 8.0 <= t <= 9.0:
            q[4] = math.radians(2.0) * math.sin(math.pi * (t - 8.0))
        cells = [f"{t:.4f}", str(int(t >= 3.0 - 1e-9))]
        for j in range(8):
            cells += [f"{q[j]:.6f}", "0", "0"]
        cells += [f"{q_ref:.6f}", "0.000000", "0.000000", "0.0000",
                  str(int(6.2 - 1e-9 <= t < 6.24 - 1e-9)),
                  str(int(8.5 - 1e-9 <= t < 8.53 - 1e-9))]
        if state_column:
            cells.append(str(state))
        lines.append(",".join(cells))
    lines.append("# pd_summary: clamped_updates=4 move_started=0 move_t0=-1 "
                 "engaged=1 engage_t=3.010000 move_amplitude=0 "
                 "move_refused=0")
    if track_summary:
        lines.append(f"# track_summary: set={set_} "
                     f"refused={0 if set_ else 2} state={states[-1][1]}")
    path = pathlib.Path(d) / name
    path.write_text("\n".join(lines) + "\n")
    return str(path)


def run(*args):
    return subprocess.run([sys.executable, TOOL, *args], capture_output=True,
                          text=True)


def phases(path):
    r = run(path, "--json")
    assert r.returncode == 0, r.stderr
    return {p["phase"]: p for p in json.loads(r.stdout)["phases"]}


def near(a, b, tol=0.02):
    assert abs(a - b) <= tol, (a, b)


with tempfile.TemporaryDirectory() as d:
    ph = phases(write_log(d, "move.csv"))
    assert list(ph) == ["supported", "released", "move", "recovery"]
    near(ph["supported"]["t_start"], 0.0)
    near(ph["supported"]["t_end"], 3.0)
    near(ph["released"]["t_end"], 5.0)
    near(ph["move"]["t_end"], 5.0 + 2.0 * LEG)
    near(ph["recovery"]["t_end"], 10.0)
    j4 = {name: p["joints"][4] for name, p in ph.items()}
    # carried 30 deg while supported: peak and final agree
    near(j4["supported"]["peak_deg"], 30.0)
    near(j4["supported"]["final_deg"], 30.0)
    # swung 5 deg out and back while released: only the peak shows it
    near(j4["released"]["peak_deg"], 5.0)
    near(j4["released"]["final_deg"], 0.0)
    # stepped 3 deg in the move and stayed
    near(j4["move"]["peak_deg"], 3.0)
    near(j4["move"]["final_deg"], 3.0)
    near(j4["recovery"]["peak_deg"], 0.0)
    # every other floating joint stayed put
    for name, p in ph.items():
        for j in (0, 1, 2, 3, 5, 7):
            near(p["joints"][j]["peak_deg"], 0.0)
    # the PD joint: out by 0.3 rad less its 0.02 rad lag, back to 0.005 short
    near(ph["move"]["joints"][6]["peak_deg"], math.degrees(0.28), 0.1)
    near(ph["move"]["pd_max_error_deg"], math.degrees(0.02))
    near(ph["recovery"]["pd_max_error_deg"], math.degrees(0.005))
    near(ph["supported"]["pd_max_error_deg"], 0.0)
    # the three limits are counted apart, each in its own phase
    assert [ph[n]["pd_cap_rows"] for n in ph] == [0, 3, 0, 0]
    assert [ph[n]["limiter_clamped_rows"] for n in ph] == [0, 0, 5, 0]
    assert [ph[n]["limiter_gated_rows"] for n in ph] == [0, 0, 0, 2]

    # the text form names the phases and says what it cannot know
    r = run(write_log(d, "move_text.csv"))
    assert r.returncode == 0, r.stderr
    for word in ("supported", "released", "move", "recovery",
                 "contact is not recorded"):
        assert word in r.stdout, word

    # a hold: two phases, the swing still shows as a peak
    ph = phases(write_log(d, "hold.csv", move_t0=None))
    assert list(ph) == ["supported", "released"]
    near(ph["released"]["joints"][4]["peak_deg"], 5.0)
    near(ph["released"]["joints"][4]["final_deg"], 3.0)

    # no release marker: the whole run is the supported phase
    ph = phases(write_log(d, "no_marker.csv", marker=None, t_end=8.0))
    assert list(ph) == ["supported"]
    near(ph["supported"]["t_end"], 8.0)

    # a signed amplitude in the summary (logs anchored at release) sets
    # the move's length as the header's does
    ph = phases(write_log(d, "signed.csv", summary_amplitude=-0.3))
    near(ph["move"]["t_end"], 5.0 + 2.0 * LEG)

    # an elbow log (run_mode elbow-pd, joint 3) whose motion stop ended the
    # run: the PD joint is the header's, and one more line (and JSON key)
    # says what stopped it; a log whose summary says stopped=0 has neither
    stopped = ("stopped=1 kind=displacement joint=4 value=0.524621 "
               "limit=0.523599 t=9.5000")
    path = write_log(d, "elbow_stop.csv", move_t0=None, elbow=True,
                     motion_stop=stopped)
    r = run(path, "--json")
    assert r.returncode == 0, r.stderr
    result = json.loads(r.stdout)
    assert result["pd_joint"] == 3, result["pd_joint"]
    assert result["motion_stop"] == {"kind": "displacement", "joint": 4,
                                     "value": 0.524621, "limit": 0.523599,
                                     "t": 9.5}, result["motion_stop"]
    r = run(path)
    assert r.returncode == 0, r.stderr
    assert ("MOTION STOP ended the run at t=9.50 s: joint 4 moved 30.1 deg "
            "from the release posture (limit 30 deg)") in r.stdout, r.stdout
    clean = write_log(d, "clean_stop.csv", motion_stop=(
        "stopped=0 kind=none joint=-1 value=0.000000 limit=0.000000 t=-1"))
    r = run(clean, "--json")
    assert r.returncode == 0 and "motion_stop" not in json.loads(r.stdout)
    assert "MOTION STOP" not in run(clean).stdout

    # x7_pd --breakaway logs of the newest form, one direction and both in
    # one launch (the probe's columns with probe_leg, one or two summary
    # lines): the phases of the same rows, the PD joint the header's
    hold = phases(write_log(d, "hold_elbow.csv", move_t0=None, elbow=True))
    for legs in (1, 2):
        path = write_log(d, f"probe_legs{legs}.csv", move_t0=None,
                         elbow=True, probe_legs=legs, motion_stop=(
                             "stopped=0 kind=none joint=-1 value=0.000000 "
                             "limit=0.000000 t=-1"))
        assert phases(path) == hold, legs
        r = run(path)
        assert r.returncode == 0 and "PD on joint 3" in r.stdout, r

    # a step run: supported, released to the row before the step row,
    # step from it to the end; the joints' history in the released phase
    # as in the hold, the PD joint 10 degrees from its new reference on
    # the step row
    path = write_log(d, "step.csv", move_t0=None, step_t=11.0, t_end=14.0)
    ph = phases(path)
    assert list(ph) == ["supported", "released", "step"], list(ph)
    near(ph["supported"]["t_end"], 3.0)
    near(ph["released"]["t_start"], 3.0)
    near(ph["released"]["t_end"], 11.0)
    near(ph["step"]["t_start"], 11.01)
    near(ph["step"]["t_end"], 14.0)
    near(ph["released"]["joints"][4]["peak_deg"], 5.0)
    near(ph["released"]["joints"][4]["final_deg"], 3.0)
    near(ph["step"]["joints"][4]["peak_deg"], 0.0)
    near(ph["step"]["joints"][6]["peak_deg"], math.degrees(STEP - 0.005))
    near(ph["step"]["joints"][6]["final_deg"], math.degrees(STEP - 0.005))
    near(ph["released"]["joints"][6]["peak_deg"], 0.0)
    near(ph["step"]["pd_max_error_deg"], 10.0)
    near(ph["released"]["pd_max_error_deg"], 0.0)
    assert [ph[n]["pd_cap_rows"] for n in ph] == [0, 3, 0]
    assert [ph[n]["limiter_clamped_rows"] for n in ph] == [0, 5, 0]
    assert [ph[n]["limiter_gated_rows"] for n in ph] == [0, 2, 0]
    r = run(path)
    assert r.returncode == 0, r.stderr
    assert "  step       PD joint: largest |q - q_ref| 10.00 deg" in r.stdout
    assert "  step        11.01.. 14.00  " in r.stdout, r.stdout

    # a refused step: the phases of a hold
    ph = phases(write_log(d, "step_refused.csv", move_t0=None, refused=True,
                          t_end=14.0))
    assert list(ph) == ["supported", "released"], list(ph)
    near(ph["released"]["t_end"], 14.0)
    near(ph["released"]["pd_max_error_deg"], 0.0)
    # a step that was not taken (move_refused=2): the phases of a hold,
    # the same as the refused step's rows give
    path = write_log(d, "step_not_taken.csv", move_t0=None, not_taken=True,
                     t_end=14.0)
    assert "move_refused=2" in pathlib.Path(path).read_text()
    assert phases(path) == ph, phases(path)
    r = run(path)
    assert r.returncode == 0, r.stderr
    assert "\n  released     3.00.. 14.00  " in r.stdout, r.stdout
    assert "\n  step " not in r.stdout, r.stdout
    # x7_pd --lift-only, a step not taken as not a lift (move_refused=3,
    # lift_only=1, a "# pd_lift:" line after the summary): the same phases
    lines = []
    for line in pathlib.Path(path).read_text().splitlines(True):
        if line.startswith("# pd: "):
            line = line[:-1] + " lift_only=1\n"
        line = line.replace(" move_refused=2", " move_refused=3")
        lines.append(line)
        if line.startswith("# pd_summary: "):
            lines.append("# pd_lift: engage_checked=1 engage_q_rad=-0.5 "
                         "engage_tau_g_nm=0.25 engage_lift=1 step_checked=1 "
                         "step_q_rad=-0.5 step_tau_g_nm=-0.25 step_lift=0 "
                         "sign=+1\n")
    lift = pathlib.Path(d) / "step_not_lift.csv"
    lift.write_text("".join(lines))
    assert "move_refused=3" in lift.read_text()
    assert "# pd_lift: " in lift.read_text()
    assert phases(str(lift)) == ph, phases(str(lift))
    r = run(str(lift))
    assert r.returncode == 0, r.stderr
    assert "\n  released     3.00.. 14.00  " in r.stdout, r.stdout
    assert "\n  step " not in r.stdout, r.stdout

    # a completed track: its phases from pd_track_state, each its own
    # states' rows (waiting: the marker's row through the pending rows)
    full = [(3.01, 1), (6.01, 2), (6.5, 3), (7.5, 4), (10.0, 5)]
    ph = phases(write_track_log(d, "track.csv", states=full))
    assert list(ph) == ["supported", "waiting", "home", "rest", "motion",
                        "after"], list(ph)
    bounds = {n: (round(p["t_start"], 2), round(p["t_end"], 2))
              for n, p in ph.items()}
    assert bounds == {"supported": (0.0, 3.0), "waiting": (3.0, 6.0),
                      "home": (6.01, 6.49), "rest": (6.5, 7.49),
                      "motion": (7.5, 9.99), "after": (10.0, 12.0)}, bounds
    # the elbow 0.01 rad behind in the home move and the motion only
    for name, err in (("waiting", 0.0), ("home", 0.01), ("rest", 0.0),
                      ("motion", 0.01), ("after", 0.0)):
        near(ph[name]["pd_max_error_deg"], math.degrees(err), 1e-6)
    # joint 4's swing out and back during the motion: a peak, no final
    near(ph["motion"]["joints"][4]["peak_deg"], 2.0, 1e-3)
    near(ph["motion"]["joints"][4]["final_deg"], 0.0, 1e-6)
    near(ph["rest"]["joints"][4]["peak_deg"], 0.0, 1e-9)
    assert [ph[n]["pd_cap_rows"] for n in ph] == [0, 0, 4, 0, 0, 0]
    r = run(write_track_log(d, "track_text.csv", states=full))
    assert r.returncode == 0, r.stderr
    assert "\n  motion       7.50..  9.99  " in r.stdout, r.stdout
    assert "\n  after       10.00.. 12.00  " in r.stdout, r.stdout

    # NOT ARRIVED (6) after the rest, and TRACK LOST (7) in the home move:
    # the held phase to the end
    ph = phases(write_track_log(d, "track_far.csv", states=[
        (3.01, 1), (6.01, 2), (6.5, 3), (7.5, 6)]))
    assert list(ph) == ["supported", "waiting", "home", "rest", "held"]
    assert (round(ph["held"]["t_start"], 2), round(ph["held"]["t_end"], 2)) \
        == (7.5, 12.0)
    near(ph["held"]["pd_max_error_deg"], 0.0, 1e-9)
    ph = phases(write_track_log(d, "track_lost.csv", states=[
        (3.01, 1), (6.01, 2), (6.3, 7)]))
    assert list(ph) == ["supported", "waiting", "home", "held"], list(ph)
    assert round(ph["home"]["t_end"], 2) == 6.29
    # the run ended during the motion: no after phase
    ph = phases(write_track_log(d, "track_short.csv", states=full,
                                t_end=9.0))
    assert list(ph)[-1] == "motion" and round(ph["motion"]["t_end"], 2) \
        == 9.0, list(ph)
    # a track refused (set=0): every row in state 0, the phases of a hold
    ph = phases(write_track_log(d, "track_refused.csv", states=[(0.0, 0)],
                                set_=0, t_end=6.0))
    assert list(ph) == ["supported", "released"], list(ph)
    near(ph["released"]["t_end"], 6.0)
    # a track log without pd_track_state or its summary: refused
    for kwargs in ({"state_column": False}, {"track_summary": False}):
        r = run(write_track_log(d, "track_bad.csv", states=full, **kwargs))
        assert r.returncode != 0 and "a track log (motion=track) without" \
            in r.stderr, (kwargs, r.stderr)

    # another joint's track (the twist, joint 2, with the elbow's motion on
    # q2 and q3 still): the same phases and errors, read from q2; the
    # first line names the joint by number and --joint name (the elbow's
    # by number only)
    path = write_track_log(d, "track_twist.csv", states=full, joint=2)
    r = run(path, "--json")
    assert r.returncode == 0, r.stderr
    result = json.loads(r.stdout)
    assert result["pd_joint"] == 2, result["pd_joint"]
    tw = {p["phase"]: p for p in result["phases"]}
    elbow_ph = phases(write_track_log(d, "track_elbow.csv", states=full))
    assert list(tw) == list(elbow_ph), list(tw)
    for name, p in tw.items():
        e = elbow_ph[name]
        for key in ("t_start", "t_end", "pd_max_error_deg", "pd_cap_rows"):
            assert p[key] == e[key], (name, key, p[key], e[key])
        figures = [{k: v for k, v in x.items() if k != "joint"}
                   for x in p["joints"]]
        e_figures = [{k: v for k, v in x.items() if k != "joint"}
                     for x in e["joints"]]
        e_figures[2], e_figures[3] = e_figures[3], e_figures[2]
        assert figures == e_figures, (name, p["joints"], e["joints"])
    first = run(path).stdout.splitlines()[0]
    assert first == (f"{path}: PD on joint 2 (twist); peak / final "
                     "displacement per phase [deg]"), first
    first = run(str(pathlib.Path(d) / "track_elbow.csv")).stdout \
        .splitlines()[0]
    assert first.endswith(": PD on joint 3; peak / final displacement per "
                          "phase [deg]"), first
    # ... and a hold of the pan (joint 0) and of the flex (joint 5) alike
    for j in (0, 5):
        path = write_track_log(d, f"hold_{j}.csv", states=[(0.0, 0)],
                               set_=0, t_end=6.0, joint=j)
        first = run(path).stdout.splitlines()[0]
        assert first == (f"{path}: PD on joint {j} ({JOINT_NAMES[j]}); peak "
                         "/ final displacement per phase [deg]"), first

    # x7_pd --gains (gains=own ending the "# pd:" line, the run's own
    # friction level and effort limit on the "# track:" line): the twist's
    # track read as the table's log, every phase and figure the same, and a
    # refused track of the pan (the phases of a hold) with its own kd alike
    table = write_track_log(d, "track_twist_table.csv", states=full, joint=2,
                            track_figures=" ff_friction_nm=0.1 "
                            "effort_limit_nm=1.5")
    own = write_track_log(d, "track_twist_own.csv", states=full, joint=2,
                          setting="kp=16 kd=0.25 cap_nm=2", gains="own",
                          track_figures=" ff_friction_nm=0.4 "
                          "effort_limit_nm=3")
    assert phases(own) == phases(table), (phases(own), phases(table))
    assert run(own).stdout.replace(own, table) == run(table).stdout
    table = write_track_log(d, "hold_pan_table.csv", states=[(0.0, 0)],
                            set_=0, t_end=6.0, joint=0)
    own = write_track_log(d, "hold_pan_own.csv", states=[(0.0, 0)], set_=0,
                          t_end=6.0, joint=0,
                          setting="kp=8 kd=0.125 cap_nm=1", gains="own")
    assert phases(own) == phases(table), (phases(own), phases(table))
    assert run(own).stdout.replace(own, table) == run(table).stdout

    # refusals
    r = run(write_log(d, "empty.csv", rows=False))
    assert r.returncode != 0 and "no rows" in r.stderr, r.stderr
    r = run(write_log(d, "float.csv", pd_line=False))
    assert r.returncode != 0 and "not an x7_pd log" in r.stderr, r.stderr
    r = run()
    assert r.returncode == 2 and "usage" in r.stderr, r.stderr

print("pd phases regressions OK")
