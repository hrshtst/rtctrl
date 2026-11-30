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
says stopped=0), and the refusals (no rows, not an x7_pd log, wrong
arguments).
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

COLUMNS = (["t", "released"]
           + [f"{n}{j}" for j in range(8) for n in ("q", "clamped", "gated")]
           + ["pd_q_ref", "pd_dq_ref", "pd_v", "pd_tau", "pd_clamped"])


def blend(u):
    return u * u * u * (10.0 + u * (-15.0 + 6.0 * u))


def write_log(d, name, *, marker: float | None = 3.0,
              move_t0: float | None = 5.0, t_end=10.0,
              summary_amplitude=None, pd_line=True, rows=True,
              elbow=False, motion_stop=None):
    lines = [f"# run_mode: {'elbow' if elbow else 'wrist'}-pd"]
    if pd_line:
        lines.append(f"# pd: joint={3 if elbow else 6} level=1 kp=1.2 "
                     "kd=0.1 cap_nm=0.5 "
                     "vel_tau_s=0.003 ramp_s=0.5 motion="
                     f"{'move' if move_t0 is not None else 'hold'} "
                     f"amplitude_rad={0.3 if move_t0 is not None else 0} "
                     "peak_speed_rad_s=0.5 move_delay_s=2")
    lines.append(",".join(COLUMNS))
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
        cells = [f"{t:.4f}", str(released)]
        for j in range(8):
            clamped = int(j == 6 and 6.0 <= t < 6.05)   # 5 rows, in the move
            gated = int(j == 6 and 9.0 <= t < 9.02)     # 2 rows, recovery
            cells += [f"{q[j]:.6f}", str(clamped), str(gated)]
        pd_clamped = int(4.0 <= t < 4.03)               # 3 rows, released
        cells += [f"{q_ref:.6f}", "0.000000", "0.000000", "0.0000",
                  str(pd_clamped)]
        lines.append(",".join(cells))
    started = int(move_t0 is not None and marker is not None)
    summary = (f"# pd_summary: clamped_updates=3 move_started={started} "
               f"move_t0={move_t0 if started else -1}")
    if summary_amplitude is not None:
        summary += f" move_amplitude={summary_amplitude}"
    lines.append(summary)
    if motion_stop is not None:
        lines.append(f"# motion_stop_summary: {motion_stop} armed=1 "
                     "max_displacement_rad=0,0,0,0,0,0,0 "
                     "max_speed_rad_s=0,0,0,0,0,0,0")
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

    # refusals
    r = run(write_log(d, "empty.csv", rows=False))
    assert r.returncode != 0 and "no rows" in r.stderr, r.stderr
    r = run(write_log(d, "float.csv", pd_line=False))
    assert r.returncode != 0 and "not an x7_pd log" in r.stderr, r.stderr
    r = run()
    assert r.returncode == 2 and "usage" in r.stderr, r.stderr

print("pd phases regressions OK")
