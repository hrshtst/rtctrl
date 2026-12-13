#!/usr/bin/env python3
"""The check between two powered runs of sitting 19 (every arm joint under
the PD), with ONE decision. It came from sittings 19 and 20's between-run
check.

usage: pd_between.py [--emulator] LOG.csv CONSOLE.txt [MOTION.zvs]

MOTION.zvs is the motion file of a track run (the dwell's or the taught
motion): the checker replays it against every joint's logged references.
A hold has none.

The tools run as "uv run --project tools" from the repository root (the
directory above this file's): uv must be on PATH.

Reads the log, the console text and the motion file only. Runs, in this
order, and prints each tool's output and exit status:

  check_float_log.py --pd [--track-motion MOTION]   the log's integrity
  pd_osc.py                 the flags, every arm joint
  pd_phases.py              the seven arm joints by phase
  pd_track.py               a track's plain report (not for a hold)

then a table of every joint's figures of a track (from pd_track.py
--json: nothing in it decides), every joint's signed final error and the
loop's timing, and one last line, the only one that answers whether the
next run may follow:

  DECISION: NEXT RUN ALLOWED
  DECISION: PAUSE FOR REVIEW (every reason)

NEXT RUN ALLOWED needs all of (RUNSHEET-ALLJOINT.md, fixed before the
sitting):

  the mode    the log is x7_pd --joint all's (run_mode arm-pd).
  integrity   check_float_log.py --pd exits 0 (a track's with its motion
              file: without it, or with another file, it does not).
  flags       a hold: pd_osc.py exits 0 with "no flag". A track: that, or
              exit 1 with one flag only, off-reference, raised by the
              TILT ALONE, at rest in the dwell or after the motion, by at
              most TILT_RESIDUAL_DEG in each sampled second it names
              (the second version, after the reviewer's reading: the
              first allowed any joint and any size). Any other flag,
              another joint, a larger residual, another stretch, or
              another exit status pauses.
  bounds      every joint's "# pd_joint_summary:" line is there and has
              clamped_updates=0, ff_clamped_updates=0 and
              effort_clamped_updates=0: one update at a bound pauses
              (pd_osc.py's at-the-cap asks for 500 capped rows in one
              second of a moving stretch).
  timing      the reply-paced loop, from the log's own summary: a mean
              rate of at least RATE_MIN_HZ, no interval over 5 periods,
              at most OVER_1_5_MAX intervals over 1.5 periods, a mean
              reply-to-write time of at most REPLY_MEAN_MAX_S and a
              largest of at most REPLY_MAX_MAX_S. (The arm's 53 logs of
              sittings 13 to 18: 999.71 to 1000.04 Hz; an interval over
              1.5 ms in 9 of them, 3 at most in one; over 5 ms only with
              a failed read; reply to write 4.8 us mean and 41 us at the
              most. The two reply-to-write limits are about four and
              five times those: the first runs with the 148-field row
              may be slower, and a pause is a review, no verdict.) --emulator reports the timing and judges none of
              it (the emulator's loop makes about 949 Hz, and my shell
              runs the program without its real-time options), and the
              decision line says so.
  tools       pd_phases.py exits 0; for a track pd_track.py exits 0.
  completed   a track: pd_track.py's outcome is COMPLETED, and the log's
              "# track_summary:" line has state=5 (done) AND bad_sample=0
              (the reviewer, 2026-12-10: both, read here from the log).
  bus end     the log's reply_paced lines: read_failures=0,
              write_failures=0, stop=none, end=observer_veto, released=1,
              marker_timeout=0, and operator_end=1 or window_complete=1;
              the motion stop did not act.
  shutdown    the console text has the line "RUN OVER: the verified
              shutdown completed; torque is off and the arm is limp", no
              "SHUTDOWN FAULT", and its "PD engaged at t=... s" is the
              log's engage time (so the text belongs to this log).
              Without a console text: pause.

TILT_RESIDUAL_DEG is 5 degrees, the tolerance the motion itself starts
within. On the arm the tilt has rested +1.5 and +2.6 degrees off after
the motion with these gains (sitting 18's fixed runs), +4.1 with the
table's (sitting 14), and no other joint more than 0.8 degree off (seven
single-joint tracks of the other six joints); the simulation puts it 3.5 degrees off on arriving
after the slow home move, 4.8 on a stickier arm.

A joint that stood while its reference moved is no reason to pause: the
table reports it (the time standing, the encoder's figure of sitting 18,
beside the time on the stall watch) and it is read after the run.

Exit status: 0 NEXT RUN ALLOWED, 2 PAUSE FOR REVIEW.
"""
import json
import os
import re
import subprocess
import sys

REPO = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
RUN_OVER = ("RUN OVER: the verified shutdown completed; torque is off and "
            "the arm is limp")
TILT = "tilt (joint 1)"
TILT_RESIDUAL_DEG = 5.0
REST_STRETCHES = ("dwell", "after")
RATE_MIN_HZ = 997.0
OVER_1_5_MAX = 3
REPLY_MEAN_MAX_S = 20e-6
REPLY_MAX_MAX_S = 200e-6
BOUND_KEYS = ("clamped_updates", "ff_clamped_updates",
              "effort_clamped_updates")
ARM_NAMES = ("pan", "tilt", "twist", "elbow", "forearm", "flex", "wrist")


def fields(line):
    return dict(x.split("=", 1) for x in line.split() if "=" in x)


def flag_stretches(what):
    """What an all-joint off-reference flag's text names, "who: span: +X
    deg in the second from t=..., span: ...; who: ...": [(who, span,
    X)]; None when the text is not of that form."""
    out = []
    for item in what.split("; "):
        m = re.match(r"^(\w+ \(joint \d\)): (.+)$", item)
        if m is None:
            return None
        for part in m.group(2).split(", "):
            p = re.match(r"^(\w+): ([+-]\d+\.\d+) deg in the second from "
                         r"t=\d+\.\d+ s$", part)
            if p is None:
                return None
            out.append((m.group(1), p.group(1), float(p.group(2))))
    return out


def tilt_residual_only(what, rest_errors):
    """Whether an off-reference flag is the one allowed in a track: the
    tilt alone, at rest in the dwell or after the motion, within
    TILT_RESIDUAL_DEG in every stretch it names. The figure compared is
    pd_osc.py's own unrounded one (rest_errors: {(who, span): the largest
    mean error over a sampled second [deg]}, from its --json), never the
    flag's text, which has two decimals: +5.004 prints as +5.00 (the
    reviewer's finding on the second version). A stretch the text names
    without a structured figure, or with one that does not round to the
    text's, is not the allowed flag."""
    where = flag_stretches(what)
    if not where:
        return False
    for who, span, shown in where:
        value = rest_errors.get((who, span))
        if value is None or abs(value - shown) > 0.005 + 1e-9:
            return False
        if not (who == TILT and span in REST_STRETCHES
                and abs(value) <= TILT_RESIDUAL_DEG):
            return False
    return True


def unrounded(what, rest_errors):
    """The structured figures behind an off-reference flag's text, for the
    pause's reason."""
    where = flag_stretches(what) or []
    return ", ".join(
        f"{who} {span} " + ("no structured figure"
                            if rest_errors.get((who, span)) is None
                            else f"{rest_errors[(who, span)]:+.4f} deg")
        for who, span, _ in where)


def rest_errors_of(text):
    """{("tilt (joint 1)", span): the largest mean error over a sampled
    second of that quiet stretch [deg], unrounded} from pd_osc.py --json;
    empty when the text is no such JSON."""
    try:
        joints = json.loads(text)["joints"]
        return {(f"{x['name']} (joint {x['joint']})", s["span"]):
                float(s["mean_error_deg"][0])
                for x in joints for s in x["stretches"]
                if s["class"] == "quiet"}
    except (ValueError, KeyError, TypeError, IndexError):
        return {}


def decide(r):
    """r: the tools' exit statuses and what was read from the log and the
    console. Returns the reasons to pause (none: the next run is allowed)."""
    why = []
    if r["run_mode"] != "arm-pd":
        why.append(f"the log's run_mode is {r['run_mode']}, not arm-pd")
    kind = r["motion"]
    if kind not in ("hold", "track"):
        why.append(f"the log's motion is {kind}, neither hold nor track")
    if r["checker_exit"] != 0:
        why.append(f"check_float_log.py --pd exit {r['checker_exit']}")
    flags = r["flags"]
    if r["osc_exit"] == 0:
        if flags or not r["no_flag_line"]:
            why.append("pd_osc.py exit 0 without its \"no flag\" line")
    elif r["osc_exit"] == 1:
        if not flags:
            why.append("pd_osc.py exit 1 without a FLAG line")
        for name, what in flags:
            if (kind == "track" and name == "off-reference"
                    and tilt_residual_only(what, r["rest_errors"])):
                continue
            detail = (unrounded(what, r["rest_errors"])
                      if name == "off-reference" else "")
            why.append(f"flag {name}: {what}"
                       + (f" [unrounded: {detail}]" if detail else ""))
    else:
        why.append(f"pd_osc.py exit {r['osc_exit']}")
    if r["phases_exit"] != 0:
        why.append(f"pd_phases.py exit {r['phases_exit']}")
    if kind == "track":
        if r["track_exit"] != 0:
            why.append(f"pd_track.py exit {r['track_exit']}")
        if r["track_outcome"] != "COMPLETED":
            why.append(f"the track's outcome is {r['track_outcome']}")
        summary = r["track_summary"]
        if summary.get("state") != "5":
            why.append("the log's track_summary state is "
                       f"{summary.get('state')}, not 5 (done)")
        if summary.get("bad_sample") != "0":
            why.append("the log's track_summary bad_sample is "
                       f"{summary.get('bad_sample')}, not 0")
    bounds = r["bounds"]
    for j, name in enumerate(ARM_NAMES):
        if j not in bounds:
            why.append(f"no pd_joint_summary line for the {name} (joint {j})")
            continue
        for key in BOUND_KEYS:
            if bounds[j].get(key) != "0":
                why.append(f"the {name} (joint {j}): {key}="
                           f"{bounds[j].get(key)}, not 0")
    why += timing_reasons(r["timing"], r["emulator"])
    bus = r["bus"]
    for key, want in (("read_failures", "0"), ("write_failures", "0"),
                      ("stop", "none"), ("end", "observer_veto"),
                      ("released", "1"), ("marker_timeout", "0")):
        if bus.get(key) != want:
            why.append(f"the log's {key} is {bus.get(key)}, not {want}")
    if bus.get("operator_end") != "1" and bus.get("window_complete") != "1":
        why.append("the run ended neither by the operator nor at the "
                   "window's end")
    if r["motion_stopped"] != "0":
        why.append(f"motion stop: stopped={r['motion_stopped']}")
    console = r["console"]
    if console is None:
        why.append("no console text given: the shutdown is not confirmed")
    else:
        if RUN_OVER not in console:
            why.append("the console text has no RUN OVER line")
        if "SHUTDOWN FAULT" in console:
            why.append("the console text has SHUTDOWN FAULT")
        engaged = re.findall(r"PD engaged at t=([0-9.]+) s", console)
        try:
            same = (len(engaged) == 1 and r["engage_t"] is not None
                    and abs(float(engaged[0]) - float(r["engage_t"]))
                    < 0.00006)
        except ValueError:
            same = False
        if not same:
            why.append("the console text's \"PD engaged at\" time "
                       f"({', '.join(engaged) or 'none'}) is not the log's "
                       f"({r['engage_t']})")
    return why


def timing_of(bus):
    """The loop's timing from the log's reply_paced summary: (figures,
    the text to print); a figure that is missing or unreadable is None."""
    def num(key):
        try:
            return float(bus[key])
        except (KeyError, ValueError):
            return None
    first, last = num("first_feedback_time_s"), num("last_feedback_time_s")
    cycles = num("cycles")
    # (the program's own figure, printReplySummary: cycles - 1 intervals
    # over the span of the feedback stamps; the second version divided
    # cycles by it, one interval too many: the reviewer's finding)
    rate = (None if None in (first, last, cycles) or last <= first
            or cycles <= 1 else (cycles - 1) / (last - first))
    t = {"rate_hz": rate, "max_interval_s": num("max_feedback_interval_s"),
         "over_1_5": num("intervals_over_1_5_periods"),
         "over_5": num("intervals_over_5_periods"),
         "reply_mean_s": num("mean_reply_to_write_s"),
         "reply_max_s": num("max_reply_to_write_s"),
         "write_to_read_max_s": num("max_write_to_read_s")}

    def show(x, scale, fmt, unit):
        return "missing" if x is None else f"{format(x * scale, fmt)}{unit}"
    text = ("timing: mean " + show(rate, 1, ".3f", " Hz")
            + ", largest feedback interval "
            + show(t["max_interval_s"], 1e3, ".3f", " ms")
            + ", intervals over 1.5 periods " + show(t["over_1_5"], 1, ".0f", "")
            + ", over 5 periods " + show(t["over_5"], 1, ".0f", "")
            + ", reply to write mean "
            + show(t["reply_mean_s"], 1e6, ".1f", " us") + " max "
            + show(t["reply_max_s"], 1e6, ".1f", " us")
            + ", write to next read max "
            + show(t["write_to_read_max_s"], 1e6, ".1f", " us"))
    return t, text


def timing_reasons(t, emulator):
    why = []
    for key, what in (("rate_hz", "mean rate"),
                      ("over_1_5", "intervals over 1.5 periods"),
                      ("over_5", "intervals over 5 periods"),
                      ("reply_mean_s", "mean reply-to-write time"),
                      ("reply_max_s", "largest reply-to-write time")):
        if t.get(key) is None:
            why.append(f"timing: the log's {what} is missing")
    if emulator:
        return why
    if t.get("rate_hz") is not None and t["rate_hz"] < RATE_MIN_HZ:
        why.append(f"timing: mean rate {t['rate_hz']:.3f} Hz, under "
                   f"{RATE_MIN_HZ:g}")
    if t.get("over_5") is not None and t["over_5"] > 0:
        why.append(f"timing: {t['over_5']:.0f} intervals over 5 periods")
    if t.get("over_1_5") is not None and t["over_1_5"] > OVER_1_5_MAX:
        why.append(f"timing: {t['over_1_5']:.0f} intervals over 1.5 "
                   f"periods, more than {OVER_1_5_MAX}")
    if t.get("reply_mean_s") is not None \
            and t["reply_mean_s"] > REPLY_MEAN_MAX_S:
        why.append(f"timing: mean reply to write "
                   f"{t['reply_mean_s'] * 1e6:.1f} us, over "
                   f"{REPLY_MEAN_MAX_S * 1e6:g}")
    if t.get("reply_max_s") is not None \
            and t["reply_max_s"] > REPLY_MAX_MAX_S:
        why.append(f"timing: largest reply to write "
                   f"{t['reply_max_s'] * 1e6:.1f} us, over "
                   f"{REPLY_MAX_MAX_S * 1e6:g}")
    return why


def final_errors(path):
    """Every arm joint's reading less its reference, the mean over the
    log's last second [deg], signed; None when the columns are not there."""
    import csv
    import math
    with open(path, errors="replace", newline="") as log:
        rows = list(csv.DictReader(x for x in log if not x.startswith("#")))
    try:
        t_end = float(rows[-1]["t"])
        last = [r for r in rows if float(r["t"]) >= t_end - 1.0]
        return [math.degrees(sum(float(r[f"q{j}"]) - float(r[f"pd_q_ref{j}"])
                                 for r in last) / len(last))
                for j in range(7)], len(last), t_end
    except (KeyError, ValueError, IndexError):
        return None


def tool(title, argv, show=True):
    run = subprocess.run(argv, cwd=REPO, capture_output=True, text=True,
                         check=False)
    out = run.stdout + run.stderr
    if show:
        print(f"--- {title}")
        print(out.rstrip("\n"))
        print(f"exit {run.returncode}")
    return run.returncode, out


def read_log(path):
    head = {"run_mode": "missing", "motion": "missing"}
    bus, summary, stop, track, bounds = {}, {}, {}, {}, {}
    with open(path, errors="replace") as log:
        for line in log:
            if not line.startswith("#"):
                continue
            if line.startswith("# run_mode:"):
                head["run_mode"] = line.split(":", 1)[1].strip()
            elif line.startswith("# pd:"):
                head["motion"] = fields(line).get("motion", "missing")
            elif line.startswith("# reply_paced:"):
                bus.update(fields(line))
            elif line.startswith("# pd_summary:"):
                summary = fields(line)
            elif line.startswith("# pd_joint_summary:"):
                f = fields(line)
                if f.get("joint", "").isdigit():
                    bounds[int(f["joint"])] = f
            elif line.startswith("# motion_stop_summary:"):
                stop = fields(line)
            elif line.startswith("# track_summary:"):
                track = fields(line)
    return head, bus, summary, stop, track, bounds


def table(text):
    """Every joint's figures of a track, from pd_track.py --json."""
    try:
        r = json.loads(text)
    except ValueError:
        return ["(no table: pd_track.py --json gave no JSON)"]

    def num(x, fmt):
        return "-" if x is None else format(x, fmt)
    lines = ["joint     | arrival | home move: largest, standing, on the "
             "watch | motion: largest, rms all rows, rms moving, standing, "
             "on the watch, at its end | fastest 50 ms | rows at the cap, "
             "ff bound, effort limit"]
    for x in r.get("joints", []):
        h, a, m = x["home"], x["arrival"], x["motion"]
        b = x["bound_rows"]
        lines.append(
            f"{x['name']:9s} | "
            + ("-" if a is None else f"{a['deg']:+.2f} deg") + " | "
            + ("-" if h is None else
               f"{h['largest_error_deg']:+.2f} deg, {h['standing_s']:.2f} s, "
               f"{h['stall_watch_s']:.2f} s") + " | "
            + ("-" if m is None else
               f"{m['largest_deg']:+.2f} deg, {m['rms_deg']:.2f}, "
               f"{num(m['rms_moving_deg'], '.2f')}, {m['standing_s']:.2f} s, "
               f"{m['stall_watch_s']:.2f} s, {m['end_deg']:+.2f} deg") + " | "
            + ("-" if m is None or m["fastest_50ms"] is None else
               f"{m['fastest_50ms']['value']:+.2f} rad/s") + " | "
            + f"{b['pd_clamped']}, {b['pd_ff_clamped']}, "
            f"{b['pd_effort_clamped']}")
    return lines


def main(argv):
    emulator = "--emulator" in argv
    argv = [a for a in argv if a != "--emulator"]
    if len(argv) not in (2, 3, 4):
        print(__doc__)
        return 2
    log = os.path.abspath(argv[1])
    console = None
    if len(argv) >= 3:
        with open(argv[2], errors="replace") as text:
            console = text.read()
    motion = os.path.abspath(argv[3]) if len(argv) == 4 else None
    head, bus, summary, stop, track_summary, bounds = read_log(log)
    print(f"=== {os.path.basename(log)}  {os.path.getsize(log)} bytes  "
          f"run_mode {head['run_mode']}, motion {head['motion']}")
    uv = ["uv", "run", "--project", "tools"]
    r = dict(head)
    check = ["python", "tests/integration/check_float_log.py", "--pd", log]
    if motion is not None:
        check += ["--track-motion", motion]
    r["checker_exit"], _ = tool("check_float_log.py --pd"
                                + ("" if motion is None else
                                   " --track-motion "
                                   + os.path.basename(motion)), uv + check)
    r["osc_exit"], osc = tool("pd_osc.py", uv + ["tools/pd_osc.py", log])
    r["flags"] = [tuple(x[5:].split(": ", 1)) for x in osc.splitlines()
                  if x.startswith("FLAG ")]
    r["flags"] = [f if len(f) == 2 else (f[0], "") for f in r["flags"]]
    r["no_flag_line"] = "no flag" in osc.splitlines()
    _, osc_json = tool("", uv + ["tools/pd_osc.py", log, "--json"],
                       show=False)
    r["rest_errors"] = rest_errors_of(osc_json)
    r["phases_exit"], _ = tool("pd_phases.py",
                               uv + ["tools/pd_phases.py", log])
    r["track_exit"], r["track_outcome"] = 0, "not a track"
    if head["motion"] == "track":
        r["track_exit"], track = tool("pd_track.py",
                                      uv + ["tools/pd_track.py", log])
        outcome = [x[9:].strip() for x in track.splitlines()
                   if x.startswith("outcome: ")]
        r["track_outcome"] = (outcome[0].split(" (")[0].split(":")[0].strip()
                              if outcome else "missing")
        _, as_json = tool("", uv + ["tools/pd_track.py", log, "--json"],
                          show=False)
        print("--- every joint's figures (they decide nothing)")
        print("\n".join(table(as_json)))
    r["track_summary"] = track_summary
    r["bounds"] = bounds
    r["timing"], timing_text = timing_of(bus)
    r["emulator"] = emulator
    r["bus"] = bus
    r["engage_t"] = summary.get("engage_t")
    r["motion_stopped"] = stop.get("stopped", "missing")
    r["console"] = console
    print("=== decision")
    print("log's end: " + " ".join(
        f"{k}={bus.get(k)}" for k in (
            "read_failures", "write_failures", "stop", "end", "released",
            "marker_timeout", "operator_end", "window_complete"))
        + f" motion_stop_stopped={r['motion_stopped']}"
        + ("" if head["motion"] != "track" else
           f" track_state={track_summary.get('state')} "
           f"bad_sample={track_summary.get('bad_sample')}"))
    print("flags: " + ("; ".join(f"{n}: {w}" for n, w in r["flags"])
                       or "none"))
    print("updates at a bound (feedback cap, feedforward bound, effort "
          "limit): " + ", ".join(
              f"{name} " + "/".join(bounds.get(j, {}).get(k, "?")
                                    for k in BOUND_KEYS)
              for j, name in enumerate(ARM_NAMES)))
    final = final_errors(log)
    print("final errors, reading less reference, mean over the log's last "
          "second: " + ("not available" if final is None else ", ".join(
              f"{name} {e:+.2f} deg" for name, e in zip(ARM_NAMES, final[0]))
              + f" ({final[1]} rows to t={final[2]:.3f} s)"))
    print(timing_text)
    why = decide(r)
    label = ("DECISION (EMULATOR rehearsal, the timing not judged; not a "
             "decision for the arm)" if emulator else "DECISION")
    if why:
        print(f"{label}: PAUSE FOR REVIEW (" + "; ".join(why) + ")")
        return 2
    print(f"{label}: NEXT RUN ALLOWED")
    return 0


if __name__ == "__main__":
    sys.exit(main(sys.argv))
