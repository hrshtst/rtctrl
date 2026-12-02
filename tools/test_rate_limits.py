#!/usr/bin/env python3
"""Regressions for rate_limits.py, run under ctest.

Synthetic x7_bus_timing logs with known feedback times: each limit's pass
and fail (and that a failure in one leaves the others passing), the first
second's exclusion, the short-run path, the read_end_ns fallback, exact
nearest-rank percentiles, malformed input (exit 2, never PASS), --check,
the comparison table and the JSON output, all unchanged by the
reply-paced findings. Synthetic reply-paced x7_float logs: detection by
their comment lines, exact feedback_time reading, the footer's failure
counts, the same verdicts as a probe log of the same feedback times; the
row-less final sample (a 12 ms interval that ended the run fails), the
run outcome (an abnormal end fails whatever the timing and names the arm's
stop, a marker timeout is a labelled void attempt, the operator's second
ENTER is a normal end), the labelled short run, the footer's largest
interval against the rows', the comparison table's outcome column and the
JSON keys; and their malformed forms (a footer key the verdict needs is
missing, a flag other than 0 or 1, contradictory flags: exit 2). A
synthetic reply-paced x7_pd log (five more columns, a "# pd_summary:" last
line) reads as the float's with the same verdicts; without that last line,
or with x7_float's columns under x7_pd's header, it is malformed, and so
is an x7_float log that carries one. A synthetic x7_pd --breakaway log
(four more columns, a "# probe_summary:" line between the PD's summary and
the motion stop's) reads the same; without that line, with it elsewhere,
with x7_pd's columns under its header, or in a PD log, it is malformed.
Its newer forms (a fifth column, probe_leg, and for two directions a
"# probe_summary2:" line right after the first summary) read the same; the
second summary before the first, alone, or in a log without probe_leg,
and four probe columns under the five-column header, are malformed.
"""

import importlib.util
import json
import pathlib
import re
import subprocess
import sys
import tempfile

spec = importlib.util.spec_from_file_location("rl", "tools/rate_limits.py")
assert spec is not None and spec.loader is not None
rl = importlib.util.module_from_spec(spec)
sys.modules["rl"] = rl
spec.loader.exec_module(rl)

# Pinned here, not taken from the tool: a header change must fail a test.
HEADER = (
    "cycle,scheduled_wake_ns,wake_ns,read_start_ns,instr_return_ns,"
    "first_reply_ns,last_reply_ns,read_end_ns,limit_start_ns,"
    "bus_write_start_ns,write_return_ns,drain_return_ns,ack_return_ns,"
    "completion_upper_ns,cycle_end_ns,read_ok,write_ok,ack_ok,"
    "skipped_periods,read_len")
assert rl.HEADER == HEADER.split(",")

MS = 1_000_000
S = 1_000_000_000
T0 = 5_000           # the first wake after the run's start
LAST_REPLY = 602_000  # wake -> last status packet
READ_END = 622_000    # wake -> the read's return


def wakes(seconds, rate_hz=1000, start=T0):
    """A grid at rate_hz (integer nanoseconds) for seconds."""
    return [start + k * S // rate_hz for k in range(round(seconds * rate_hz))]


def shifted(times, at, by_ns):
    """Delay every wake from index at by by_ns: one longer gap."""
    return times[:at] + [t + by_ns for t in times[at:]]


def row(k, wake, read_ok=1, write_ok=1, reply=True):
    read_start = wake + 2_000
    first = wake + 400_000 if read_ok and reply else -1
    last = wake + LAST_REPLY if read_ok and reply else -1
    end = wake + READ_END
    limit = end + 5_000
    bus = limit + 1_000
    ret = bus + 30_000
    return [k, wake - 1_000, wake, read_start, read_start + 30_000, first,
            last, end, limit, bus, ret, -1, -1, -1, ret + 5_000, read_ok,
            write_ok, 0, 0, 10]


def rows(times, read_fail=(), write_fail=(), no_reply=()):
    return [row(k, t, read_ok=0 if k in read_fail else 1,
                write_ok=0 if k in write_fail else 1, reply=k not in no_reply)
            for k, t in enumerate(times, start=1)]


def write(directory, name, body, header=HEADER):
    path = pathlib.Path(directory) / name
    with open(path, "w") as stream:
        stream.write(header + "\n")
        for r in body:
            stream.write(",".join(str(v) for v in r) + "\n")
    return path


def analyze(path, **limits):
    return rl.analyze(rl.load(path), rl.Limits(**limits))


# A probe log's result keys, pinned: the reply-paced footer findings add
# keys to an x7_float log's result only.
PROBE_KEYS = {"source", "rows", "t0_ns", "successful_samples",
              "samples_after_skip", "rate", "mean_rate_hz",
              "mean_rate_samples", "mean_rate_span_ns", "gaps",
              "first_second_gaps", "read_failures", "write_failures",
              "longest_read_failure_run", "limits", "verdict"}


# The x7_float column header, pinned here as above.
FLOAT_HEADER = (
    "t,feedback_time,feedback_seq,submitted_seq,submission_time,accepted,"
    "applied_valid,applied_seq,latest_apply_time,"
    "feedback_minus_latest_apply,released,operator_event") + "".join(
    f",q{i},dqservo{i},tau_meas{i},tau_request{i},tau_applied{i},"
    f"clamped{i},gated{i},goal_cnt{i},present_cnt{i}" for i in range(8))
assert rl.FLOAT_HEADER == FLOAT_HEADER.split(",")
# x7_pd's: the float's, then the wrist PD's five columns.
PD_HEADER = FLOAT_HEADER + ",pd_q_ref,pd_dq_ref,pd_v,pd_tau,pd_clamped"
assert rl.PD_HEADER == PD_HEADER.split(",")
# x7_pd --breakaway's: the PD's, then the breakaway probe's four columns.
PROBE_HEADER = PD_HEADER + ",probe_gravity,probe_bias,probe_level,probe_state"
assert rl.PROBE_HEADER == PROBE_HEADER.split(",")
# ... and since the two-direction probe, probe_leg after them.
PROBE_LEG_HEADER = PROBE_HEADER + ",probe_leg"
assert rl.PROBE_LEG_HEADER == PROBE_LEG_HEADER.split(",")
FLOAT_HEAD = ["# run_mode: demonstration", "# loop: reply",
              "# reply_loop: nominal_period_s=0.001 rt_priority=80 rt_cpu=3",
              "# duration_s: 20.0", "# evaluation_window_s: 5",
              "# events per row: ...",
              "# command_torque_scale: 0.810455 0.669167 0.810455 0.810455 "
              "0.810455 0.810455 0.810455 0.810455"]
FLOAT_T0 = 68000 * S + 123_000  # feedback_time of the first row [ns]


def seconds(ns):
    """Integer nanoseconds as the app prints them (%.6f seconds)."""
    assert ns % 1000 == 0, ns
    return f"{ns // S}.{ns % S // 1000:06d}"


def nanoseconds(text):
    """A %.6f feedback_time field back to integer nanoseconds; None for
    the deliberately malformed ones."""
    whole, dot, micro = text.partition(".")
    if not (dot and whole.isdigit() and micro.isdigit() and len(micro) == 6):
        return None
    return int(whole) * S + int(micro) * 1000


def float_footer(body, read_failures=0, write_failures=0, longest=0,
                 end="observer_veto", window_complete=1, marker_timeout=0,
                 operator_end=0, released=1, last=None, max_interval=None,
                 stop="none", drop=(), extra=()):
    """The two footer lines appendReplyFooter writes, every key in its
    order, consistent with the rows unless told otherwise:
    last_feedback_time_s the last row's feedback_time (or last [ns]),
    max_feedback_interval_s the largest row interval (or max_interval
    [ns]). Keys in drop are left out; extra (key, value) pairs follow."""
    times = [t for t in (nanoseconds(r[1]) for r in body) if t is not None]
    if last is None:
        last = times[-1] if times else 0
    if max_interval is None:
        max_interval = max((b - a for a, b in zip(times, times[1:])),
                           default=0)
    cycles = len(body) + (1 if times and last > times[-1] else 0)
    first = [("cycles", cycles), ("full_reads", cycles // 100),
             ("read_failures", read_failures),
             ("max_consecutive_read_failures", longest),
             ("write_failures", write_failures),
             ("stale_feedback_refusals", 0), ("floor_waits", 0),
             ("first_feedback_time_s", body[0][1] if body else "0.000000"),
             ("last_feedback_time_s", seconds(last)),
             ("max_feedback_interval_s",
              f"{max_interval // S}.{max_interval % S:09d}"),
             ("intervals_over_1_5_periods", 0),
             ("intervals_over_5_periods", 0),
             ("reply_to_write_count", len(body)),
             ("mean_reply_to_write_s", "0.000080000"),
             ("max_reply_to_write_s", "0.000120000"),
             ("max_write_to_read_s", "0.000050000"), ("stop", stop),
             ("late_feedback_refusals", 0),
             ("first_feedback_delay_s", "0.001100000")]
    second = [("end", end), ("end_cycle", len(body)), ("long_intervals", 0),
              ("max_interval_s", "0.001000000"), ("duplicates", 0),
              ("rows", len(body)), ("released", released),
              ("window_complete", window_complete),
              ("marker_timeout", marker_timeout),
              ("operator_end", operator_end), ("ignored_presses", 0),
              ("console_lines_dropped", 0)] + list(extra)
    return ["# reply_paced: " + " ".join(f"{k}={v}" for k, v in line
                                         if k not in drop)
            for line in (first, second)]


def float_rows(times):
    """One row per feedback time [ns]; every other field a placeholder."""
    width = len(FLOAT_HEADER.split(","))
    out = []
    for k, t in enumerate(times):
        row = ["0"] * width
        row[0] = f"{(t - times[0]) / S:.4f}"
        row[1] = seconds(t)
        row[2] = str(100 + k)
        out.append(row)
    return out


def write_float(directory, name, body, head=None, footer=None,
                header=FLOAT_HEADER):
    path = pathlib.Path(directory) / name
    lines = list(FLOAT_HEAD if head is None else head) + [header]
    lines += [",".join(r) for r in body]
    lines += float_footer(body) if footer is None else footer
    path.write_text("\n".join(lines) + "\n")
    return path


def float_times(span_s, rate_hz=1000, start=FLOAT_T0):
    """Feedback times on a grid at rate_hz, in whole microseconds."""
    return [start + (k * S // rate_hz) // 1000 * 1000
            for k in range(round(span_s * rate_hz))]


def failing(result):
    return set(rl.failed_limits(result))


def cli(*args):
    return subprocess.run([sys.executable, "tools/rate_limits.py",
                           *map(str, args)], capture_output=True, text=True)


def malformed(path, message):
    """The tool refuses the file (exit 2, no verdict) and names why."""
    try:
        rl.analyze(rl.load(path), rl.Limits())
    except rl.LogError as e:
        assert message in str(e), (message, str(e))
    else:
        raise AssertionError(f"{path.name}: accepted")
    run = cli("--check", path)
    assert run.returncode == 2, (path.name, run.returncode, run.stdout)
    assert message in run.stderr and "PASS" not in run.stdout, run


# Nearest rank is exact on hand-computed cases: rank ceil(q n).
five = [1, 2, 3, 4, 5]
assert rl.nearest_rank(five, (1, 2)) == 3     # ceil(2.5) = 3
assert rl.nearest_rank(five, (99, 100)) == 5  # ceil(4.95) = 5
assert rl.nearest_rank(five, (1, 5)) == 1     # ceil(1.0) = 1, not 2
assert rl.nearest_rank(five, (21, 100)) == 2  # ceil(1.05) = 2
thousand = list(range(1, 1001))
assert rl.nearest_rank(thousand, rl.P999) == 999  # rank 999: not the max
assert rl.nearest_rank(thousand, rl.P99) == 990
assert rl.nearest_rank(thousand + [1001], rl.P999) == 1000  # ceil(999.999)
g = rl.gap_stats([4, 1, 1_600_000, 2_600_000, 5_000_000, 5_000_001])
assert g["n"] == 6 and g["p50_ns"] == 1_600_000 and g["max_ns"] == 5_000_001
assert g["p99_ns"] == 5_000_001 and g["p999_ns"] == 5_000_001
# Strictly above each threshold: exactly 5 ms is not above 5 ms.
assert (g["above_1.5_ms"], g["above_2.5_ms"], g["above_5_ms"]) == (4, 3, 1)
assert rl.gap_stats([]) == {"n": 0}

# The feedback time is last_reply_ns, or read_end_ns when the read gave
# no reply stamp; failed reads are no sample.
log = {"read_ok": [1, 1, 0, 1], "last_reply_ns": [100, -1, -1, 5_000],
       "read_end_ns": [120, 2_000, 3_000, 5_020]}
assert rl.feedback_times(log) == [100, 2_000, 5_000]

# Windows [start, start + 10) in steps of 1 over times 0..20: a window
# counts when it ends no later than the last time (20), so the last one
# starts at 10. The earliest window with the fewest samples is reported.
assert rl.min_window(list(range(21)), 1, 10, step_ns=1) == (10, 1, 10)
assert rl.min_window(list(range(21)), 10, 10, step_ns=1) == (1, 10, 10)
assert rl.min_window(list(range(21)), 11, 10, step_ns=1) is None
assert rl.min_window([0, 1, 2, 30, 31, 32], 0, 10, step_ns=1) == (23, 3, 0)

# The longest run of consecutive read failures.
assert rl.longest_run([1, 0, 0, 1, 0, 0, 0, 1], 0) == 3
assert rl.longest_run([1, 1], 0) == 0

# Logs are labelled by file name; colliding names take only as many
# parent directories as tell them apart, never the whole path.
assert rl.labels([pathlib.Path("a/run.csv"), pathlib.Path("b/run.csv"),
                  pathlib.Path("c/other.csv")]) == ["a/run.csv", "b/run.csv",
                                                    "other.csv"]
assert rl.labels([pathlib.Path("/x/a/run.csv"), pathlib.Path("/x/b/run.csv"),
                  pathlib.Path("/y/a/run.csv")]) == ["x/a/run.csv",
                                                     "b/run.csv",
                                                     "y/a/run.csv"]

with tempfile.TemporaryDirectory() as tmp:
    d = pathlib.Path(tmp)

    # A perfect 1 kHz run of 15 s passes everything. Feedback times are
    # t0 + k ms + 0.602 ms: 1000 samples fall in the first second, 14000
    # after it. Windows start at t0 + 1 s, 2 s, ...; the last feedback time
    # is t0 + 14.999602 s, so windows from t0 + 1..4 s count (4 windows),
    # each holding exactly 10000 samples.
    perfect = write(d, "perfect.csv", rows(wakes(15)))
    r = analyze(perfect)
    assert r["verdict"] == "PASS" and failing(r) == set(), r["limits"]
    assert r["rows"] == 15000 and r["t0_ns"] == T0
    assert r["successful_samples"] == 15000 and r["samples_after_skip"] == 14000
    assert not r["rate"]["short_run"] and r["rate"]["windows"] == 4
    assert r["rate"]["samples"] == 10000 and r["rate"]["rate_hz"] == 1000.0
    assert r["rate"]["start_s"] == 1.0  # the earliest of the equal windows
    g = r["gaps"]
    assert g["n"] == 13999
    assert g["p50_ns"] == g["p99_ns"] == g["p999_ns"] == g["max_ns"] == MS
    assert (g["above_1.5_ms"], g["above_2.5_ms"], g["above_5_ms"]) == (0, 0, 0)
    assert r["first_second_gaps"]["n"] == 999
    assert r["first_second_gaps"]["max_ns"] == MS
    # Mean rate: the 13999 samples in [t0 + 1 s, last) over 13.999602 s.
    assert r["mean_rate_samples"] == 13999
    assert r["mean_rate_span_ns"] == 13_999_602_000
    assert abs(r["mean_rate_hz"] - 13999 / 13.999602) < 1e-9
    assert r["read_failures"] == r["write_failures"] == 0
    assert r["longest_read_failure_run"] == 0

    # 985 Hz fails only the rate: its gaps (1.015 ms) are inside the gap
    # limits.
    r = analyze(write(d, "slow.csv", rows(wakes(15, rate_hz=985))))
    assert failing(r) == {"rate"}, r["limits"]
    assert 984.5 < r["rate"]["rate_hz"] < 985.5
    assert r["gaps"]["max_ns"] <= 1_015_229

    # Exactly 990 Hz in every window passes: the limit is "at least".
    r = analyze(write(d, "edge.csv", rows(wakes(15, rate_hz=990))))
    assert r["rate"]["samples"] == 9900 and failing(r) == set(), r["rate"]

    # One 6 ms gap fails only the maximum (the window holding it loses 5
    # samples: 999.5 Hz).
    r = analyze(write(d, "gap6.csv", rows(shifted(wakes(15), 8000, 5 * MS))))
    assert failing(r) == {"gap_max"}, r["limits"]
    assert r["gaps"]["max_ns"] == 6 * MS and r["gaps"]["p999_ns"] == MS
    assert (r["gaps"]["above_2.5_ms"], r["gaps"]["above_5_ms"]) == (1, 1)
    assert r["rate"]["samples"] == 9995
    # The gap limits are "at most": a gap of exactly 5 ms passes, and so
    # does a p99 of exactly 1 ms against a 1.0 ms limit.
    r = analyze(write(d, "gap5.csv", rows(shifted(wakes(15), 8000, 4 * MS))))
    assert r["gaps"]["max_ns"] == 5 * MS and failing(r) == set(), r["limits"]
    assert r["gaps"]["above_5_ms"] == 0
    assert failing(analyze(perfect, p99_ms=1.0, p999_ms=1.0,
                           max_gap_ms=1.0)) == set()

    # p99.9 against p99. Of 13999 gaps, p99.9 is rank 13986 (the 14th
    # largest) and p99 rank 13860 (the 140th largest): 50 long gaps decide
    # p99.9 but not p99. Gaps of exactly 2 ms (the brief's figure) are inside
    # 2.1 ms, so they pass; gaps of 2.2 ms fail p99.9 alone.
    def long_gaps(by_ns, count=50):
        times = wakes(15)
        for i in range(count):
            times = shifted(times, 1100 + 250 * i, by_ns)
        return times

    r = analyze(write(d, "gaps2.csv", rows(long_gaps(1 * MS))))
    assert r["gaps"]["p999_ns"] == 2 * MS and r["gaps"]["p99_ns"] == MS
    assert failing(r) == set(), r["limits"]
    r = analyze(write(d, "gaps22.csv", rows(long_gaps(1_200_000))))
    assert r["gaps"]["p999_ns"] == 2_200_000 and r["gaps"]["p99_ns"] == MS
    assert r["gaps"]["above_1.5_ms"] == 50 and r["gaps"]["above_2.5_ms"] == 0
    assert failing(r) == {"gap_p999"}, r["limits"]
    # 13 long gaps are one too few to reach rank 13986.
    r = analyze(write(d, "gaps22few.csv", rows(long_gaps(1_200_000, 13))))
    assert r["gaps"]["p999_ns"] == MS and failing(r) == set(), r["limits"]

    # A slow first second (250 Hz, with one 8 ms gap) is excluded: the gap
    # across t0 + 1 s belongs to neither span, and the first second is
    # reported on its own.
    first = [T0 + 4 * MS * k for k in range(250) if k != 100]
    slow_start = first + [T0 + S + k * MS for k in range(14000)]
    path = write(d, "slowstart.csv", rows(slow_start))
    r = analyze(path)
    assert failing(r) == set(), r["limits"]
    assert r["gaps"]["n"] == 13999 and r["gaps"]["max_ns"] == MS
    fs = r["first_second_gaps"]
    assert fs["n"] == 248 and fs["p50_ns"] == 4 * MS and fs["max_ns"] == 8 * MS
    assert fs["above_2.5_ms"] == 248 and fs["above_5_ms"] == 1
    # Included (--skip-s 0), the same run fails the rate and every gap
    # limit: the first window holds 249 + 9000 samples.
    r = analyze(path, skip_s=0)
    assert failing(r) == {"rate", "gap_p99", "gap_p999", "gap_max"}, r
    assert r["rate"]["samples"] == 9249 and r["first_second_gaps"] == {"n": 0}

    # A 5 s run has no full 10 s window: one rate over [t0 + 1 s, last),
    # 3999 samples in 3.999602 s, marked as a short run and still judged.
    short = write(d, "short.csv", rows(wakes(5)))
    r = analyze(short)
    assert r["rate"]["short_run"] and r["rate"]["windows"] == 0
    assert r["rate"]["samples"] == 3999
    assert r["rate"]["span_ns"] == 3_999_602_000
    assert failing(r) == set(), r["limits"]
    r = analyze(write(d, "shortslow.csv", rows(wakes(5, rate_hz=985))))
    assert r["rate"]["short_run"] and failing(r) == {"rate"}, r["limits"]
    # 11 s just fits one window (it ends at t0 + 11 s <= t0 + 11.000602 s);
    # 10.9 s fits none.
    assert analyze(write(d, "w1.csv", rows(wakes(11.001))))["rate"][
        "windows"] == 1
    assert analyze(write(d, "w0.csv", rows(wakes(10.9))))["rate"]["short_run"]

    # One read failure fails only its limit (its 2 ms gap is inside every
    # gap limit); so does one in the first second (the whole run counts).
    for k in (5000, 10):
        r = analyze(write(d, f"readfail{k}.csv",
                          rows(wakes(15), read_fail={k})))
        assert failing(r) == {"read_failures"}, (k, r["limits"])
        assert r["read_failures"] == 1 and r["longest_read_failure_run"] == 1
    # Three consecutive failures: one 4 ms gap, a run of 3.
    r = analyze(write(d, "readfail3.csv",
                      rows(wakes(15), read_fail={7000, 7001, 7002})))
    assert failing(r) == {"read_failures"}, r["limits"]
    assert r["read_failures"] == 3 and r["longest_read_failure_run"] == 3
    assert r["gaps"]["max_ns"] == 4 * MS
    # One write failure fails only its limit.
    r = analyze(write(d, "writefail.csv", rows(wakes(15), write_fail={6000})))
    assert failing(r) == {"write_failures"}, r["limits"]
    assert r["write_failures"] == 1 and r["read_failures"] == 0

    # A successful read without a reply stamp falls back to read_end_ns
    # (20 us later): the gap before it grows by 20 us, the one after shrinks.
    r = analyze(write(d, "noreply.csv", rows(wakes(15), no_reply={5000})))
    assert r["gaps"]["max_ns"] == MS + READ_END - LAST_REPLY
    assert failing(r) == set(), r["limits"]
    times = rl.feedback_times(rl.load(d / "noreply.csv"))
    assert times[4999] == wakes(15)[4999] + READ_END
    assert times[4998] == wakes(15)[4998] + LAST_REPLY

    # A 60 s run: windows from t0 + 1..49 s.
    r = analyze(write(d, "long.csv", rows(wakes(60))))
    assert r["rate"]["windows"] == 49 and failing(r) == set()

    # Malformed input: exit 2 with the reason, never a verdict.
    malformed(write(d, "oldheader.csv", rows(wakes(2)),
                    header=HEADER.rsplit(",", 1)[0]), "not an x7_bus_timing")
    body = rows(wakes(3))
    body[100][6] = "1.5e6"
    malformed(write(d, "float.csv", body), "last_reply_ns is not an integer")
    body = rows(wakes(3))
    body[100][15] = 2
    malformed(write(d, "readok2.csv", body), "read_ok is 2")
    body = rows(wakes(3))
    body[100] = body[100][:-1]
    malformed(write(d, "short_row.csv", body), "19 fields")
    body = rows(wakes(3))
    body[100][7] = -2
    malformed(write(d, "stamp.csv", body), "below -1")
    body = rows(wakes(3), no_reply={101})
    body[100][7] = -1
    malformed(write(d, "notime.csv", body), "neither")
    body = rows(wakes(3))
    body[100][6] = body[99][6]
    malformed(write(d, "repeat.csv", body), "does not follow")
    body = rows(wakes(3))
    body[0][2] = -1
    malformed(write(d, "not0.csv", body), "run time zero unknown")
    malformed(write(d, "header_only.csv", []), "no rows")
    empty = d / "empty.csv"
    empty.write_text("")
    malformed(empty, "empty file")
    malformed(write(d, "brief.csv", rows(wakes(0.9))),
              "0 successful feedback samples after")
    malformed(write(d, "allfail.csv",
                    rows(wakes(3), read_fail=set(range(1001, 3001)))),
              "0 successful feedback samples after")
    malformed(write(d, "one.csv", rows([T0 + k * MS for k in range(1001)])),
              "1 successful feedback samples after")
    malformed(d / "missing.csv", "cannot read")

    # --check: 0 when every limit passes, 1 when any fails (only with
    # --check), 2 for malformed input whatever else is given.
    slow = d / "slow.csv"
    run = cli("--check", perfect)
    assert run.returncode == 0, run
    assert "verdict         PASS" in run.stdout, run.stdout
    assert "comparison:" not in run.stdout  # one log: no table
    assert cli("--check", slow).returncode == 1
    run = cli(slow)
    assert run.returncode == 0 and "verdict         FAIL (rate)" in run.stdout
    assert cli("--check", perfect, slow).returncode == 1
    assert cli("--check", perfect, d / "oldheader.csv").returncode == 2
    # The limits are options: 985 Hz passes a 980 Hz limit, and a tighter
    # p99 fails the perfect run.
    assert cli("--check", "--min-rate-hz", 980, slow).returncode == 0
    assert cli("--check", "--p99-ms", 0.999, perfect).returncode == 1
    assert cli("--window-s", 0, perfect).returncode == 2  # argparse usage
    # A short run says so.
    run = cli(short)
    assert run.returncode == 0 and "short run: no full 10 s window" in \
        run.stdout, run.stdout
    # A probe log's report and result are those of the tool before the
    # reply-paced footer findings (no outcome, no qualified verdict).
    assert set(analyze(perfect)) == PROBE_KEYS
    assert set(analyze(short)) == PROBE_KEYS
    assert cli(perfect).stdout == "\n".join([
        "perfect.csv: 15000 rows, 15000 successful feedback samples (14000 "
        "from t0 + 1 s)",
        "  rate               1000.000 Hz  >= 990 Hz    PASS  (minimum of 4 "
        "windows of 10 s: 10000 samples from t0 + 1 s)",
        "  gap p99            1.000000 ms  <= 1.1 ms    PASS  (over 13999 "
        "gaps after t0 + 1 s)",
        "  gap p99.9          1.000000 ms  <= 2.1 ms    PASS  (over 13999 "
        "gaps after t0 + 1 s)",
        "  gap max            1.000000 ms  <= 5 ms      PASS  (over 13999 "
        "gaps after t0 + 1 s)",
        "  read failures                0  == 0         PASS  (whole run)",
        "  write failures               0  == 0         PASS  (whole run)",
        "  verdict         PASS",
        "  descriptive (no verdict):",
        "    after t0 + 1 s: mean rate 999.957 Hz (13999 samples in "
        "13.999602 s); 13999 gaps, p50 1.000, p99 1.000, p99.9 1.000, max "
        "1.000 ms; > 1.5 ms: 0, > 2.5 ms: 0, > 5 ms: 0",
        "    first 1 s: 999 gaps, p50 1.000, p99 1.000, p99.9 1.000, max "
        "1.000 ms; > 1.5 ms: 0, > 2.5 ms: 0, > 5 ms: 0",
        "    longest run of consecutive read failures: 0", ""])
    run = cli(short)
    assert "verdict         PASS\n" in run.stdout, run.stdout

    # Several logs end with one comparison row each, labelled by file name.
    run = cli(perfect, slow, short)
    assert run.returncode == 0, run
    table = run.stdout.split("comparison:\n", 1)[1].splitlines()
    assert table[0].split()[:3] == ["log", "min", "rate"], table
    assert table[0].rstrip().endswith("outcome  verdict"), table
    assert table[1].startswith("perfect.csv") and table[1].endswith("PASS")
    assert table[2].startswith("slow.csv") and table[2].endswith("FAIL")
    assert table[3].startswith("short.csv") and "*" in table[3]
    # A probe log has no run outcome; its verdict cell is unqualified.
    assert [row.split()[-2:] for row in table[1:4]] == [
        ["-", "PASS"], ["-", "FAIL"], ["-", "PASS"]], table
    assert table[4].startswith("* short run"), table

    # --json holds every log's numbers and verdicts, and never overwrites.
    out = d / "limits.json"
    run = cli("--json", out, perfect, slow)
    assert run.returncode == 0, run
    doc = json.loads(out.read_text())
    assert doc["format"] == "rtctrl-rate-limits" and doc["verdict"] == "FAIL"
    assert doc["limits"]["min_rate_hz"] == 990.0
    assert [log["label"] for log in doc["logs"]] == ["perfect.csv", "slow.csv"]
    # File names only: the directories stay out of the result.
    assert [log["file"] for log in doc["logs"]] == ["perfect.csv", "slow.csv"]
    assert tmp not in out.read_text()
    assert doc["logs"][0]["verdict"] == "PASS"
    assert doc["logs"][0]["gaps"]["p999_ns"] == MS
    assert {c["name"]: c["verdict"] for c in doc["logs"][1]["limits"]} == {
        "rate": "FAIL", "gap_p99": "PASS", "gap_p999": "PASS",
        "gap_max": "PASS", "read_failures": "PASS", "write_failures": "PASS"}
    before = out.read_text()
    run = cli("--json", out, perfect)
    assert run.returncode == 2 and "refusing to overwrite" in run.stderr, run
    assert out.read_text() == before
    # Malformed input writes no JSON.
    assert cli("--json", d / "bad.json", d / "float.csv").returncode == 2
    assert not (d / "bad.json").exists()

    # Reply-paced x7_float logs. A perfect 1 kHz run of 15 s passes: every
    # row is a sample, run time zero is the first row's feedback_time, and
    # the microsecond stamps are read exactly.
    ftimes = float_times(15)
    fperfect = write_float(d, "float_perfect.csv", float_rows(ftimes))
    r = analyze(fperfect)
    assert r["source"] == "x7_float", r["source"]
    assert r["verdict"] == "PASS" and failing(r) == set(), r["limits"]
    assert r["rows"] == r["successful_samples"] == 15000
    assert r["t0_ns"] == FLOAT_T0 and r["samples_after_skip"] == 14000
    assert not r["rate"]["short_run"] and r["rate"]["samples"] == 10000
    g = r["gaps"]
    assert g["n"] == 13999 and g["p50_ns"] == g["max_ns"] == MS, g
    assert r["read_failures"] == r["write_failures"] == 0
    assert r["longest_read_failure_run"] == 0
    # A probe log of the same feedback times gives the same gaps and
    # verdicts (its t0 is the first wake, LAST_REPLY earlier).
    rp = analyze(write(d, "probe_same.csv",
                       rows([t - LAST_REPLY for t in ftimes])))
    assert rp["source"] == "x7_bus_timing"
    assert rp["gaps"] == r["gaps"] and rp["verdict"] == r["verdict"], rp
    assert rp["first_second_gaps"] == r["first_second_gaps"]
    # The same limits bite: a 6 ms gap fails only the maximum, 985 Hz
    # only the rate.
    r = analyze(write_float(d, "float_gap6.csv",
                            float_rows(shifted(ftimes, 8000, 5 * MS))))
    assert failing(r) == {"gap_max"} and r["gaps"]["max_ns"] == 6 * MS, r
    r = analyze(write_float(d, "float_slow.csv",
                            float_rows(float_times(15, rate_hz=985))))
    assert failing(r) == {"rate"}, r["limits"]
    # Failed reads leave no row: the counts come from the footer.
    body = float_rows(ftimes)
    r = analyze(write_float(d, "float_readfail.csv", body,
                            footer=float_footer(body, read_failures=2,
                                                longest=2)))
    assert failing(r) == {"read_failures"}, r["limits"]
    assert r["read_failures"] == 2 and r["longest_read_failure_run"] == 2
    r = analyze(write_float(d, "float_writefail.csv", body,
                            footer=float_footer(body, write_failures=1)))
    assert failing(r) == {"write_failures"} and r["write_failures"] == 1
    # The CLI: --check, the comparison with a probe log, the JSON source.
    assert cli("--check", fperfect).returncode == 0
    assert cli("--check", d / "float_readfail.csv").returncode == 1
    run = cli(perfect, fperfect)
    assert run.returncode == 0, run
    table = run.stdout.split("comparison:\n", 1)[1].splitlines()
    assert table[1].startswith("perfect.csv") and table[1].endswith("PASS")
    assert table[2].startswith("float_perfect.csv"), table
    assert table[2].endswith("PASS"), table
    out = d / "float.json"
    assert cli("--json", out, fperfect).returncode == 0
    doc = json.loads(out.read_text())
    assert doc["logs"][0]["source"] == "x7_float"
    assert doc["logs"][0]["verdict"] == "PASS"
    # The perfect float: a normal end, no row-less sample, the footer's
    # maximum consistent with the rows.
    r = analyze(fperfect)
    assert r["timing_verdict"] == "PASS" and r["verdict_label"] == "PASS"
    assert r["outcome"]["end"] == "observer_veto", r["outcome"]
    assert r["outcome"]["class"] == "normal" and r["fail_reasons"] == []
    assert not r["short_run"] and not r["final_sample"]["rowless"]
    assert r["footer_max_interval"] == {
        "footer_ns": MS, "shown_ns": MS, "resolution_ns": 1000,
        "relation": "consistent", "used_for_gap_max": False}

    # The row-less final sample (review finding). A clean 14 s stretch,
    # then a 12 ms interval that stopped the run (end=sample_interval)
    # before the observer wrote its row: only the footer has it, as
    # last_feedback_time_s 12 ms after the last row and as
    # max_feedback_interval_s. The sample counts and its interval is the
    # maximum: FAIL on gap max, and the outcome is named. (Read from the
    # rows alone, as before, this log passed every limit.)
    clean = float_rows(float_times(14))
    last_row = nanoseconds(clean[-1][1])
    abort = write_float(d, "float_abort.csv", clean,
                        footer=float_footer(clean, end="sample_interval",
                                            window_complete=0,
                                            last=last_row + 12 * MS,
                                            max_interval=12 * MS))
    r = analyze(abort)
    assert r["verdict"] == r["timing_verdict"] == "FAIL", r["limits"]
    assert failing(r) == {"gap_max"}, r["limits"]
    assert r["gaps"]["max_ns"] == 12 * MS and r["gaps"]["p999_ns"] == MS
    assert r["gaps"]["above_5_ms"] == 1
    assert r["rows"] == 14000 and r["successful_samples"] == 14001
    assert r["samples_after_skip"] == 13001
    assert r["final_sample"] == {"rowless": True, "time_s": 14.011,
                                 "interval_ns": 12 * MS, "evaluated": True}
    assert r["outcome"]["end"] == "sample_interval"
    assert r["outcome"]["class"] == "abnormal"
    assert r["outcome"]["description"] == "feedback interval too long"
    assert r["footer_max_interval"]["relation"] == "consistent"
    assert r["fail_reasons"] == ["gap_max", "end=sample_interval"]
    assert r["verdict_label"] == "FAIL (gap_max; run end: sample_interval)"
    run = cli("--check", abort)
    assert run.returncode == 1, run
    assert "verdict         FAIL (gap_max; run end: sample_interval)" in \
        run.stdout, run.stdout
    assert "run end         sample_interval: ABNORMAL end" in run.stdout
    assert "final sample    no row: the footer's last_feedback_time_s is " \
        "12.000000 ms after the last row" in run.stdout, run.stdout
    assert "gap max           12.000000 ms" in run.stdout, run.stdout
    # The same rows ending normally pass: the final sample decides.
    r = analyze(write_float(d, "float_clean14.csv", clean))
    assert r["verdict"] == "PASS" and r["successful_samples"] == 14000

    # end=read_failed with clean rows (readState can fail with no failed
    # read counted: the arm quiesced or escalated): every limit passes,
    # and the outcome fails the run.
    readfail_end = write_float(d, "float_end_readfail.csv", body,
                               footer=float_footer(body, end="read_failed",
                                                   window_complete=0))
    r = analyze(readfail_end)
    assert failing(r) == set() and r["timing_verdict"] == "PASS", r["limits"]
    assert r["verdict"] == "FAIL" and r["fail_reasons"] == ["end=read_failed"]
    assert r["verdict_label"] == "FAIL (run end: read_failed)"
    assert not r["final_sample"]["rowless"]
    run = cli("--check", readfail_end)
    assert run.returncode == 1, run
    assert "verdict         FAIL (run end: read_failed)" in run.stdout
    assert "longest run of consecutive read failures 0)" in run.stdout
    assert cli(readfail_end).returncode == 0  # a verdict only with --check
    # With its failed reads counted, both reasons are named.
    r = analyze(write_float(d, "float_end_readfail3.csv", body,
                            footer=float_footer(body, end="read_failed",
                                                window_complete=0,
                                                read_failures=3, longest=3)))
    assert r["fail_reasons"] == ["read_failures", "end=read_failed"]
    assert r["outcome"]["max_consecutive_read_failures"] == 3
    # Every other abnormal end fails the same way. Those the runner takes
    # before the observer (command_rejected, sequence_gap) leave a
    # row-less final sample, here 1 ms on; observer_veto with no marker
    # flag is abnormal too.
    for end, after_ns in (("step_failed", 0), ("cycle_cap", 0),
                          ("invalid_duration", 0), ("observer_veto", 0),
                          ("command_rejected", MS), ("sequence_gap", MS)):
        r = analyze(write_float(d, f"float_end_{end}.csv", body,
                                footer=float_footer(
                                    body, end=end, window_complete=0,
                                    last=ftimes[-1] + after_ns)))
        assert failing(r) == set() and r["verdict"] == "FAIL", (end, r)
        assert r["fail_reasons"] == [f"end={end}"], (end, r["fail_reasons"])
        assert r["final_sample"]["rowless"] == (after_ns > 0), end
        assert r["successful_samples"] == 15000 + (after_ns > 0), end
        if end == "observer_veto":
            assert r["outcome"]["description"] == (
                "the observer stopped the run with none of window_complete, "
                "marker_timeout and operator_end"), r["outcome"]
    # backward_clock: the offending sample went back in time, so the
    # footer's last stamp precedes the last row's: accepted, no interval,
    # FAIL on the outcome.
    r = analyze(write_float(d, "float_end_backward.csv", body,
                            footer=float_footer(body, end="backward_clock",
                                                window_complete=0,
                                                last=ftimes[-1] - 3 * MS)))
    assert failing(r) == set() and r["fail_reasons"] == ["end=backward_clock"]
    assert not r["final_sample"]["rowless"] and r["successful_samples"] == 15000
    # completed (a feel-check's normal end): the sample that reached the
    # duration has no row; it counts, and the run passes.
    r = analyze(write_float(d, "float_end_completed.csv", body,
                            footer=float_footer(body, end="completed",
                                                window_complete=0,
                                                last=ftimes[-1] + MS)))
    assert r["verdict_label"] == "PASS" and r["outcome"]["class"] == "normal"
    assert r["final_sample"]["rowless"] and r["successful_samples"] == 15001

    # A normal short run: a float with a 5 s window after its marker ends
    # about 8 s in (observer_veto, window_complete=1), with no full 10 s
    # window after the first second. Its rate is a short-run measurement,
    # judged against the same limit: PASS (short run), --check exits 0.
    sbody = float_rows(float_times(8))
    fshort = write_float(d, "float_short.csv", sbody)
    r = analyze(fshort)
    assert r["verdict"] == "PASS" and r["short_run"] and r["rate"]["short_run"]
    assert r["outcome"]["class"] == "normal" and r["fail_reasons"] == []
    assert r["verdict_label"] == "PASS (short run)"
    run = cli("--check", fshort)
    assert run.returncode == 0, run
    assert "verdict         PASS (short run)" in run.stdout, run.stdout
    assert "short run: no full 10 s window" in run.stdout
    # A short run can fail.
    r = analyze(write_float(d, "float_shortslow.csv",
                            float_rows(float_times(8, rate_hz=985))))
    assert r["verdict_label"] == "FAIL (rate; short run)", r["verdict_label"]

    # A marker timeout: no marker within 8 s (observer_veto,
    # marker_timeout=1). A void attempt, not a loop failure: the timing
    # verdict stands, labelled, and --check exits 0 on its PASS.
    tbody = float_rows(float_times(8.002))
    ftimeout = write_float(d, "float_timeout.csv", tbody,
                           footer=float_footer(tbody, window_complete=0,
                                               marker_timeout=1, released=0))
    r = analyze(ftimeout)
    assert r["verdict"] == r["timing_verdict"] == "PASS", r
    assert r["outcome"]["class"] == "void" and r["fail_reasons"] == []
    assert r["verdict_label"] == "PASS (marker timeout: void attempt; " \
        "short run)", r["verdict_label"]
    run = cli("--check", ftimeout)
    assert run.returncode == 0, run
    assert "run end         observer_veto (window_complete=0, " \
        "marker_timeout=1, operator_end=0): MARKER TIMEOUT" in run.stdout, \
        run.stdout
    # The operator ended the run with a second ENTER (observer_veto,
    # operator_end=1): a normal end, like a completed window. The timing
    # verdict decides, unlabelled by the end.
    fop = write_float(d, "float_operator_end.csv", tbody,
                      footer=float_footer(tbody, window_complete=0,
                                          operator_end=1))
    r = analyze(fop)
    assert r["verdict"] == r["timing_verdict"] == "PASS", r
    assert r["outcome"]["class"] == "normal" and r["fail_reasons"] == []
    assert r["outcome"]["operator_end"] == 1, r["outcome"]
    assert r["outcome"]["window_complete"] == 0, r["outcome"]
    assert r["outcome"]["description"] == \
        "the operator ended the run (second ENTER)", r["outcome"]
    assert r["verdict_label"] == "PASS (short run)", r["verdict_label"]
    assert rl.outcome_cell(r) == "operator_end"
    run = cli("--check", fop)
    assert run.returncode == 0, run
    assert "run end         observer_veto (window_complete=0, " \
        "marker_timeout=0, operator_end=1): normal end (the operator ended " \
        "the run (second ENTER)" in run.stdout, run.stdout
    # A completed window reads as such in the table, not as operator_end.
    assert rl.outcome_cell(analyze(fshort)) == "window_complete"
    # A run the loop stopped is no void attempt, and its description names
    # the arm's stop.
    r = analyze(write_float(d, "float_stop_abort.csv", tbody,
                            footer=float_footer(
                                tbody, end="read_failed", window_complete=0,
                                released=0, stop="feedback_gap")))
    assert r["verdict"] == "FAIL" and r["outcome"]["class"] == "abnormal"
    assert r["outcome"]["description"] == \
        "feedback read failed (arm stop: feedback_gap)", r["outcome"]

    # The footer's maximum larger than any interval the rows show (more
    # than the 1 us stamp resolution): an interval without its rows. It
    # is the maximum the gap max limit judges, and the report says so.
    def footer_max(name, ns):
        return analyze(write_float(d, name, body, footer=float_footer(
            body, max_interval=ns)))

    r = footer_max("float_fmax3.csv", 3 * MS)
    assert failing(r) == set() and r["gaps"]["max_ns"] == MS, r["limits"]
    assert {c["name"]: c["value"] for c in r["limits"]}["gap_max"] == 3.0
    assert r["footer_max_interval"]["relation"] == "footer_larger"
    assert r["footer_max_interval"]["used_for_gap_max"]
    assert r["verdict_label"] == "PASS (gap max from the footer)"
    r = footer_max("float_fmax7.csv", 7 * MS)
    assert failing(r) == {"gap_max"}, r["limits"]
    assert r["verdict_label"] == "FAIL (gap_max; gap max from the footer)"
    run = cli("--check", d / "float_fmax7.csv")
    assert run.returncode == 1 and "an interval without its rows" in \
        run.stdout, run.stdout
    # Within the resolution the two agree; one nanosecond past it they
    # do not.
    r = footer_max("float_fmax_edge.csv", MS + 1000)
    assert r["footer_max_interval"]["relation"] == "consistent"
    assert r["verdict_label"] == "PASS"
    r = footer_max("float_fmax_over.csv", MS + 1001)
    assert r["footer_max_interval"]["used_for_gap_max"]
    assert {c["name"]: c["value"] for c in r["limits"]}["gap_max"] == 1.001001
    # A footer maximum below the rows' (a missing row): reported, and the
    # rows' larger value stands.
    r = footer_max("float_fmax_low.csv", MS // 2)
    assert r["footer_max_interval"]["relation"] == "rows_larger"
    assert r["verdict_label"] == "PASS" and r["gaps"]["max_ns"] == MS
    # The footer covers the whole run: a long interval in the first second
    # matches it, and stays out of the limits.
    first = [FLOAT_T0 + k * MS for k in range(500)]
    first += [first[-1] + 8 * MS + k * MS for k in range(15000)]
    fbody = float_rows(first)
    r = analyze(write_float(d, "float_fmax_first.csv", fbody))
    assert r["footer_max_interval"]["footer_ns"] == 8 * MS
    assert r["footer_max_interval"]["relation"] == "consistent"
    assert r["verdict_label"] == "PASS" and r["gaps"]["max_ns"] == MS

    # Footer keys this tool does not know are tolerated and listed; every
    # key x7_float writes is known.
    assert analyze(fperfect)["outcome"]["extra_footer"] == {}
    r = analyze(write_float(d, "float_extra.csv", body, footer=float_footer(
        body, extra=[("stop_reason", "none")])))
    assert r["verdict_label"] == "PASS"
    assert r["outcome"]["extra_footer"] == {"stop_reason": "none"}
    assert "footer extras   stop_reason=none" in cli(
        d / "float_extra.csv").stdout

    # The comparison table's outcome column ("-" for a probe log) and
    # verdict cells, its max cell from the footer marked.
    run = cli(perfect, abort, fshort, ftimeout, d / "float_fmax3.csv", fop)
    assert run.returncode == 0, run
    table = run.stdout.split("comparison:\n", 1)[1].splitlines()
    assert table[0].split()[-2:] == ["outcome", "verdict"], table
    cells = [line.split("  ") for line in table[1:7]]
    cells = [[c.strip() for c in row if c.strip()] for row in cells]
    assert cells[0][0] == "perfect.csv" and cells[0][-2:] == ["-", "PASS"]
    assert cells[1][0] == "float_abort.csv", cells[1]
    assert cells[1][-2:] == ["sample_interval (abnormal)", "FAIL"], cells[1]
    assert cells[1][6] == "12.000", cells[1]
    assert cells[2][-2:] == ["window_complete", "PASS (short run)"], cells[2]
    assert cells[2][1].endswith("*"), cells[2]
    assert cells[3][-2:] == ["marker_timeout (void)", "PASS (short run)"]
    assert cells[4][6] == "3.000^", cells[4]
    assert cells[4][-1] == "PASS (gap max from the footer)", cells[4]
    assert cells[5][0] == "float_operator_end.csv", cells[5]
    assert cells[5][-2:] == ["operator_end", "PASS (short run)"], cells[5]
    assert table[7].startswith("* short run") and table[8].startswith("^ ")

    # --json: the reply-paced keys; a probe log keeps exactly its own.
    out = d / "reply.json"
    assert cli("--json", out, perfect, abort, fshort, ftimeout).returncode == 0
    doc = json.loads(out.read_text())
    assert doc["verdict"] == "FAIL"
    probe, fa, fs, ft = doc["logs"]
    assert set(probe) == PROBE_KEYS | {"file", "label"}, set(probe)
    reply_keys = {"timing_verdict", "verdict_label", "fail_reasons",
                  "short_run", "outcome", "final_sample",
                  "footer_max_interval"}
    assert set(fa) == PROBE_KEYS | {"file", "label"} | reply_keys, set(fa)
    assert fa["verdict"] == "FAIL" and fa["timing_verdict"] == "FAIL"
    assert fa["fail_reasons"] == ["gap_max", "end=sample_interval"]
    assert fa["outcome"]["end"] == "sample_interval"
    assert fa["outcome"]["class"] == "abnormal"
    assert fa["final_sample"]["interval_ns"] == 12 * MS
    assert fa["gaps"]["max_ns"] == 12 * MS
    assert fs["short_run"] is True and fs["verdict"] == "PASS"
    assert fs["verdict_label"] == "PASS (short run)"
    assert ft["outcome"]["class"] == "void" and ft["verdict"] == "PASS"

    # Malformed x7_float logs: exit 2 with the reason, never a verdict.
    grid_head = [c for c in FLOAT_HEAD if not c.startswith(
        ("# loop:", "# reply_loop:"))]
    malformed(write_float(d, "float_grid.csv", body, head=grid_head,
                          footer=[]), "without '# loop: reply'")
    malformed(write_float(d, "float_header.csv", body,
                          header=FLOAT_HEADER.rsplit(",", 1)[0]),
              "column header")
    bad = float_rows(ftimes)
    bad[5] = bad[5][:-1]
    # 7 comment lines, the column header, then data rows from line 9.
    malformed(write_float(d, "float_fields.csv", bad),
              "line 14: 83 fields, expected 84")
    for value in ("1e3", "nan", "-1.000000", "68000.5x", ""):
        bad = float_rows(ftimes)
        bad[100][1] = value
        malformed(write_float(d, "float_time.csv", bad),
                  "feedback_time is not a decimal number")
    bad = float_rows(ftimes)
    bad[100][1] = bad[99][1]
    malformed(write_float(d, "float_repeat.csv", bad), "does not follow")
    malformed(write_float(d, "float_nofooter.csv", body, footer=[]),
              "no '# reply_paced:' footer")
    malformed(write_float(d, "float_nokey.csv", body,
                          footer=["# reply_paced: read_failures=0 "
                                  "write_failures=0"]),
              "footer: no max_consecutive_read_failures")
    malformed(write_float(d, "float_negative.csv", body,
                          footer=float_footer(body, read_failures=-1)),
              "read_failures is not a nonnegative integer")
    malformed(write_float(d, "float_twice.csv", body,
                          footer=float_footer(body) + float_footer(body)),
              "repeated")
    malformed(write_float(d, "float_token.csv", body,
                          footer=float_footer(body)
                          + ["# reply_paced: oops"]),
              "malformed key=value")
    malformed(write_float(d, "float_trailing.csv", body,
                          footer=["# another comment"] + float_footer(body)),
              "unexpected trailing line")
    malformed(write_float(d, "float_norows.csv", []), "no rows")
    # x7_pd's log (the wrist PD on x7_float's skeleton): five more columns
    # and a "# pd_summary:" line after the footer. Read as the float's, with
    # the same verdicts; the summary must be its last line, and an
    # x7_float log never carries one.
    pd_body = [r + ["0.100000", "0.000000", "0.000000", "0.0000", "0"]
               for r in float_rows(ftimes)]
    pd_summary = ["# pd_summary: clamped_updates=0 move_started=0 "
                  "move_t0=-1"]
    fpd = write_float(d, "pd_perfect.csv", pd_body, header=PD_HEADER,
                      footer=float_footer(pd_body) + pd_summary)
    rpd, rf = analyze(fpd), analyze(fperfect)
    assert rpd["source"] == "x7_float" and rpd["verdict"] == "PASS", rpd
    for key in ("rows", "t0_ns", "gaps", "rate", "outcome", "verdict_label"):
        assert rpd[key] == rf[key], (key, rpd[key], rf[key])
    assert cli("--check", fpd).returncode == 0
    # The summary of a PD anchored at the release (more keys) reads the
    # same: its content is check_float_log.py's to judge.
    pd_release_summary = [
        pd_summary[0] + " engaged=1 engage_t=3.456789 move_amplitude=-0.3 "
        "move_refused=0 limiter_clamped_rows=0 limiter_gated_rows=0"]
    fpd_release = write_float(d, "pd_release.csv", pd_body, header=PD_HEADER,
                              footer=float_footer(pd_body)
                              + pd_release_summary)
    rpd_release = analyze(fpd_release)
    for key in ("source", "verdict", "rows", "t0_ns", "gaps", "rate",
                "outcome", "verdict_label"):
        assert rpd_release[key] == rpd[key], (key, rpd_release[key], rpd[key])
    assert cli("--check", fpd_release).returncode == 0
    # Since the motion stop, its summary follows the PD's as the last line:
    # read the same; alone, or before the PD's, it is malformed.
    motion_stop_summary = [
        "# motion_stop_summary: stopped=0 kind=none joint=-1 value=0.000000 "
        "limit=0.000000 t=-1 armed=1 max_displacement_rad="
        "0,0,0,0,0,0,0 max_speed_rad_s=0,0,0,0,0,0,0"]
    fpd_stop = write_float(d, "pd_motion_stop.csv", pd_body, header=PD_HEADER,
                           footer=float_footer(pd_body) + pd_release_summary
                           + motion_stop_summary)
    rpd_stop = analyze(fpd_stop)
    for key in ("source", "verdict", "rows", "t0_ns", "gaps", "rate",
                "outcome", "verdict_label"):
        assert rpd_stop[key] == rpd[key], (key, rpd_stop[key], rpd[key])
    malformed(write_float(d, "pd_stop_only.csv", pd_body, header=PD_HEADER,
                          footer=float_footer(pd_body)
                          + motion_stop_summary),
              "an x7_pd log whose last line is not its '# pd_summary:' line")
    malformed(write_float(d, "pd_stop_first.csv", pd_body, header=PD_HEADER,
                          footer=float_footer(pd_body) + motion_stop_summary
                          + pd_release_summary),
              "unexpected trailing line")
    malformed(write_float(d, "pd_nosummary.csv", pd_body, header=PD_HEADER),
              "an x7_pd log whose last line is not its '# pd_summary:' line")
    malformed(write_float(d, "pd_early_summary.csv", pd_body,
                          header=PD_HEADER,
                          footer=pd_summary + float_footer(pd_body)),
              "an x7_pd log whose last line is not its '# pd_summary:' line")
    malformed(write_float(d, "pd_narrow.csv", float_rows(ftimes),
                          header=PD_HEADER,
                          footer=float_footer(body) + pd_summary),
              "line 9: 84 fields, expected 89")
    malformed(write_float(d, "float_pd_summary.csv", body,
                          footer=float_footer(body) + pd_summary),
              "unexpected trailing line")
    # x7_pd --breakaway (the breakaway probe): four more columns, and its
    # "# probe_summary:" line between the PD's summary and the motion
    # stop's. Read as the float's, with the same verdicts; without that
    # line, or with it elsewhere, it is malformed, and so is a PD log (five
    # columns) that carries one.
    probe_body = [r + ["-0.012334", "0.000000", "0", "1"] for r in pd_body]
    probe_summary = [
        "# probe_summary: state=onset sign=+1 t_start=3.448101 "
        "t_ramp=5.449047 t_end=9.270828 steps_held=7 last_still_nm=0.175000 "
        "onset_nm=0.200000 t_onset=9.265569 other_joint=-1 "
        "peak_after_rad=0.019942 gravity_at_ramp_nm=-0.012334 "
        "q_still=0,0,0,0,0,0,0"]
    fprobe = write_float(d, "probe.csv", probe_body, header=PROBE_HEADER,
                         footer=float_footer(probe_body) + pd_release_summary
                         + probe_summary + motion_stop_summary)
    rprobe = analyze(fprobe)
    for key in ("source", "verdict", "rows", "t0_ns", "gaps", "rate",
                "outcome", "verdict_label"):
        assert rprobe[key] == rpd[key], (key, rprobe[key], rpd[key])
    assert cli("--check", fprobe).returncode == 0
    # Since the upper-arm twist's own limit: the servos' temperatures
    # between the probe's summary and the motion stop's are passed over;
    # the line anywhere else, or in a PD log, is an unexpected line.
    temperature = ["# servo_temperature_c: start=35,35,35,35,35,35,35,35 "
                   "end=36,35,35,35,35,35,35,35"]
    ftemp = write_float(d, "probe_temperature.csv", probe_body,
                        header=PROBE_HEADER,
                        footer=float_footer(probe_body) + pd_release_summary
                        + probe_summary + temperature + motion_stop_summary)
    rtemp = analyze(ftemp)
    for key in ("verdict", "rows", "t0_ns", "gaps", "rate", "outcome",
                "verdict_label"):
        assert rtemp[key] == rprobe[key], (key, rtemp[key], rprobe[key])
    assert cli("--check", ftemp).returncode == 0
    malformed(write_float(d, "probe_temperature_first.csv", probe_body,
                          header=PROBE_HEADER,
                          footer=float_footer(probe_body) + pd_release_summary
                          + temperature + probe_summary + motion_stop_summary),
              "an x7_pd log whose last line is not its '# pd_summary:' line")
    malformed(write_float(d, "pd_temperature.csv", pd_body,
                          header=PD_HEADER,
                          footer=float_footer(pd_body) + pd_release_summary
                          + temperature + motion_stop_summary),
              "an x7_pd log whose last line is not its '# pd_summary:' line")
    malformed(write_float(d, "probe_nosummary.csv", probe_body,
                          header=PROBE_HEADER,
                          footer=float_footer(probe_body) + pd_release_summary
                          + motion_stop_summary),
              "an x7_pd breakaway-probe log without its '# probe_summary:' "
              "line after its '# pd_summary:' line")
    malformed(write_float(d, "probe_summary_last.csv", probe_body,
                          header=PROBE_HEADER,
                          footer=float_footer(probe_body) + pd_release_summary
                          + motion_stop_summary + probe_summary),
              "an x7_pd log whose last line is not its '# pd_summary:' line")
    malformed(write_float(d, "pd_probe_summary.csv", pd_body,
                          header=PD_HEADER,
                          footer=float_footer(pd_body) + pd_release_summary
                          + probe_summary + motion_stop_summary),
              "an x7_pd log whose last line is not its '# pd_summary:' line")
    malformed(write_float(d, "probe_narrow.csv", pd_body,
                          header=PROBE_HEADER,
                          footer=float_footer(pd_body) + pd_release_summary
                          + probe_summary + motion_stop_summary),
              "line 9: 89 fields, expected 93")
    # Since the two-direction probe: a fifth column (probe_leg), and a
    # two-direction log's "# probe_summary2:" line right after its
    # "# probe_summary:" line. Both forms read as the four-column log, with
    # the same verdicts; the second summary anywhere else, or in a log
    # without the probe_leg column, is malformed.
    leg_body = [r + ["1"] for r in probe_body]
    probe_summary2 = [
        "# probe_summary2: state=ceiling sign=-1 t_start=9.270828 "
        "t_ramp=11.271000 t_end=13.271000 steps_held=4 "
        "undetected_nm=0.100000 detected_nm=0.000000 t_onset=-1 pending=0 "
        "t_pending=-1 other_joint=-1 peak_after_rad=0.000000 "
        "gravity_at_ramp_nm=-0.012334 q_still=0,0,0,0,0,0,0 "
        "q_release=0,0,0,0,0,0,0 excursion_rad=0.000000 gate_joint=-1 "
        "gate_diff=0.000000"]
    for name, footer in (
            ("probe_leg1.csv", probe_summary),
            ("probe_leg2.csv", probe_summary + probe_summary2)):
        fleg = write_float(d, name, leg_body, header=PROBE_LEG_HEADER,
                           footer=float_footer(leg_body) + pd_release_summary
                           + footer + motion_stop_summary)
        rleg = analyze(fleg)
        for key in ("source", "verdict", "rows", "t0_ns", "gaps", "rate",
                    "outcome", "verdict_label"):
            assert rleg[key] == rpd[key], (name, key, rleg[key], rpd[key])
        assert cli("--check", fleg).returncode == 0, name
    malformed(write_float(d, "probe_summary2_first.csv", leg_body,
                          header=PROBE_LEG_HEADER,
                          footer=float_footer(leg_body) + pd_release_summary
                          + probe_summary2 + probe_summary
                          + motion_stop_summary),
              "an x7_pd log whose last line is not its '# pd_summary:' line")
    malformed(write_float(d, "probe_summary2_alone.csv", leg_body,
                          header=PROBE_LEG_HEADER,
                          footer=float_footer(leg_body) + pd_release_summary
                          + probe_summary2 + motion_stop_summary),
              "an x7_pd breakaway-probe log without its '# probe_summary:' "
              "line after its '# pd_summary:' line")
    malformed(write_float(d, "probe_summary2_no_leg.csv", probe_body,
                          header=PROBE_HEADER,
                          footer=float_footer(probe_body) + pd_release_summary
                          + probe_summary + probe_summary2
                          + motion_stop_summary),
              "an x7_pd breakaway-probe log without its '# probe_summary:' "
              "line after its '# pd_summary:' line")
    malformed(write_float(d, "probe_leg_narrow.csv", probe_body,
                          header=PROBE_LEG_HEADER,
                          footer=float_footer(probe_body) + pd_release_summary
                          + probe_summary + motion_stop_summary),
              "line 9: 93 fields, expected 94")
    malformed(write_float(d, "float_brief.csv",
                          float_rows(float_times(0.9))),
              "0 successful feedback samples after")
    # The footer keys the verdict needs. x7_float writes every one of
    # them, so a log without one cannot be judged: exit 2.
    mbody = float_rows(float_times(3))
    for key in ("last_feedback_time_s", "max_feedback_interval_s", "end",
                "window_complete", "marker_timeout", "operator_end"):
        malformed(write_float(d, f"float_no_{key}.csv", mbody,
                              footer=float_footer(mbody, drop={key})),
                  f"footer: no {key} (a reply-paced log cannot be judged")
    # A run that ended in its first second is no gap to evaluate, and the
    # message names its end.
    malformed(write_float(d, "float_brief_abort.csv",
                          float_rows(float_times(0.5)),
                          footer=float_footer(float_rows(float_times(0.5)),
                                              end="sample_interval",
                                              window_complete=0)),
              "no gap to evaluate (the run ended on sample_interval)")
    malformed(write_float(d, "float_end_unknown.csv", mbody,
                          footer=float_footer(mbody, end="exploded")),
              "footer: unknown end='exploded'")
    malformed(write_float(d, "float_flag2.csv", mbody,
                          footer=float_footer(mbody, window_complete=2)),
              "window_complete is '2', not 0 or 1")
    malformed(write_float(d, "float_op_flag2.csv", mbody,
                          footer=float_footer(mbody, window_complete=0,
                                              operator_end=2)),
              "operator_end is '2', not 0 or 1")
    malformed(write_float(d, "float_flags.csv", mbody,
                          footer=float_footer(mbody, marker_timeout=1)),
              "both window_complete=1 and marker_timeout=1")
    malformed(write_float(d, "float_op_flags.csv", mbody,
                          footer=float_footer(mbody, operator_end=1)),
              "both window_complete=1 and operator_end=1")
    malformed(write_float(d, "float_op_timeout.csv", mbody,
                          footer=float_footer(mbody, window_complete=0,
                                              marker_timeout=1,
                                              operator_end=1)),
              "both marker_timeout=1 and operator_end=1")
    malformed(write_float(d, "float_all_flags.csv", mbody,
                          footer=float_footer(mbody, marker_timeout=1,
                                              operator_end=1)),
              "all of window_complete=1 and marker_timeout=1 and "
              "operator_end=1")
    malformed(write_float(d, "float_flag_end.csv", mbody,
                          footer=float_footer(mbody, end="completed")),
              "contradictory end: end=completed with a marker flag set")
    malformed(write_float(d, "float_op_end.csv", mbody,
                          footer=float_footer(mbody, end="completed",
                                              window_complete=0,
                                              operator_end=1)),
              "contradictory end: end=completed with a marker flag set")
    malformed(write_float(d, "float_last_early.csv", mbody,
                          footer=float_footer(
                              mbody, last=nanoseconds(mbody[-1][1]) - MS)),
              "precedes the last row's feedback_time")
    def with_value(key, value):
        """The consistent footer with one key's value replaced."""
        return [re.sub(rf"(?<= ){key}=\S+", f"{key}={value}", line)
                for line in float_footer(mbody)]

    for key, value in (("last_feedback_time_s", "nan"),
                       ("last_feedback_time_s", "-3.000000"),
                       ("max_feedback_interval_s", "1e-3")):
        malformed(write_float(d, "float_time_bad.csv", mbody,
                              footer=with_value(key, value)),
                  f"footer: {key} is not a decimal number of seconds")
    malformed(write_float(d, "float_cycle_bad.csv", mbody,
                          footer=with_value("end_cycle", "x")),
              "end_cycle is not an integer")

print("rate limits regressions OK")
