#!/usr/bin/env python3
"""Regressions for rate_limits.py, run under ctest.

Synthetic x7_bus_timing logs with known feedback times: each limit's pass
and fail (and that a failure in one leaves the others passing), the first
second's exclusion, the short-run path, the read_end_ns fallback, exact
nearest-rank percentiles, malformed input (exit 2, never PASS), --check,
the comparison table and the JSON output. Synthetic reply-paced x7_float
logs: detection by their comment lines, exact feedback_time reading, the
footer's failure counts, the same verdicts as a probe log of the same
feedback times, and their malformed forms.
"""

import importlib.util
import json
import pathlib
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


# The x7_float column header, pinned here as above.
FLOAT_HEADER = (
    "t,feedback_time,feedback_seq,submitted_seq,submission_time,accepted,"
    "applied_valid,applied_seq,latest_apply_time,"
    "feedback_minus_latest_apply,released,operator_event") + "".join(
    f",q{i},dqservo{i},tau_meas{i},tau_request{i},tau_applied{i},"
    f"clamped{i},gated{i},goal_cnt{i},present_cnt{i}" for i in range(8))
assert rl.FLOAT_HEADER == FLOAT_HEADER.split(",")
FLOAT_HEAD = ["# run_mode: demonstration", "# loop: reply",
              "# reply_loop: nominal_period_s=0.001 rt_priority=80 rt_cpu=3",
              "# duration_s: 20.0", "# evaluation_window_s: 5",
              "# events per row: ...",
              "# command_torque_scale: 0.810455 0.669167 0.810455 0.810455 "
              "0.810455 0.810455 0.810455 0.810455"]
FLOAT_T0 = 68000 * S + 123_000  # feedback_time of the first row [ns]


def float_footer(read_failures=0, write_failures=0, longest=0):
    return [f"# reply_paced: cycles=1 read_failures={read_failures} "
            f"max_consecutive_read_failures={longest} "
            f"write_failures={write_failures}",
            "# reply_paced: end=observer_veto rows=1"]


def seconds(ns):
    """Integer nanoseconds as the app prints them (%.6f seconds)."""
    assert ns % 1000 == 0, ns
    return f"{ns // S}.{ns % S // 1000:06d}"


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
    lines += float_footer() if footer is None else footer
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

    # Several logs end with one comparison row each, labelled by file name.
    run = cli(perfect, slow, short)
    assert run.returncode == 0, run
    table = run.stdout.split("comparison:\n", 1)[1].splitlines()
    assert table[0].split()[:3] == ["log", "min", "rate"], table
    assert table[0].rstrip().endswith("verdict"), table
    assert table[1].startswith("perfect.csv") and table[1].endswith("PASS")
    assert table[2].startswith("slow.csv") and table[2].endswith("FAIL")
    assert table[3].startswith("short.csv") and "*" in table[3]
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
                            footer=float_footer(read_failures=2, longest=2)))
    assert failing(r) == {"read_failures"}, r["limits"]
    assert r["read_failures"] == 2 and r["longest_read_failure_run"] == 2
    r = analyze(write_float(d, "float_writefail.csv", body,
                            footer=float_footer(write_failures=1)))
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
                          footer=float_footer(read_failures=-1)),
              "read_failures is not a nonnegative integer")
    malformed(write_float(d, "float_twice.csv", body,
                          footer=float_footer() + float_footer()),
              "repeated")
    malformed(write_float(d, "float_token.csv", body,
                          footer=float_footer() + ["# reply_paced: oops"]),
              "malformed key=value")
    malformed(write_float(d, "float_trailing.csv", body,
                          footer=["# another comment"] + float_footer()),
              "unexpected trailing line")
    malformed(write_float(d, "float_norows.csv", []), "no rows")
    malformed(write_float(d, "float_brief.csv",
                          float_rows(float_times(0.9))),
              "0 successful feedback samples after")

print("rate limits regressions OK")
