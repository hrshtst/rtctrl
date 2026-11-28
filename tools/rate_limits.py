#!/usr/bin/env python3
"""Check near-1 kHz loop logs against the feedback limits.

Reads one or more x7_bus_timing probe logs (one row per bus cycle; every
_ns column is nanoseconds on one monotonic clock since the run's start,
-1 where not recorded) or reply-paced x7_float logs (x7_float --loop
reply; see below) and evaluates the acceptance limits agreed with the
owner for a near-1 kHz feedback loop, PASS or FAIL per limit:

  rate      at least --min-rate-hz (990) successful feedback samples per
            second, averaged over every --window-s (10 s) window after
            the first --skip-s (1 s) of the run;
  gaps      the time between consecutive successful feedback samples
            after the first second: p99 at most --p99-ms (1.1), p99.9 at
            most --p999-ms (2.1), maximum at most --max-gap-ms (5);
  failures  no read failure and no write failure over the whole run.

Definitions:
  - a row is a successful feedback sample when read_ok is 1; its
    feedback time is last_reply_ns when recorded (>= 0), otherwise
    read_end_ns;
  - run time zero (t0) is the first row's wake_ns. A sample is after the
    first second when its feedback time is at least t0 + --skip-s, and a
    gap is evaluated when both of its samples are;
  - windows [start, start + --window-s) start at t0 + --skip-s and step
    by 1 s. A window counts only when it ends no later than the last
    feedback time; its rate is the number of samples in it over its
    length, and the rate limit applies to the minimum over the windows.
    A run too short for one window is a short run: its single rate is
    the number of samples in [t0 + --skip-s, last feedback time) over
    that span (the half-open convention of the windows), judged against
    the same limit;
  - percentiles are exact nearest-rank values over the evaluated gaps
    (the value at rank ceil(q n) of the n sorted gaps);
  - a read failure is a row with read_ok 0, a write failure a row with
    write_ok 0.

Also reported, without a verdict: the median gap, the evaluated gaps
above 1.5 ms, 2.5 ms and 5 ms, the longest run of consecutive read
failures, the row count, the mean rate after the first second (the
short-run formula over the whole run) and the same gap statistics for
the first second alone.

A reply-paced x7_float log is recognized by its leading comment lines
(it starts with "#" and carries "# loop: reply"). Each data row is one
successful feedback sample (failed reads leave no row), its feedback time
the feedback_time column (seconds on the arm's monotonic clock, printed to
the microsecond, read exactly). Run time zero is the first row's
feedback_time. The read and write failure counts, and the longest run of
consecutive read failures, come from the footer the app writes after the
run ("# reply_paced: key=value ..." lines: read_failures, write_failures,
max_consecutive_read_failures).

Malformed input is an error (exit status 2), never a PASS: a header
other than x7_bus_timing's, a missing or non-integer field, read_ok or
write_ok other than 0 or 1, a stamp below -1, a first row without
wake_ns, a successful sample with no feedback time, feedback times that
do not increase, or fewer than two successful samples after the first
second (no gap to evaluate). For an x7_float log: a log without
"# loop: reply" (the 100 Hz grid loop), a column header other than the
app's, a row with another field count or a feedback_time that is not a
finite decimal number, or a missing or malformed footer. Otherwise the
exit status is 0, or with
--check 1 when any limit of any log fails. --json writes every number
and verdict to a new file (never over an existing one), naming each log
by its file name only. With several logs the report ends with one
comparison row per log.

  uv run --project tools python tools/rate_limits.py [--check] \\
      [--json OUT.json] run1.csv [run2.csv ...]
"""

from __future__ import annotations

import argparse
import bisect
import csv
import json
import math
import pathlib
import re
import sys
from fractions import Fraction
from typing import NamedTuple

HEADER = (
    "cycle,scheduled_wake_ns,wake_ns,read_start_ns,instr_return_ns,"
    "first_reply_ns,last_reply_ns,read_end_ns,limit_start_ns,"
    "bus_write_start_ns,write_return_ns,drain_return_ns,ack_return_ns,"
    "completion_upper_ns,cycle_end_ns,read_ok,write_ok,ack_ok,"
    "skipped_periods,read_len").split(",")
COLUMN = {name: i for i, name in enumerate(HEADER)}
# The stamp columns are contiguous: scheduled_wake_ns .. cycle_end_ns.
STAMPS = slice(COLUMN["scheduled_wake_ns"], COLUMN["cycle_end_ns"] + 1)
assert all(name.endswith("_ns") for name in HEADER[STAMPS])
assert sum(name.endswith("_ns") for name in HEADER) == len(HEADER[STAMPS])

# The x7_float log's column header (shared columns, then nine per joint
# for its eight joints).
FLOAT_HEADER = (
    "t,feedback_time,feedback_seq,submitted_seq,submission_time,accepted,"
    "applied_valid,applied_seq,latest_apply_time,"
    "feedback_minus_latest_apply,released,operator_event").split(",") + [
    f"{c}{i}" for i in range(8)
    for c in ("q", "dqservo", "tau_meas", "tau_request", "tau_applied",
              "clamped", "gated", "goal_cnt", "present_cnt")]
FLOAT_TIME = FLOAT_HEADER.index("feedback_time")
REPLY_MARK = "# loop: reply"
FOOTER_PREFIX = "# reply_paced:"
FOOTER_COUNTS = ("read_failures", "write_failures",
                 "max_consecutive_read_failures")

NS_PER_S = 1_000_000_000
NS_PER_MS = 1_000_000
WINDOW_STEP_NS = NS_PER_S
# Nearest-rank quantiles as exact fractions (numerator, denominator).
P50, P99, P999 = (1, 2), (99, 100), (999, 1000)
# Descriptive gap thresholds, counted strictly above: (label in ms, ns).
ABOVE = (("1.5", 1_500_000), ("2.5", 2_500_000), ("5", 5_000_000))


class Limits(NamedTuple):
    """The agreed limits and the evaluation span (the CLI defaults)."""
    min_rate_hz: float = 990.0
    p99_ms: float = 1.1
    p999_ms: float = 2.1
    max_gap_ms: float = 5.0
    skip_s: float = 1.0
    window_s: float = 10.0


class LogError(Exception):
    """Malformed input; reported with exit status 2, never a verdict."""


def first_line(path: pathlib.Path) -> str:
    """The file's first line ("" when empty), to tell the log kinds
    apart."""
    try:
        with open(path, newline="") as stream:
            return stream.readline()
    except OSError as e:
        raise LogError(f"cannot read: {e.strerror or e}") from None
    except UnicodeDecodeError as e:
        raise LogError(f"not a CSV text file: {e}") from None


def load(path: pathlib.Path) -> dict:
    """The columns this tool uses, after checking every field of every
    row: an x7_bus_timing log, or (leading comment lines) an x7_float
    log."""
    if first_line(path).startswith("#"):
        return load_float(path)
    wake: list[int] = []
    last_reply: list[int] = []
    read_end: list[int] = []
    read_ok: list[int] = []
    write_ok: list[int] = []
    i_wake, i_last, i_end = (COLUMN["wake_ns"], COLUMN["last_reply_ns"],
                             COLUMN["read_end_ns"])
    i_read, i_write = COLUMN["read_ok"], COLUMN["write_ok"]
    try:
        with open(path, newline="") as stream:
            reader = csv.reader(stream)
            header = next(reader, None)
            if header is None:
                raise LogError("empty file")
            if header != HEADER:
                raise LogError("not an x7_bus_timing log: the header is not "
                               + ",".join(HEADER))
            for row in reader:
                line = reader.line_num
                if len(row) != len(HEADER):
                    raise LogError(f"line {line}: {len(row)} fields, "
                                   f"expected {len(HEADER)}")
                try:
                    values = list(map(int, row))
                except ValueError:
                    name, field = next((n, f) for n, f in zip(HEADER, row)
                                       if not is_int(f))
                    raise LogError(f"line {line}: {name} is not an integer: "
                                   f"{field!r}") from None
                if min(values[STAMPS]) < -1:
                    raise LogError(f"line {line}: a stamp below -1 (-1 "
                                   "means not recorded)")
                for i in (i_read, i_write):
                    if values[i] not in (0, 1):
                        raise LogError(f"line {line}: {HEADER[i]} is "
                                       f"{values[i]}, not 0 or 1")
                wake.append(values[i_wake])
                last_reply.append(values[i_last])
                read_end.append(values[i_end])
                read_ok.append(values[i_read])
                write_ok.append(values[i_write])
    except OSError as e:
        raise LogError(f"cannot read: {e.strerror or e}") from None
    except (UnicodeDecodeError, csv.Error) as e:
        raise LogError(f"not a CSV text file: {e}") from None
    if not wake:
        raise LogError("no rows")
    return {"source": "x7_bus_timing", "rows": len(wake), "wake_ns": wake,
            "last_reply_ns": last_reply, "read_end_ns": read_end,
            "read_ok": read_ok, "write_ok": write_ok}


DECIMAL = re.compile(r"\d+(\.\d+)?")


def seconds_to_ns(text: str, line: int) -> int:
    """A feedback_time field (decimal seconds) as integer nanoseconds,
    exactly: the app prints microseconds."""
    if DECIMAL.fullmatch(text) is None:
        raise LogError(f"line {line}: feedback_time is not a decimal "
                       f"number of seconds: {text!r}")
    return round(Fraction(text) * NS_PER_S)


def parse_footer(lines: list[str]) -> dict:
    """The footer's counts this tool uses, from its key=value tokens."""
    if not lines:
        raise LogError(f"no '{FOOTER_PREFIX}' footer: the run did not "
                       "finish its log")
    fields: dict[str, str] = {}
    for line in lines:
        if not line.startswith(FOOTER_PREFIX):
            raise LogError(f"unexpected trailing line: {line[:40]!r}")
        for token in line[len(FOOTER_PREFIX):].split():
            key, sep, value = token.partition("=")
            if not (sep and key and value):
                raise LogError(f"footer: malformed key=value {token!r}")
            if key in fields:
                raise LogError(f"footer: {key} repeated")
            fields[key] = value
    counts = {}
    for key in FOOTER_COUNTS:
        if key not in fields:
            raise LogError(f"footer: no {key}")
        if not fields[key].isdigit():
            raise LogError(f"footer: {key} is not a nonnegative integer: "
                           f"{fields[key]!r}")
        counts[key] = int(fields[key])
    return counts


def load_float(path: pathlib.Path) -> dict:
    """A reply-paced x7_float log: the feedback times of its rows and the
    footer's failure counts, after checking the header, every row's field
    count and feedback_time, and the footer."""
    try:
        with open(path, newline="") as stream:
            lines = stream.read().splitlines()
    except OSError as e:
        raise LogError(f"cannot read: {e.strerror or e}") from None
    except UnicodeDecodeError as e:
        raise LogError(f"not a CSV text file: {e}") from None
    head = 0
    while head < len(lines) and lines[head].startswith("#"):
        head += 1
    tail = len(lines)
    while tail > head and lines[tail - 1].startswith("#"):
        tail -= 1
    if REPLY_MARK not in lines[:head]:
        raise LogError(f"an x7_float log without '{REPLY_MARK}' (the 100 Hz "
                       "grid loop): only a reply-paced log is checked "
                       "against these limits")
    try:
        rows = list(csv.reader(lines[head:tail]))
    except csv.Error as e:
        raise LogError(f"not a CSV text file: {e}") from None
    if not rows or rows[0] != FLOAT_HEADER:
        raise LogError("not a reply-paced x7_float log: the column header "
                       "is not x7_float's")
    times: list[int] = []
    for k, row in enumerate(rows[1:]):
        line = head + 2 + k  # 1-based: the comments, then the header
        if len(row) != len(FLOAT_HEADER):
            raise LogError(f"line {line}: {len(row)} fields, expected "
                           f"{len(FLOAT_HEADER)}")
        t = seconds_to_ns(row[FLOAT_TIME], line)
        if times and t <= times[-1]:
            raise LogError(f"line {line}: feedback time {t} ns does not "
                           f"follow the previous sample's {times[-1]} ns")
        times.append(t)
    if not times:
        raise LogError("no rows")
    counts = parse_footer(lines[tail:])
    return {"source": "x7_float", "rows": len(times), "t0_ns": times[0],
            "times": times, "read_failures": counts["read_failures"],
            "write_failures": counts["write_failures"],
            "longest_read_failure_run":
                counts["max_consecutive_read_failures"]}


def is_int(field: str) -> bool:
    try:
        int(field)
    except ValueError:
        return False
    return True


def feedback_times(log: dict) -> list[int]:
    """The feedback time of each successful sample, in row order:
    last_reply_ns when recorded, otherwise read_end_ns. They must
    increase."""
    times: list[int] = []
    for row, (ok, last, end) in enumerate(zip(log["read_ok"],
                                              log["last_reply_ns"],
                                              log["read_end_ns"]), start=1):
        if not ok:
            continue
        t = last if last >= 0 else end
        if t < 0:
            raise LogError(f"data row {row}: a successful read with neither "
                           "last_reply_ns nor read_end_ns")
        if times and t <= times[-1]:
            raise LogError(f"data row {row}: feedback time {t} ns does not "
                           f"follow the previous sample's {times[-1]} ns")
        times.append(t)
    return times


def nearest_rank(ordered: list[int], q: tuple[int, int]) -> int:
    """The exact nearest-rank quantile num/den of sorted values: the
    value at rank ceil(num n / den), in integer arithmetic."""
    num, den = q
    rank = -(-num * len(ordered) // den)
    return ordered[max(0, min(len(ordered) - 1, rank - 1))]


def gap_stats(gaps: list[int]) -> dict:
    """Nearest-rank statistics (ns) and counts above the descriptive
    thresholds; only the count when there is no gap."""
    if not gaps:
        return {"n": 0}
    ordered = sorted(gaps)
    out = {"n": len(ordered),
           "p50_ns": nearest_rank(ordered, P50),
           "p99_ns": nearest_rank(ordered, P99),
           "p999_ns": nearest_rank(ordered, P999),
           "max_ns": ordered[-1]}
    for label, threshold in ABOVE:
        out[f"above_{label}_ms"] = (len(ordered)
                                    - bisect.bisect_right(ordered, threshold))
    return out


def min_window(times: list[int], start_ns: int, window_ns: int,
               step_ns: int = WINDOW_STEP_NS) -> tuple[int, int, int] | None:
    """(windows, start, samples): how many windows [start, start + window)
    from start_ns in steps of step_ns end no later than the last time, and
    the earliest of them with the fewest samples. None when none fits.

    The scan stops at the first empty window: nothing is lower, and it
    keeps a corrupt far-future stamp from costing one step per second."""
    last = times[-1]
    if start_ns + window_ns > last:
        return None
    windows = (last - start_ns - window_ns) // step_ns + 1
    best_start, best = start_ns, len(times) + 1
    for k in range(windows):
        start = start_ns + k * step_ns
        count = (bisect.bisect_left(times, start + window_ns)
                 - bisect.bisect_left(times, start))
        if count < best:
            best_start, best = start, count
            if count == 0:
                break
    return windows, best_start, best


def longest_run(flags: list[int], value: int) -> int:
    """The longest run of consecutive entries equal to value."""
    best = run = 0
    for f in flags:
        run = run + 1 if f == value else 0
        best = max(best, run)
    return best


def to_ns(value: float, scale: int) -> int:
    return round(value * scale)


def samples(log: dict) -> tuple[int, list[int], int, int, int]:
    """(t0, feedback times, read failures, write failures, longest run of
    consecutive read failures) of a loaded log of either kind."""
    if log.get("source") == "x7_float":
        return (log["t0_ns"], log["times"], log["read_failures"],
                log["write_failures"], log["longest_read_failure_run"])
    t0 = log["wake_ns"][0]
    if t0 < 0:
        raise LogError("the first row has no wake_ns: run time zero unknown")
    return (t0, feedback_times(log), log["rows"] - sum(log["read_ok"]),
            log["rows"] - sum(log["write_ok"]), longest_run(log["read_ok"], 0))


def analyze(log: dict, limits: Limits) -> dict:
    """Every number and verdict for one loaded log."""
    t0, times, read_failures, write_failures, longest = samples(log)
    skip_ns = to_ns(limits.skip_s, NS_PER_S)
    window_ns = to_ns(limits.window_s, NS_PER_S)
    begin = t0 + skip_ns
    split = bisect.bisect_left(times, begin)
    before, after = times[:split], times[split:]
    if len(after) < 2:
        raise LogError(f"{len(after)} successful feedback samples after t0 + "
                       f"{limits.skip_s:g} s: no gap to evaluate")
    last = after[-1]
    gaps = [b - a for a, b in zip(after, after[1:])]
    before_gaps = [b - a for a, b in zip(before, before[1:])]

    # The whole span [begin, last): every sample after the first second
    # but the last one, which closes the span.
    span_samples, span_ns = len(after) - 1, last - begin
    windows = min_window(times, begin, window_ns)
    if windows is not None:
        n, start, count = windows
        rate = {"short_run": False, "windows": n,
                "samples": count, "span_ns": window_ns,
                "start_s": (start - t0) / NS_PER_S}
    else:
        rate = {"short_run": True, "windows": 0, "samples": span_samples,
                "span_ns": span_ns, "start_s": skip_ns / NS_PER_S}
    rate["rate_hz"] = rate["samples"] * NS_PER_S / rate["span_ns"]
    rate_ok = (Fraction(rate["samples"] * NS_PER_S, rate["span_ns"])
               >= Fraction(limits.min_rate_hz))

    stats = gap_stats(gaps)

    def gap_limit(name, key, limit_ms):
        value = stats[key]
        return {"name": name, "value": value / NS_PER_MS, "unit": "ms",
                "comparison": "<=", "limit": limit_ms,
                "verdict": verdict(value <= to_ns(limit_ms, NS_PER_MS))}

    def count_limit(name, value):
        return {"name": name, "value": value, "unit": "", "comparison": "==",
                "limit": 0, "verdict": verdict(value == 0)}

    checks = [
        {"name": "rate", "value": rate["rate_hz"], "unit": "Hz",
         "comparison": ">=", "limit": limits.min_rate_hz,
         "verdict": verdict(rate_ok)},
        gap_limit("gap_p99", "p99_ns", limits.p99_ms),
        gap_limit("gap_p999", "p999_ns", limits.p999_ms),
        gap_limit("gap_max", "max_ns", limits.max_gap_ms),
        count_limit("read_failures", read_failures),
        count_limit("write_failures", write_failures),
    ]
    return {
        "source": log.get("source", "x7_bus_timing"),
        "rows": log["rows"],
        "t0_ns": t0,
        "successful_samples": len(times),
        "samples_after_skip": len(after),
        "rate": rate,
        "mean_rate_hz": span_samples * NS_PER_S / span_ns,
        "mean_rate_samples": span_samples,
        "mean_rate_span_ns": span_ns,
        "gaps": stats,
        "first_second_gaps": gap_stats(before_gaps),
        "read_failures": read_failures,
        "write_failures": write_failures,
        "longest_read_failure_run": longest,
        "limits": checks,
        "verdict": verdict(all(c["verdict"] == "PASS" for c in checks)),
    }


def verdict(ok: bool) -> str:
    return "PASS" if ok else "FAIL"


def failed_limits(result: dict) -> list[str]:
    return [c["name"] for c in result["limits"] if c["verdict"] != "PASS"]


def ms(ns: int) -> str:
    return f"{ns / NS_PER_MS:.3f}"


def describe_gaps(stats: dict) -> str:
    above = ", ".join(f"> {label} ms: {stats[f'above_{label}_ms']}"
                      for label, _ in ABOVE)
    return (f"{stats['n']} gaps, p50 {ms(stats['p50_ns'])}, p99 "
            f"{ms(stats['p99_ns'])}, p99.9 {ms(stats['p999_ns'])}, max "
            f"{ms(stats['max_ns'])} ms; {above}")


LIMIT_TITLES = {"rate": "rate", "gap_p99": "gap p99", "gap_p999": "gap p99.9",
                "gap_max": "gap max", "read_failures": "read failures",
                "write_failures": "write failures"}


def report(label: str, r: dict, limits: Limits) -> list[str]:
    """The per-log block: one line per limit, then the descriptive
    numbers."""
    skip = f"{limits.skip_s:g} s"
    lines = [f"{label}: {r['rows']} rows, {r['successful_samples']} "
             f"successful feedback samples ({r['samples_after_skip']} from "
             f"t0 + {skip})"]
    rate = r["rate"]
    for c in r["limits"]:
        if c["name"] == "rate":
            value = f"{c['value']:.3f} Hz"
            limit = f">= {c['limit']:g} Hz"
            if rate["short_run"]:
                note = (f"short run: no full {limits.window_s:g} s window; "
                        f"{rate['samples']} samples in "
                        f"{rate['span_ns'] / NS_PER_S:.6f} s from t0 + {skip}")
            else:
                note = (f"minimum of {rate['windows']} windows of "
                        f"{limits.window_s:g} s: {rate['samples']} samples "
                        f"from t0 + {rate['start_s']:g} s")
        elif c["unit"] == "ms":
            # Gaps are whole nanoseconds: six decimals print them exactly.
            value = f"{c['value']:.6f} ms"
            limit = f"<= {c['limit']:g} ms"
            note = f"over {r['gaps']['n']} gaps after t0 + {skip}"
        else:
            value = f"{c['value']}"
            limit = "== 0"
            note = "whole run"
        lines.append(f"  {LIMIT_TITLES[c['name']]:<15} {value:>14}  "
                     f"{limit:<12} {c['verdict']:<5} ({note})")
    failed = failed_limits(r)
    lines.append(f"  verdict         {r['verdict']}"
                 + (f" ({', '.join(failed)})" if failed else ""))
    lines.append("  descriptive (no verdict):")
    lines.append(f"    after t0 + {skip}: mean rate {r['mean_rate_hz']:.3f} Hz "
                 f"({r['mean_rate_samples']} samples in "
                 f"{r['mean_rate_span_ns'] / NS_PER_S:.6f} s); "
                 + describe_gaps(r["gaps"]))
    first = r["first_second_gaps"]
    lines.append(f"    first {skip}: " + (describe_gaps(first) if first["n"]
                                          else "no gap"))
    lines.append(f"    longest run of consecutive read failures: "
                 f"{r['longest_read_failure_run']}")
    return lines


def comparison(labels: list[str], results: list[dict]) -> list[str]:
    """One row per log: the compact comparison of several runs."""
    head = ["log", "min rate Hz", "mean Hz", "p50 ms", "p99 ms", "p99.9 ms",
            "max ms", "read fail", "write fail", "verdict"]
    rows = []
    for label, r in zip(labels, results):
        g = r["gaps"]
        rows.append([label,
                     f"{r['rate']['rate_hz']:.3f}"
                     + ("*" if r["rate"]["short_run"] else ""),
                     f"{r['mean_rate_hz']:.3f}", ms(g["p50_ns"]),
                     ms(g["p99_ns"]), ms(g["p999_ns"]), ms(g["max_ns"]),
                     str(r["read_failures"]), str(r["write_failures"]),
                     r["verdict"]])
    widths = [max(len(row[i]) for row in [head] + rows)
              for i in range(len(head))]

    def fmt(row):
        cells = [row[0].ljust(widths[0])]
        cells += [cell.rjust(w) for cell, w in zip(row[1:-1], widths[1:-1])]
        return "  ".join(cells + [row[-1]])

    out = ["comparison:", fmt(head)] + [fmt(row) for row in rows]
    if any(r["rate"]["short_run"] for r in results):
        out.append("* short run: one rate over the whole span after the "
                   "first second, no full window")
    return out


def labels(paths: list[pathlib.Path]) -> list[str]:
    """Each log's file name, extended by its parent directories only as
    far as it takes to tell colliding names apart."""
    out = []
    for i, path in enumerate(paths):
        others = [q.parts for j, q in enumerate(paths) if j != i]
        tail = path.parts
        for depth in range(1, len(path.parts) + 1):
            tail = path.parts[-depth:]
            if all(q[-depth:] != tail for q in others):
                break
        out.append(str(pathlib.PurePath(*tail)))
    return out


def positive(text: str) -> float:
    value = float(text)
    if not (math.isfinite(value) and value > 0):
        raise argparse.ArgumentTypeError(f"not a positive number: {text}")
    return value


def nonnegative(text: str) -> float:
    value = float(text)
    if not (math.isfinite(value) and value >= 0):
        raise argparse.ArgumentTypeError(f"not a nonnegative number: {text}")
    return value


def main(argv: list[str] | None = None) -> int:
    d = Limits()
    parser = argparse.ArgumentParser(
        description="Check x7_bus_timing logs and reply-paced x7_float logs "
        "against the near-1 kHz feedback limits (rate, feedback gaps, read "
        "and write failures).")
    parser.add_argument("logs", nargs="+", type=pathlib.Path,
                        metavar="LOG.csv")
    parser.add_argument("--check", action="store_true",
                        help="exit 1 if any limit of any log fails")
    parser.add_argument("--json", type=pathlib.Path, metavar="OUT",
                        help="write every number and verdict to OUT (a new "
                        "file)")
    parser.add_argument("--min-rate-hz", type=positive, default=d.min_rate_hz)
    parser.add_argument("--p99-ms", type=positive, default=d.p99_ms)
    parser.add_argument("--p999-ms", type=positive, default=d.p999_ms)
    parser.add_argument("--max-gap-ms", type=positive, default=d.max_gap_ms)
    parser.add_argument("--skip-s", type=nonnegative, default=d.skip_s,
                        help="the start of the run left out of the limits")
    parser.add_argument("--window-s", type=positive, default=d.window_s,
                        help="the rate window (stepped by 1 s)")
    args = parser.parse_args(argv)
    if args.json is not None and args.json.exists():
        print(f"rate_limits: error: {args.json}: exists; refusing to "
              "overwrite", file=sys.stderr)
        return 2
    limits = Limits(args.min_rate_hz, args.p99_ms, args.p999_ms,
                    args.max_gap_ms, args.skip_s, args.window_s)
    names = labels(args.logs)
    results, errors = [], []
    for path in args.logs:
        try:
            results.append(analyze(load(path), limits))
        except LogError as e:
            errors.append(f"{path}: {e}")
    if errors:
        for e in errors:
            print(f"rate_limits: error: {e}", file=sys.stderr)
        return 2
    blocks = ["\n".join(report(label, r, limits))
              for label, r in zip(names, results)]
    if len(results) > 1:
        blocks.append("\n".join(comparison(names, results)))
    print("\n\n".join(blocks))
    if args.json is not None:
        # File names only: a log's directory (an archive location) stays
        # out of a result file that may be shared.
        document = {"format": "rtctrl-rate-limits", "version": 1,
                    "limits": {**limits._asdict(),
                               "window_step_s": WINDOW_STEP_NS / NS_PER_S},
                    "logs": [{"file": path.name, "label": label, **r}
                             for path, label, r in zip(args.logs, names,
                                                       results)],
                    "verdict": verdict(all(r["verdict"] == "PASS"
                                           for r in results))}
        try:
            with open(args.json, "x") as out:
                json.dump(document, out, indent=2, allow_nan=False)
                out.write("\n")
        except OSError as e:
            print(f"rate_limits: error: {args.json}: {e.strerror or e}",
                  file=sys.stderr)
            return 2
    failed = any(r["verdict"] != "PASS" for r in results)
    return 1 if args.check and failed else 0


if __name__ == "__main__":
    raise SystemExit(main())
