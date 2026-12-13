#!/usr/bin/env python3
"""A console whose reader stalls: does the program still finish its work?

Runs a command with standard output and standard error on one pipe, reads
that pipe up to the first line matching --stall-at, then stops reading and
fills the pipe (through a description of its own, so the command's
descriptor keeps its flags) until not even a two-byte line fits. From then
on a blocking write of the command to its console waits for as long as this
reader stays stalled, and a non-blocking one is refused.

While stalled it watches --wait-file for a line matching --wait-line (a
line the command writes only after the work under test, e.g. a log's
closing summary written after the verified shutdown). The verdict is one
line on standard output, after the command's own output:

  stalled reader: PASS ...   the line appeared within --timeout seconds
  stalled reader: FAIL ...   it did not (or the stall line never came)

Only then is the pipe read again, to the end, so that the command can
finish; its output is printed without the filler. The exit status is the
command's own (98 when it had to be killed, 2 on a usage error); the
caller reads the verdict line.

--enter-after S writes one newline to the command's standard input S
seconds after the launch and closes it, as `(sleep S; echo) |` does.
"""
import argparse
import os
import re
import select
import subprocess
import sys
import time

FILL_LINE = b"~\n"
FILL_CHUNK = FILL_LINE * 2048  # one page: written whole or not at all
DRAIN_TIMEOUT_S = 60.0


def fill(fd):
    """Fills the pipe behind fd (non-blocking) to the last line."""
    total = 0
    for piece in (FILL_CHUNK, FILL_LINE):
        while True:
            try:
                total += os.write(fd, piece)
            except BlockingIOError:
                break
    return total


def has_line(path, pattern):
    try:
        with open(path, "r", errors="replace") as f:
            return any(pattern.search(line) for line in f)
    except OSError:
        return False


def main():
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--enter-after", type=float, required=True)
    ap.add_argument("--stall-at", required=True)
    ap.add_argument("--wait-file", required=True)
    ap.add_argument("--wait-line", required=True)
    ap.add_argument("--timeout", type=float, required=True)
    ap.add_argument("command", nargs="+")
    args = ap.parse_args()
    stall_at = re.compile(args.stall_at)
    wait_line = re.compile(args.wait_line)

    r, w = os.pipe()
    filler = os.open(f"/proc/self/fd/{w}", os.O_WRONLY | os.O_NONBLOCK)
    child = subprocess.Popen(args.command, stdin=subprocess.PIPE, stdout=w,
                             stderr=w)
    os.close(w)
    t0 = time.monotonic()

    # Read up to the stall line, sending the ENTER on the way.
    seen = b""
    entered = False
    stalled = False
    while not stalled:
        now = time.monotonic() - t0
        if not entered and now >= args.enter_after:
            child.stdin.write(b"\n")
            child.stdin.close()
            entered = True
        wait = 0.05 if entered else min(0.05, args.enter_after - now)
        if select.select([r], [], [], max(wait, 0.0))[0]:
            data = os.read(r, 4096)
            if not data:
                break  # the command closed its console: it ended
            seen += data
            stalled = any(stall_at.search(line.decode(errors="replace"))
                          for line in seen.split(b"\n")[:-1])
        elif child.poll() is not None or now > args.enter_after + 60.0:
            break

    verdict = "FAIL: the stall line never came"
    if stalled:
        t_stall = time.monotonic()
        filled = fill(filler)
        found = False
        while time.monotonic() - t_stall < args.timeout:
            if has_line(args.wait_file, wait_line):
                found = True
                break
            time.sleep(0.05)
        waited = time.monotonic() - t_stall
        # Still full: nothing was read meanwhile, and nothing fits.
        still_full = fill(filler) == 0
        if found and still_full:
            verdict = (f"PASS: {args.wait_file} gained its line {waited:.2f} s "
                       f"into the stall, the console pipe full ({filled} "
                       "filler bytes) and unread throughout")
        elif found:
            verdict = "FAIL: the console pipe did not stay full"
        else:
            verdict = (f"FAIL: {args.wait_file} had no such line after "
                       f"{waited:.1f} s of a stalled reader")
    os.close(filler)
    if not entered:
        child.stdin.close()

    # Read on, to the end, so that the command can finish.
    t_drain = time.monotonic()
    killed = False
    while True:
        if select.select([r], [], [], 0.2)[0]:
            data = os.read(r, 65536)
            if not data:
                break
            seen += data
        elif time.monotonic() - t_drain > DRAIN_TIMEOUT_S:
            child.kill()
            killed = True
            break
    os.close(r)
    rc = child.wait()

    lines = [line for line in seen.split(b"\n") if line + b"\n" != FILL_LINE]
    sys.stdout.write(b"\n".join(lines).decode(errors="replace"))
    if lines and lines[-1]:
        sys.stdout.write("\n")
    print(f"stalled reader: {verdict}")
    return 98 if killed else rc


if __name__ == "__main__":
    sys.exit(main())
