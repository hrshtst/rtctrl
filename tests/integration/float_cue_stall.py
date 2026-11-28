"""x7_float --loop reply with a stalled console: the reviewer's
confirmation for the release cue (review finding: a cue blocked behind a
stalled console could reach the operator after the run had stopped).

    float_cue_stall.py MODE STALL_S TRANSCRIPT LOG -- COMMAND...

Runs COMMAND (x7_float --loop reply ... --log LOG) with its standard output
and error into one pipe, the operator's console, and its standard input
from this script (ENTER is a newline). MODE says when the reader stalls:

  at-marker      it reads everything up to the last line before the run
                 ("switching to current mode"), so the pipe is empty, waits
                 2 s into the run, presses ENTER and stops reading for
                 STALL_S seconds;
  before-marker  it reads nothing: the output written before the run stays
                 unread in the pipe. Once that output is there (FIONREAD),
                 it waits 2 s, presses ENTER and stalls the same way.

Then it reads the rest to the end, writes everything read to TRANSCRIPT and
checks:
  the bus (from LOG's footer): no read failure, no interval over 5 ms, no
    stale or late refusal, the arm's stop "none"; the run ended by the
    observer on the failed cue (cue_failed=1) with released never set, at
    the press itself (before-marker: the cue was never written) or within
    one cycle past the bound (at-marker); the exit status is nonzero;
  what the operator reads: at-marker, the cue line, if it appears, is
    directly followed by the retraction; before-marker, no cue line at all.
    Either way the void-attempt message appears and no success line does.
Prints "cue stall MODE OK" when every check holds."""
import array
import fcntl
import os
import re
import select
import subprocess
import sys
import termios
import time

mode, stall_s, transcript, log = sys.argv[1], float(sys.argv[2]), \
    sys.argv[3], sys.argv[4]
command = sys.argv[sys.argv.index("--") + 1:]
assert mode in ("at-marker", "before-marker"), mode
LAST_LINE = b"switching to current mode"
RELEASED = "RELEASED (t="
RETRACTION = "RELEASE CUE VOID: KEEP SUPPORTING THE ARM"
DEADLINE_S = 60.0


def unread(fd):
    """Bytes waiting in the pipe, not consumed."""
    n = array.array("i", [0])
    fcntl.ioctl(fd, termios.FIONREAD, n, True)
    return n[0]


def fail(why, seen=b""):
    sys.stdout.write(seen.decode(errors="replace"))
    print(f"cue stall {mode}: {why}")
    sys.exit(1)


proc = subprocess.Popen(command, stdin=subprocess.PIPE,
                        stdout=subprocess.PIPE, stderr=subprocess.STDOUT)
fd = proc.stdout.fileno()
seen = b""
start = time.monotonic()
if mode == "at-marker":
    # Read as it comes until the last line before the run is complete; then
    # the pipe is empty (nothing is printed during the run).
    while LAST_LINE not in seen or not seen.endswith(b"\n"):
        if time.monotonic() - start > DEADLINE_S:
            fail("the run never started", seen)
        ready, _, _ = select.select([fd], [], [], 1.0)
        if ready:
            chunk = os.read(fd, 65536)
            if not chunk:
                fail("the app ended before the run", seen)
            seen += chunk
    assert unread(fd) == 0
else:
    while unread(fd) == 0:
        if time.monotonic() - start > DEADLINE_S or proc.poll() is not None:
            fail("no output before the run")
        time.sleep(0.01)
before_stall = len(seen)
time.sleep(2.0)  # into the run, past the rate tool's first second
proc.stdin.write(b"\n")
proc.stdin.flush()
pending_at_enter = unread(fd)
time.sleep(stall_s)  # the stalled reader
exited_during_stall = proc.poll() is not None
while True:
    chunk = os.read(fd, 65536)
    if not chunk:
        break
    seen += chunk
status = proc.wait(timeout=DEADLINE_S)
with open(transcript, "wb") as out:
    out.write(seen)
text = seen.decode()
print(text, end="")
print(f"[stall reader: {mode}; read {before_stall} bytes before ENTER; "
      f"{pending_at_enter} bytes unread at ENTER; stalled {stall_s:g} s; "
      f"the app exited during the stall: {exited_during_stall}; exit status "
      f"{status}]")

# The bus, from the log's footer and rows.
with open(log) as stream:
    lines = stream.read().splitlines()
footer = {}
for line in lines:
    if line.startswith("# reply_paced:"):
        for token in line.split(":", 1)[1].split():
            key, _, value = token.partition("=")
            footer[key] = value
rows = [line for line in lines if line and not line.startswith("#")]
header, data = rows[0].split(","), [r.split(",") for r in rows[1:]]
released = header.index("released")
for key, value in (("read_failures", "0"), ("intervals_over_5_periods", "0"),
                   ("stale_feedback_refusals", "0"),
                   ("late_feedback_refusals", "0"), ("stop", "none"),
                   ("end", "observer_veto"), ("released", "0"),
                   ("cue_failed", "1"), ("window_complete", "0"),
                   ("marker_timeout", "0"),
                   ("cue_retracted", "1" if mode == "at-marker" else "0"),
                   ("console_lines_dropped", "0")):
    if footer.get(key) != value:
        fail(f"footer {key}={footer.get(key)}, expected {value}")
if any(r[released] != "0" for r in data):
    fail("a row with released=1")
bound = float(re.search(r" release_cue_bound_s=(\S+)", "\n".join(lines))[1])
press = float(footer["cue_press_t_s"])
ended = float(data[-1][0]) - press  # the t column, to 0.1 ms
if mode == "at-marker":
    if not bound - 1e-4 < ended <= bound + 0.005:
        fail(f"the run ended {ended:.4f} s after the press (bound {bound})")
elif abs(ended) > 1e-4:
    fail(f"the run ended {ended:.4f} s after the press, not at it")
print(f"[log: press at t={press:.6f} s, last row {ended * 1e3:.1f} ms "
      f"later; bound {bound * 1e3:.0f} ms]")
if status == 0:
    fail("exit status 0 for a failed cue")

# What the operator ultimately reads.
shown = text.splitlines()
cues = [k for k, line in enumerate(shown) if line.startswith(RELEASED)]
if mode == "before-marker" and cues:
    fail("a cue line was written behind unread output")
for k in cues:
    if k + 1 >= len(shown) or not shown[k + 1].startswith(RETRACTION):
        fail("the cue line is not directly followed by the retraction")
if mode == "at-marker" and not cues:
    fail("no cue line: the reader was not drained at the marker")
if not any("void attempt" in line for line in shown):
    fail("no void-attempt message")
if not any(line.startswith("RELEASE CUE FAILED") for line in shown):
    fail("no RELEASE CUE FAILED line")
if any(line.rstrip().endswith("done") for line in shown):
    fail("a success line")
print(f"cue stall {mode} OK")
