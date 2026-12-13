"""x7_float --loop reply with a stalled console reader: the run carries on
to its normal end with the loop's timing kept, and the console lines are
queued or dropped (counted), never an instruction to let go (review
finding: queued output must never authorize a physical release).

    float_console_stall.py MODE TRANSCRIPT LOG -- COMMAND...

Runs COMMAND (x7_float --loop reply ... --log LOG) with its standard output
and error into one pipe, the operator's console, and its standard input
from this script (ENTER is a newline). MODE says how the reader stalls:

  at-marker      it reads everything up to the last line before the run
                 ("switching to current mode"), then stops reading, presses
                 ENTER 2 s later and resumes only after the app has exited;
  before-marker  it reads nothing: the output written before the run stays
                 unread in the pipe. Once that output is there (FIONREAD),
                 it waits 2 s, presses ENTER and resumes only after the app
                 has exited;
  full-pipe      as before-marker, but right before ENTER this script fills
                 the pipe to capacity (through a non-blocking description
                 of its own), so the console refuses the line acknowledging
                 the marker. It resumes once LOG's footer is written (the
                 arm has been shut down; the app's ordinary stdio output
                 after the run waits for the reader, as stdio does).

Then it reads the rest to the end, writes everything read to TRANSCRIPT and
checks:
  the run (exit status and LOG): exit status 0; the footer's normal end
    (observer_veto with window_complete=1, released=1), no read failure,
    no feedback or runner interval over 5 ms, no stale or late refusal,
    the arm's stop "none", console_lines_dropped 1 for full-pipe and 0
    otherwise; the marker on a row past the first second;
  what the operator reads after the instructions (everything from the
    "switching to current mode" line on; the instructions themselves say
    the program never tells the operator when to let go): no line matching
    (?i)release the arm|let go|RELEASED|\\bNOW\\b, the READY line, the
    marker's acknowledgement with the marker's time (none for full-pipe:
    it was dropped), the completed window, and no abort.
Prints "console stall MODE OK" when every check holds."""
import array
import fcntl
import os
import re
import select
import subprocess
import sys
import termios
import time

mode, transcript, log = sys.argv[1], sys.argv[2], sys.argv[3]
command = sys.argv[sys.argv.index("--") + 1:]
assert mode in ("at-marker", "before-marker", "full-pipe"), mode
LAST_LINE = b"switching to current mode"
LET_GO = re.compile(r"(?i)release the arm|let go|RELEASED|\bNOW\b")
READY = "READY (t="
ACK = re.compile(r"^release marker recorded \(t=([0-9.]+) s\)")
FILLER = b"." * 63 + b"\n"
DEADLINE_S = 60.0


def unread(fd):
    """Bytes waiting in the pipe, not consumed."""
    n = array.array("i", [0])
    fcntl.ioctl(fd, termios.FIONREAD, n, True)
    return n[0]


def fail(why, seen=b""):
    sys.stdout.write(seen.decode(errors="replace"))
    print(f"console stall {mode}: {why}")
    sys.exit(1)


def footer_written():
    """LOG's last footer line is complete: the arm has been shut down."""
    try:
        with open(log, "rb") as stream:
            return any(line.startswith(b"# reply_paced: end=")
                       for line in stream.read().split(b"\n")[:-1])
    except OSError:
        return False


r, w = os.pipe()
proc = subprocess.Popen(command, stdin=subprocess.PIPE, stdout=w, stderr=w,
                        close_fds=True)
# full-pipe: a description of this script's own, so O_NONBLOCK does not
# reach the app's standard output (the same pipe, another description).
fill = (os.open(f"/proc/self/fd/{w}", os.O_WRONLY | os.O_NONBLOCK)
        if mode == "full-pipe" else None)
os.close(w)
seen = b""
start = time.monotonic()
if mode == "at-marker":
    # Read as it comes until the last line before the run is complete.
    while LAST_LINE not in seen or not seen.endswith(b"\n"):
        if time.monotonic() - start > DEADLINE_S:
            proc.kill()
            fail("the run never started", seen)
        ready, _, _ = select.select([r], [], [], 1.0)
        if ready:
            chunk = os.read(r, 65536)
            if not chunk:
                fail("the app ended before the run", seen)
            seen += chunk
else:
    while unread(r) == 0:
        if time.monotonic() - start > DEADLINE_S or proc.poll() is not None:
            proc.kill()
            fail("no output before the run")
        time.sleep(0.01)
before_stall = len(seen)
time.sleep(2.0)  # into the run, past the first cycle
filled = 0
if fill is not None:
    # Whole filler lines while they fit, then newlines into the last page:
    # the pipe is then full, and the next line is refused whole.
    for piece in (FILLER, b"\n"):
        while True:
            try:
                filled += os.write(fill, piece)
            except BlockingIOError:
                break
    os.close(fill)
pending_at_enter = unread(r)
proc.stdin.write(b"\n")
proc.stdin.flush()
if mode == "full-pipe":
    while not footer_written():
        if time.monotonic() - start > DEADLINE_S:
            proc.kill()
            fail("the log's footer never appeared")
        time.sleep(0.05)
    exited_before_resume = proc.poll() is not None
else:
    try:
        proc.wait(timeout=DEADLINE_S)
    except subprocess.TimeoutExpired:
        proc.kill()
        fail("the app did not exit")
    exited_before_resume = True
while True:
    chunk = os.read(r, 65536)
    if not chunk:
        break
    seen += chunk
os.close(r)
status = proc.wait(timeout=DEADLINE_S)
with open(transcript, "wb") as out:
    out.write(seen)
text = seen.decode()
shown = [line for line in text.splitlines()
         if line.encode() + b"\n" != FILLER and line != ""]
print("\n".join(shown))
print(f"[stall reader: {mode}; read {before_stall} bytes before ENTER; "
      f"{pending_at_enter} bytes unread at ENTER ({filled} of them filler); "
      f"the app had exited when the reader resumed: "
      f"{exited_before_resume}; exit status {status}]")

# The run, from the exit status, the log's footer and its rows.
with open(log) as stream:
    lines = stream.read().splitlines()
footer = {}
for line in lines:
    if line.startswith("# reply_paced:"):
        for token in line.split(":", 1)[1].split():
            key, _, value = token.partition("=")
            footer[key] = value
if status != 0:
    fail(f"exit status {status}")
dropped = "1" if mode == "full-pipe" else "0"
for key, value in (("read_failures", "0"), ("intervals_over_5_periods", "0"),
                   ("long_intervals", "0"), ("stale_feedback_refusals", "0"),
                   ("late_feedback_refusals", "0"), ("stop", "none"),
                   ("end", "observer_veto"), ("released", "1"),
                   ("window_complete", "1"), ("marker_timeout", "0"),
                   ("console_lines_dropped", dropped)):
    if footer.get(key) != value:
        fail(f"footer {key}={footer.get(key)}, expected {value}")
rows = [line for line in lines if line and not line.startswith("#")]
header, data = rows[0].split(","), [row.split(",") for row in rows[1:]]
released = header.index("released")
marks = [float(row[0]) for row in data if row[released] == "1"]
t_marker = marks[0]
if t_marker <= 1.0:
    fail(f"the marker at t={t_marker} s, before the press")
print(f"[log: marker at t={t_marker:.4f} s, {len(data)} rows]")

# What the operator reads after the instructions.
switch = next(k for k, line in enumerate(shown)
              if line.startswith(LAST_LINE.decode()))
after = shown[switch + 1:]
actionable = [line for line in after if LET_GO.search(line)]
if actionable:
    fail(f"an instruction to let go reached the reader: {actionable}")
if not any(line.startswith(READY) for line in after):
    fail("no READY line")
acks = [m for m in (ACK.match(line) for line in after) if m]
if mode == "full-pipe":
    if acks:
        fail("the marker acknowledgement was written into a full pipe")
elif len(acks) != 1 or abs(float(acks[0][1]) - t_marker) > 0.0051:
    fail(f"marker acknowledgement {[a[0] for a in acks]}, marker at "
         f"{t_marker}")
if not any("window complete" in line for line in after):
    fail("no completed window")
if any(word in line for line in after
       for word in ("void attempt", "ABORTED", "INCOMPLETE", "FAULT")):
    fail("an aborted run")
print(f"console stall {mode} OK")
