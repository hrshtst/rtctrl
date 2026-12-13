"""x7_float on a terminal whose reader resumes only after the app has
exited: the reviewer's regression for the release protocol (review finding:
on a pseudo-terminal a line the reader has not taken is reported as
written, so an instruction to let go could be displayed after the run had
ended and torque was gone).

    float_terminal_resume.py [--grid] [--operator-end] [--stale-lines=N] \\
        [--stale-keys=SEQ] TRANSCRIPT LOG -- COMMAND...

Runs COMMAND (x7_float ... --log LOG) with its standard output and error on
a pseudo-terminal, the operator's console, and its standard input from this
script (ENTER is a newline). The reader reads the startup instructions as
they come, up to the last line before the run ("switching to current
mode"), then stops reading. 2 s later, with the run live, it presses ENTER
(the release marker). With --operator-end it presses five more times at
0.3 s intervals, as a held key repeats (each within 1 s of the previous
ENTER: ignored, although the last two come more than 1 s after the marker),
and once more 1.3 s after the last (the operator's end of the run, 2.8 s
after the marker); without it the run ends when its evaluation window
completes. The
reader resumes only after the app has exited; it then takes everything the
terminal still holds, writes the whole transcript to TRANSCRIPT and checks
the points below.

With --stale-lines=N the app's standard input is a second pseudo-terminal in
canonical mode (echo off), and N blank lines are typed into it BEFORE the
app is launched (review finding: a canonical terminal returns one line per
read, so 17 stale lines outlasted a startup drain of 16 reads; the
seventeenth became the release marker at t = 0 and the operator's first
live ENTER ended the run). The live presses then go through that terminal.
--stale-keys=SEQ types SEQ first, also before the launch: "d" is Ctrl-D and
"n" is ENTER (review finding: Ctrl-D at the start of a line makes one read
return zero bytes, which is not an empty input; with "dn" queued, a drain
that took the zero-byte read for "empty" issued READY one read too early
and the queued ENTER became the marker at t = 0).

Checks:
  the first live ENTER is the release marker: the acknowledgement's time is
    at least 1 s into the run (a stale press would give t = 0), and with
    --operator-end the run ends 2.8 s after it (the last live press, never
    one of the repeats);
  the run: exit status 0 and, for a reply-paced run (no --grid), LOG's
    footer: released=1, window_complete=1 (with --operator-end:
    operator_end=1 and ignored_presses=5), no read failure, the arm's stop
    "none", no feedback or runner interval above 5 ms. A grid-paced log
    has no footer: its caller validates it with check_float_log.py;
  what the operator reads after resuming: the end of the run, and NO line
    matching (?i)release the arm|let go|RELEASED|\\bNOW\\b.
Prints "terminal resume OK" when every check holds."""
import os
import re
import select
import subprocess
import sys
import termios
import time

own = sys.argv[1:sys.argv.index("--")]
grid = "--grid" in own
operator_end = "--operator-end" in own
stale_lines = 0
stale_keys = b""
for a in own:
    if a.startswith("--stale-lines="):
        stale_lines = int(a.split("=", 1)[1])
    if a.startswith("--stale-keys="):
        stale_keys = b"".join({"d": b"\x04", "n": b"\n"}[key]
                              for key in a.split("=", 1)[1])
transcript, log = [a for a in own if not a.startswith("--")]
command = sys.argv[sys.argv.index("--") + 1:]
LAST_LINE = b"switching to current mode"
LET_GO = re.compile(r"(?i)release the arm|let go|RELEASED|\bNOW\b")
DONE = "run ended by the operator" if operator_end else "window complete"
DEADLINE_S = 60.0


def fail(why, seen=b""):
    sys.stdout.write(seen.decode(errors="replace"))
    print(f"terminal resume: {why}")
    sys.exit(1)


# The parent keeps the slave open as well, so reading the master after the
# app has exited drains what the terminal holds instead of ending on EIO.
master, slave = os.openpty()
if stale_lines or stale_keys:
    # The operator's keyboard: a terminal in canonical mode, with the stale
    # keys and lines typed before the app exists.
    key_master, key_slave = os.openpty()
    attrs = termios.tcgetattr(key_slave)
    attrs[3] = (attrs[3] | termios.ICANON) & ~termios.ECHO
    termios.tcsetattr(key_slave, termios.TCSANOW, attrs)
    os.write(key_master, stale_keys + b"\n" * stale_lines)
    proc = subprocess.Popen(command, stdin=key_slave, stdout=slave,
                            stderr=slave, close_fds=True)

    def press():
        os.write(key_master, b"\n")
else:
    proc = subprocess.Popen(command, stdin=subprocess.PIPE, stdout=slave,
                            stderr=slave, close_fds=True)

    def press():
        proc.stdin.write(b"\n")
        proc.stdin.flush()
seen = b""
start = time.monotonic()
while LAST_LINE not in seen or not seen.endswith(b"\n"):
    if time.monotonic() - start > DEADLINE_S:
        proc.kill()
        fail("the run never started", seen)
    if proc.poll() is not None:
        fail(f"the app ended before the run (status {proc.returncode})",
             seen)
    ready, _, _ = select.select([master], [], [], 0.1)
    if ready:
        seen += os.read(master, 65536)
before = len(seen)
# The reader stops here. ENTER 2 s later, well after the first cycle.
time.sleep(2.0)
press()
if operator_end:
    # Five repeats, each too soon after the previous ENTER (ignored), then
    # the operator's end.
    for _ in range(5):
        time.sleep(0.3)
        press()
    time.sleep(1.3)
    press()
try:
    status = proc.wait(timeout=DEADLINE_S)
except subprocess.TimeoutExpired:
    proc.kill()
    fail("the app did not exit")
# The app has exited: the reader resumes and takes everything left.
while True:
    ready, _, _ = select.select([master], [], [], 0.5)
    if not ready:
        break
    chunk = os.read(master, 65536)
    if not chunk:
        break
    seen += chunk
os.close(slave)
os.close(master)
with open(transcript, "wb") as out:
    out.write(seen)
text = seen.decode()
print(text, end="")
late = seen[before:].decode().splitlines()
print(f"[terminal reader: read {before} bytes before ENTER, then nothing "
      f"until the app had exited (status {status}); {len(late)} lines "
      "delivered after that:]")
for line in late:
    print(f"  | {line}")

# The run, from the exit status and the log's footer.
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
ending = ((("operator_end", "1"), ("ignored_presses", "5"),
           ("window_complete", "0")) if operator_end
          else (("window_complete", "1"), ("operator_end", "0")))
for key, value in () if grid else (
        ("released", "1"), *ending, ("read_failures", "0"),
        ("stop", "none"), ("intervals_over_5_periods", "0"),
        ("long_intervals", "0")):
    if footer.get(key) != value:
        fail(f"footer {key}={footer.get(key)}, expected {value}")

# The first live ENTER is the release marker (never a stale one), and the
# run ends at the operator's end press (never at an earlier one).
marker = re.search(r"^release marker recorded \(t=([0-9.]+) s\)", text,
                   re.MULTILINE)
if marker is None:
    fail("no release marker acknowledgement")
t_marker = float(marker.group(1))
if t_marker < 1.0:
    fail(f"the release marker at t={t_marker} s is not the live ENTER "
         "(pressed 2 s after the switch)")
if operator_end:
    ended = re.search(r"^run ended by the operator at t=[0-9.]+ s, "
                      r"([0-9.]+) s after", text, re.MULTILINE)
    if ended is None:
        fail("no operator-end message")
    if not 2.5 <= float(ended.group(1)) <= 3.1:
        fail(f"the run ended {ended.group(1)} s after the marker, not at "
             "the end press 2.8 s after it")

# What the operator reads once the reader resumes.
if not any(DONE in line for line in late):
    fail("the end of the run was not delivered after the reader resumed")
actionable = [line for line in late if LET_GO.search(line)]
if actionable:
    fail("an instruction to let go was delivered after the app had "
         f"exited: {actionable}")
print("terminal resume OK")
