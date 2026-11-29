"""x7_float --loop reply on a terminal whose reader resumes only after the
app has exited: the reviewer's regression for the release protocol (review
finding: on a pseudo-terminal a line the reader has not taken is reported
as written, so an instruction to let go could be displayed after the run
had ended and torque was gone).

    float_terminal_resume.py TRANSCRIPT LOG -- COMMAND...

Runs COMMAND (x7_float --loop reply ... --log LOG) with its standard output
and error on a pseudo-terminal, the operator's console, and its standard
input from this script (ENTER is a newline). The reader reads the startup
instructions as they come, up to the last line before the run ("switching
to current mode"), then stops reading. 2 s later, with the run live, it
presses ENTER, and it resumes reading only after the app has exited; it then
takes everything the terminal still holds, writes the whole transcript to
TRANSCRIPT and checks:
  the run (exit status and LOG's footer): exit status 0, released=1,
    window_complete=1, no read failure, the arm's stop "none", no feedback
    or runner interval above 5 ms;
  what the operator reads after resuming: the end of the run, and NO line
    matching (?i)release the arm|let go|RELEASED|\\bNOW\\b.
Prints "terminal resume OK" when every check holds."""
import os
import re
import select
import subprocess
import sys
import time

transcript, log = sys.argv[1], sys.argv[2]
command = sys.argv[sys.argv.index("--") + 1:]
LAST_LINE = b"switching to current mode"
LET_GO = re.compile(r"(?i)release the arm|let go|RELEASED|\bNOW\b")
DONE = "window complete"
DEADLINE_S = 60.0


def fail(why, seen=b""):
    sys.stdout.write(seen.decode(errors="replace"))
    print(f"terminal resume: {why}")
    sys.exit(1)


# The parent keeps the slave open as well, so reading the master after the
# app has exited drains what the terminal holds instead of ending on EIO.
master, slave = os.openpty()
proc = subprocess.Popen(command, stdin=subprocess.PIPE, stdout=slave,
                        stderr=slave, close_fds=True)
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
proc.stdin.write(b"\n")
proc.stdin.flush()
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
for key, value in (("released", "1"), ("window_complete", "1"),
                   ("read_failures", "0"), ("stop", "none"),
                   ("intervals_over_5_periods", "0"),
                   ("long_intervals", "0")):
    if footer.get(key) != value:
        fail(f"footer {key}={footer.get(key)}, expected {value}")

# What the operator reads once the reader resumes.
if not any(DONE in line for line in late):
    fail("the end of the run was not delivered after the reader resumed")
actionable = [line for line in late if LET_GO.search(line)]
if actionable:
    fail("an instruction to let go was delivered after the app had "
         f"exited: {actionable}")
print("terminal resume OK")
