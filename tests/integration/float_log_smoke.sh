#!/usr/bin/env bash
# End-to-end x7_float --log validation over the dxl_emu pty
# (docs/records/history.md gravity calibration M-GC1/M-GC2). Every phase runs the
# vendor-scale config: since the 2026-07-31 un-parking decision the
# app refuses any other calibration in EVERY mode before bus contact
# (default-scale adoption was declined, so the repo default is the
# known-failed all-1.0 configuration — covered by rejection ctests).
#  1. no marker: the position-hold -> preloaded switch startup, the
#     log contract, AND the marker-timeout abort path (exit nonzero
#     at ~8 s with the void-attempt message — short durations are
#     rejected outright, so this IS the no-marker behavior);
#  2. piped release marker: a requested 6 s evaluation must be
#     recorded and run to completion, and every applied torque must equal
#     scale * tau_request — the end-to-end proof the calibration is
#     applied exactly once through the RealArm path.
# The later phases cover the feel-check, the checker's negatives, a failed
# log, and the release protocol (owner decision 2026-11-29: nothing printed
# tells the operator to let go; the first ENTER marks the operator's own
# release, a second one ends the run, the evaluation window is the
# backstop), on a terminal whose reader resumes only after the app exited
# and whose keyboard had Ctrl-D, ENTER and 17 blank lines typed before the
# launch (review findings: the startup drain must see an empty input
# before READY, and on a terminal a zero-byte read is not one), and with
# an input that never goes quiet.
# Run from the repo root (models/ and config/ by relative path).
set -eu
EMU="$1"
FLOAT="$2"
OUT="$3"
mkdir -p "$OUT"
LINK="$OUT/ttyDXL"
# x7_float creates logs EXCLUSIVELY (never overwrites), so every log
# from a previous run must be cleared or reruns would be refused.
rm -f "$LINK" "$OUT/float.csv" "$OUT/float_demo.csv" \
  "$OUT/float_feel.csv" "$OUT/float_feel_bad.csv" \
  "$OUT/float_feel_gated.csv" "$OUT/float_capped.csv" \
  "$OUT/float_opend.csv" "$OUT/float_opend_moved.csv" \
  "$OUT/float_noisy.csv"
"$EMU" --link "$LINK" &
EMU_PID=$!
trap 'kill "$EMU_PID" 2>/dev/null || true' EXIT
for _ in $(seq 1 50); do
  [ -e "$LINK" ] && break
  sleep 0.1
done
[ -e "$LINK" ] || { echo "emulator link never appeared"; exit 1; }

# Phase 1: durations below deadline+window are now rejected, so the
# no-marker path IS the marker-timeout abort — exercise it end-to-end:
# exit nonzero, the void-attempt message, and a valid log up to ~8 s.
set +e
PHASE1=$("$FLOAT" --config config/crane_x7_vendor_scale.toml \
  --port "$LINK" --log "$OUT/float.csv" 20 < /dev/null 2>&1)
RC=$?
set -e
if [ "$RC" -eq 0 ]; then
  echo "expected the marker-timeout abort, got success"
  exit 1
fi
echo "$PHASE1" | grep -q "NO release marker" || {
  echo "missing the marker-timeout message:"; echo "$PHASE1"; exit 1;
}
# An input at EOF is empty at once: READY in the first cycle.
echo "$PHASE1" | grep -q "^READY (t=0.00 s): " || {
  echo "missing the READY line:"; echo "$PHASE1"; exit 1;
}
if echo "$PHASE1" | grep -q "never went quiet"; then
  echo "an empty input was reported as never quiet"; exit 1
fi
python3 "$(dirname "$0")/check_float_log.py" "$OUT/float.csv"

# Phase 1b: standard input never goes quiet (review finding: READY and the
# marker need an input observed empty; the drain continues on every
# cycle). No READY, no marker: the run ends at the 8 s deadline as a void
# attempt and says why.
set +e
NOISY=$(yes '' | "$FLOAT" --config config/crane_x7_vendor_scale.toml \
  --port "$LINK" --log "$OUT/float_noisy.csv" 20 2>&1)
RC=$?
set -e
if [ "$RC" -eq 0 ]; then
  echo "noisy input: expected the abort, got success"; exit 1
fi
echo "$NOISY" | grep -q "^standard input never went quiet" || {
  echo "noisy input: missing the reason:"; echo "$NOISY"; exit 1;
}
echo "$NOISY" | grep -q "NO release marker" || {
  echo "noisy input: missing the marker-timeout message"; exit 1;
}
if echo "$NOISY" | grep -q "^READY\|^release marker recorded"; then
  echo "noisy input: READY or a marker with input still arriving"; exit 1
fi
python3 "$(dirname "$0")/check_float_log.py" "$OUT/float_noisy.csv"

# Phase 2 pipes the marker LATE (~5.5-6 s of run time; a full 2 s
# clear of the 8 s deadline so parallel-suite load jitter cannot tip
# it into a timeout) — the late-marker regression: the evaluation
# window must still complete in full before the outer deadline (the
# derived 16 s minimum guarantees the margin; review finding). A byte
# without a newline 3 s earlier is never a press (review finding): the
# marker is the ENTER.
DEMO=$( (sleep 3; printf x; sleep 3; echo) | "$FLOAT" \
  --config config/crane_x7_vendor_scale.toml \
  --port "$LINK" --log "$OUT/float_demo.csv" \
  --evaluation-time 6 16 2>&1)
echo "$DEMO"
echo "$DEMO" | grep -q "^demonstration window complete" || {
  echo "missing the completion message"; exit 1;
}
MARK=$(echo "$DEMO" | sed -n 's/^release marker recorded (t=\([0-9.]*\) s).*/\1/p')
awk -v t="$MARK" 'BEGIN { exit !(t > 4.2) }' || {
  echo "the release marker at t=$MARK s is not the ENTER"; exit 1;
}
# Nothing printed once the run is live tells the operator to let go (the
# cue the app printed until 2026-11-29 matched every one of these).
if echo "$DEMO" | sed -n '/^switching to current mode/,$p' | tail -n +2 |
    grep -Eqi 'release the arm|let go|RELEASED|\bNOW\b'; then
  echo "a line once the run was live tells the operator to let go"; exit 1
fi
python3 "$(dirname "$0")/check_float_log.py" --demo \
  "$OUT/float_demo.csv"
if python3 "$(dirname "$0")/check_float_log.py" --demo --operator-end \
    "$OUT/float_demo.csv" >/dev/null 2>&1; then
  echo "a completed window validated as an operator-ended run"
  exit 1
fi
if python3 "$(dirname "$0")/check_float_log.py" --vendor \
    "$OUT/float_demo.csv" >/dev/null 2>&1; then
  echo "demonstration log validated as acceptance evidence"
  exit 1
fi

# Phase 3: feel-check mode — marker required as ever, but the session
# runs to the OUTER deadline; the log must self-mark run_mode:
# feel-check (never acceptance evidence). The two extra ENTERs after
# the marker are OPERATOR EVENT MARKS (reviewer-directed notch
# instrumentation) — they must land as operator_event rows strictly
# after the release marker (the checker enforces ordering; the count
# is asserted below). The marker comes 2 s after the launch: a press before
# the first cycle would be discarded as stale.
(sleep 2; echo; sleep 3; echo; sleep 2; echo) | \
  "$FLOAT" --config config/crane_x7_vendor_scale.toml \
  --port "$LINK" --log "$OUT/float_feel.csv" --feel 15
python3 "$(dirname "$0")/check_float_log.py" --feel \
  "$OUT/float_feel.csv"
python3 - "$OUT/float_feel.csv" <<'EOF'
import csv
import sys
rows = list(csv.DictReader(
    ln for ln in open(sys.argv[1]) if not ln.startswith("#")))
events = [float(r["t"]) for r in rows if r["operator_event"] == "1"]
assert len(events) == 2, f"expected 2 operator event marks: {events}"
t_marker = next(float(r["t"]) for r in rows if r["released"] == "1")
assert all(t > t_marker for t in events), (t_marker, events)
print(f"operator event marks at {events} (marker {t_marker})")
EOF

# Negative: an event mark ON the release-transition row must be
# REJECTED (review finding: released == 1 alone admitted it — the
# ordering is strict, marker first, events on later rows only).
python3 - "$OUT/float_feel.csv" "$OUT/float_feel_bad.csv" <<'EOF'
import csv
import sys
lines = open(sys.argv[1]).read().splitlines()
head = [ln for ln in lines if ln.startswith("#")]
rows = list(csv.DictReader(
    ln for ln in lines if not ln.startswith("#")))
next(r for r in rows if r["released"] == "1")["operator_event"] = "1"
with open(sys.argv[2], "w", newline="") as f:
    f.write("\n".join(head) + "\n")
    w = csv.DictWriter(f, fieldnames=list(rows[0].keys()))
    w.writeheader()
    w.writerows(rows)
EOF
if python3 "$(dirname "$0")/check_float_log.py" --feel \
    "$OUT/float_feel_bad.csv" 2>/dev/null; then
  echo "checker admitted an event mark on the release-transition row"
  exit 1
fi
echo "transition-row event mark correctly rejected"

# --gate-free (disposition revision 2026-07-31): the emulator feel
# session has no gate events, so it must PASS gate-free validation;
# flipping a single gated flag must void it — while remaining valid
# WITHOUT the flag (gates are not otherwise an error).
python3 "$(dirname "$0")/check_float_log.py" --feel --gate-free \
  "$OUT/float_feel.csv"
python3 - "$OUT/float_feel.csv" "$OUT/float_feel_gated.csv" <<'EOF'
import csv
import sys
lines = open(sys.argv[1]).read().splitlines()
head = [ln for ln in lines if ln.startswith("#")]
rows = list(csv.DictReader(
    ln for ln in lines if not ln.startswith("#")))
rows[len(rows) // 2]["gated0"] = "1"
with open(sys.argv[2], "w", newline="") as f:
    f.write("\n".join(head) + "\n")
    w = csv.DictWriter(f, fieldnames=list(rows[0].keys()))
    w.writeheader()
    w.writerows(rows)
EOF
python3 "$(dirname "$0")/check_float_log.py" --feel \
  "$OUT/float_feel_gated.csv"
if python3 "$(dirname "$0")/check_float_log.py" --feel --gate-free \
    "$OUT/float_feel_gated.csv" 2>/dev/null; then
  echo "checker admitted a gated row under --gate-free"
  exit 1
fi
echo "gated row correctly voids a --gate-free session"

# Log failure: a file-size cap makes the kernel refuse the queued writes
# once the log outgrows it (EFBIG; SIGXFSZ ignored so the process
# survives). The run is NOT aborted for it (an abort would de-torque a
# released arm): the window still completes, then the attempt is voided
# as LOG INCOMPLETE with exit 1 and no success verdict.
set +e
CAPPED=$( (sleep 2; echo) | (
  ulimit -f 8
  trap '' XFSZ
  exec "$FLOAT" --config config/crane_x7_vendor_scale.toml \
    --port "$LINK" --log "$OUT/float_capped.csv" --evaluation-time 5 15
) 2>&1)
RC=$?
set -e
if [ "$RC" -eq 0 ]; then
  echo "capped log: expected a failing exit"; echo "$CAPPED"; exit 1
fi
echo "$CAPPED" | grep -q "^LOG INCOMPLETE: writing .*float_capped.csv failed" || {
  echo "capped log: missing the LOG INCOMPLETE verdict:"; echo "$CAPPED"; exit 1;
}
echo "$CAPPED" | grep -q "^release marker recorded (t=" || {
  echo "capped log: the release marker never registered:"; echo "$CAPPED"
  exit 1
}
if echo "$CAPPED" | grep -q "ABORTED\|window complete\|DEADMAN"; then
  echo "capped log: unexpected abort or success verdict:"; echo "$CAPPED"
  exit 1
fi
[ "$(stat -c %s "$OUT/float_capped.csv")" -le 8192 ]
echo "capped log voids the attempt without aborting the run"

# The release protocol on a terminal whose reader stops before the first
# ENTER and resumes only after the app has exited (the reviewer's
# regression, float_terminal_resume.py): the marker 2 s into the run, a
# five presses at 0.3 s intervals (a held key: all ignored), and the
# operator's end 1.3 s after the last,
# before the 6 s window's. Nothing the terminal delivers afterwards tells
# the operator to let go. Its keyboard is a second terminal in canonical
# mode with Ctrl-D, ENTER and 17 blank lines typed before the launch (the
# reviewer's cases): the first live ENTER must still be the release
# marker. The log validates
# only as an operator-ended run: never as a demonstration or as acceptance
# evidence.
python3 "$(dirname "$0")/float_terminal_resume.py" --grid --operator-end \
  --stale-keys=dn --stale-lines=17 \
  "$OUT/float_opend.txt" "$OUT/float_opend.csv" \
  -- "$FLOAT" --config config/crane_x7_vendor_scale.toml \
  --port "$LINK" --log "$OUT/float_opend.csv" --evaluation-time 6 16
[ "$(grep -c "^ENTER ignored (t=" "$OUT/float_opend.txt")" -eq 5 ] || {
  echo "operator end: expected five ignored presses"; exit 1;
}
python3 "$(dirname "$0")/check_float_log.py" --demo --operator-end \
  "$OUT/float_opend.csv"
for mode in --demo --vendor "--vendor --operator-end"; do
  # shellcheck disable=SC2086  # two flags in one word
  if python3 "$(dirname "$0")/check_float_log.py" $mode \
      "$OUT/float_opend.csv" >/dev/null 2>&1; then
    echo "an operator-ended demonstration log validated with $mode"
    exit 1
  fi
done
# Negative: the operator's end must be the LAST row. Moving the event to
# an earlier row must be rejected.
python3 - "$OUT/float_opend.csv" "$OUT/float_opend_moved.csv" <<'EOF'
import csv
import sys
lines = open(sys.argv[1]).read().splitlines()
head = [ln for ln in lines if ln.startswith("#")]
rows = list(csv.DictReader(
    ln for ln in lines if not ln.startswith("#")))
assert rows[-1]["operator_event"] == "1"
rows[-1]["operator_event"] = "0"
rows[-20]["operator_event"] = "1"
with open(sys.argv[2], "w", newline="") as f:
    f.write("\n".join(head) + "\n")
    w = csv.DictWriter(f, fieldnames=list(rows[0].keys()))
    w.writeheader()
    w.writerows(rows)
EOF
if python3 "$(dirname "$0")/check_float_log.py" --demo --operator-end \
    "$OUT/float_opend_moved.csv" 2>/dev/null; then
  echo "checker admitted an operator end that is not the last row"
  exit 1
fi
echo "operator-ended run validated; never demonstration or acceptance"
