#!/usr/bin/env bash
# x7_float --loop reply (the near-1 kHz reply-paced loop) end to end over
# the dxl_emu pty, with the vendor-scale config the app requires. In reply
# mode no output ever tells the operator to let go: ENTER marks the
# operator's own release, accepted only while the run is live.
#  1. a stale ENTER before the switch, then a live one: the stale press is
#     discarded in the first cycle and the release marker is the live one
#     (at ~4.5 s of run time); the 5 s demonstration window completes; the
#     console shows READY and the marker's acknowledgement and no
#     instruction to let go; the log validates in check_float_log.py's
#     reply mode and is refused in every other mode (a reply-paced log is
#     never M-GC3 evidence); rate_limits.py parses it; the footer records
#     zero read and write failures and no dropped console line (standard
#     output is the command substitution's pipe, drained by bash); four
#     tampered copies fail validation;
#  2. only a stale ENTER (then EOF on standard input): it never counts, and
#     the run ends in the marker-timeout abort (nonzero exit, void attempt)
#     with a valid log;
#  3-5. the console's reader stalls (float_console_stall.py): at the marker,
#     before it with output unread, and with the pipe full at the marker.
#     The run carries on to its normal end with the loop's timing kept;
#     the lines are queued (and read late) or, with the pipe full, the
#     marker's acknowledgement is dropped and counted; none tells the
#     operator to let go;
#  6. standard output on a pseudo-terminal whose reader stops before ENTER
#     and resumes only after the app has exited (float_terminal_resume.py,
#     the reviewer's regression): the run ends normally, and nothing the
#     terminal delivers afterwards tells the operator to let go.
# The emulator services its port on its own ~1 ms polling tick, so no rate
# is asserted (and rate_limits.py runs without --check): the loop summary
# and the rate report are printed for the record. Phases 3 to 6 assert the
# loop's own limits (no interval over 5 ms, no failed read), as the stop
# rules already do; each presses ENTER 2 s into the run, so each lasts
# about 9 s.
# Run from the repo root (models/ and config/ by relative path).
set -eu
EMU="$1"
FLOAT="$2"
INSPECT="$3"
OUT="$4"
CHECK="$(dirname "$0")/check_float_log.py"
STALL="$(dirname "$0")/float_console_stall.py"
TERMINAL="$(dirname "$0")/float_terminal_resume.py"
# What an instruction to let go looks like (the grid loop's cue has every
# one of these): no reply-mode line written once the run is live matches.
LET_GO='release the arm|let go|RELEASED|\bNOW\b'
mkdir -p "$OUT"
LINK="$OUT/tty"
# x7_float creates logs EXCLUSIVELY, so every log of a previous run goes.
rm -f "$LINK" "$OUT"/reply*.csv
# Fast Sync Read needs firmware v45 or later.
"$EMU" --link "$LINK" --firmware 45 >"$OUT/emu.log" 2>&1 &
EMU_PID=$!
trap 'kill "$EMU_PID" 2>/dev/null || true' EXIT
for _ in $(seq 1 50); do
  [ -e "$LINK" ] && break
  sleep 0.1
done
[ -e "$LINK" ] || { echo "emulator link never appeared"; exit 1; }
# The bounded read assumes Return Delay Time 0, as on the arm (the
# emulated servos ship 250, which activation refuses).
for id in 2 3 4 5 6 7 8 9; do
  "$INSPECT" --port "$LINK" write "$id" return_delay_time 0 >/dev/null
done

# The lines after "switching to current mode" (once the run is live) must
# hold no instruction to let go.
after_switch() {
  sed -n '/^switching to current mode/,$p' | tail -n +2
}

# Phase 1: a stale ENTER at once (before the switch), the live one at
# ~4.5 s of run time, well clear of the 8 s deadline.
set +e
RUN=$( (echo; sleep 5; echo) | "$FLOAT" \
  --config config/crane_x7_vendor_scale.toml \
  --port "$LINK" --loop reply --log "$OUT/reply.csv" \
  --evaluation-time 5 15 2>&1)
RC=$?
set -e
echo "$RUN"
[ "$RC" -eq 0 ] || { echo "reply-paced run failed (exit $RC)"; exit 1; }
echo "$RUN" | grep -q "^demonstration window complete" || {
  echo "missing the completion message"; exit 1;
}
echo "$RUN" | grep -q "^reply-paced loop: " || {
  echo "missing the loop summary"; exit 1;
}
echo "$RUN" | grep -q "^READY (t=0.00 s): " || {
  echo "missing the READY line"; exit 1;
}
MARK=$(echo "$RUN" | sed -n 's/^release marker recorded (t=\([0-9.]*\) s).*/\1/p')
[ -n "$MARK" ] || { echo "missing the marker acknowledgement"; exit 1; }
# The stale ENTER (t = 0) never counts: the marker is the live press.
awk -v t="$MARK" 'BEGIN { exit !(t > 2.0) }' || {
  echo "the release marker at t=$MARK s is not the live press"; exit 1;
}
if echo "$RUN" | after_switch | grep -Eqi "$LET_GO"; then
  echo "a line once the run was live tells the operator to let go"; exit 1
fi
python3 "$CHECK" --reply "$OUT/reply.csv"
for mode in --demo --vendor --feel ""; do
  # shellcheck disable=SC2086  # an empty mode is no argument
  if WHY=$(python3 "$CHECK" $mode "$OUT/reply.csv" 2>&1); then
    echo "a reply-paced log validated as '${mode:-phase 1}' evidence"
    exit 1
  fi
  echo "$WHY" | grep -q "never M-GC3 evidence" || {
    echo "'${mode:-phase 1}' refused the log for another reason:"
    echo "$WHY"; exit 1;
  }
done
echo "the reply-paced log is refused as 100 Hz evidence in every mode"
grep -q '^# reply_paced: .* read_failures=0 ' "$OUT/reply.csv"
grep -q '^# reply_paced: .* write_failures=0 ' "$OUT/reply.csv"
grep -q '^# reply_paced: end=observer_veto .* window_complete=1 ' \
  "$OUT/reply.csv"
grep -q '^# reply_paced: .* stop=none ' "$OUT/reply.csv"
grep -q '^# reply_paced: .* released=1 .* console_lines_dropped=0$' \
  "$OUT/reply.csv"
uv run --project tools python tools/rate_limits.py "$OUT/reply.csv"

# Tampered copies: no '# loop: reply', a dropped row, a footer that
# reports a failed write, more console lines dropped than were written.
# Each must fail --reply.
grep -v '^# loop: reply$' "$OUT/reply.csv" >"$OUT/reply_unmarked.csv"
awk 'NR != 2000' "$OUT/reply.csv" >"$OUT/reply_gap.csv"
sed 's/ write_failures=0 / write_failures=1 /' "$OUT/reply.csv" \
  >"$OUT/reply_writefail.csv"
sed 's/ console_lines_dropped=0$/ console_lines_dropped=3/' \
  "$OUT/reply.csv" >"$OUT/reply_dropped.csv"
for bad in reply_unmarked reply_gap reply_writefail reply_dropped; do
  if python3 "$CHECK" --reply "$OUT/$bad.csv" >/dev/null 2>&1; then
    echo "$bad.csv validated in reply mode"
    exit 1
  fi
done
echo "tampered reply-paced logs correctly refused"

# Phase 2: only a stale ENTER, typed before the switch, then EOF. It never
# counts: the run aborts at the 8 s deadline as a void attempt, and its
# log is still valid.
set +e
RUN=$(printf '\n' | "$FLOAT" --config config/crane_x7_vendor_scale.toml \
  --port "$LINK" --loop reply --log "$OUT/reply_nomarker.csv" \
  --evaluation-time 5 15 2>&1)
RC=$?
set -e
echo "$RUN"
[ "$RC" -ne 0 ] || { echo "expected the marker-timeout abort"; exit 1; }
echo "$RUN" | grep -q "^NO release marker within 8 s .*void attempt" || {
  echo "missing the marker-timeout message"; exit 1;
}
if echo "$RUN" | grep -q "^release marker recorded"; then
  echo "the stale ENTER counted as the release marker"; exit 1
fi
if echo "$RUN" | after_switch | grep -Eqi "$LET_GO"; then
  echo "a line once the run was live tells the operator to let go"; exit 1
fi
python3 "$CHECK" --reply "$OUT/reply_nomarker.csv"
grep -q '^# reply_paced: end=observer_veto .* released=0 .* marker_timeout=1 ' \
  "$OUT/reply_nomarker.csv"

# Phases 3 to 5: the console's reader stalls at the marker, before it with
# output unread, and with the pipe full at the marker. Each run ends
# normally, and rate_limits.py reads it as a normal end.
for mode in at-marker before-marker full-pipe; do
  set +e
  python3 "$STALL" "$mode" "$OUT/stall_$mode.txt" "$OUT/reply_$mode.csv" \
    -- "$FLOAT" --config config/crane_x7_vendor_scale.toml --port "$LINK" \
    --loop reply --log "$OUT/reply_$mode.csv" --evaluation-time 5 15
  RC=$?
  set -e
  [ "$RC" -eq 0 ] || { echo "stalled-console phase $mode failed"; exit 1; }
  python3 "$CHECK" --reply "$OUT/reply_$mode.csv"
  uv run --project tools python tools/rate_limits.py \
    "$OUT/reply_$mode.csv" >"$OUT/rate_$mode.txt" 2>&1 || {
    cat "$OUT/rate_$mode.txt"; echo "rate_limits.py refused the log"; exit 1;
  }
  grep -q "): normal end " "$OUT/rate_$mode.txt" || {
    cat "$OUT/rate_$mode.txt"; echo "rate_limits.py: not a normal end"; exit 1;
  }
done

# Phase 6: the terminal whose reader resumes only after the app has exited.
set +e
python3 "$TERMINAL" "$OUT/terminal.txt" "$OUT/reply_terminal.csv" \
  -- "$FLOAT" --config config/crane_x7_vendor_scale.toml --port "$LINK" \
  --loop reply --log "$OUT/reply_terminal.csv" --evaluation-time 5 15
RC=$?
set -e
[ "$RC" -eq 0 ] || { echo "terminal-resume phase failed"; exit 1; }
python3 "$CHECK" --reply "$OUT/reply_terminal.csv"
echo "float reply smoke OK"
