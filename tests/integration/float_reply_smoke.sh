#!/usr/bin/env bash
# x7_float --loop reply (the near-1 kHz reply-paced loop) end to end over
# the dxl_emu pty, with the vendor-scale config the app requires:
#  1. a piped release marker: the 5 s demonstration window completes; the
#     log validates in check_float_log.py's reply mode and is refused in
#     every other mode (a reply-paced log is never M-GC3 evidence);
#     rate_limits.py parses it; the footer records zero read and write
#     failures and a confirmed release cue (standard output is the command
#     substitution's pipe, drained by bash: the confirmation path through
#     a pipe's FIONREAD); four tampered copies fail validation;
#  2. no marker: the marker-timeout abort (nonzero exit, void attempt) with
#     a valid log;
#  3. the console's reader stalls AT the marker (float_cue_stall.py): the
#     cue goes into the empty pipe but is not read within the 50 ms bound,
#     so the run ends while the arm is still supported; the loop's timing
#     holds to the end, released never becomes 1, and when the reader
#     resumes the cue is directly followed by the retraction and the
#     void-attempt message;
#  4. the reader stalls BEFORE the marker with output still unread: no cue
#     line is ever written, and the run ends at the press.
# The emulator services its port on its own ~1 ms polling tick, so no rate
# is asserted (and rate_limits.py runs without --check): the loop summary
# and the rate report are printed for the record. Phases 3 and 4 assert the
# loop's own limits (no interval over 5 ms, no failed read), as the stop
# rules already do; each presses ENTER 2 s into the run and stalls its
# reader for 3 s, the app exiting meanwhile, so the two add about 12 s.
# Run from the repo root (models/ and config/ by relative path).
set -eu
EMU="$1"
FLOAT="$2"
INSPECT="$3"
OUT="$4"
CHECK="$(dirname "$0")/check_float_log.py"
STALL="$(dirname "$0")/float_cue_stall.py"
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

# Phase 1: the marker at ~4.5 s of run time, well clear of the 8 s deadline.
set +e
RUN=$( (sleep 5; echo) | "$FLOAT" --config config/crane_x7_vendor_scale.toml \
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
echo "$RUN" | grep -q "^RELEASED (t=" || { echo "missing the cue"; exit 1; }
if echo "$RUN" | grep -q "RELEASE CUE"; then
  echo "a confirmed run reported a failed or void cue"; exit 1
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
grep -q '^# reply_paced: .* released=1 .* cue_failed=0 cue_retracted=0 '\
'console_lines_dropped=0 cue_press_t_s=[0-9]' "$OUT/reply.csv"
uv run --project tools python tools/rate_limits.py "$OUT/reply.csv"

# Tampered copies: no '# loop: reply', a dropped row, a footer that
# reports a failed write, a release confirmed long after its press. Each
# must fail --reply.
grep -v '^# loop: reply$' "$OUT/reply.csv" >"$OUT/reply_unmarked.csv"
awk 'NR != 2000' "$OUT/reply.csv" >"$OUT/reply_gap.csv"
sed 's/ write_failures=0 / write_failures=1 /' "$OUT/reply.csv" \
  >"$OUT/reply_writefail.csv"
sed 's/ cue_press_t_s=[0-9.]*$/ cue_press_t_s=0.000000/' "$OUT/reply.csv" \
  >"$OUT/reply_lateconfirm.csv"
for bad in reply_unmarked reply_gap reply_writefail reply_lateconfirm; do
  if python3 "$CHECK" --reply "$OUT/$bad.csv" >/dev/null 2>&1; then
    echo "$bad.csv validated in reply mode"
    exit 1
  fi
done
echo "tampered reply-paced logs correctly refused"

# Phase 2: no marker. The run aborts at the 8 s deadline as a void
# attempt, and its log is still valid.
set +e
RUN=$("$FLOAT" --config config/crane_x7_vendor_scale.toml --port "$LINK" \
  --loop reply --log "$OUT/reply_nomarker.csv" --evaluation-time 5 15 \
  </dev/null 2>&1)
RC=$?
set -e
echo "$RUN"
[ "$RC" -ne 0 ] || { echo "expected the marker-timeout abort"; exit 1; }
echo "$RUN" | grep -q "^NO release marker within 8 s .*void attempt" || {
  echo "missing the marker-timeout message"; exit 1;
}
python3 "$CHECK" --reply "$OUT/reply_nomarker.csv"
grep -q '^# reply_paced: end=observer_veto .* marker_timeout=1 ' \
  "$OUT/reply_nomarker.csv"
grep -q '^# reply_paced: .* cue_press_t_s=none$' "$OUT/reply_nomarker.csv"

# Phases 3 and 4: the console's reader stalls at the marker, and before it
# with output unread. Each run is a valid void attempt in reply mode, and
# rate_limits.py labels it so.
for mode in at-marker before-marker; do
  set +e
  python3 "$STALL" "$mode" 3 "$OUT/stall_$mode.txt" "$OUT/reply_$mode.csv" \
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
  grep -q "RELEASE CUE FAILED" "$OUT/rate_$mode.txt" || {
    cat "$OUT/rate_$mode.txt"; echo "rate_limits.py: no void label"; exit 1;
  }
done
echo "float reply smoke OK"
