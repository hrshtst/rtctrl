#!/usr/bin/env bash
# examples/x7_float_1khz (a program of one's own on the reply-paced 1 kHz
# loop, library headers only) end to end over the dxl_emu pty, with the
# library's 1 kHz preset unchanged:
#  1. refusals before any bus contact: no --port (there is no default
#     port), the default config (torque scale 1.0: not the vendor scale the
#     example states), a log file that exists; and a model that cannot be
#     loaded, which ends the program before it switched anything on (no
#     RUN OVER then);
#  2. a float of 3 s ended by the time: exit 0, RUN OVER, no failed read or
#     write, one log row per cycle with arm::CycleLog's 57 columns (no
#     columns of the program's own), every servo limp afterwards;
#  3. a float ended by ENTER after 2 s (an ENTER typed before the run is
#     live never counts);
#  4. a float ended by SIGINT (Ctrl-C) after 2 s: the verified shutdown
#     runs, exit 0, every servo limp;
#  5. on a second emulator whose wrist is carried at 5 rad/s (dxl_emu
#     --ramp): the motion stop ends the run, exit 1, RUN OVER.
# The emulator services its port on its own ~1 ms polling tick, so no rate
# is asserted. Run from the repo root (models/ and config/ by relative
# path).
set -eu
EMU="$1"
FLOAT="$2"
INSPECT="$3"
OUT="$4"
mkdir -p "$OUT"
LINK="$OUT/tty"
LINK2="$OUT/tty2"
# The example creates its logs EXCLUSIVELY, so every log of a previous run
# goes.
rm -f "$LINK" "$LINK2" "$OUT"/*.csv "$OUT"/*.txt

start_emu() {  # link, log, extra args...
  local link="$1" log="$2"
  shift 2
  # Fast Sync Read needs firmware v45 or later.
  "$EMU" --link "$link" --firmware 45 "$@" >"$log" 2>&1 &
  EMU_PID=$!
  for _ in $(seq 1 50); do
    [ -e "$link" ] && break
    sleep 0.1
  done
  [ -e "$link" ] || { echo "emulator link never appeared"; exit 1; }
  # The bounded read assumes Return Delay Time 0, as on the arm (the
  # emulated servos ship 250, which activation refuses).
  for id in 2 3 4 5 6 7 8 9; do
    "$INSPECT" --port "$link" write "$id" return_delay_time 0 >/dev/null
  done
}

EMU_PID=
RUN_PID=
trap '[ -n "$RUN_PID" ] && kill "$RUN_PID" 2>/dev/null;
      [ -n "$EMU_PID" ] && kill "$EMU_PID" 2>/dev/null; true' EXIT

every_servo_limp() {  # link
  for id in 2 3 4 5 6 7 8 9; do
    local torque
    torque=$("$INSPECT" --port "$1" read "$id" torque_enable)
    case "$torque" in
      *" 0"|0) ;;
      *) echo "servo $id still has torque enabled ($torque)"; exit 1 ;;
    esac
  done
}

rows() { tail -n +2 "$1" | wc -l; }

# ---- 1. refusals before any bus contact
set +e
R=$("$FLOAT" --log "$OUT/none.csv" 2>&1); RC=$?
set -e
[ "$RC" -eq 2 ] || { echo "no --port: expected exit 2, got $RC"; exit 1; }
echo "$R" | grep -q "^--port and --log are required$" || {
  echo "no --port: missing the refusal"; exit 1; }
[ ! -e "$OUT/none.csv" ] || { echo "no --port: a log was created"; exit 1; }

set +e
R=$("$FLOAT" --port /nonexistent-rtctrl-port --config config/crane_x7.toml \
    --log "$OUT/scale.csv" 2>&1); RC=$?
set -e
[ "$RC" -eq 1 ] || { echo "plain config: expected exit 1, got $RC"; exit 1; }
echo "$R" | grep -q "^refused before any bus contact (torque scale): " || {
  echo "plain config: missing the torque-scale refusal"; echo "$R"; exit 1; }

start_emu "$LINK" "$OUT/emu.log"

: >"$OUT/exists.csv"
set +e
R=$("$FLOAT" --port "$LINK" --log "$OUT/exists.csv" 3 2>&1 </dev/null); RC=$?
set -e
[ "$RC" -eq 1 ] || { echo "existing log: expected exit 1, got $RC"; exit 1; }
echo "$R" | grep -q "^cannot create log file .*never overwritten" || {
  echo "existing log: missing the refusal"; echo "$R"; exit 1; }

# A model that cannot be loaded: the program ends before it switched
# anything on, and must not report a limp arm from a shutdown that never
# ran (review finding).
set +e
R=$("$FLOAT" --port "$LINK" --log "$OUT/nomodel.csv" \
    --model /nonexistent-rtctrl-model.ztk 3 2>&1 </dev/null); RC=$?
set -e
[ "$RC" -eq 1 ] || { echo "bad model: expected exit 1, got $RC"; exit 1; }
if echo "$R" | grep -q "RUN OVER"; then
  echo "bad model: RUN OVER although nothing was switched on"; echo "$R"
  exit 1
fi
echo "$R" | grep -q "^this program switched nothing on" || {
  echo "bad model: missing its line"; echo "$R"; exit 1; }
every_servo_limp "$LINK"

# ---- 2. ended by the time
set +e
R=$("$FLOAT" --port "$LINK" --log "$OUT/timed.csv" 3 2>&1 </dev/null); RC=$?
set -e
echo "$R"
[ "$RC" -eq 0 ] || { echo "timed run failed (exit $RC)"; exit 1; }
echo "$R" | grep -q "^run ended after 3\.0[0-9] s: the time was up$" || {
  echo "timed run: missing its end line"; exit 1; }
echo "$R" | grep -q "^RUN OVER: " || { echo "timed run: no RUN OVER"; exit 1; }
echo "$R" | grep -q "^reply-paced loop: .* 0 failed reads, 0 failed writes; runner: completed; loop stop: " || {
  echo "timed run: the loop summary reports a failure"; exit 1; }
CYCLES=$(echo "$R" | sed -n 's/^reply-paced loop: \([0-9]*\) cycles.*/\1/p')
[ -n "$CYCLES" ] && [ "$CYCLES" -gt 2000 ] || {
  echo "timed run: too few cycles ($CYCLES)"; exit 1; }
# one row per cycle but the last (the cycle that reaches the time writes no
# command), give or take the two cycles of the run's start
N=$(rows "$OUT/timed.csv")
[ "$N" -ge $((CYCLES - 3)) ] && [ "$N" -le "$CYCLES" ] || {
  echo "timed run: $N rows for $CYCLES cycles"; exit 1; }
COLS=$(head -1 "$OUT/timed.csv" | tr ',' '\n' | wc -l)
[ "$COLS" -eq 57 ] || { echo "timed run: $COLS columns, not 57"; exit 1; }
BAD=$(tail -n +2 "$OUT/timed.csv" | awk -F, 'NF != 57' | wc -l)
[ "$BAD" -eq 0 ] || { echo "timed run: $BAD rows of another width"; exit 1; }
head -1 "$OUT/timed.csv" | grep -q "^t,feedback_time,feedback_seq," || {
  echo "timed run: unexpected header"; exit 1; }
every_servo_limp "$LINK"

# ---- 3. ended by ENTER (a stale ENTER first, which never counts)
set +e
R=$( (echo; sleep 2.5; echo; sleep 1) | "$FLOAT" --port "$LINK" \
     --log "$OUT/enter.csv" 10 2>&1); RC=$?
set -e
echo "$R"
[ "$RC" -eq 0 ] || { echo "ENTER run failed (exit $RC)"; exit 1; }
T=$(echo "$R" | sed -n 's/^run ended after \([0-9.]*\) s: ENTER$/\1/p')
[ -n "$T" ] || { echo "ENTER run: missing its end line"; exit 1; }
awk -v t="$T" 'BEGIN { exit !(t > 0.5 && t < 6.0) }' || {
  echo "ENTER run: ended at $T s (the stale ENTER counted, or the live one "
  echo "did not)"; exit 1; }
echo "$R" | grep -q "^RUN OVER: " || { echo "ENTER run: no RUN OVER"; exit 1; }
every_servo_limp "$LINK"

# ---- 4. ended by SIGINT
"$FLOAT" --port "$LINK" --log "$OUT/sigint.csv" 10 \
  >"$OUT/sigint.txt" 2>&1 </dev/null &
RUN_PID=$!
sleep 2.5
kill -INT "$RUN_PID"
set +e
wait "$RUN_PID"; RC=$?
set -e
RUN_PID=
cat "$OUT/sigint.txt"
[ "$RC" -eq 0 ] || { echo "SIGINT run failed (exit $RC)"; exit 1; }
grep -q "^run ended after [0-9.]* s: stopped by a signal (Ctrl-C)$" \
  "$OUT/sigint.txt" || { echo "SIGINT run: missing its end line"; exit 1; }
grep -q "^RUN OVER: " "$OUT/sigint.txt" || {
  echo "SIGINT run: no RUN OVER"; exit 1; }
[ "$(rows "$OUT/sigint.csv")" -gt 500 ] || {
  echo "SIGINT run: the log is short"; exit 1; }
every_servo_limp "$LINK"

kill "$EMU_PID" 2>/dev/null || true
wait "$EMU_PID" 2>/dev/null || true
EMU_PID=

# ---- 5. the motion stop: the wrist carried 0.5 rad in 0.1 s (5 rad/s,
# above the example's 4 rad/s), 2 s after the switch to current mode
start_emu "$LINK2" "$OUT/emu2.log" --ramp 8:2:0.5:0.1
set +e
R=$("$FLOAT" --port "$LINK2" --log "$OUT/stop.csv" 10 2>&1 </dev/null); RC=$?
set -e
echo "$R"
[ "$RC" -eq 1 ] || { echo "motion stop: expected exit 1, got $RC"; exit 1; }
echo "$R" | grep -q "^run ended after [0-9.]* s: the motion stop$" || {
  echo "motion stop: missing its end line"; exit 1; }
echo "$R" | grep -q "^MOTION STOP: joint 6 at [0-9.-]* rad/s (limit 4.00) at t=" || {
  echo "motion stop: missing its line"; exit 1; }
echo "$R" | grep -q "^RUN OVER: " || { echo "motion stop: no RUN OVER"; exit 1; }
every_servo_limp "$LINK2"

echo "float 1 kHz example smoke OK"
