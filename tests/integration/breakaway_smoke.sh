#!/usr/bin/env bash
# x7_pd --joint elbow --breakaway positive|negative (the breakaway probe,
# apps/gravity/breakaway_probe.hpp, wired into gravity/float_app.cpp) end to
# end over the dxl_emu pty, on the reply-paced loop (the only loop it runs
# on), with the vendor-scale config the app requires. Each run on a fresh
# emulator (dxl_emu --firmware 45, Return Delay Time 0, as pd_smoke.sh's
# reply runs). The emulated servos do not move under current commands, so
# the arm is still unless dxl_emu --ramp ID:T:DELTA:DUR carries one servo
# DELTA rad over DUR s, T s of emulator time after torque-on in current
# mode. The ENTER comes 4 s after the launch (the marker about 3.5 s into
# the run, the probe's start one sample later), so on a still arm the
# staircase begins about 5.5 s into the run. Emulator time runs slower than
# the run's (the emulator ticks a fixed step per poll, and sleeps between
# polls): a ramp at T = 7.25 s starts about 0.4 s later in run time.
# Every run: no output once the run is live tells the operator to let go,
# its log validates with check_float_log.py --pd (the probe recomputed from
# the rows), every float mode refuses it, and the numbers are printed.
#  1. ceiling: a still arm, --breakaway positive at the default ceiling
#     (0.6 Nm), --evaluation-time 16: the staircase starts 2 s after the
#     engagement and climbs 24 steps to 0.6 Nm (12 s), state ceiling,
#     undetected_nm=0.600000, then the window ends the run (exit 0, 2 s
#     after the ceiling); the 16 s window is shorter than the 8 s settling
#     deadline plus the 12 s staircase, so a WARNING says so (stderr);
#  1b. --breakaway-ceiling 2.0 (the maximum), ended by the operator 5 s
#     after the marker, a few levels into its 40 s staircase: the header
#     (ceiling_nm=2 ceiling_requested_nm=2), the instructions and the
#     staircase line say 2.000 Nm, the defaults that follow the ceiling are
#     a 50 s window and a 60 s outer duration, the log validates, and the
#     closing block says the probe was still running;
#  1c. --breakaway-ceiling 0.1 on a still arm: 4 levels (2 s) to the
#     ceiling, undetected_nm=0.100000, then a 6 s window ends the run;
#  1d. --breakaway-ceiling 2.5, above the maximum: capped at 2.0 Nm, never
#     refused, with a WARNING on stderr before any bus contact, a NOTE line
#     right after the probe sentence of the instructions, and a sentence in
#     the closing block; the header says ceiling_nm=2
#     ceiling_requested_nm=2.5; ended by the operator early (exit 0), the
#     log valid;
#  2. onset: the elbow (id 5) ramped 13 counts (0.02 rad) over 0.2 s in the
#     bias direction 7.25 s of emulator time after torque-on: state onset,
#     detected_nm - undetected_nm = 0.025, no bias on any row after the end,
#     and the interval in the band the ramp's timing allows (see
#     ONSET_LEVELS below); the operator's second ENTER ends the run;
#  3. the same, negative direction, with the ramp negative;
#  4. reverse: positive bias, the elbow ramped negative: state reverse;
#  5. other joint: the forearm twist (id 6, joint 4) ramped 10 counts during
#     the staircase: state other_moved, other_joint=4;
#  6. not still: the forearm twist turning at 0.01 rad/s from before the
#     marker until long after the 8 s still deadline (a 2.5-count band
#     lasts 0.38 s): state not_still, probe_bias 0 on every row, no
#     staircase line;
#  7. the probe joint's own stop: the elbow ramped 8 degrees over 1 s in
#     the bias direction during the staircase: the onset is detected and
#     the bias removed, then the motion stop ends the run on joint 3 at its
#     own 5-degree limit (exit 1), the log valid;
#  8. the limiter: the elbow's Current Limit register lowered on the
#     emulator so that the limiter clamps the staircase's request at level
#     10 (0.250 Nm): the applied record's clamped3 flag ends the probe
#     (aborted, no result), the bias removed, the log valid;
#  9. tampered copies of the onset log, each refused by --pd (the release
#     posture and the probe's renamed and new keys among them); two
#     synthetic INCONCLUSIVE copies of the ceiling log (review finding 2,
#     both directions: the elbow 3 counts off from 2 ms before the
#     staircase's end, the rows and summaries rewritten as the rules give)
#     that must validate as INCONCLUSIVE, and the same rows still saying
#     ceiling, refused; and one copy
#     that must still validate: a one-count flicker of the elbow inside the
#     still window puts its still position on a half count, where the onset
#     comparison falls exactly on its limit and the print cannot decide it
#     (the checker follows the log); with a two-count flicker the onset row
#     is impossible and the copy is refused;
#     and the two cases of the sitting of 2026-12-01 as synthetic copies:
#     a read the arm refused to send, with no failed read (validates; any
#     other arm stop behind that end is refused), and the held row of the
#     repeated initial control time (validates; refused when not held, and
#     on any later row);
# 10. the refusals before any bus contact (none opens the log), those of
#     --breakaway-ceiling among them (a request that is not a whole number
#     of 0.025 Nm steps, at least one), and the too-short window's warning,
#     first on stderr, before the port's error;
# 11. tools/rate_limits.py reads probe logs (normal end), tools/pd_phases.py
#     reads one, and tools/breakaway.py reads the two onsets with the run
#     the motion stop ended: that run's banner, its travel from the release
#     posture through the tripping sample (5 degrees and more), its
#     exclusion from the combined detections, and the pair line.
# RUN_SERIAL in ctest, as the other reply-paced smokes. Run from the repo
# root (models/ and config/ by relative path).
set -eu
MODE="$1"
EMU="$2"
PD="$3"
FLOAT="$4"
INSPECT="$5"
OUT="$6"
CHECK="$(dirname "$0")/check_float_log.py"
CONFIG=config/crane_x7_vendor_scale.toml
LET_GO='release the arm|let go|RELEASED|\bNOW\b'
[ "$MODE" = reply ] || {
  echo "usage: breakaway_smoke.sh reply EMU X7_PD X7_FLOAT DXL_INSPECT OUT"
  echo "(the breakaway probe runs on the reply-paced loop only)"
  exit 2
}
START=$(date +%s)
mkdir -p "$OUT"
# x7_pd creates logs EXCLUSIVELY, so every log of a previous run goes.
for n in 1 2 3 4 5 6 7 8 9 10 11; do rm -f "$OUT/tty$n"; done
rm -f "$OUT"/*.csv "$OUT"/*.check "$OUT"/*.txt
EMU_PIDS=""
trap 'for p in $EMU_PIDS; do kill "$p" 2>/dev/null || true; done' EXIT

# start_emu LINK LOG [dxl_emu options]: one emulator on its own pty link.
start_emu() {
  local link="$1" log="$2"
  shift 2
  # Fast Sync Read needs firmware v45 or later.
  "$EMU" --link "$link" --firmware 45 "$@" >"$log" 2>&1 &
  EMU_PIDS="$EMU_PIDS $!"
  for _ in $(seq 1 50); do
    [ -e "$link" ] && break
    sleep 0.1
  done
  [ -e "$link" ] || { echo "emulator link $link never appeared"; exit 1; }
  # The bounded read assumes Return Delay Time 0, as on the arm.
  for id in 2 3 4 5 6 7 8 9; do
    "$INSPECT" --port "$link" write "$id" return_delay_time 0 >/dev/null
  done
}

after_switch() {
  sed -n '/^switching to current mode/,$p' | tail -n +2
}

no_let_go() {
  if echo "$1" | after_switch | grep -Eqi "$LET_GO"; then
    echo "a line once the run was live tells the operator to let go"; exit 1
  fi
}

# Every float mode refuses a probe log, and says to use --pd.
refused_by_float_modes() {
  local log="$1" mode why
  local expect="an elbow breakaway-probe log (x7_pd --breakaway, run_mode: elbow-breakaway) is never float evidence"
  for mode in "" --demo --vendor --feel --reply "--demo --operator-end" \
      "--vendor --operator-end" "--legacy --vendor"; do
    # shellcheck disable=SC2086  # flags in one word; empty is no argument
    if why=$(python3 "$CHECK" $mode "$log" 2>&1); then
      echo "$log validated as '${mode:-phase 1}' float evidence"; exit 1
    fi
    echo "$why" | grep -q "$expect" || {
      echo "'${mode:-phase 1}' refused $log for another reason:"
      echo "$why"; exit 1;
    }
  done
}

# probe_run NAME LINK DIRECTION END [x7_pd options]: one probe run. END is
# the second ENTER's delay after the first (s), or "none" (one ENTER only).
# RUN and RC are its result.
probe_run() {
  local name="$1" link="$2" direction="$3" end="$4"
  shift 4
  set +e
  if [ "$end" = none ]; then
    RUN=$( (sleep 4; echo) | "$PD" --config "$CONFIG" --port "$link" \
      --loop reply --joint elbow --breakaway "$direction" \
      --log "$OUT/$name.csv" "$@" 2>&1)
  else
    RUN=$( (sleep 4; echo; sleep "$end"; echo) | "$PD" --config "$CONFIG" \
      --port "$link" --loop reply --joint elbow --breakaway "$direction" \
      --log "$OUT/$name.csv" "$@" 2>&1)
  fi
  RC=$?
  set -e
  echo "$RUN"
  echo "$RUN" | grep -q "^elbow BREAKAWAY PROBE on the reply-paced loop, $direction direction (outer deadline [0-9]* s).$" || {
    echo "$name: missing the probe's headline"; exit 1;
  }
  echo "$RUN" | grep -q "^From your first ENTER on, the elbow (joint 3, servo ID 5) keeps floating like every other joint; once the whole arm has been still for 2 s, a bias torque is added to the elbow in the $direction direction of joint 3, in steps of 0.025 Nm every 0.5 s up to $CEIL Nm, and removed when a sustained displacement of the elbow is detected (3 encoder counts for 5 ms).$" || {
    echo "$name: missing the probe's instructions"; exit 1;
  }
  echo "$RUN" | grep -q "^The run ends by itself, arm limp, if the elbow moves more than 5 degrees or any other arm joint more than 30 degrees from where it is at your first ENTER, or any arm joint faster than 2 rad/s.$" || {
    echo "$name: missing the motion stop's sentence with the elbow's limit"
    exit 1;
  }
  if echo "$RUN" | grep -q "PD DEMONSTRATION\|PD level\|held where it is"; then
    echo "$name: a probe run described a PD"; exit 1
  fi
  echo "$RUN" | grep -q "^READY (t=0.00 s): " || {
    echo "$name: missing the READY line"; exit 1;
  }
  echo "$RUN" | grep -q "^release marker recorded (t=" || {
    echo "$name: missing the marker acknowledgement"; exit 1;
  }
  echo "$RUN" | grep -q "^  probe started at t=[0-9.]* s (the sample after the release marker)$" || {
    echo "$name: missing the probe's start in its closing block"; exit 1;
  }
  echo "$RUN" | grep -q "^  limiter on joint 3: command clamped on $CLAMPED rows, soft-limit gate on 0 rows$" || {
    echo "$name: missing the limiter counts (or the limiter acted otherwise)"
    exit 1;
  }
  echo "$RUN" | grep -q "^RUN OVER: the verified shutdown completed; torque is off and the arm is limp$" || {
    echo "$name: missing the verified shutdown"; exit 1;
  }
  no_let_go "$RUN"
  python3 "$CHECK" --pd "$OUT/$name.csv" >"$OUT/$name.check"
  cat "$OUT/$name.check"
  grep -q "^elbow breakaway-probe log ok: .*, elbow breakaway probe verified (anchor at release, engaged at t=[0-9.]* s; breakaway probe $direction: .*; zero gains: pd_tau 0 on every row; limiter on joint 3: $CLAMPED clamped rows, 0 gated rows; .*); NEVER acceptance evidence$" \
    "$OUT/$name.check"
  grep -q '^# run_mode: elbow-breakaway$' "$OUT/$name.csv"
  grep -q '^# pd: joint=3 level=0 kp=0 kd=0 cap_nm=0.5 vel_tau_s=0.003 vel_hyst_rad=0 vel_res_tau_s=0 ramp_s=0.5 motion=hold amplitude_rad=0 peak_speed_rad_s=0.3 move_delay_s=2 anchor=release$' \
    "$OUT/$name.csv"
  local sign=+1
  [ "$direction" = negative ] && sign=-1
  grep -A 2 '^# pd: ' "$OUT/$name.csv" | sed -n 2p | grep -q '^# motion_stop: displacement_rad=0.523599 speed_rad_s=2 speed_window_s=0.05 joints=0-6 from=release probe_joint=3 probe_displacement_rad=0.087266$' || {
    echo "$name: the motion stop's line (with the elbow's limit) does not follow the pd line"
    exit 1;
  }
  grep -A 2 '^# pd: ' "$OUT/$name.csv" | sed -n 3p | grep -q "^# probe: joint=3 sign=$sign step_nm=0.025 step_s=0.5 ceiling_nm=$CEIL_G ceiling_requested_nm=$REQ_G still_window_s=2 still_counts=2 still_deadline_s=8 onset_counts=3 onset_sustain_s=0.005 other_counts=6\$" || {
    echo "$name: the probe line does not follow the motion stop's"; exit 1;
  }
  grep -q '^t,.*,pd_q_ref,pd_dq_ref,pd_v,pd_tau,pd_clamped,probe_gravity,probe_bias,probe_level,probe_state$' \
    "$OUT/$name.csv"
  # The last three lines: the PD's summary, the probe's, the motion stop's.
  tail -n 3 "$OUT/$name.csv" | sed -n 1p | grep -q "^# pd_summary: clamped_updates=0 move_started=0 move_t0=-1 engaged=1 engage_t=[0-9.]* move_amplitude=0 move_refused=0 limiter_clamped_rows=$CLAMPED limiter_gated_rows=0\$"
  tail -n 3 "$OUT/$name.csv" | sed -n 2p | grep -q "^# probe_summary: state=[a-z_]* sign=$sign t_start=[0-9.]* t_ramp=[-0-9.]* t_end=[-0-9.]* steps_held=[0-9]* undetected_nm=[0-9.]* detected_nm=[0-9.]* t_onset=[-0-9.]* pending=\(-1\|0\|1\) t_pending=[-0-9.]* other_joint=-\?[0-9] peak_after_rad=[-0-9.]* gravity_at_ramp_nm=[-0-9.]* q_still=[-0-9.]*\(,[-0-9.]*\)\{6\} q_release=[-0-9.]*\(,[-0-9.]*\)\{6\}\$"
  tail -n 1 "$OUT/$name.csv" | grep -q '^# motion_stop_summary: '
  refused_by_float_modes "$OUT/$name.csv"
}

# The rows on which the limiter clamped the elbow's command, as every run
# expects them: none, but in case 8 (the limiter's own case).
CLAMPED=0
# The run's ceiling as the texts print it (%.3f) and as the "# probe:" line
# records it (ceiling_nm, %g), and the ceiling asked for as that line
# records it (ceiling_requested_nm): the default, but in cases 1b to 1d.
CEIL=0.600
CEIL_G=0.6
REQ_G=0.6

# summary NAME KEY: a value of the log's "# probe_summary:" line.
summary() {
  sed -n 's/^# probe_summary: //p' "$OUT/$1.csv" | tr ' ' '\n' \
    | sed -n "s/^$2=//p"
}

# measure NAME: the run's numbers from its log, for the record (and the
# checks below): the engagement, the staircase, the elbow's first move from
# its still position, the end, the bias rows.
measure() {
  python3 - "$OUT/$1.csv" <<'EOF'
import csv
import math
import sys
lines = open(sys.argv[1]).read().splitlines()
rows = list(csv.DictReader(ln for ln in lines if not ln.startswith("#")))
s = dict(tok.split("=", 1) for tok in next(
    ln for ln in lines if ln.startswith("# probe_summary:")).split(":", 1)[1].split())
state = [int(r["probe_state"]) for r in rows]
k_engage = state.index(1)
q_still = [float(v) for v in s["q_still"].split(",")]
count = 2 * math.pi / 4096
first = {}
for j in (3, 4):
    first[j] = next((r["t"] for r in rows[k_engage:]
                     if abs(float(r[f"q{j}"]) - float(rows[k_engage][f"q{j}"]))
                     > 0.5 * count), "never")
biased = [r for r in rows if float(r["probe_bias"]) != 0.0]
k_end = next((k for k, x in enumerate(state) if x > 2), None)
after = [r for r in rows[k_end + 1:]] if k_end is not None else []
print(f"{sys.argv[1].rsplit('/', 1)[-1]}: {len(rows)} rows; engaged t="
      f"{rows[k_engage]['t']}; staircase t_ramp={s['t_ramp']}; elbow first "
      f"moved t={first[3]}, forearm twist t={first[4]}; state {s['state']} "
      f"at t_end={s['t_end']}; steps_held={s['steps_held']} interval "
      f"[{s['undetected_nm']}, {s['detected_nm']}] Nm (none detected, "
      f"detected), t_onset={s['t_onset']}, pending={s['pending']}, "
      f"other_joint={s['other_joint']}, peak_after="
      f"{math.degrees(float(s['peak_after_rad'])):.2f} deg, gravity at ramp "
      f"{s['gravity_at_ramp_nm']} Nm; {len(biased)} rows with a bias (largest "
      f"{max((abs(float(r['probe_bias'])) for r in biased), default=0):.3f} "
      f"Nm); {sum(float(r['probe_bias']) != 0.0 for r in after)} biased rows "
      "after the end")
EOF
}

# Case 1: ceiling at the default 0.6 Nm. A still arm; the 16 s window ends
# the run 2 s after the staircase's last step (marker + 2 s still + 24 x
# 0.5 s). It is shorter than the settling deadline plus the staircase
# (8 + 12 s), which a warning says before the run.
start_emu "$OUT/tty1" "$OUT/emu1.log"
probe_run ceiling "$OUT/tty1" positive none --evaluation-time 16
[ "$RC" -eq 0 ] || { echo "ceiling run failed (exit $RC)"; exit 1; }
echo "$RUN" | grep -q "^WARNING: the window of 16 s can end the run before the staircase reaches its ceiling (needs up to 20 s)$" || {
  echo "missing the short window's warning"; exit 1;
}
echo "$RUN" | grep -q "^breakaway probe (t=[0-9.]* s): the arm has been still for 2 s; a bias on the elbow starts in the positive direction of joint 3, 0.025 Nm every 0.5 s, up to 0.600 Nm$" || {
  echo "missing the staircase's start line"; exit 1;
}
echo "$RUN" | grep -q "^breakaway probe (t=[0-9.]* s): no sustained displacement detected through 0.600 Nm of bias, the ceiling; the bias is removed and the elbow floats$" || {
  echo "missing the ceiling line"; exit 1;
}
echo "$RUN" | grep -A 2 "^elbow breakaway probe, positive direction: no sustained displacement detected through 0.600 Nm, the ceiling (each level held 0.5 s; detection: 3 counts for 5 ms): not a lower bound on the friction$" > "$OUT/ceiling.closing" || {
  echo "missing the ceiling's closing line"; exit 1;
}
sed -n 2p "$OUT/ceiling.closing" | grep -q "^  gravity term [-0-9.]* Nm when the staircase began at t=[0-9.]* s; the elbow then moved at most 0.00 degrees along the bias$" || {
  echo "missing the ceiling's gravity and travel line"; exit 1;
}
sed -n 3p "$OUT/ceiling.closing" | grep -q "^  the elbow settled 0.00 degrees from its release posture before the staircase$" || {
  echo "missing the ceiling's settled line"; exit 1;
}
if echo "$RUN" | grep -qi "lower bound only\|no motion up to"; then
  echo "the ceiling is worded as a lower bound"; exit 1
fi
echo "$RUN" | grep -q "^demonstration window complete (marker at .*NOT acceptance evidence) — done$" || {
  echo "the ceiling run did not end at its window"; exit 1;
}
grep -q "; breakaway probe positive: none detected through 0.600 Nm, the ceiling (not a lower bound); ceiling 0.600 Nm (24 levels);" \
  "$OUT/ceiling.check"
[ "$(summary ceiling state)" = ceiling ] || { echo "ceiling: state $(summary ceiling state)"; exit 1; }
[ "$(summary ceiling undetected_nm)" = 0.600000 ] || { echo "ceiling: undetected_nm $(summary ceiling undetected_nm)"; exit 1; }
[ "$(summary ceiling steps_held)" = 24 ] || { echo "ceiling: steps_held $(summary ceiling steps_held)"; exit 1; }
measure ceiling
# check_staircase LOG LEVELS: the staircase began 2 s after the engagement
# and reached the ceiling LEVELS steps of 0.5 s later, every level and its
# bias logged.
check_staircase() {
  python3 - "$OUT/$1.csv" "$2" <<'EOF'
import csv
import sys
lines = open(sys.argv[1]).read().splitlines()
rows = list(csv.DictReader(ln for ln in lines if not ln.startswith("#")))
s = dict(tok.split("=", 1) for tok in next(
    ln for ln in lines if ln.startswith("# probe_summary:")).split(":", 1)[1].split())
n = int(sys.argv[2])
# The summary's times (%.6f) of the engaging sample, the staircase's first
# and the ceiling's: the probe compares the unrounded times, so each
# difference is its own within two %.6f roundings (1 us). (The row's t
# column prints 0.1 ms and cannot be compared with them.)
t_engage, t_ramp, t_end = (float(s["t_start"]), float(s["t_ramp"]),
                           float(s["t_end"]))
# The staircase starts 2 s after the engagement on a still arm (the first
# sample at least 2 s after it), and the ceiling n steps of 0.5 s later.
assert 2.0 - 1e-6 <= t_ramp - t_engage <= 2.0 + 0.012, (t_engage, t_ramp)
assert 0.5 * n - 1e-6 <= t_end - t_ramp <= 0.5 * n + 0.012, (t_ramp, t_end)
levels = sorted({int(r["probe_level"]) for r in rows})
assert levels == list(range(n + 1)), levels
biases = sorted({round(float(r["probe_bias"]), 6) for r in rows})
assert biases == [round(0.025 * k, 6) for k in range(n + 1)], biases
print(f"{sys.argv[1].rsplit('/', 1)[-1]}: staircase "
      f"{t_ramp - t_engage:.4f} s after the engagement, ceiling "
      f"{t_end - t_ramp:.4f} s after the staircase began; levels 0..{n} and "
      f"biases 0..{0.025 * n:.3f} Nm all logged")
EOF
}
check_staircase ceiling 24

# Case 1b: the maximum ceiling, 2.0 Nm, ended by the operator 5 s after
# the marker (the staircase about 3 s old, a few levels up): the run's
# ceiling is in the header, the instructions and the staircase's line, the
# defaults that follow it are a 50 s window and a 60 s outer duration, and
# the closing block says the probe was still running (no measurement).
CEIL=2.000
CEIL_G=2
REQ_G=2
start_emu "$OUT/tty9" "$OUT/emu9.log"
probe_run ceil20 "$OUT/tty9" positive 5 --breakaway-ceiling 2.0
[ "$RC" -eq 0 ] || { echo "2.0 Nm run failed (exit $RC)"; exit 1; }
echo "$RUN" | grep -q "^breakaway probe (t=[0-9.]* s): the arm has been still for 2 s; a bias on the elbow starts in the positive direction of joint 3, 0.025 Nm every 0.5 s, up to 2.000 Nm$" || {
  echo "2.0 Nm: missing the staircase's start line with 2.000 Nm"; exit 1;
}
echo "$RUN" | grep -q "^elbow breakaway probe, positive direction: the probe was still running when the run ended (the staircase at 0\.[0-9]* Nm since t=[0-9.]* s): the bias was removed by the shutdown (no result)$" || {
  echo "2.0 Nm: missing the still-running closing line"; exit 1;
}
echo "$RUN" | grep -q "^run ended by the operator at t=.*NOT acceptance evidence" || {
  echo "2.0 Nm: missing the operator-end message"; exit 1;
}
# The defaults at the maximum: 8 s + 40 s staircase + 2 s = 50 s, plus 10.
echo "$RUN" | grep -q "^elbow BREAKAWAY PROBE on the reply-paced loop, positive direction (outer deadline 60 s).$" || {
  echo "2.0 Nm: the default outer deadline is not 60 s"; exit 1;
}
echo "$RUN" | grep -q "^Without a second ENTER the run ends 50.0 s after the first; " || {
  echo "2.0 Nm: the default window is not 50 s"; exit 1;
}
grep -q '^# duration_s: 60.0$' "$OUT/ceil20.csv"
grep -q '^# evaluation_window_s: 50$' "$OUT/ceil20.csv"
if echo "$RUN" | grep -q "WARNING: the window\|capped\|NOTE:"; then
  echo "2.0 Nm: a window or cap warning at the maximum itself"; exit 1
fi
[ "$(summary ceil20 state)" = ramping ] || { echo "2.0 Nm: state $(summary ceil20 state)"; exit 1; }
grep -q "; breakaway probe positive: still ramping when the run ended; no result; ceiling 2.000 Nm (80 levels);" \
  "$OUT/ceil20.check"
measure ceil20
CEIL=0.600
CEIL_G=0.6
REQ_G=0.6

# Case 1c: the ceiling 0.1 Nm: 4 levels (2 s), on a still arm; a 6 s window
# ends the run 2 s after the ceiling.
CEIL=0.100
CEIL_G=0.1
REQ_G=0.1
start_emu "$OUT/tty10" "$OUT/emu10.log"
probe_run ceil01 "$OUT/tty10" positive none --breakaway-ceiling 0.1 \
  --evaluation-time 6
[ "$RC" -eq 0 ] || { echo "0.1 Nm run failed (exit $RC)"; exit 1; }
echo "$RUN" | grep -q "^breakaway probe (t=[0-9.]* s): no sustained displacement detected through 0.100 Nm of bias, the ceiling; the bias is removed and the elbow floats$" || {
  echo "0.1 Nm: missing the ceiling line"; exit 1;
}
echo "$RUN" | grep -q "^demonstration window complete (marker at .*NOT acceptance evidence) — done$" || {
  echo "0.1 Nm: the run did not end at its window"; exit 1;
}
[ "$(summary ceil01 state)" = ceiling ] || { echo "0.1 Nm: state $(summary ceil01 state)"; exit 1; }
[ "$(summary ceil01 undetected_nm)" = 0.100000 ] || { echo "0.1 Nm: undetected_nm $(summary ceil01 undetected_nm)"; exit 1; }
[ "$(summary ceil01 steps_held)" = 4 ] || { echo "0.1 Nm: steps_held $(summary ceil01 steps_held)"; exit 1; }
grep -q "; breakaway probe positive: none detected through 0.100 Nm, the ceiling (not a lower bound); ceiling 0.100 Nm (4 levels);" \
  "$OUT/ceil01.check"
echo "$RUN" | grep -q "^WARNING: the window of 6 s can end the run before the staircase reaches its ceiling (needs up to 10 s)$" || {
  echo "0.1 Nm: missing the short window's warning"; exit 1;
}
measure ceil01
check_staircase ceil01 4
CEIL=0.600
CEIL_G=0.6
REQ_G=0.6

# Case 1d: a ceiling above the maximum, 2.5 Nm: capped at 2.0 Nm with a
# warning (three times), never refused; ended by the operator 5 s after the
# marker.
CEIL=2.000
CEIL_G=2
REQ_G=2.5
start_emu "$OUT/tty11" "$OUT/emu11.log"
probe_run ceilcap "$OUT/tty11" positive 5 --breakaway-ceiling 2.5
[ "$RC" -eq 0 ] || { echo "capped run failed (exit $RC)"; exit 1; }
# (a) at once, on stderr, before any bus contact (before the "bus:" line).
echo "$RUN" | grep -q "^WARNING: --breakaway-ceiling 2.500 Nm is above the maximum; this run's ceiling is capped at 2.000 Nm$" || {
  echo "capped: missing the WARNING line"; exit 1;
}
[ "$(echo "$RUN" | grep -n "^WARNING: --breakaway-ceiling" | cut -d: -f1)" -lt \
  "$(echo "$RUN" | grep -n "^bus: " | cut -d: -f1)" ] || {
  echo "capped: the WARNING came after the bus contact"; exit 1;
}
# (b) the instructions: its own line right after the probe sentence, which
# says the capped ceiling.
echo "$RUN" | grep -A 1 "^From your first ENTER on, the elbow" | sed -n 2p | grep -q "^NOTE: the ceiling you asked for (2.500 Nm) was capped at the maximum, 2.000 Nm.$" || {
  echo "capped: the NOTE line does not follow the probe sentence"; exit 1;
}
echo "$RUN" | grep -q "^breakaway probe (t=[0-9.]* s): the arm has been still for 2 s; a bias on the elbow starts in the positive direction of joint 3, 0.025 Nm every 0.5 s, up to 2.000 Nm$" || {
  echo "capped: missing the staircase's start line with 2.000 Nm"; exit 1;
}
# (c) the closing block.
echo "$RUN" | grep -q "^  the ceiling you asked for (2.500 Nm) was capped at the maximum: this run's ceiling was 2.000 Nm$" || {
  echo "capped: missing the closing block's sentence"; exit 1;
}
echo "$RUN" | grep -q "^elbow BREAKAWAY PROBE on the reply-paced loop, positive direction (outer deadline 60 s).$" || {
  echo "capped: the default outer deadline is not 60 s"; exit 1;
}
[ "$(summary ceilcap state)" = ramping ] || { echo "capped: state $(summary ceilcap state)"; exit 1; }
grep -q "; breakaway probe positive: still ramping when the run ended; no result; ceiling 2.000 Nm (80 levels; capped at the maximum from the 2.500 Nm asked for);" \
  "$OUT/ceilcap.check"
# None of the three says to let go (the console's lines are checked by
# probe_run; the WARNING is before the switch, so check it here).
if echo "$RUN" | grep -i "capped\|WARNING" | grep -Eqi "$LET_GO"; then
  echo "capped: a warning tells the operator to let go"; exit 1
fi
measure ceilcap
CEIL=0.600
CEIL_G=0.6
REQ_G=0.6

# The onset cases. Emulator time runs about 5 % slower than the run's, so
# a ramp at T = 7.25 s starts about 7.65 s into the run, and the elbow
# reaches 3 counts 0.03 s later; the staircase begins about 5.45 s into the
# run (the marker at about 3.45 s, plus 2 s). The onset then falls in the
# middle of level 5 (5.45 + 2.0 .. 2.5 s), [0.100, 0.125] Nm. The marker's
# time (the launch's startup) and the emulator's lag (the host's load) each
# move it by a few hundredths of a second here, more on a loaded host, and
# one level is 0.5 s: the asserted band is levels 3 to 7 (detected_nm 0.075 to
# 0.175 Nm). The checker recomputes the exact level from the rows.
ONSET_DELAY=7.25
check_onset() {
  local name="$1" direction="$2"
  [ "$(summary "$name" state)" = onset ] || { echo "$name: state $(summary "$name" state)"; exit 1; }
  python3 - "$OUT/$name.csv" <<'EOF'
import csv
import sys
lines = open(sys.argv[1]).read().splitlines()
rows = list(csv.DictReader(ln for ln in lines if not ln.startswith("#")))
s = dict(tok.split("=", 1) for tok in next(
    ln for ln in lines if ln.startswith("# probe_summary:")).split(":", 1)[1].split())
last, onset = float(s["undetected_nm"]), float(s["detected_nm"])
assert abs(onset - last - 0.025) <= 1e-9, (last, onset)
assert 0.075 - 1e-9 <= onset <= 0.175 + 1e-9, (
    f"onset at {onset} Nm, outside the band the ramp's timing allows")
k_end = [int(r["probe_state"]) for r in rows].index(3)
late = [r["t"] for r in rows[k_end + 1:] if float(r["probe_bias"]) != 0.0]
assert not late, f"a bias after the probe ended, at t={late[:3]}"
print(f"onset: interval [{last:.3f}, {onset:.3f}] Nm, no bias on the "
      f"{len(rows) - k_end - 1} rows after the end")
EOF
}

# Case 2: onset, positive.
start_emu "$OUT/tty2" "$OUT/emu2.log" --ramp "5:$ONSET_DELAY:0.02:0.2"
probe_run onset_pos "$OUT/tty2" positive 6
[ "$RC" -eq 0 ] || { echo "onset run failed (exit $RC)"; exit 1; }
echo "$RUN" | grep -q "^breakaway probe (t=[0-9.]* s): a sustained displacement of the elbow was detected at 0\.[0-9]* Nm of bias (none detected through 0\.[0-9]* Nm); the bias is removed and the elbow floats$" || {
  echo "missing the onset line"; exit 1;
}
echo "$RUN" | grep -A 3 "^elbow breakaway probe, positive direction: sustained displacement first detected at 0\.[0-9]* Nm of commanded bias; none detected through 0\.[0-9]* Nm (each level held 0.5 s; detection: 3 counts from the still position for 5 ms)$" > "$OUT/onset_pos.closing" || {
  echo "missing the onset's closing line"; exit 1;
}
sed -n 2p "$OUT/onset_pos.closing" | grep -q "^  this is the first bias at which motion was DETECTED, not the breakaway torque: a joint sliding slowly can go undetected for a level or more$" || {
  echo "missing the onset's caveat line"; exit 1;
}
sed -n 3p "$OUT/onset_pos.closing" | grep -q "^  gravity term [-0-9.]* Nm when the staircase began at t=[0-9.]* s; the elbow then moved at most [0-9.]* degrees along the bias$" || {
  echo "missing the onset's gravity and travel line"; exit 1;
}
sed -n 4p "$OUT/onset_pos.closing" | grep -q "^  the elbow settled -\?[0-9.]* degrees from its release posture before the staircase$" || {
  echo "missing the onset's settled line"; exit 1;
}
echo "$RUN" | grep -q "^run ended by the operator at t=.*NOT acceptance evidence" || {
  echo "missing the operator-end message"; exit 1;
}
# The probe's defaults at the default ceiling (a 12 s staircase): a 40 s
# window (its minimum) and an outer deadline 10 s more, 50 s.
echo "$RUN" | grep -q "^elbow BREAKAWAY PROBE on the reply-paced loop, positive direction (outer deadline 50 s).$" || {
  echo "the probe's default outer deadline is not 50 s"; exit 1;
}
echo "$RUN" | grep -q "^Without a second ENTER the run ends 40.0 s after the first; " || {
  echo "the probe's default window is not 40 s"; exit 1;
}
grep -q '^# duration_s: 50.0$' "$OUT/onset_pos.csv"
grep -q '^# evaluation_window_s: 40$' "$OUT/onset_pos.csv"
grep -q "; breakaway probe positive: sustained displacement first detected at 0\.[0-9]* Nm (none through 0\.[0-9]* Nm); staircase from t=" \
  "$OUT/onset_pos.check"
check_onset onset_pos positive
measure onset_pos

# Case 3: onset, negative (the ramp negative too).
start_emu "$OUT/tty3" "$OUT/emu3.log" --ramp "5:$ONSET_DELAY:-0.02:0.2"
probe_run onset_neg "$OUT/tty3" negative 6
[ "$RC" -eq 0 ] || { echo "negative onset run failed (exit $RC)"; exit 1; }
echo "$RUN" | grep -q "^breakaway probe (t=[0-9.]* s): the arm has been still for 2 s; a bias on the elbow starts in the negative direction of joint 3, 0.025 Nm every 0.5 s, up to 0.600 Nm$" || {
  echo "missing the negative staircase's start line"; exit 1;
}
echo "$RUN" | grep -q "^breakaway probe (t=[0-9.]* s): a sustained displacement of the elbow was detected at " || {
  echo "missing the negative onset line"; exit 1;
}
echo "$RUN" | grep -A 2 "^elbow breakaway probe, negative direction: sustained displacement first detected at " | sed -n 3p | grep -q " the elbow then moved at most [0-9.]* degrees along the bias$" || {
  echo "missing the negative onset's closing line"; exit 1;
}
grep -q "; breakaway probe negative: sustained displacement first detected at " "$OUT/onset_neg.check"
check_onset onset_neg negative
# The bias is negative on every biased row.
python3 - "$OUT/onset_neg.csv" <<'EOF'
import csv
import sys
rows = list(csv.DictReader(ln for ln in open(sys.argv[1]) if not ln.startswith("#")))
b = [float(r["probe_bias"]) for r in rows if float(r["probe_bias"]) != 0.0]
assert b and all(x < 0.0 for x in b), "a non-negative bias in a negative run"
EOF
measure onset_neg

# Case 4: reverse: positive bias, the elbow carried the other way.
start_emu "$OUT/tty4" "$OUT/emu4.log" --ramp "5:$ONSET_DELAY:-0.02:0.2"
probe_run reverse "$OUT/tty4" positive 6
[ "$RC" -eq 0 ] || { echo "reverse run failed (exit $RC)"; exit 1; }
echo "$RUN" | grep -q "^breakaway probe ended (t=[0-9.]* s): the elbow moved against the bias at 0\.[0-9]* Nm; the bias is removed; no result$" || {
  echo "missing the reverse line"; exit 1;
}
echo "$RUN" | grep -q "^elbow breakaway probe, positive direction: ended at t=[0-9.]* s: the elbow moved against the bias at 0\.[0-9]* Nm (no result)$" || {
  echo "missing the reverse closing line"; exit 1;
}
[ "$(summary reverse state)" = reverse ] || { echo "reverse: state $(summary reverse state)"; exit 1; }
[ "$(summary reverse detected_nm)" = 0.000000 ] || { echo "reverse: a detection level"; exit 1; }
grep -q "; breakaway probe positive: ended at t=[0-9.]* s, the joint moved against the bias at " \
  "$OUT/reverse.check"
measure reverse

# Case 5: another joint: the forearm twist (id 6, joint 4) carried 10
# counts during the staircase.
start_emu "$OUT/tty5" "$OUT/emu5.log" --ramp "6:$ONSET_DELAY:0.0153398:0.2"
probe_run other "$OUT/tty5" positive 6
[ "$RC" -eq 0 ] || { echo "other-joint run failed (exit $RC)"; exit 1; }
echo "$RUN" | grep -q "^breakaway probe ended (t=[0-9.]* s): joint 4 moved at 0\.[0-9]* Nm of bias; the bias is removed; no result$" || {
  echo "missing the other-joint line"; exit 1;
}
[ "$(summary other state)" = other_moved ] || { echo "other: state $(summary other state)"; exit 1; }
[ "$(summary other other_joint)" = 4 ] || { echo "other: other_joint $(summary other other_joint)"; exit 1; }
grep -q "; breakaway probe positive: ended at t=[0-9.]* s, joint 4 moved at " \
  "$OUT/other.check"
measure other

# Case 6: not still: the forearm twist turning at 0.01 rad/s from 1 s of
# emulator time (before the marker) for 13 s, past the probe's 8 s deadline
# (about 11.5 s into the run); the operator ends the run 9.5 s after the
# marker.
start_emu "$OUT/tty6" "$OUT/emu6.log" --ramp "6:1.0:0.13:13.0"
probe_run not_still "$OUT/tty6" positive 9.5
[ "$RC" -eq 0 ] || { echo "not-still run failed (exit $RC)"; exit 1; }
echo "$RUN" | grep -q "^breakaway probe not started (t=[0-9.]* s): the arm was not still for 2 s within 8 s of the release marker; no bias was applied$" || {
  echo "missing the not-started line"; exit 1;
}
if echo "$RUN" | grep -q "a bias on the elbow starts"; then
  echo "not still: a staircase line"; exit 1
fi
[ "$(summary not_still state)" = not_still ] || { echo "not_still: state $(summary not_still state)"; exit 1; }
[ "$(summary not_still t_ramp)" = -1 ] || { echo "not_still: a staircase"; exit 1; }
python3 - "$OUT/not_still.csv" <<'EOF'
import csv
import sys
rows = list(csv.DictReader(ln for ln in open(sys.argv[1]) if not ln.startswith("#")))
biased = [r["t"] for r in rows if float(r["probe_bias"]) != 0.0]
assert not biased, f"a bias at t={biased[:3]}"
print(f"not still: probe_bias 0 on all {len(rows)} rows")
EOF
grep -q "; breakaway probe positive: not started (the arm was not still for 2 s within 8 s); no result;" \
  "$OUT/not_still.check"
measure not_still

# Case 7: the probed joint's own stop: the elbow carried 8 degrees over 1 s
# in the bias direction during the staircase (0.14 rad/s, far below the
# speed limit): the onset first, then the 5-degree displacement stop.
start_emu "$OUT/tty7" "$OUT/emu7.log" --ramp "5:$ONSET_DELAY:0.1396263402:1.0"
probe_run own_stop "$OUT/tty7" positive none
[ "$RC" -eq 1 ] || { echo "own stop: expected exit 1 (the motion stop), got $RC"; exit 1; }
echo "$RUN" | grep -q "^breakaway probe (t=[0-9.]* s): a sustained displacement of the elbow was detected at " || {
  echo "own stop: missing the onset line before the stop"; exit 1;
}
echo "$RUN" | grep -q "^MOTION STOP (t=[0-9.]* s): joint 3 moved 5\.[0-9] degrees from where it was at the release marker (limit 5); the run ends and the arm goes limp.$" || {
  echo "own stop: missing the MOTION STOP line on joint 3 at 5 degrees"; exit 1;
}
echo "$RUN" | grep -q "^MOTION STOP ended this run at t=[0-9.]* s, [0-9.]* s after the release marker: joint 3 moved 5\.[0-9] degrees from where it was at the release posture (limit 5 degrees).$" || {
  echo "own stop: missing the closing MOTION STOP block"; exit 1;
}
echo "$RUN" | grep -q "^An unsuccessful run (NOT a completed demonstration).$" || {
  echo "own stop: missing the unsuccessful verdict"; exit 1;
}
[ "$(summary own_stop state)" = onset ] || { echo "own stop: state $(summary own_stop state)"; exit 1; }
tail -n 1 "$OUT/own_stop.csv" | grep -q '^# motion_stop_summary: stopped=1 kind=displacement joint=3 value=0.08[0-9]* limit=0.087266 t=[0-9.]* armed=1 ' || {
  echo "own stop: the motion stop's summary is not joint 3 at 0.087266"
  tail -n 1 "$OUT/own_stop.csv"; exit 1;
}
grep -q "; MOTION STOP ended the run (a valid log of an unsuccessful run): joint 3 displacement 0.08[0-9]* rad over the limit 0.087266 at t=" \
  "$OUT/own_stop.check"
# A probe run has no PD: its closing block says the bias went off.
echo "$RUN" | grep -q "^  The bias and the gravity support are off: torque is off on every servo and the arm is limp.$" || {
  echo "own stop: the closing block does not say the bias went off"; exit 1;
}
if echo "$RUN" | grep -q "The PD and the gravity support"; then
  echo "own stop: a probe run's closing block names a PD"; exit 1
fi
# Review finding 3: the probe records the tripping sample (the last row)
# in its travel after the end: it reaches the stop's own displacement.
python3 - "$OUT/own_stop.csv" <<'EOF'
import sys
lines = open(sys.argv[1]).read().splitlines()
s = dict(tok.split("=", 1) for tok in next(
    ln for ln in lines if ln.startswith("# probe_summary:")).split(":", 1)[1].split())
m = dict(tok.split("=", 1) for tok in lines[-1].split(":", 1)[1].split())
peak, value = float(s["peak_after_rad"]), abs(float(m["value"]))
q_still = float(s["q_still"].split(",")[3])
q_release = float(s["q_release"].split(",")[3])
# the probe's travel is from the still position, the stop's from release
assert abs(peak - (value - (q_still - q_release))) <= 2e-6, (peak, value)
assert peak > 0.087266 - abs(q_still - q_release), peak
print(f"own stop: peak_after_rad {peak:.6f} (the tripping sample's "
      f"{value:.6f} rad from the release posture, still position "
      f"{q_still - q_release:+.6f} rad from it)")
EOF
measure own_stop

# Case 8: the limiter. The elbow's Current Limit register (id 5, EEPROM,
# torque off before the run) lowered on its own emulator to 224 counts
# (0.603 A): less the config's 0.5 A margin, the limiter clamps the elbow
# at 0.103 A, about 0.226 Nm of request at the vendor scale. The request is
# the gravity term (-0.012 Nm at the emulator's posture) plus the bias, so
# level 9 (0.213 Nm) passes and level 10 (0.238 Nm) is clamped: the applied
# record says so one row after the clamped write, and the probe ends there
# (aborted, no result), the bias removed. The flag is on the two
# rows whose applied writes carried level 10's bias.
start_emu "$OUT/tty8" "$OUT/emu8.log"
"$INSPECT" --port "$OUT/tty8" write 5 current_limit 224 >/dev/null
CLAMPED=2
probe_run limiter "$OUT/tty8" positive 8.5
CLAMPED=0
[ "$RC" -eq 0 ] || { echo "limiter run failed (exit $RC)"; exit 1; }
echo "$RUN" | grep -q "^breakaway probe ended (t=[0-9.]* s): the bias could not be applied (limiter or refused) at 0.250 Nm; the bias is removed; no result$" || {
  echo "missing the limiter's abort line at 0.250 Nm"; exit 1;
}
echo "$RUN" | grep -q "^elbow breakaway probe, positive direction: ended at t=[0-9.]* s: the bias could not be applied (limiter or refused) at 0.250 Nm (no result)$" || {
  echo "missing the limiter's closing line"; exit 1;
}
[ "$(summary limiter state)" = aborted ] || { echo "limiter: state $(summary limiter state)"; exit 1; }
[ "$(summary limiter steps_held)" = 9 ] || { echo "limiter: steps_held $(summary limiter steps_held)"; exit 1; }
grep -q "; breakaway probe positive: ended at t=[0-9.]* s by the limiter at 0.250 Nm of bias; no result;" \
  "$OUT/limiter.check"
python3 - "$OUT/limiter.csv" <<'EOF'
import csv
import sys
rows = list(csv.DictReader(ln for ln in open(sys.argv[1]) if not ln.startswith("#")))
state = [int(r["probe_state"]) for r in rows]
k_end = state.index(8)
flagged = [k for k, r in enumerate(rows) if r["clamped3"] == "1"]
# the abort's row is the first with the flag, under level 10's bias
assert flagged and flagged[0] == k_end, (flagged, k_end)
assert abs(float(rows[k_end]["probe_bias"]) - 0.25) < 1e-9, rows[k_end]["probe_bias"]
late = [r["t"] for r in rows[k_end + 1:] if float(r["probe_bias"]) != 0.0]
assert not late, f"a bias after the abort at t={late[:3]}"
print(f"limiter: clamped3 on rows {flagged} (t="
      f"{[rows[k]['t'] for k in flagged]}); aborted on row {k_end} under "
      f"probe_bias {rows[k_end]['probe_bias']}; no bias on the "
      f"{len(rows) - k_end - 1} rows after it")
EOF
measure limiter
GOOD="ceiling ceil20 ceil01 ceilcap onset_pos onset_neg reverse other not_still own_stop limiter"

# Case 9: tampered copies of the onset log. Rows are edited in place
# (header and footer kept where they are).
tamper() {
  python3 - "$@" <<'EOF'
import math
import sys
src, dst, what = sys.argv[1:4]
lines = open(src).read().splitlines()
head = 0
while lines[head].startswith("#"):
    head += 1
tail = len(lines)
while lines[tail - 1].startswith("#"):
    tail -= 1
columns = lines[head].split(",")
rows = [ln.split(",") for ln in lines[head + 1:tail]]
footer = lines[tail:]
col = {c: i for i, c in enumerate(columns)}
state = [int(r[col["probe_state"]]) for r in rows]
k_engage = state.index(1)
k_ramp = state.index(2)
k_end = next(k for k, s in enumerate(state) if s > 2)
k_probe = next(k for k, ln in enumerate(footer)
               if ln.startswith("# probe_summary:"))
count = 2 * math.pi / 4096
if what == "bias_changed":
    k = (k_ramp + k_end) // 2
    rows[k][col["probe_bias"]] = f"{float(rows[k][col['probe_bias']]) + 0.001:.6f}"
elif what == "state_changed":
    rows[(k_ramp + k_end) // 2][col["probe_state"]] = "1"
elif what == "level_changed":
    k = (k_ramp + k_end) // 2
    rows[k][col["probe_level"]] = str(int(rows[k][col["probe_level"]]) + 1)
elif what == "pd_tau":
    rows[(k_ramp + k_end) // 2][col["pd_tau"]] = "0.0001"
elif what == "pre_engage_bias":
    k = k_engage // 2
    rows[k][col["probe_bias"]] = "0.025000"
elif what == "aborted":
    # the onset's row reported as an abort (no limiter flag, no stop)
    rows[k_end][col["probe_state"]] = "8"
elif what in ("flicker1", "flicker2"):
    # The elbow flickers by one (or two) counts inside the still window
    # (after the engaging row, through the row that began the staircase):
    # its still position is the middle of the band. The summary follows.
    up = 1 if what == "flicker1" else 2
    for k in range(k_engage + 1, k_ramp + 1, 2):
        rows[k][col["q3"]] = f"{float(rows[k][col['q3']]) + up * count:.6f}"
    band = [float(r[col["q3"]]) for r in rows[k_engage:k_ramp + 1]]
    still = 0.5 * (min(band) + max(band))
    after = [float(r[col["q3"]]) - still for r in rows[k_end + 1:]]
    peak = max(after, key=abs)
    keys = footer[k_probe].split(" ")
    for i, tok in enumerate(keys):
        if tok.startswith("q_still="):
            q = tok.split("=", 1)[1].split(",")
            q[3] = f"{still:.6f}"
            keys[i] = "q_still=" + ",".join(q)
        elif tok.startswith("peak_after_rad="):
            keys[i] = f"peak_after_rad={peak:.6f}"
    footer[k_probe] = " ".join(keys)
else:
    raise SystemExit(f"unknown tampering {what}")
out = lines[:head + 1] + [",".join(r) for r in rows] + footer
open(dst, "w").write("\n".join(out) + "\n")
EOF
}
BAD=""
bad() {
  tamper "$OUT/$2.csv" "$OUT/$1.csv" "$3"
  BAD="$BAD $1"
}
bad_sed() {
  local name="$1" src="$2"
  shift 2
  sed "$@" "$OUT/$src.csv" >"$OUT/$name.csv"
  BAD="$BAD $name"
}
bad_sed bad_probe_step onset_pos 's/^\(# probe: .*\) step_nm=0.025 /\1 step_nm=0.03 /'
# The ceiling (ceiling_nm with ceiling_requested_nm): above the maximum
# (2.025) or between steps (0.61) on any log; 0.8 on the ceiling's log,
# whose rows end the staircase at 0.6; 0.1 on the onset's, whose rows climb
# past 4 levels. The request: removed, below the ceiling, not a whole
# number of steps, and a capped request whose ceiling is not the maximum.
bad_sed bad_ceiling_2025 onset_pos 's/ ceiling_nm=0.6 ceiling_requested_nm=0.6 / ceiling_nm=2.025 ceiling_requested_nm=2.025 /'
bad_sed bad_ceiling_2025_on_20 ceil20 's/ ceiling_nm=2 ceiling_requested_nm=2 / ceiling_nm=2.025 ceiling_requested_nm=2.025 /'
bad_sed bad_ceiling_061 ceiling 's/ ceiling_nm=0.6 ceiling_requested_nm=0.6 / ceiling_nm=0.61 ceiling_requested_nm=0.61 /'
bad_sed bad_ceiling_061_on_01 ceil01 's/ ceiling_nm=0.1 ceiling_requested_nm=0.1 / ceiling_nm=0.61 ceiling_requested_nm=0.61 /'
bad_sed bad_ceiling_08 ceiling 's/ ceiling_nm=0.6 ceiling_requested_nm=0.6 / ceiling_nm=0.8 ceiling_requested_nm=0.8 /'
bad_sed bad_ceiling_01 onset_pos 's/ ceiling_nm=0.6 ceiling_requested_nm=0.6 / ceiling_nm=0.1 ceiling_requested_nm=0.1 /'
bad_sed bad_requested_removed onset_pos 's/^\(# probe: .*\) ceiling_requested_nm=0.6 /\1 /'
bad_sed bad_requested_below onset_pos 's/^\(# probe: .*\) ceiling_requested_nm=0.6 /\1 ceiling_requested_nm=0.5 /'
bad_sed bad_requested_off onset_pos 's/^\(# probe: .*\) ceiling_requested_nm=0.6 /\1 ceiling_requested_nm=0.61 /'
bad_sed bad_requested_above onset_pos 's/^\(# probe: .*\) ceiling_requested_nm=0.6 /\1 ceiling_requested_nm=0.8 /'
bad_sed bad_capped_not_max ceilcap 's/ ceiling_nm=2 ceiling_requested_nm=2.5 / ceiling_nm=1.5 ceiling_requested_nm=2.5 /'
bad_sed bad_probe_still onset_pos 's/^\(# probe: .*\) still_counts=2 /\1 still_counts=3 /'
bad_sed bad_probe_line onset_pos '/^# probe: /d'
bad_sed bad_probe_sign onset_pos -e 's/^\(# probe: .*\) sign=+1 /\1 sign=-1 /' \
  -e 's/^\(# probe_summary: .*\) sign=+1 /\1 sign=-1 /'
bad_sed bad_probe_limit onset_pos 's/ probe_displacement_rad=0.087266$/ probe_displacement_rad=0.100000/'
bad_sed bad_probe_stop_keys onset_pos 's/ probe_joint=3 probe_displacement_rad=0.087266$//'
bad_sed bad_run_mode onset_pos 's/^# run_mode: elbow-breakaway$/# run_mode: elbow-pd/'
bad_sed bad_level onset_pos 's/^# pd: joint=3 level=0 kp=0 kd=0 /# pd: joint=3 level=1 kp=0.6 kd=0.15 /'
bad bad_bias onset_pos bias_changed
bad bad_state onset_pos state_changed
bad bad_probe_level onset_pos level_changed
bad bad_pd_tau onset_pos pd_tau
bad bad_pre_engage_bias onset_pos pre_engage_bias
bad bad_aborted onset_pos aborted
bad bad_flicker2 onset_pos flicker2
bad_sed bad_interval onset_pos 's/^\(# probe_summary: .*\) detected_nm=\([0-9.]*\) /\1 detected_nm=0.300000 /'
bad_sed bad_last_still onset_pos 's/^\(# probe_summary: .*\) undetected_nm=0\.\([0-9]*\) /\1 undetected_nm=0.9\2 /'
bad_sed bad_steps_held onset_pos 's/^\(# probe_summary: .*\) steps_held=\([0-9]*\) /\1 steps_held=1\2 /'
bad_sed bad_summary_state onset_pos 's/^\(# probe_summary:\) state=onset /\1 state=ceiling /'
bad_sed bad_gravity onset_pos 's/^\(# probe_summary: .*\) gravity_at_ramp_nm=\([-0-9.]*\) /\1 gravity_at_ramp_nm=1.000000 /'
bad_sed bad_q_still onset_pos 's/^\(# probe_summary: .*\) q_still=\([-0-9.]*\),/\1 q_still=0.100000,/'
bad_sed bad_no_summary onset_pos '/^# probe_summary: /d'
bad_sed bad_not_still_bias not_still 's/^\(# probe_summary: .*\) t_ramp=-1 /\1 t_ramp=5.000000 /'
bad_sed bad_ceiling_steps ceiling 's/^\(# probe_summary: .*\) steps_held=24 /\1 steps_held=23 /'
# A one-count flicker in the still window: the onset comparison sits on
# its limit and the print cannot decide it; the log's choice is followed.
tamper "$OUT/onset_pos.csv" "$OUT/flicker1.csv" flicker1
python3 "$CHECK" --pd "$OUT/flicker1.csv" >"$OUT/flicker1.check"
cat "$OUT/flicker1.check"
grep -q "probe recomputed on [0-9]* rows ([1-9][0-9]* with a comparison the print cannot decide)" \
  "$OUT/flicker1.check" || {
  echo "the half-count still position left no undecided comparison"; exit 1;
}
# Review finding 2, its boundary in both directions on the checker: the
# default-ceiling CEILING log with the elbow shifted 3 counts (+ and -) from
# the row about 2 ms before the staircase's ending sample on. The rules then
# leave the displacement unconfirmed when the staircase ends: inconclusive,
# steps_held 23, pending +1 (or -1). The emulator cannot time a 2 ms event,
# so these copies are synthetic: the rows' state, the probe and motion stop
# summaries are rewritten to what the rules give (consistent copies, which
# must validate as INCONCLUSIVE), or left saying ceiling (which must be
# refused).
synth_inconclusive() {
  python3 - "$@" <<'EOF'
import math
import sys
src, dst, shift, mode = sys.argv[1], sys.argv[2], int(sys.argv[3]), sys.argv[4]
lines = open(src).read().splitlines()
head = 0
while lines[head].startswith("#"):
    head += 1
tail = len(lines)
while lines[tail - 1].startswith("#"):
    tail -= 1
columns = lines[head].split(",")
rows = [ln.split(",") for ln in lines[head + 1:tail]]
footer = lines[tail:]
col = {c: i for i, c in enumerate(columns)}
count = 2 * math.pi / 4096
state = [int(r[col["probe_state"]]) for r in rows]
k_engage, k_end = state.index(1), state.index(4)
fb = [float(r[col["feedback_time"]]) for r in rows]
# the latest row 2 ms or more before the staircase's ending sample
k0 = max(k for k in range(k_end) if fb[k_end] - fb[k] >= 0.002)
gap = fb[k_end] - fb[k0]
assert gap < 0.004, gap  # well inside the 5 ms the rules need to confirm
for r in rows[k0:]:
    r[col["q3"]] = f"{float(r[col['q3']]) + shift * count:.6f}"
q3 = [float(r[col["q3"]]) for r in rows]
k_ps = next(k for k, ln in enumerate(footer)
            if ln.startswith("# probe_summary:"))
k_ms = next(k for k, ln in enumerate(footer)
            if ln.startswith("# motion_stop_summary:"))
ps = footer[k_ps].split(" ")
q_still = float(next(t for t in ps if t.startswith("q_still=")).split(
    "=")[1].split(",")[3])
# the motion stop's largest elbow displacement and speed (the envelope over
# the rows, a window of 50 ms back)
anchor = q3[k_engage]
max_d = max(abs(x - anchor) for x in q3[k_engage + 1:])
max_v, c = 0.0, k_engage
for k in range(k_engage + 1, len(rows)):
    while c + 1 < k and fb[k] - fb[c + 1] >= 0.05:
        c += 1
    if fb[k] - fb[c] >= 0.05:
        max_v = max(max_v, abs(q3[k] - q3[c]) / (fb[k] - fb[c]))
ms = footer[k_ms].split(" ")
for i, tok in enumerate(ms):
    for key, value, fmt in (("max_displacement_rad=", max_d, "%.6f"),
                            ("max_speed_rad_s=", max_v, "%.4f")):
        if tok.startswith(key):
            vals = tok[len(key):].split(",")
            vals[3] = fmt % value
            ms[i] = key + ",".join(vals)
footer[k_ms] = " ".join(ms)
if mode == "consistent":
    for r in rows[k_end:]:  # the end's state, logged on every later row
        r[col["probe_state"]] = "9"
    sign = 1 if shift > 0 else -1
    after = [x - q_still for x in q3[k_end + 1:]]  # the bias is positive
    peak = max(after, key=abs)
    edits = {"state": "inconclusive", "steps_held": "23",
             "undetected_nm": "0.575000", "pending": str(sign),
             "t_pending": f"{fb[k0] - fb[1]:.6f}",
             "peak_after_rad": f"{peak:.6f}"}
    footer[k_ps] = " ".join(
        f"{t.split('=')[0]}={edits[t.split('=')[0]]}"
        if "=" in t and t.split("=")[0] in edits else t for t in ps)
out = lines[:head + 1] + [",".join(r) for r in rows] + footer
open(dst, "w").write("\n".join(out) + "\n")
print(f"{dst.rsplit('/', 1)[-1]}: q3 {shift:+d} counts from row {k0} "
      f"({1e3 * gap:.3f} ms before the ending row {k_end}), {mode}")
EOF
}
for dir in up down; do
  [ "$dir" = up ] && counts=3 || counts=-3
  synth_inconclusive "$OUT/ceiling.csv" "$OUT/inconclusive_$dir.csv" "$counts" consistent
  python3 "$CHECK" --pd "$OUT/inconclusive_$dir.csv" >"$OUT/inconclusive_$dir.check"
  cat "$OUT/inconclusive_$dir.check"
  [ "$dir" = up ] && way=along || way=against
  grep -q "; breakaway probe positive: INCONCLUSIVE at the ceiling 0.600 Nm (a displacement pending, $way the bias, first seen at t=[0-9.]* s); no result; ceiling 0.600 Nm (24 levels);" \
    "$OUT/inconclusive_$dir.check" || {
    echo "inconclusive_$dir: not the INCONCLUSIVE verdict"; exit 1;
  }
  synth_inconclusive "$OUT/ceiling.csv" "$OUT/bad_ceiling_shifted_$dir.csv" "$counts" ceiling
  BAD="$BAD bad_ceiling_shifted_$dir"
done
# ... and the consistent copy with its pending direction flipped, or with
# the release posture changed
bad_sed bad_pending_flipped inconclusive_up 's/^\(# probe_summary: .*\) pending=1 /\1 pending=-1 /'
bad_sed bad_q_release onset_pos 's/^\(# probe_summary: .*\) q_release=\([-0-9.]*\),/\1 q_release=0.100000,/'
# The two cases of the sitting of 2026-12-01 that the checker refused
# (reviewer: fix both narrowly). The emulator cannot place a 12 ms stall in
# the 30 us between a write and the next read, nor move a joint between the
# first two samples, so these copies are synthetic, as above.
#  a. b8-neg-08-2: the arm refused to SEND a read that could no longer leave
#     within the freshness deadline (end read_failed, arm stop feedback_gap)
#     with no failed read at all. The CEILING log with only its footer
#     rewritten to that end must validate; the same footer under any other
#     arm stop must still be refused for want of a failed read.
#  b. b7-pos-08: the runner controls the very first read and the first fresh
#     sample both at t = 0, JointPd holds its state and output on the second,
#     so row 1 carries row 0's reference whatever its own position. The
#     ONSET log with row 1's elbow one count further must validate; it must
#     be refused when row 1's reference follows its own position (not held),
#     when row 1's request differs from row 0's (not held), and when the
#     same lag sits on row 2 (no repeated control time there).
synth_sitting() {
  python3 - "$@" <<'EOF'
import math
import sys
src, dst, what = sys.argv[1], sys.argv[2], sys.argv[3]
lines = open(src).read().splitlines()
head = 0
while lines[head].startswith("#"):
    head += 1
tail = len(lines)
while lines[tail - 1].startswith("#"):
    tail -= 1
columns = lines[head].split(",")
rows = [ln.split(",") for ln in lines[head + 1:tail]]
footer = lines[tail:]
col = {c: i for i, c in enumerate(columns)}
count = 2 * math.pi / 4096


def bump(r, name, counts):
    r[col[name]] = f"{float(r[col[name]]) + counts * count:.6f}"


if what == "gap_stop":
    n = len(rows)
    edits = {"stop": "feedback_gap", "end": "read_failed",
             "end_cycle": str(n), "window_complete": "0",
             "max_write_to_read_s": "0.011724632"}
    seen = set()
    for k, ln in enumerate(footer):
        if not ln.startswith("# reply_paced:"):
            continue
        toks = ln.split(" ")
        for i, tok in enumerate(toks):
            key = tok.split("=")[0]
            if "=" in tok and key in edits:
                toks[i] = f"{key}={edits[key]}"
                seen.add(key)
        footer[k] = " ".join(toks)
    assert seen == set(edits), sorted(set(edits) - seen)
elif what in ("held", "held_own_ref", "held_request"):
    assert rows[0][col["t"]] == rows[1][col["t"]] == "0.0000", rows[1][:2]
    assert rows[1][col["pd_q_ref"]] == rows[0][col["pd_q_ref"]]
    bump(rows[1], "q3", 1)
    if what == "held_own_ref":
        rows[1][col["pd_q_ref"]] = rows[1][col["q3"]]
    if what == "held_request":
        rows[1][col["tau_request1"]] = (
            f"{float(rows[1][col['tau_request1']]) + 0.0001:.4f}")
elif what == "row2_lag":
    assert float(rows[2][col["t"]]) > 0.0, rows[2][:2]
    bump(rows[2], "q3", 1)
else:
    raise SystemExit(f"unknown copy {what}")
out = lines[:head + 1] + [",".join(r) for r in rows] + footer
open(dst, "w").write("\n".join(out) + "\n")
EOF
}
synth_sitting "$OUT/ceiling.csv" "$OUT/gap_stop.csv" gap_stop
python3 "$CHECK" --pd "$OUT/gap_stop.csv" >"$OUT/gap_stop.check"
cat "$OUT/gap_stop.check"
grep -q "end read_failed, arm stop feedback_gap, .*breakaway probe positive: none detected through 0.600 Nm, the ceiling" \
  "$OUT/gap_stop.check" || {
  echo "gap_stop: the refused-read end with no failed read did not validate as such"; exit 1;
}
for other in consecutive_read_failures late_feedback escalated quiesced not_active; do
  bad_sed "bad_gap_stop_$other" gap_stop "s/ stop=feedback_gap / stop=$other /"
done
for other in escalated quiesced not_active; do
  if WHY=$(python3 "$CHECK" --pd "$OUT/bad_gap_stop_$other.csv" 2>&1); then
    echo "bad_gap_stop_$other.csv validated with --pd"; exit 1
  fi
  echo "$WHY" | grep -q "read_failed without a failed read, arm stop $other" || {
    echo "bad_gap_stop_$other: refused for another reason: $(echo "$WHY" | tail -n 1)"; exit 1;
  }
done
synth_sitting "$OUT/onset_pos.csv" "$OUT/held_row.csv" held
python3 "$CHECK" --pd "$OUT/held_row.csv" >"$OUT/held_row.check"
cat "$OUT/held_row.check"
synth_sitting "$OUT/onset_pos.csv" "$OUT/bad_held_own_ref.csv" held_own_ref
synth_sitting "$OUT/onset_pos.csv" "$OUT/bad_held_request.csv" held_request
synth_sitting "$OUT/onset_pos.csv" "$OUT/bad_row2_lag.csv" row2_lag
BAD="$BAD bad_held_own_ref bad_held_request bad_row2_lag"
for pair in "bad_held_own_ref:is not row 0's .* (held)" \
            "bad_held_request:tau_request1 .* is not row 0's .* (held)" \
            "bad_row2_lag:row 2 .*is not that row's q3 .* before the PD engaged"; do
  name=${pair%%:*}
  if WHY=$(python3 "$CHECK" --pd "$OUT/$name.csv" 2>&1); then
    echo "$name.csv validated with --pd"; exit 1
  fi
  echo "$WHY" | tr '\n' ' ' | grep -q "${pair#*:}" || {
    echo "$name: refused for another reason: $(echo "$WHY" | tail -n 1)"; exit 1;
  }
done
for b in $BAD; do
  for good in $GOOD flicker1 inconclusive_up inconclusive_down gap_stop held_row; do
    if cmp -s "$OUT/$good.csv" "$OUT/$b.csv"; then
      echo "$b.csv: the tampering changed nothing"; exit 1
    fi
  done
  if WHY=$(python3 "$CHECK" --pd "$OUT/$b.csv" 2>&1); then
    echo "$b.csv validated with --pd"; exit 1
  fi
  echo "$b.csv refused: $(echo "$WHY" | tail -n 1)"
done
echo "tampered probe logs correctly refused"

# Case 10: refusals before any bus contact. Each exits before opening its
# log (the port is opened after it): no log file, no "bus:" line; and the
# port named is one that does not exist.
refuse() {
  local expect="$1" log="$OUT/never.csv" why
  shift
  rm -f "$log"
  if why=$("$@" --config "$CONFIG" --port /nonexistent-rtctrl-port \
      --log "$log" 2>&1); then
    echo "accepted: $*"; exit 1
  fi
  echo "$why" | grep -q -- "$expect" || {
    echo "refused for another reason: $*"; echo "$why"; exit 1;
  }
  if echo "$why" | grep -q "^bus:" || [ -e "$log" ]; then
    echo "reached the log or the bus: $*"; exit 1
  fi
}
refuse "x7_pd --breakaway is offered on the elbow only (--joint elbow), not on the wrist" \
  "$PD" --loop reply --breakaway positive
refuse "x7_pd --breakaway is offered on the elbow only (--joint elbow), not on the wrist" \
  "$PD" --joint wrist --loop reply --breakaway negative
refuse "x7_pd --breakaway requires --loop reply" \
  "$PD" --joint elbow --loop grid --breakaway positive
refuse "x7_pd --breakaway requires --loop reply" \
  "$PD" --joint elbow --breakaway positive
refuse "x7_pd --breakaway refuses --level" \
  "$PD" --joint elbow --loop reply --breakaway positive --level 1
refuse "x7_pd --breakaway refuses --move" \
  "$PD" --joint elbow --loop reply --breakaway positive --move
refuse "x7_pd --breakaway refuses --velocity-hysteresis" \
  "$PD" --joint elbow --loop reply --breakaway positive --velocity-hysteresis
refuse "x7_pd --breakaway refuses --feel" \
  "$PD" --joint elbow --loop reply --breakaway positive --feel
refuse "--breakaway given more than once" \
  "$PD" --joint elbow --loop reply --breakaway positive --breakaway negative
refuse "--breakaway requires a value (positive or negative)" \
  "$PD" --joint elbow --loop reply --breakaway
refuse "--breakaway requires a value (positive or negative)" \
  "$PD" --joint elbow --breakaway --loop reply
refuse "--breakaway must be positive or negative, not up" \
  "$PD" --joint elbow --loop reply --breakaway up
refuse "unknown argument: --breakaway" "$FLOAT" --breakaway positive
# --breakaway-ceiling: with --breakaway only, once, with a number that is a
# multiple of 0.025 Nm, at least 0.025 Nm (above the 2.0 Nm maximum it is
# capped, never refused: case 1d).
CEILING_RULE="--breakaway-ceiling must be a multiple of 0.025 Nm, at least 0.025 Nm, not"
refuse "x7_pd --breakaway-ceiling applies to --breakaway only" \
  "$PD" --joint elbow --loop reply --level 1 --breakaway-ceiling 0.6
refuse "--breakaway-ceiling given more than once" \
  "$PD" --joint elbow --loop reply --breakaway positive \
  --breakaway-ceiling 0.6 --breakaway-ceiling 0.8
refuse "--breakaway-ceiling requires a value (the largest bias in Nm, e.g. 0.6)" \
  "$PD" --joint elbow --loop reply --breakaway positive --breakaway-ceiling
refuse "--breakaway-ceiling requires a value (the largest bias in Nm, e.g. 0.6)" \
  "$PD" --joint elbow --breakaway positive --breakaway-ceiling --loop reply
refuse "--breakaway-ceiling: not a number: abc" \
  "$PD" --joint elbow --loop reply --breakaway positive --breakaway-ceiling abc
for c in 0 -0.6 0.61 0.0249 2.51; do
  refuse "$CEILING_RULE $c\$" \
    "$PD" --joint elbow --loop reply --breakaway positive --breakaway-ceiling "$c"
done
refuse "unknown argument: --breakaway-ceiling" "$FLOAT" --breakaway-ceiling 0.6
# --level stays required for every PD run; the probe's defaults (40 s
# window) keep the duration rules, and its 10 s window is refused as a PD
# run's is.
refuse "x7_pd requires --level N, one of the elbow PD's gain levels" \
  "$PD" --joint elbow --loop reply
refuse "x7_pd refuses the 10 s evaluation window" \
  "$PD" --joint elbow --loop reply --breakaway positive --evaluation-time 10
refuse "duration 45.0 s is shorter than the marker deadline + evaluation window + margin (50.0 s minimum)" \
  "$PD" --joint elbow --loop reply --breakaway positive 45
# At the maximum ceiling the default window is 50 s: an explicit duration
# below its 60 s minimum is refused as ever.
refuse "duration 55.0 s is shorter than the marker deadline + evaluation window + margin (60.0 s minimum)" \
  "$PD" --joint elbow --loop reply --breakaway positive \
  --breakaway-ceiling 2.0 55
echo "x7_pd --breakaway refusals before any bus contact OK"

# The too-short window's warning, before any bus contact: an explicit 30 s
# window at the maximum ceiling (8 s settling + 40 s staircase), on a port
# that does not exist. Its stderr: the WARNING first, then the port's
# error (the run never starts). Its log is created before the port is
# opened, and removed with the others at the next run.
set +e
WHY=$("$PD" --config "$CONFIG" --port /nonexistent-rtctrl-port \
  --log "$OUT/window_warning.csv" --joint elbow --loop reply \
  --breakaway positive --breakaway-ceiling 2.0 --evaluation-time 30 \
  2>&1 >/dev/null)
RC=$?
set -e
[ "$RC" -ne 0 ] || { echo "the run on a missing port did not fail"; exit 1; }
echo "$WHY" | sed -n 1p | grep -q "^WARNING: the window of 30 s can end the run before the staircase reaches its ceiling (needs up to 48 s)$" || {
  echo "the short window's warning is not the first line on stderr:"
  echo "$WHY"; exit 1;
}
echo "$WHY" | sed -n 2p | grep -q "^error: Port: cannot open /nonexistent-rtctrl-port$" || {
  echo "the port's error does not follow the warning:"; echo "$WHY"; exit 1;
}
echo "short-window warning before any bus contact OK"

# Case 11: the tools read probe logs.
for log in ceiling onset_pos not_still; do
  uv run --project tools python tools/rate_limits.py "$OUT/$log.csv" \
    >"$OUT/rate_$log.txt" 2>&1 || {
    cat "$OUT/rate_$log.txt"; echo "rate_limits.py refused $log.csv"; exit 1;
  }
  grep -q "): normal end " "$OUT/rate_$log.txt" || {
    cat "$OUT/rate_$log.txt"; echo "rate_limits.py: $log not a normal end"
    exit 1;
  }
done
cat "$OUT/rate_onset_pos.txt"
uv run --project tools python tools/pd_phases.py "$OUT/onset_pos.csv" \
  >"$OUT/phases_onset_pos.txt" 2>&1 || {
  cat "$OUT/phases_onset_pos.txt"; echo "pd_phases.py refused onset_pos.csv"
  exit 1;
}
cat "$OUT/phases_onset_pos.txt"
grep -q "PD on joint 3" "$OUT/phases_onset_pos.txt"
grep -q "^  released " "$OUT/phases_onset_pos.txt"
# tools/breakaway.py on the two onsets and the run the motion stop ended
# (review finding 3): the stopped run carries the banner, its travel from
# the release posture reaches the stop (5 degrees and more, from the rows
# through the tripping sample), and it is not combined with the others; the
# two onsets (one per direction, the same posture) give the pair line.
uv run --project tools python tools/breakaway.py "$OUT/onset_pos.csv" \
  "$OUT/onset_neg.csv" "$OUT/own_stop.csv" >"$OUT/breakaway.txt" 2>&1 || {
  cat "$OUT/breakaway.txt"; echo "breakaway.py refused the logs"; exit 1;
}
cat "$OUT/breakaway.txt"
grep -q "^\*\*\* MOTION STOP: joint 3 at 5\.[0-9][0-9] degrees from the release posture (limit 5.00): this run ended by the stop; review it before using its result \*\*\*$" \
  "$OUT/breakaway.txt" || { echo "breakaway.py: no motion stop banner"; exit 1; }
grep -A 1 "^\*\*\* MOTION STOP" "$OUT/breakaway.txt" | sed -n 2p | grep -q "^$OUT/own_stop.csv: " || {
  echo "breakaway.py: the banner does not lead the stopped run"; exit 1;
}
if grep -q "^  included: $OUT/own_stop.csv" "$OUT/breakaway.txt"; then
  echo "breakaway.py: the stopped run was combined"; exit 1
fi
grep -A 3 "^excluded pending review:$" "$OUT/breakaway.txt" | grep -q "^  $OUT/own_stop.csv: ended by the motion stop$" || {
  echo "breakaway.py: the stopped run is not excluded pending review"; exit 1;
}
grep -q "^  mean and half-difference of the detected biases (not a friction or gravity-error measurement by themselves): mean " \
  "$OUT/breakaway.txt" || { echo "breakaway.py: no pair line"; exit 1; }
uv run --project tools python tools/breakaway.py --json "$OUT/onset_pos.csv" \
  "$OUT/onset_neg.csv" "$OUT/own_stop.csv" >"$OUT/breakaway.json"
python3 - "$OUT/breakaway.json" <<'EOF'
import json
import sys
out = json.load(open(sys.argv[1]))
pos, neg, stop = out["runs"]
assert pos["included"] and neg["included"], (pos["excluded"], neg["excluded"])
assert neg["match"]["matched"], neg["match"]
assert not stop["included"] and stop["motion_stop"]["joint"] == 3, stop
travel = stop["travel"]["from_release_deg"]
assert travel >= 5.0, travel
print(f"breakaway.py: own_stop travel {travel:.2f} deg from the release "
      f"posture ({stop['travel']['from_still_deg_along_bias']:+.2f} deg "
      f"from the still position) over {stop['travel']['rows']} rows, "
      f"excluded ({stop['excluded']['reason']}); pair mean "
      f"{out['summary']['pair']['mean_nm']:.4f} Nm, half-difference "
      f"{out['summary']['pair']['half_difference_nm']:+.4f} Nm")
EOF
echo "breakaway smoke OK ($MODE) in $(( $(date +%s) - START )) s"
