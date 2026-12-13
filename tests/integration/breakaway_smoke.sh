#!/usr/bin/env bash
# x7_pd --joint elbow --breakaway positive|negative (the breakaway probe,
# apps/gravity/breakaway_probe.hpp, wired into gravity/float_app.cpp) and
# --breakaway positive-negative|negative-positive (both directions in one
# launch, apps/gravity/breakaway_sequence.hpp) end to
# end over the dxl_emu pty, on the reply-paced loop (the only loop it runs
# on), with the vendor-scale config the app requires. Each run on a fresh
# emulator (dxl_emu --firmware 45, Return Delay Time 0, as pd_smoke.sh's
# reply runs). The emulated servos do not move under current commands, so
# the arm is still unless dxl_emu --ramp ID:T:DELTA:DUR carries one servo
# DELTA rad over DUR s, T s of emulator time after torque-on in current
# mode (given twice for one servo, two ramps one after the other). One-
# direction logs carry legs=1 and the probe_leg column since the
# two-direction probe. Every probe log's "# probe:" line has compare=counts
# since the probe compares positions in whole encoder half-counts (reviewer,
# 2026-12-02), and check_float_log.py --pd then recomputes it in counts
# ("probe recomputed in encoder counts on N rows"). Since the upper-arm
# twist's own limit (breakaway_probe.hpp: joint 2 may be 12 counts from its
# still position when that is within 10 degrees of zero, 6 otherwise) the
# line ends "compare=counts twist_joint=2 twist_counts=12
# twist_range_rad=0.174533", each summary line ends with the leg's
# twist_limit_counts, old_limit_t and old_limit_level, a
# "# servo_temperature_c:" line (the emulator's 35 degrees C on every servo,
# start and end) comes right before the motion stop's summary, the closing
# block says per staircase which limit the twist had (the emulated arm
# starts at zero: 12 counts, but in case 8e), and the checker's verdict
# ends the probe's part with the twist's limit ("upper-arm twist limit 12
# counts (earlier 6 not passed)").
# The ENTER comes 4 s after the launch (the marker about 3.5 s into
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
#  8b. the ties of the comparisons in counts: the elbow and the forearm twist
#     each step one count inside the still window (both still positions on
#     a half count); in the staircase the forearm twist then rests exactly
#     6.5 counts from its still position (another joint: more than 6.5, the
#     tie excluded: the staircase goes on), then the elbow exactly 2.5
#     counts from its own along the bias (the onset: at least 2.5, the tie
#     included: detected on the first row there); the log validates in
#     counts, and with the compare key removed (with the twist's keys and
#     line) under the radians rules, which cannot decide either tie from the
#     print;
#  8c. the upper-arm twist (id 4, joint 2) near zero creeps 10 counts during
#     the staircase and stays: beyond the earlier limit (6.5 counts) but
#     within its own (12.5), so the staircase goes on to the elbow's
#     detection scripted after it; the summary says twist_limit_counts=12
#     and the first row beyond 6.5 counts (old_limit_t, old_limit_level),
#     the closing block says so, and the log validates;
#  8d. the twist carried 14 counts: other_moved, other_joint=2, under the
#     limit of 12 (the earlier limit's crossing recorded on the way);
#  8e. the twist carried 130 counts (11.4 degrees) before the marker, its
#     still position outside 10 degrees of zero, then 7 counts during the
#     staircase: other_moved under the limit of 6, no old_limit_t;
#  8f. the twist near zero carried 14 counts within one emulator tick (a
#     0.1 ms ramp) during the staircase: no row between 6.5 and 12.5
#     counts, the one row beyond the earlier limit beyond 12.5 too:
#     other_moved, other_joint=2, and that row recorded as the earlier
#     limit's crossing (old_limit_t the staircase's end time t_end,
#     old_limit_level steps_held + 1); the closing block says the same
#     sample ended the staircase, and the checker's verdict says so;
#  9. tampered copies of the onset log, each refused by --pd (the release
#     posture and the probe's renamed and new keys among them, and the
#     compare key with another value, before legs, or twice; a copy with
#     the key removed is checked under the radians rules, not refused for
#     that alone); two synthetic copies of case 8b's log with a tie taken
#     the other way (the onset begun one row late, the forearm twist's tie
#     ending the probe), refused in counts and valid without the key; two
#     synthetic INCONCLUSIVE copies of the ceiling log (review finding 2,
#     both directions: the elbow 3 counts off from 2 ms before the
#     staircase's end, the rows and summaries rewritten as the rules give)
#     that must validate as INCONCLUSIVE, and the same rows still saying
#     ceiling, refused; and one copy
#     that must still validate: a one-count flicker of the elbow inside the
#     still window puts its still position on a half count, where the onset
#     comparison falls exactly on its limit: decided in counts (the tie
#     included), the onset log's own verdict, and undecided from the print
#     under the radians rules with the compare key removed (the checker
#     follows the log); with a two-count flicker the onset row is
#     impossible and the copy is refused;
#     and the two cases of the sitting of 2026-12-01 as synthetic copies:
#     a read the arm refused to send, with no failed read (validates; any
#     other arm stop behind that end is refused), and the held row of the
#     repeated initial control time (validates; refused when not held, and
#     on any later row);
#     and the twist's limit: copies of case 8c's log with a twist key
#     changed (twist_counts=13, twist_joint=1, twist_range_rad=0.2), one
#     removed, repeated, the keys before compare= or without it; a
#     summary's twist_limit_counts changed, old_limit_t moved and set to -1,
#     old_limit_level changed; copies of case 8f's log with old_limit_t=-1
#     and old_limit_level=0 (the crossing on the row that ended the
#     staircase not recorded, as the probe wrote it before it recorded
#     one there), old_limit_t one sample earlier, and old_limit_level one
#     lower; the temperature line removed, out of range, short of a value,
#     given twice or out of its place; each refused for its own reason.
#     The earlier format: case 1's log with the twist keys,
#     the summary keys and the temperature line stripped validates under
#     the earlier rules with the same verdict (but for the twist's words),
#     as do case 8e's (the limit of 6 is the earlier one) and case 8f's
#     (the earlier limit ends its staircase on the same row); case 8c's
#     stripped alike is refused (the earlier limit ends its staircase where
#     the log goes on); a stripped copy that keeps the temperature line, or
#     the summary keys, is refused;
# 10. the refusals before any bus contact (none opens the log), those of
#     --breakaway-ceiling among them (a request that is not a whole number
#     of 0.025 Nm steps, at least one), and the too-short window's warning,
#     first on stderr, before the port's error;
# 11. tools/rate_limits.py reads probe logs (normal end), tools/pd_phases.py
#     reads one, and tools/breakaway.py reads the two onsets with the run
#     the motion stop ended: that run's banner, its travel from the release
#     posture through the tripping sample (5 degrees and more), its
#     exclusion from the combined detections, and the pair line.
# Both directions in one launch, at the 0.1 Nm ceiling (four levels, 2 s
# per staircase), the checks of cases 1 to 11 for two legs on every run
# (both staircases in the instructions, every probe line naming its leg,
# the "# probe:" line with legs=2 and the posture tolerances, the
# "# probe_summary2:" line, the log validated, every float mode refusing
# it, and from the rows: probe_leg 0, then 1, then 2 from the row after
# the first leg's end, the bias in the first direction only in the first
# staircase, none between the legs, the other direction only in the
# second staircase, none after it):
# 12. both legs to their ceiling, positive first: the second staircase 2 s
#     after the first leg's end, the default 40 s window, the excursion 0;
# 13. the same, negative first;
# 14. a detection in both legs: the elbow carried along each leg's bias in
#     the middle of its staircase (two ramps on id 5), where it rests: both
#     onset, leg 2's still position 12 to 13 counts from leg 1's;
# 15. the first leg ended without a completed observation (reverse): no
#     second leg, its summary idle at its defaults;
# 16. the forearm twist rolled 4 degrees between the legs: posture_changed
#     (gate joint 4), no bias after the first leg;
# 17. the second leg never still (the forearm twist turning from the first
#     leg's end on): not_still, no excursion, no bias after the first leg;
# 18. the motion stop while the second leg settles (the elbow carried past
#     5 degrees): MOTION STOP, exit status 1, the second leg aborted;
# 19. tampered copies of those logs, each refused by --pd (the bias and
#     leg changes by the rules themselves, the second summary's twist limit
#     changed);
# 20. a log of the earlier one-direction format (no legs key, no compare
#     key, no twist keys, no probe_leg column, no temperature line) made
#     from case 1's: valid with the same verdict (but for the words of the
#     radians rules and the twist's), read by the tools; with compare=counts
#     added to it, refused (compare comes after legs);
# 21. the two-direction refusals before any bus contact (a bad --breakaway
#     value, every probe refusal with a pair, a default window above the
#     reviewed 50 s) and the second staircase's too-short window warning;
# 22. the tools on two-direction logs: rate_limits.py, pd_phases.py, and
#     breakaway.py's two entries per log and within-launch pairs; and a
#     copy of case 14's log with the limiter's flag on the second leg's
#     last biased command (seen by the app only after the leg's end):
#     valid for --pd with one clamped row, the leg flagged by breakaway.py
#     and the launch without a pair.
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
for n in 1 2 3 4 5 6 7 8 9 10 11 12 13 14 15 16 17 18 19 20 21 22 23; do
  rm -f "$OUT/tty$n"
done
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
  # compare=counts: the positions compared in counts, only times left open;
  # then the upper-arm twist's limit
  grep -q "; probe recomputed in encoder counts on [0-9]* rows ([0-9]* with a time comparison the print cannot decide); upper-arm twist limit [^;]*; zero gains: " \
    "$OUT/$name.check" || {
    echo "$name: the probe was not recomputed in encoder counts (with the twist's limit)"; exit 1;
  }
  grep -q '^# run_mode: elbow-breakaway$' "$OUT/$name.csv"
  grep -q '^# pd: joint=3 level=0 kp=0 kd=0 cap_nm=0.5 vel_tau_s=0.003 vel_hyst_rad=0 vel_res_tau_s=0 ramp_s=0.5 motion=hold amplitude_rad=0 peak_speed_rad_s=0.3 move_delay_s=2 anchor=release$' \
    "$OUT/$name.csv"
  local sign=+1
  [ "$direction" = negative ] && sign=-1
  grep -A 2 '^# pd: ' "$OUT/$name.csv" | sed -n 2p | grep -q '^# motion_stop: displacement_rad=0.523599 speed_rad_s=2 speed_window_s=0.05 joints=0-6 from=release probe_joint=3 probe_displacement_rad=0.087266$' || {
    echo "$name: the motion stop's line (with the elbow's limit) does not follow the pd line"
    exit 1;
  }
  grep -A 2 '^# pd: ' "$OUT/$name.csv" | sed -n 3p | grep -q "^# probe: joint=3 sign=$sign step_nm=0.025 step_s=0.5 ceiling_nm=$CEIL_G ceiling_requested_nm=$REQ_G still_window_s=2 still_counts=2 still_deadline_s=8 onset_counts=3 onset_sustain_s=0.005 other_counts=6 legs=1 compare=counts twist_joint=2 twist_counts=12 twist_range_rad=0.174533\$" || {
    echo "$name: the probe line does not follow the motion stop's"; exit 1;
  }
  grep -q '^t,.*,pd_q_ref,pd_dq_ref,pd_v,pd_tau,pd_clamped,probe_gravity,probe_bias,probe_level,probe_state,probe_leg$' \
    "$OUT/$name.csv"
  # The last four lines: the PD's summary, the probe's (ending with the
  # twist's limit), the servos' temperatures, the motion stop's.
  tail -n 4 "$OUT/$name.csv" | sed -n 1p | grep -q "^# pd_summary: clamped_updates=0 move_started=0 move_t0=-1 engaged=1 engage_t=[0-9.]* move_amplitude=0 move_refused=0 limiter_clamped_rows=$CLAMPED limiter_gated_rows=0\$"
  tail -n 4 "$OUT/$name.csv" | sed -n 2p | grep -q "^# probe_summary: state=[a-z_]* sign=$sign t_start=[0-9.]* t_ramp=[-0-9.]* t_end=[-0-9.]* steps_held=[0-9]* undetected_nm=[0-9.]* detected_nm=[0-9.]* t_onset=[-0-9.]* pending=\(-1\|0\|1\) t_pending=[-0-9.]* other_joint=-\?[0-9] peak_after_rad=[-0-9.]* gravity_at_ramp_nm=[-0-9.]* q_still=[-0-9.]*\(,[-0-9.]*\)\{6\} q_release=[-0-9.]*\(,[-0-9.]*\)\{6\} twist_limit_counts=\(0\|6\|12\) old_limit_t=[-0-9.]* old_limit_level=[0-9]*\$"
  tail -n 4 "$OUT/$name.csv" | sed -n 3p | grep -q "^$TEMPERATURE\$" || {
    echo "$name: the temperature line is not the emulator's, right before the motion stop's summary"
    tail -n 4 "$OUT/$name.csv" | sed -n 3p; exit 1;
  }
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
# The servos' temperatures every probe log records: the emulator's Present
# Temperature (35 degrees C) on all eight, at the start and at the end.
TEMPERATURE="# servo_temperature_c: start=35,35,35,35,35,35,35,35 end=35,35,35,35,35,35,35,35"
# The upper-arm twist's limit as the closing block states it, near zero
# (every run but case 8e's).
TWIST_NEAR="  upper-arm twist (joint 2): limit 12 counts in this staircase (its still position is within 10 degrees of zero)"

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
echo "$RUN" | grep -A 4 "^elbow breakaway probe, positive direction: no sustained displacement detected through 0.600 Nm, the ceiling (each level held 0.5 s; detection: 3 counts for 5 ms): not a lower bound on the friction$" > "$OUT/ceiling.closing" || {
  echo "missing the ceiling's closing line"; exit 1;
}
sed -n 2p "$OUT/ceiling.closing" | grep -q "^  gravity term [-0-9.]* Nm when the staircase began at t=[0-9.]* s; the elbow then moved at most 0.00 degrees along the bias$" || {
  echo "missing the ceiling's gravity and travel line"; exit 1;
}
sed -n 3p "$OUT/ceiling.closing" | grep -q "^  the elbow settled 0.00 degrees from its release posture before the staircase$" || {
  echo "missing the ceiling's settled line"; exit 1;
}
# The upper-arm twist's limit (the emulated arm starts at zero), and no
# passing of the earlier limit (the twist never moved).
[ "$(sed -n 4p "$OUT/ceiling.closing")" = "$TWIST_NEAR" ] || {
  echo "missing the ceiling's twist line after the settled line"; exit 1;
}
if sed -n 5p "$OUT/ceiling.closing" | grep -q "passed the earlier limit"; then
  echo "the ceiling: the twist passed the earlier limit"; exit 1
fi
grep -q "; upper-arm twist limit 12 counts (earlier 6 not passed); zero gains: " \
  "$OUT/ceiling.check" || {
  echo "the ceiling: not the twist's limit of 12 counts, not passed, in the verdict"; exit 1;
}
[ "$(summary ceiling twist_limit_counts)" = 12 ] && [ "$(summary ceiling old_limit_t)" = -1 ] \
  && [ "$(summary ceiling old_limit_level)" = 0 ] || {
  echo "ceiling: the twist's summary keys $(summary ceiling twist_limit_counts) $(summary ceiling old_limit_t) $(summary ceiling old_limit_level)"; exit 1;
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

# earlier_format SRC DST: SRC (a log of the upper-arm twist's own limit) in
# the format from before that limit: the "# probe:" line's twist keys, each
# summary line's twist keys and the temperature line removed (compare=counts
# kept). Each must have been there, and nothing of them may be left.
earlier_format() {
  grep -q ' compare=counts twist_joint=2 twist_counts=12 twist_range_rad=0\.174533$' "$1" \
    && grep -q ' twist_limit_counts=[0-9]* old_limit_t=[-0-9.]* old_limit_level=[0-9]*$' "$1" \
    && grep -q '^# servo_temperature_c: ' "$1" || {
    echo "earlier_format: $1 has no twist keys or temperature line"; exit 1;
  }
  sed -e 's/ twist_joint=2 twist_counts=12 twist_range_rad=0\.174533$//' \
    -e 's/^\(# probe_summary2\?: .*\) twist_limit_counts=[0-9]* old_limit_t=[-0-9.]* old_limit_level=[0-9]*$/\1/' \
    -e '/^# servo_temperature_c: /d' "$1" >"$2"
  if grep -q 'twist_\|old_limit_\|servo_temperature' "$2"; then
    echo "earlier_format: $2 still has a twist key or the temperature line"; exit 1
  fi
}
# radians_format SRC DST: earlier_format, and without compare=counts: the
# format of the logs from before the comparisons in counts (radians rules).
radians_format() {
  earlier_format "$1" "$2"
  sed -i 's/^\(# probe: .*\) compare=counts$/\1/' "$2"
  if grep -q 'compare=' "$2"; then
    echo "radians_format: $2 still has the compare key"; exit 1
  fi
}

# Case 8b: positions exactly on the ties of the probe's comparisons, which
# it makes in whole encoder half-counts (reviewer, 2026-12-02: on the arm
# the elbow stood exactly 2.5 counts from a half-count still position, and
# the comparison in radians fell either way by rounding). Inside the still
# window (emulator time 4.25 s, about 4.5 s into the run: a second after
# the engagement, a second before the staircase) the elbow (id 5) and the
# forearm twist (id 6, joint 4) each step one count, so each band is one
# count wide and each still position a half count from the anchor (the
# engaging row). In the staircase the forearm twist is carried 6 counts
# further (6.0 s, about 6.35 s into the run, level 2 or so) and rests there,
# exactly 6.5 counts from its still position: another joint ends the probe
# only beyond that (the tie excluded), so the staircase goes on. Then the
# elbow is carried 2 counts along the bias (7.25 s, about 7.65 s into the
# run) and rests there, exactly 2.5 counts from its still position: the
# onset's threshold with the tie included, so the onset is detected there,
# on the first row at that count (its sustain starting on it), and the
# elbow never goes further. One count is 2 pi / 4096 rad; each ramp is at
# 0.15 rad/s, far below the motion stop's speed.
start_emu "$OUT/tty19" "$OUT/emu19.log" --ramp 5:4.25:0.0015339808:0.01 \
  --ramp 6:4.25:0.0015339808:0.01 --ramp 6:6.0:0.0092038847:0.06 \
  --ramp 5:7.25:0.0030679616:0.02
probe_run ties "$OUT/tty19" positive 6
[ "$RC" -eq 0 ] || { echo "ties run failed (exit $RC)"; exit 1; }
[ "$(summary ties state)" = onset ] || { echo "ties: state $(summary ties state)"; exit 1; }
grep -q "; breakaway probe positive: sustained displacement first detected at 0\.[0-9]* Nm (none through 0\.[0-9]* Nm); staircase from t=" \
  "$OUT/ties.check"
python3 - "$OUT/ties.csv" <<'EOF'
import csv
import math
import sys
lines = open(sys.argv[1]).read().splitlines()
rows = list(csv.DictReader(ln for ln in lines if not ln.startswith("#")))
s = dict(tok.split("=", 1) for tok in next(
    ln for ln in lines if ln.startswith("# probe_summary:")).split(":", 1)[1].split())
count = 2 * math.pi / 4096
state = [int(r["probe_state"]) for r in rows]
level = [int(r["probe_level"]) for r in rows]
fb = [float(r["feedback_time"]) for r in rows]
k_engage, k_ramp = state.index(1), state.index(2)
k_end = next(k for k, x in enumerate(state) if x > 2)
q_still = [float(v) for v in s["q_still"].split(",")]


def counts(j):
    """Joint j's whole counts from the probe's anchor (the engaging row)."""
    a = float(rows[k_engage][f"q{j}"])
    out = []
    for r in rows:
        x = (float(r[f"q{j}"]) - a) / count
        assert abs(x - round(x)) < 0.01, (j, r["t"], x)
        out.append(round(x))
    return out


n = {j: counts(j) for j in (3, 4)}
for j in (3, 4):
    # the step inside the still window: a band of one count, the still
    # position half a count from the anchor
    band = sorted(set(n[j][k_engage:k_ramp + 1]))
    assert band == [0, 1], (
        f"joint {j}: counts {band} in the still window (the step missed it)")
    half = (q_still[j] - float(rows[k_engage][f"q{j}"])) / count
    assert abs(half - 0.5) < 0.01, (
        f"joint {j}: still position {half:.4f} counts from the anchor, not "
        "a half count")
# the forearm twist rests 7 counts from the anchor (6.5 from its still
# position) through the staircase's end, never further, and the staircase
# went on (ramping on every row from its first there)
k4 = n[4].index(7)
assert max(n[4]) == 7 and set(n[4][k4:]) == {7}, sorted(set(n[4][k4:]))
assert k_ramp < k4 < k_end and set(state[k4:k_end]) == {2}, (
    k_ramp, k4, k_end, sorted(set(state[k4:k_end])))
# the elbow rests 3 counts from the anchor (2.5 from its still position),
# never further, and the onset began on its first row there
k3 = n[3].index(3)
assert max(n[3]) == 3 and set(n[3][k3:]) == {3}, sorted(set(n[3][k3:]))
assert k4 < k3 < k_end and set(state[k3:k_end]) == {2}, (k4, k3, k_end)
t3 = fb[k3] - fb[1]
assert abs(t3 - float(s["t_onset"])) <= 2e-6, (t3, s["t_onset"])
assert abs(float(s["detected_nm"]) - 0.025 * level[k3 - 1]) <= 1e-9, (
    s["detected_nm"], level[k3 - 1])
print(f"ties: forearm twist 6.5 counts from its half-count still position "
      f"from row {k4} (t={rows[k4]['t']}, level {level[k4]}) on, the "
      f"staircase going on; elbow 2.5 counts from its own from row {k3} "
      f"(t={rows[k3]['t']}, level {level[k3 - 1]}): onset begun there, "
      f"confirmed on row {k_end} (t={rows[k_end]['t']}), detected_nm "
      f"{s['detected_nm']}")
EOF
measure ties
# The same log without the compare key (and the twist's keys and line): the
# radians rules of the logs from before it, which cannot decide either tie
# from the print (the margins are within its rounding): it validates with
# the log's choices followed.
radians_format "$OUT/ties.csv" "$OUT/ties_radians.csv"
python3 "$CHECK" --pd "$OUT/ties_radians.csv" >"$OUT/ties_radians.check"
cat "$OUT/ties_radians.check"
grep -q "; probe recomputed on [0-9]* rows ([1-9][0-9]* with a comparison the print cannot decide); " \
  "$OUT/ties_radians.check" || {
  echo "ties_radians: the ties left no undecided comparison under the radians rules"; exit 1;
}

# Cases 8c to 8f: the upper-arm twist's own limit (breakaway_probe.hpp, a
# trial: the twist, servo id 4, canonical joint 2, may be 12 counts from its
# still position when that is within 10 degrees of zero; 6 counts, the
# earlier limit, otherwise). One count is 2 pi / 4096 rad.
# check_twist NAME KIND: what the rows show of the twist (asserted, and
# printed): its whole counts from the probe's anchor (the engaging row),
# still through the still window, its still position within 10 degrees of
# zero or not, the limit the summary records, and the first row beyond the
# earlier limit (more than 6.5 counts: 7) against old_limit_t and
# old_limit_level (the level in force there: the row before's). KIND:
#   creep: within the range; the twist rests at 10 counts; the staircase
#     goes on past the earlier limit to the elbow's detection;
#   beyond: within the range; the staircase goes on past the earlier limit
#     and ends as other_moved (joint 2) on the first row at 13 counts;
#   outside: outside the range; it ends as other_moved (joint 2) on the
#     first row at 7 counts, under the limit of 6, with no old_limit_t;
#   jump: within the range; the twist at its still position on every row
#     before the end, no row of the staircase more than 6.5 and at most
#     12.5 counts from it, and the first row beyond 6.5 counts at 13 or
#     more: that row ended the staircase as other_moved (joint 2) and is
#     recorded as the earlier limit's crossing too (old_limit_t equal to
#     t_end, old_limit_level the level in force there, steps_held + 1).
check_twist() {
  python3 - "$OUT/$1.csv" "$2" <<'EOF'
import csv
import math
import sys
path, kind = sys.argv[1:3]
lines = open(path).read().splitlines()
rows = list(csv.DictReader(ln for ln in lines if not ln.startswith("#")))
s = dict(tok.split("=", 1) for tok in next(
    ln for ln in lines if ln.startswith("# probe_summary:")).split(":", 1)[1].split())
count = 2 * math.pi / 4096
n = len(rows)
state = [int(r["probe_state"]) for r in rows]
level = [int(r["probe_level"]) for r in rows]
fb = [float(r["feedback_time"]) for r in rows]
k_engage, k_ramp = state.index(1), state.index(2)
k_end = next(k for k in range(n) if state[k] > 2)
anchor = float(rows[k_engage]["q2"])
n2 = []
for r in rows:
    x = (float(r["q2"]) - anchor) / count
    assert abs(x - round(x)) < 0.01, (r["t"], x)
    n2.append(round(x))
# still through the still window: its still position is the anchor
assert set(n2[k_engage:k_ramp + 1]) == {0}, sorted(set(n2[k_engage:k_ramp + 1]))
q_still2 = float(s["q_still"].split(",")[2])
assert abs(q_still2 - anchor) <= 1e-6, (q_still2, anchor)
within = abs(q_still2) <= math.radians(10.0)
assert within == (kind != "outside"), (kind, q_still2)
limit = 12 if within else 6
assert s["twist_limit_counts"] == str(limit), s["twist_limit_counts"]
# (from the engaging row on: before it the twist may have been elsewhere,
# case 8e)
k7 = next(k for k in range(k_engage, n) if abs(n2[k]) >= 7)
assert k_ramp < k7 <= k_end, (k_ramp, k7, k_end)
if kind == "outside":
    # the earlier limit is the limit: the staircase ends on that row
    assert k7 == k_end and state[k_end] == 7 and s["other_joint"] == "2", (
        k7, k_end, state[k_end], s["other_joint"])
    assert s["old_limit_t"] == "-1" and s["old_limit_level"] == "0", (
        s["old_limit_t"], s["old_limit_level"])
elif kind == "jump":
    # Beyond both limits in one sample. In half-counts from the still
    # position (the anchor, as asserted above: 0), a row of the staircase
    # more than 13 and at most 25 before the end would be a crossing of the
    # earlier limit the staircase went on past (the tie at 12.5 counts does
    # not end it): none; the twist is at its still position on every row
    # before the end.
    a2 = [abs(2 * x) for x in n2]
    between = [k for k in range(k_ramp, k_end) if 13 < a2[k] <= 25]
    assert not between, (
        f"rows {between[:5]} of the staircase between the limits before "
        f"its end (t={[rows[k]['t'] for k in between[:5]]})")
    assert set(n2[k_engage:k_end]) == {0}, sorted(set(n2[k_engage:k_end]))
    # the first row beyond 6.5 counts is beyond 12.5 and ended the
    # staircase: other_moved, joint 2
    assert k7 == k_end and a2[k_end] > 25 and state[k_end] == 7 \
        and s["other_joint"] == "2", (
            k7, k_end, n2[k_end], state[k_end], s["other_joint"])
    # recorded as the earlier limit's crossing too: at the end's time (the
    # same summary value as t_end, never -1), the level in force there (the
    # row before's), steps_held + 1
    assert s["old_limit_t"] == s["t_end"] != "-1", (
        s["old_limit_t"], s["t_end"])
    t_end = fb[k_end] - fb[1]
    assert abs(t_end - float(s["old_limit_t"])) <= 2e-6, (
        t_end, s["old_limit_t"])
    assert (int(s["old_limit_level"]) == int(s["steps_held"]) + 1
            == level[k_end - 1] >= 1), (
        s["old_limit_level"], s["steps_held"], level[k_end - 1])
else:
    # past the earlier limit the staircase goes on, ramping, and the
    # summary records that row and the level in force on it
    assert k7 < k_end and set(state[k7:k_end]) == {2}, (
        k7, k_end, sorted(set(state[k7:k_end])))
    t7 = fb[k7] - fb[1]
    assert abs(t7 - float(s["old_limit_t"])) <= 2e-6, (t7, s["old_limit_t"])
    assert int(s["old_limit_level"]) == level[k7 - 1] >= 1, (
        s["old_limit_level"], level[k7 - 1])
    if kind == "creep":
        # it rests at 10 counts, never further; the elbow's detection
        # ends the staircase
        k10 = n2.index(10, k_engage)
        assert max(map(abs, n2)) == 10 and set(n2[k10:]) == {10}, sorted(
            set(n2[k10:]))
        assert k10 < k_end and state[k_end] == 3, (k10, k_end, state[k_end])
    else:
        # beyond 12.5 counts on its first row at 13: other_moved there
        k13 = next(k for k in range(k_engage, n) if abs(n2[k]) >= 13)
        assert k13 == k_end and state[k_end] == 7 and s["other_joint"] == "2", (
            k13, k_end, state[k_end], s["other_joint"])
print(f"{path.rsplit('/', 1)[-1]}: upper-arm twist still at "
      f"{math.degrees(q_still2):+.2f} degrees (limit {limit} counts); "
      f"7 counts from it on row {k7} (t={rows[k7]['t']}, level "
      f"{level[k7 - 1]}); old_limit_t={s['old_limit_t']} "
      f"old_limit_level={s['old_limit_level']}; the staircase ended "
      f"{s['state']} on row {k_end} (t={rows[k_end]['t']})")
EOF
}

# Case 8c: the twist near zero (the emulated arm starts at zero) creeps 10
# counts over 0.5 s during the staircase (emulator time 6.25 s, about 6.65
# s into the run, level 3 or so) and stays there: past the earlier limit on
# the way, within its own. The staircase goes on; the elbow, carried 13
# counts along the bias later (8.25 s, about 8.65 s into the run, level 7
# or so), ends it as a detection, well before the operator's end (7.5 s
# after the marker, about 10.95 s into the run).
start_emu "$OUT/tty20" "$OUT/emu20.log" --ramp 4:6.25:0.0153398078788564:0.5 \
  --ramp 5:8.25:0.02:0.2
probe_run twist_creep "$OUT/tty20" positive 7.5
[ "$RC" -eq 0 ] || { echo "twist_creep run failed (exit $RC)"; exit 1; }
[ "$(summary twist_creep state)" = onset ] && [ "$(summary twist_creep twist_limit_counts)" = 12 ] || {
  echo "twist_creep: state $(summary twist_creep state), twist limit $(summary twist_creep twist_limit_counts)"; exit 1;
}
LEVEL=$(summary twist_creep old_limit_level)
echo "$RUN" | grep -qxF "$TWIST_NEAR" || {
  echo "twist_creep: missing the twist's limit in the closing block"; exit 1;
}
echo "$RUN" | grep -q "^  the upper-arm twist passed the earlier limit of 6 counts at t=[0-9.]* s (level $LEVEL, 0\.[0-9][0-9][0-9] Nm of bias); the staircase went on under the limit of 12$" || {
  echo "twist_creep: missing the closing block's line on the earlier limit"; exit 1;
}
grep -q "; breakaway probe positive: sustained displacement first detected at .*; upper-arm twist limit 12 counts (earlier 6 passed at t=[0-9.]* s, level $LEVEL); zero gains: " \
  "$OUT/twist_creep.check" || {
  echo "twist_creep: not the detection with the earlier limit passed in the verdict"; exit 1;
}
check_twist twist_creep creep
measure twist_creep

# Case 8d: the twist near zero carried 14 counts over 0.2 s during the
# staircase: past the earlier limit (recorded), then more than 12.5 counts:
# other_moved, joint 2, under the limit of 12.
start_emu "$OUT/tty21" "$OUT/emu21.log" --ramp 4:6.25:0.0214757310304:0.2
probe_run twist_beyond "$OUT/tty21" positive 6
[ "$RC" -eq 0 ] || { echo "twist_beyond run failed (exit $RC)"; exit 1; }
[ "$(summary twist_beyond state)" = other_moved ] && [ "$(summary twist_beyond other_joint)" = 2 ] \
  && [ "$(summary twist_beyond twist_limit_counts)" = 12 ] || {
  echo "twist_beyond: state $(summary twist_beyond state), other joint $(summary twist_beyond other_joint), twist limit $(summary twist_beyond twist_limit_counts)"; exit 1;
}
echo "$RUN" | grep -q "^breakaway probe ended (t=[0-9.]* s): joint 2 moved at 0\.[0-9]* Nm of bias; the bias is removed; no result$" || {
  echo "twist_beyond: missing the other-joint line for joint 2"; exit 1;
}
echo "$RUN" | grep -q "^elbow breakaway probe, positive direction: ended at t=[0-9.]* s: joint 2 moved at 0\.[0-9]* Nm of bias (no result)$" || {
  echo "twist_beyond: missing the other-joint closing line for joint 2"; exit 1;
}
echo "$RUN" | grep -qxF "$TWIST_NEAR" || {
  echo "twist_beyond: missing the twist's limit in the closing block"; exit 1;
}
echo "$RUN" | grep -q "^  the upper-arm twist passed the earlier limit of 6 counts at t=[0-9.]* s (level $(summary twist_beyond old_limit_level), 0\.[0-9][0-9][0-9] Nm of bias); the staircase went on under the limit of 12$" || {
  echo "twist_beyond: missing the closing block's line on the earlier limit"; exit 1;
}
grep -q "; breakaway probe positive: ended at t=[0-9.]* s, joint 2 moved at 0\.[0-9]* Nm of bias; no result; .*; upper-arm twist limit 12 counts (earlier 6 passed at t=[0-9.]* s, level [0-9]*); zero gains: " \
  "$OUT/twist_beyond.check" || {
  echo "twist_beyond: not joint 2 under the limit of 12 in the verdict"; exit 1;
}
check_twist twist_beyond beyond
measure twist_beyond

# Case 8e: the twist carried 130 counts (11.4 degrees) over 1 s right after
# the switch to current mode (emulator time 0.3 s, done about 2 s before
# the marker), so its still position is outside 10 degrees of zero; then 7
# counts during the staircase: other_moved, joint 2, under the earlier
# limit of 6, and no old_limit_t.
start_emu "$OUT/tty22" "$OUT/emu22.log" --ramp 4:0.3:0.199417502425133:1.0 \
  --ramp 4:6.25:0.0107378655152:0.2
probe_run twist_outside "$OUT/tty22" positive 6
[ "$RC" -eq 0 ] || { echo "twist_outside run failed (exit $RC)"; exit 1; }
[ "$(summary twist_outside state)" = other_moved ] && [ "$(summary twist_outside other_joint)" = 2 ] \
  && [ "$(summary twist_outside twist_limit_counts)" = 6 ] \
  && [ "$(summary twist_outside old_limit_t)" = -1 ] || {
  echo "twist_outside: state $(summary twist_outside state), other joint $(summary twist_outside other_joint), twist limit $(summary twist_outside twist_limit_counts), old_limit_t $(summary twist_outside old_limit_t)"; exit 1;
}
echo "$RUN" | grep -qxF "  upper-arm twist (joint 2): limit 6 counts in this staircase (its still position is outside 10 degrees of zero)" || {
  echo "twist_outside: missing the twist's limit of 6 in the closing block"; exit 1;
}
if echo "$RUN" | grep -q "passed the earlier limit"; then
  echo "twist_outside: an earlier limit passed under the earlier limit itself"; exit 1
fi
grep -q "; breakaway probe positive: ended at t=[0-9.]* s, joint 2 moved at 0\.[0-9]* Nm of bias; no result; .*; upper-arm twist limit 6 counts (still position outside 10 degrees); zero gains: " \
  "$OUT/twist_outside.check" || {
  echo "twist_outside: not joint 2 under the limit of 6 in the verdict"; exit 1;
}
check_twist twist_outside outside
measure twist_outside

# Case 8f: the twist near zero carried 14 counts in one sample during the
# staircase: from its still position straight to beyond 12.5 counts, no
# sample between the limits. The emulator advances its clock 1 ms per poll
# and moves a ramp's servo only in those ticks; this ramp lasts 0.1 ms and
# starts half a tick off the tick grid (emulator time 6.2505 s, about 6.65
# s into the run, level 3 or so), so the first tick past its start is half
# a tick in and completes it: the twist reads 0 counts from the anchor on
# every sample before that tick and 14 on every one after. That one sample
# beyond the earlier limit is beyond the wider one too: other_moved, joint
# 2, and it is recorded as the earlier limit's crossing (old_limit_t the
# staircase's end time, old_limit_level the level in force, steps_held +
# 1). The motion stop's speed, over 50 ms or more, sees at most 0.43 rad/s
# of it (limit 2 rad/s).
start_emu "$OUT/tty23" "$OUT/emu23.log" --ramp 4:6.2505:0.0214757310304:0.0001
probe_run twist_jump "$OUT/tty23" positive 6
[ "$RC" -eq 0 ] || { echo "twist_jump run failed (exit $RC)"; exit 1; }
[ "$(summary twist_jump state)" = other_moved ] && [ "$(summary twist_jump other_joint)" = 2 ] \
  && [ "$(summary twist_jump twist_limit_counts)" = 12 ] || {
  echo "twist_jump: state $(summary twist_jump state), other joint $(summary twist_jump other_joint), twist limit $(summary twist_jump twist_limit_counts)"; exit 1;
}
# The summary: old_limit_t is the staircase's end time (the same value as
# t_end, never -1), old_limit_level the level in force there (steps_held +
# 1, at least 1).
JUMP_T_END=$(summary twist_jump t_end)
JUMP_LEVEL=$(summary twist_jump old_limit_level)
JUMP_HELD=$(summary twist_jump steps_held)
[ "$(summary twist_jump old_limit_t)" = "$JUMP_T_END" ] && [ "$JUMP_T_END" != -1 ] \
  && [ "$JUMP_LEVEL" -eq $((JUMP_HELD + 1)) ] && [ "$JUMP_LEVEL" -ge 1 ] || {
  echo "twist_jump: old_limit_t $(summary twist_jump old_limit_t) old_limit_level $JUMP_LEVEL, t_end $JUMP_T_END steps_held $JUMP_HELD"; exit 1;
}
# The bias in force there, as the app prints it (%.3f).
JUMP_BIAS=$(python3 -c "import sys; print(f'{min(int(sys.argv[1]) * 0.025, 0.6):.3f}')" "$JUMP_LEVEL")
JUMP_BIAS_RE=${JUMP_BIAS//./\\.}
# The other-joint lines for joint 2 at that bias (the closing block's time
# is t_end at %.2f; the live line and the earlier limit's line give the same
# sample's).
JUMP_T2=$(echo "$RUN" | sed -n "s/^elbow breakaway probe, positive direction: ended at t=\([0-9.]*\) s: joint 2 moved at $JUMP_BIAS_RE Nm of bias (no result)\$/\1/p")
[ -n "$JUMP_T2" ] || {
  echo "twist_jump: missing the other-joint closing line for joint 2 at $JUMP_BIAS Nm"; exit 1;
}
echo "$RUN" | grep -qxF "breakaway probe ended (t=$JUMP_T2 s): joint 2 moved at $JUMP_BIAS Nm of bias; the bias is removed; no result" || {
  echo "twist_jump: missing the other-joint line for joint 2 at t=$JUMP_T2 s, $JUMP_BIAS Nm"; exit 1;
}
echo "$RUN" | grep -qxF "$TWIST_NEAR" || {
  echo "twist_jump: missing the twist's limit in the closing block"; exit 1;
}
# The earlier limit's line: passed by the sample that ended the staircase.
echo "$RUN" | grep -qxF "  the upper-arm twist passed the earlier limit of 6 counts at t=$JUMP_T2 s (level $JUMP_LEVEL, $JUMP_BIAS Nm of bias); the same sample was beyond the limit of 12 and ended the staircase" || {
  echo "twist_jump: missing the closing block's line on the earlier limit passed by the ending sample"; exit 1;
}
if echo "$RUN" | grep -q "the staircase went on under the limit"; then
  echo "twist_jump: the closing block says the staircase went on"; exit 1
fi
# The verdict: the end and the earlier limit's crossing at the same time
# (%.4f), at the level in force there.
grep -q "; breakaway probe positive: ended at t=\([0-9.]*\) s, joint 2 moved at $JUMP_BIAS_RE Nm of bias; no result; .*; upper-arm twist limit 12 counts (earlier 6 passed at t=\1 s, level $JUMP_LEVEL, by the sample beyond 12 that ended the staircase); zero gains: " \
  "$OUT/twist_jump.check" || {
  echo "twist_jump: not joint 2 ending the staircase where it passed the earlier limit, in the verdict"; exit 1;
}
check_twist twist_jump jump
measure twist_jump
GOOD="ceiling ceil20 ceil01 ceilcap onset_pos onset_neg reverse other not_still own_stop limiter ties twist_creep twist_beyond twist_outside twist_jump"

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
elif what == "old_limit_row_before":
    # The summary's old_limit_t one sample earlier: the run time (the
    # feedback stamp less row 1's, as the probe's) of the row before the
    # one that ended the staircase.
    fb = [float(r[col["feedback_time"]]) for r in rows]
    assert fb[k_end - 1] < fb[k_end], (fb[k_end - 1], fb[k_end])
    keys = footer[k_probe].split(" ")
    i = next(i for i, tok in enumerate(keys) if tok.startswith("old_limit_t="))
    moved = f"old_limit_t={fb[k_end - 1] - fb[1]:.6f}"
    assert keys[i] != moved, (keys[i], moved)
    keys[i] = moved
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
# refused_for NAME TEXT: NAME.csv is refused by --pd, for the reason TEXT
# (a fixed string in its error's last line).
refused_for() {
  local why
  if why=$(python3 "$CHECK" --pd "$OUT/$1.csv" 2>&1); then
    echo "$1.csv validated with --pd"; exit 1
  fi
  echo "$why" | tail -n 1 | grep -qF -- "$2" || {
    echo "$1: refused for another reason: $(echo "$why" | tail -n 1)"; exit 1;
  }
}
# The compare key: another value, the key before legs, the key given twice;
# each refused for the key itself. A copy with the key REMOVED (and the
# twist's keys and line with it, radians_format) is not refused for that
# alone: the checker reads it as a log from before the key and checks it
# under the radians rules, which admit every decision the counts make (on a
# tie they follow the log), so such a copy of a valid log validates
# (flicker1_radians, ties_radians).
bad_sed bad_compare_radians onset_pos 's/^\(# probe: .*\) compare=counts /\1 compare=radians /'
bad_sed bad_compare_before_legs onset_pos 's/^\(# probe: .*\) legs=1 compare=counts /\1 compare=counts legs=1 /'
bad_sed bad_compare_twice onset_pos 's/^\(# probe: .*\) compare=counts /\1 compare=counts compare=counts /'
refused_for bad_compare_radians "probe compare=radians, not counts"
refused_for bad_compare_before_legs "'other_counts', 'compare', 'legs', 'twist_joint', 'twist_counts', 'twist_range_rad'], expected"
refused_for bad_compare_twice "key compare repeated"
# The upper-arm twist's limit, on case 8c's log (the twist past the earlier
# limit, within its own): a twist key with another value, one removed, one
# repeated, the keys before compare=counts, the keys without it; the first
# summary's twist_limit_counts, old_limit_t (another time, and none) and
# old_limit_level changed; the temperature line removed, out of range,
# short of a value, given twice (one in the header) or before the probe's
# summary. Each refused for its own reason.
bad_sed bad_twist_counts twist_creep 's/^\(# probe: .*\) twist_counts=12 /\1 twist_counts=13 /'
bad_sed bad_twist_joint twist_creep 's/^\(# probe: .*\) twist_joint=2 /\1 twist_joint=1 /'
bad_sed bad_twist_range twist_creep 's/^\(# probe: .*\) twist_range_rad=0\.174533$/\1 twist_range_rad=0.2/'
bad_sed bad_twist_key_removed twist_creep 's/^\(# probe: .*\) twist_counts=12 /\1 /'
bad_sed bad_twist_repeated twist_creep 's/^\(# probe: .*\) twist_counts=12 /\1 twist_counts=12 twist_counts=12 /'
bad_sed bad_twist_before_compare twist_creep 's/^\(# probe: .*\) compare=counts \(twist_.*\)$/\1 \2 compare=counts/'
bad_sed bad_twist_no_compare twist_creep 's/^\(# probe: .*\) compare=counts /\1 /'
bad_sed bad_twist_limit twist_creep 's/^\(# probe_summary: .*\) twist_limit_counts=12 /\1 twist_limit_counts=6 /'
bad_sed bad_old_limit_t twist_creep 's/^\(# probe_summary: .*\) old_limit_t=[0-9.]* /\1 old_limit_t=5.000000 /'
bad_sed bad_old_limit_none twist_creep 's/^\(# probe_summary: .*\) old_limit_t=[0-9.]* /\1 old_limit_t=-1 /'
bad_sed bad_old_limit_level twist_creep 's/^\(# probe_summary: .*\) old_limit_level=[0-9]*$/\1 old_limit_level=99/'
bad_sed bad_temperature_removed twist_creep '/^# servo_temperature_c: /d'
bad_sed bad_temperature_hot twist_creep 's/^\(# servo_temperature_c: start=\)[0-9]*,/\1101,/'
bad_sed bad_temperature_seven twist_creep 's/^\(# servo_temperature_c: .* end=\)[0-9]*,/\1/'
bad_sed bad_temperature_twice twist_creep "/^# probe: /a $TEMPERATURE"
bad_sed bad_temperature_place twist_creep -e '/^# servo_temperature_c: /d' \
  -e "/^# probe_summary: /i $TEMPERATURE"
refused_for bad_twist_counts "probe twist_counts=13, the constant is 12"
refused_for bad_twist_joint "probe twist_joint=1, the constant is 2"
refused_for bad_twist_range "probe twist_range_rad=0.2, the constant is 0.174533 (10 degrees)"
refused_for bad_twist_key_removed "'compare', 'twist_joint', 'twist_range_rad'], expected"
refused_for bad_twist_repeated "key twist_counts repeated"
refused_for bad_twist_before_compare "'legs', 'twist_joint', 'twist_counts', 'twist_range_rad', 'compare'], expected"
refused_for bad_twist_no_compare "probe twist keys in a '# probe:' line without compare=counts"
refused_for bad_twist_limit "probe_summary twist_limit_counts=6, the rows give 12"
refused_for bad_old_limit_t "probe_summary old_limit_t=5.0, the rows give "
refused_for bad_old_limit_none "probe_summary old_limit_t=-1.0, the rows give "
refused_for bad_old_limit_level "probe_summary old_limit_level=99, the rows give "
# Case 8f's log (the twist beyond both limits in one sample): the summary
# without the crossing (old_limit_t=-1 old_limit_level=0, what the probe
# wrote before it recorded a crossing on the row that ends the staircase),
# with old_limit_t one sample earlier (the run time of the row before the
# end), and with old_limit_level one lower. Each refused: the rows put the
# crossing on the end's own row (the time the refusal gives is t_end), at
# the level in force there.
bad_sed bad_jump_old_limit_none twist_jump 's/^\(# probe_summary: .*\) old_limit_t=[0-9.]* old_limit_level=[0-9]*$/\1 old_limit_t=-1 old_limit_level=0/'
bad bad_jump_old_limit_earlier twist_jump old_limit_row_before
bad_sed bad_jump_old_limit_level twist_jump "s/^\(# probe_summary: .*\) old_limit_level=$JUMP_LEVEL\$/\1 old_limit_level=$((JUMP_LEVEL - 1))/"
# jump_refused NAME TEXT: refused_for NAME TEXT, the time the rows give
# being the staircase's end (t_end, within the summary's rounding).
jump_refused() {
  local why given
  if why=$(python3 "$CHECK" --pd "$OUT/$1.csv" 2>&1); then
    echo "$1.csv validated with --pd"; exit 1
  fi
  why=$(echo "$why" | tail -n 1)
  echo "$why" | grep -qF -- "$2" || {
    echo "$1: refused for another reason: $why"; exit 1;
  }
  given=${why##*, the rows give }
  python3 -c 'import sys; a, b = map(float, sys.argv[1:]); assert abs(a - b) <= 2e-6, (a, b)' \
    "$given" "$JUMP_T_END" || {
    echo "$1: the rows give old_limit_t $given, not the staircase's end $JUMP_T_END"; exit 1;
  }
}
jump_refused bad_jump_old_limit_none "probe_summary old_limit_t=-1.0, the rows give "
jump_refused bad_jump_old_limit_earlier "probe_summary old_limit_t=$(python3 -c 'import sys; print(float(sys.argv[1]))' "$(summary bad_jump_old_limit_earlier old_limit_t)"), the rows give "
refused_for bad_jump_old_limit_level "probe_summary old_limit_level=$((JUMP_LEVEL - 1)), the rows give $JUMP_LEVEL"
refused_for bad_temperature_removed "0 '# servo_temperature_c:' lines in a log with the twist keys, one expected"
refused_for bad_temperature_hot "servo_temperature_c start=101,35,35,35,35,35,35,35: 8 whole numbers from 0 to 100 expected"
refused_for bad_temperature_seven "servo_temperature_c end=35,35,35,35,35,35,35: 8 whole numbers from 0 to 100 expected"
refused_for bad_temperature_twice "2 '# servo_temperature_c:' lines in a log with the twist keys, one expected"
refused_for bad_temperature_place "the '# servo_temperature_c:' line (a log with the twist keys) does not come right before the '# motion_stop_summary:' line"
# The earlier format (the rules from before the twist's limit: other_counts
# for every joint): a clean run's log stripped of the twist's keys and line
# validates under them with its own verdict but for the twist's words (case
# 1's; case 8e's, whose limit of 6 is the earlier one; and case 8f's, whose
# jump the earlier limit ends on the same row); case 8c's,
# whose twist went past the earlier limit while the staircase went on, is
# refused there (the earlier rules end the staircase on that row). A
# stripped copy that keeps the temperature line, or the summary's twist
# keys, is refused for it.
for log in ceiling twist_outside twist_jump; do
  earlier_format "$OUT/$log.csv" "$OUT/${log}_earlier.csv"
  python3 "$CHECK" --pd "$OUT/${log}_earlier.csv" >"$OUT/${log}_earlier.check"
  cat "$OUT/${log}_earlier.check"
  diff <(sed 's/; upper-arm twist limit [^;]*; zero gains: /; zero gains: /' "$OUT/$log.check") \
    "$OUT/${log}_earlier.check" || {
    echo "${log}_earlier: another verdict than its own under the earlier rules"; exit 1;
  }
done
earlier_format "$OUT/twist_creep.csv" "$OUT/bad_twist_creep_earlier.csv"
BAD="$BAD bad_twist_creep_earlier"
refused_for bad_twist_creep_earlier "the probe's rules give other_moved at level 0, the log says ramping at level"
bad_sed bad_temperature_earlier ceiling_earlier "/^# motion_stop_summary: /i $TEMPERATURE"
refused_for bad_temperature_earlier "a '# servo_temperature_c:' line in a log without the twist keys"
bad_sed bad_summary_twist_earlier ceiling -e 's/ twist_joint=2 twist_counts=12 twist_range_rad=0\.174533$//' \
  -e '/^# servo_temperature_c: /d'
refused_for bad_summary_twist_earlier "'q_release', 'twist_limit_counts', 'old_limit_t', 'old_limit_level'], expected"
# A one-count flicker in the still window puts the elbow's still position on
# a half count, and the onset's comparison exactly on its limit on the
# first row the elbow stands 3 counts out. In counts the checker decides it
# (the tie included), as the probe does: the copy's verdict is the onset
# log's own, word for word. With the compare key removed the same copy is
# checked under the radians rules, which cannot decide that comparison from
# the print: it validates there with the log's choice followed.
tamper "$OUT/onset_pos.csv" "$OUT/flicker1.csv" flicker1
python3 "$CHECK" --pd "$OUT/flicker1.csv" >"$OUT/flicker1.check"
cat "$OUT/flicker1.check"
cmp -s "$OUT/onset_pos.check" "$OUT/flicker1.check" || {
  echo "flicker1: not the onset log's verdict in counts"
  diff "$OUT/onset_pos.check" "$OUT/flicker1.check"; exit 1;
}
radians_format "$OUT/flicker1.csv" "$OUT/flicker1_radians.csv"
python3 "$CHECK" --pd "$OUT/flicker1_radians.csv" >"$OUT/flicker1_radians.check"
cat "$OUT/flicker1_radians.check"
grep -q "probe recomputed on [0-9]* rows ([1-9][0-9]* with a comparison the print cannot decide)" \
  "$OUT/flicker1_radians.check" || {
  echo "the half-count still position left no undecided comparison under the radians rules"; exit 1;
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
# Case 8b's ties taken the other way, as synthetic copies of its log (the
# rows' probe columns, the bias with the request and the next row's applied
# record, and the probe's summary rewritten to what the rules give then;
# the positions unchanged):
#  onset_late: the elbow's tie on its first row at 2.5 counts read as short
#    of the threshold, so the onset's sustain starts on the next row and
#    the onset is confirmed on the first row 5 ms after that one;
#  other_moved: the forearm twist's tie at 6.5 counts read as beyond the
#    limit: the probe ends there as other_moved, no bias after it.
# With compare=counts both are refused (the ties decided as the probe
# decides them); with the key removed both validate under the radians
# rules, which cannot decide either tie from the print.
synth_tie() {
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
n = len(rows)
count = 2 * math.pi / 4096
state = [int(r[col["probe_state"]]) for r in rows]
level = [int(r[col["probe_level"]]) for r in rows]
fb = [float(r[col["feedback_time"]]) for r in rows]
# the run time as the checker takes it (row 1's stamp the origin)
tm = [0.0] + [fb[k] - fb[1] for k in range(1, n)]
k_engage, k_ramp = state.index(1), state.index(2)
k_end = next(k for k in range(n) if state[k] > 2)
assert state[k_end] == 3, state[k_end]  # the run's onset
k_ps = next(k for k, ln in enumerate(footer)
            if ln.startswith("# probe_summary:"))
ps = footer[k_ps].split(" ")
assert "sign=+1" in ps, footer[k_ps]
q_still3 = float(next(t for t in ps if t.startswith("q_still=")).split(
    "=")[1].split(",")[3])


def counts(j):
    """Joint j's whole counts from the engaging row (the probe's anchor)."""
    a = float(rows[k_engage][col[f"q{j}"]])
    return [round((float(r[col[f"q{j}"]]) - a) / count) for r in rows]


def set_bias(k, value):
    """Row k's bias, kept consistent around it: its request the gravity
    term plus the bias, and the next row's applied record (that request at
    the vendor scale, 0.810455 on joint 3; its goal count the wire's, 1.783
    Nm/A, 2.69 mA)."""
    r = rows[k]
    r[col["probe_bias"]] = f"{value:.6f}"
    request = float(r[col["probe_gravity"]]) + value
    r[col["tau_request3"]] = f"{request:.4f}"
    if k + 1 < n:
        p = rows[k + 1]
        assert p[col["applied_seq"]] == r[col["submitted_seq"]], k
        applied = 0.810455 * request
        p[col["tau_applied3"]] = f"{applied:.4f}"
        p[col["goal_cnt3"]] = str(round(applied / 1.783 / 0.00269))


def peak_after(k):
    """The elbow's largest displacement from its still position along the
    (positive) bias over the rows after row k, the probe's end."""
    after = [float(r[col["q3"]]) - q_still3 for r in rows[k + 1:]]
    return max(after, key=abs) if after else 0.0


if what == "onset_late":
    n3 = counts(3)
    k3 = n3.index(3)
    assert k_ramp < k3 < k_end and set(state[k3:k_end]) == {2}, (k3, k_end)
    # the sustain from the row after k3: the first row 5 ms after it
    k_on = next(k for k in range(k3 + 2, n)
                if tm[k] - tm[k3 + 1] - 0.005 >= 0.0)
    assert k_on >= k_end, (k_on, k_end)
    for k in range(k_end, k_on):
        # still ramping, at the level of the row's time
        level[k] = 1 + math.floor((tm[k] - tm[k_ramp]) / 0.5 + 1e-9)
        rows[k][col["probe_state"]] = "2"
        rows[k][col["probe_level"]] = str(level[k])
    for k in range(k_end + 1, k_on + 1):
        set_bias(k, 0.025 * level[k - 1])
    onset_level = level[k3]  # the level in force on the row after k3
    edits = {"t_end": f"{tm[k_on]:.6f}", "t_onset": f"{tm[k3 + 1]:.6f}",
             "steps_held": str(onset_level - 1),
             "undetected_nm": f"{0.025 * (onset_level - 1):.6f}",
             "detected_nm": f"{0.025 * onset_level:.6f}",
             "peak_after_rad": f"{peak_after(k_on):.6f}"}
    what_done = (f"onset begun on row {k3 + 1} instead of {k3}, confirmed "
                 f"on row {k_on} instead of {k_end}")
elif what == "other_moved":
    n4 = counts(4)
    k4 = n4.index(7)
    assert k_ramp < k4 < k_end and set(state[k4:k_end]) == {2}, (k4, k_end)
    steps = level[k4 - 1] - 1
    for k in range(k4, n):
        rows[k][col["probe_state"]] = "7"
        rows[k][col["probe_level"]] = "0"
    for k in range(k4 + 1, k_end + 1):
        set_bias(k, 0.0)
    edits = {"state": "other_moved", "t_end": f"{tm[k4]:.6f}",
             "steps_held": str(steps),
             "undetected_nm": f"{0.025 * steps:.6f}",
             "detected_nm": "0.000000", "t_onset": "-1", "other_joint": "4",
             "peak_after_rad": f"{peak_after(k4):.6f}"}
    what_done = f"other_moved (joint 4) on row {k4} instead of onset on row {k_end}"
else:
    raise SystemExit(f"unknown copy {what}")
seen = set()
for i, tok in enumerate(ps):
    key = tok.split("=")[0]
    if "=" in tok and key in edits:
        ps[i] = f"{key}={edits[key]}"
        seen.add(key)
assert seen == set(edits), sorted(set(edits) - seen)
footer[k_ps] = " ".join(ps)
out = lines[:head + 1] + [",".join(r) for r in rows] + footer
open(dst, "w").write("\n".join(out) + "\n")
print(f"{dst.rsplit('/', 1)[-1]}: {what_done}")
EOF
}
synth_tie "$OUT/ties.csv" "$OUT/bad_ties_onset_late.csv" onset_late
synth_tie "$OUT/ties.csv" "$OUT/bad_ties_other_moved.csv" other_moved
BAD="$BAD bad_ties_onset_late bad_ties_other_moved"
for copy in onset_late other_moved; do
  radians_format "$OUT/bad_ties_$copy.csv" "$OUT/ties_${copy}_radians.csv"
  python3 "$CHECK" --pd "$OUT/ties_${copy}_radians.csv" >"$OUT/ties_${copy}_radians.check" || {
    echo "ties_${copy}_radians: refused under the radians rules"; exit 1;
  }
  cat "$OUT/ties_${copy}_radians.check"
  grep -q "; probe recomputed on [0-9]* rows ([1-9][0-9]* with a comparison the print cannot decide); " \
    "$OUT/ties_${copy}_radians.check" || {
    echo "ties_${copy}_radians: no undecided comparison under the radians rules"; exit 1;
  }
done
grep -q "; breakaway probe positive: ended at t=[0-9.]* s, joint 4 moved at 0\.[0-9]* Nm of bias; no result;" \
  "$OUT/ties_other_moved_radians.check" || {
  echo "ties_other_moved_radians: not the other-joint verdict"; exit 1;
}
# In counts: the elbow's onset begins on the tie's own row (the log's late
# start is refused on the row the onset is confirmed, or, when that row is
# the same, on the summary's onset time), and the forearm twist's tie does
# not end the probe.
if WHY=$(python3 "$CHECK" --pd "$OUT/bad_ties_onset_late.csv" 2>&1); then
  echo "bad_ties_onset_late.csv validated with --pd"; exit 1
fi
echo "$WHY" | tail -n 1 | grep -Eq "the probe's rules give onset at level 0, the log says ramping at level [0-9]+|probe_summary t_onset=" || {
  echo "bad_ties_onset_late: refused for another reason: $(echo "$WHY" | tail -n 1)"; exit 1;
}
refused_for bad_ties_other_moved "the log says other_moved at level 0"
for b in $BAD; do
  for good in $GOOD flicker1 flicker1_radians ties_radians \
      ties_onset_late_radians ties_other_moved_radians inconclusive_up \
      inconclusive_down gap_stop held_row ceiling_earlier \
      twist_outside_earlier twist_jump_earlier; do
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
refuse "--breakaway requires a value (positive, negative, positive-negative or negative-positive)" \
  "$PD" --joint elbow --loop reply --breakaway
refuse "--breakaway requires a value (positive, negative, positive-negative or negative-positive)" \
  "$PD" --joint elbow --breakaway --loop reply
refuse "--breakaway must be positive, negative, positive-negative or negative-positive, not up" \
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
echo "one-direction cases done in $(( $(date +%s) - START )) s"

# Cases 12 to 20: both directions in one launch (--breakaway
# positive-negative|negative-positive, gravity/breakaway_sequence.hpp), each
# on a fresh emulator, at the 0.1 Nm ceiling (four levels, 2 s per
# staircase). On a still arm the first staircase begins about 5.45 s into
# the run and ends about 7.45 s, the second (its own 2 s still window)
# about 9.45 s and 11.45 s.
TWO_START=$(date +%s)
CEIL=0.100
CEIL_G=0.1
REQ_G=0.1

# probe_run2 NAME LINK FIRST END [x7_pd options]: one two-direction run
# (--breakaway FIRST-SECOND), with probe_run's checks for two legs. END is
# the second ENTER's delay after the first (s), or "none". RUN and RC are
# its result.
probe_run2() {
  local name="$1" link="$2" first="$3" end="$4"
  shift 4
  local second=negative sign=+1
  [ "$first" = negative ] && { second=positive; sign=-1; }
  set +e
  if [ "$end" = none ]; then
    RUN=$( (sleep 4; echo) | "$PD" --config "$CONFIG" --port "$link" \
      --loop reply --joint elbow --breakaway "$first-$second" \
      --log "$OUT/$name.csv" "$@" 2>&1)
  else
    RUN=$( (sleep 4; echo; sleep "$end"; echo) | "$PD" --config "$CONFIG" \
      --port "$link" --loop reply --joint elbow \
      --breakaway "$first-$second" --log "$OUT/$name.csv" "$@" 2>&1)
  fi
  RC=$?
  set -e
  echo "$RUN"
  echo "$RUN" | grep -q "^elbow BREAKAWAY PROBE on the reply-paced loop, $first then $second direction (outer deadline [0-9]* s).$" || {
    echo "$name: missing the two-direction headline"; exit 1;
  }
  echo "$RUN" | grep -q "^From your first ENTER on, the elbow (joint 3, servo ID 5) keeps floating like every other joint; once the whole arm has been still for 2 s, a bias torque is added to the elbow in the $first direction of joint 3, in steps of 0.025 Nm every 0.5 s up to $CEIL Nm, and removed when a sustained displacement of the elbow is detected (3 encoder counts for 5 ms).$" || {
    echo "$name: missing the first staircase's instructions"; exit 1;
  }
  echo "$RUN" | grep -A 1 "^From your first ENTER on, the elbow" | sed -n 2p | grep -q "^Then, once the whole arm has been still for 2 s again and its posture is unchanged (shoulder tilt, upper-arm twist, elbow, forearm twist and wrist bend within 3 degrees, the elbow's gravity term within 0.05 Nm), the same staircase in the $second direction.$" || {
    echo "$name: the second staircase's instructions do not follow the first's"; exit 1;
  }
  echo "$RUN" | grep -q "^The run ends by itself, arm limp, if the elbow moves more than 5 degrees or any other arm joint more than 30 degrees from where it is at your first ENTER, or any arm joint faster than 2 rad/s.$" || {
    echo "$name: missing the motion stop's sentence with the elbow's limit"
    exit 1;
  }
  if echo "$RUN" | grep -q "PD DEMONSTRATION\|PD level\|held where it is"; then
    echo "$name: a probe run described a PD"; exit 1
  fi
  # No one-direction line in a two-direction run: every probe line names
  # its leg.
  if echo "$RUN" | grep -q "^breakaway probe \((\|not\|ended\)"; then
    echo "$name: a probe line without its leg"; exit 1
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
  echo "$RUN" | grep -q "^  limiter on joint 3: command clamped on 0 rows, soft-limit gate on 0 rows$" || {
    echo "$name: missing the limiter counts"; exit 1;
  }
  echo "$RUN" | grep -q "^RUN OVER: the verified shutdown completed; torque is off and the arm is limp$" || {
    echo "$name: missing the verified shutdown"; exit 1;
  }
  no_let_go "$RUN"
  python3 "$CHECK" --pd "$OUT/$name.csv" >"$OUT/$name.check"
  cat "$OUT/$name.check"
  grep -q "^elbow breakaway-probe log ok: .*, elbow breakaway probe verified (anchor at release, engaged at t=[0-9.]* s; breakaway probe $first then $second: leg 1 .*; leg 2 .*; ceiling $CEIL Nm (4 levels); probe recomputed in encoder counts on [0-9]* rows ([0-9]* with a time or posture-gate comparison the print cannot decide); upper-arm twist limit: leg 1 [^;]*, leg 2 [^;]*; zero gains: pd_tau 0 on every row; limiter on joint 3: 0 clamped rows, 0 gated rows; .*); NEVER acceptance evidence$" \
    "$OUT/$name.check"
  grep -q '^# run_mode: elbow-breakaway$' "$OUT/$name.csv"
  grep -A 2 '^# pd: ' "$OUT/$name.csv" | sed -n 3p | grep -q "^# probe: joint=3 sign=$sign step_nm=0.025 step_s=0.5 ceiling_nm=$CEIL_G ceiling_requested_nm=$REQ_G still_window_s=2 still_counts=2 still_deadline_s=8 onset_counts=3 onset_sustain_s=0.005 other_counts=6 legs=2 match_posture_rad=0.052360 match_gravity_nm=0.05 match_joints=1-5 compare=counts twist_joint=2 twist_counts=12 twist_range_rad=0.174533\$" || {
    echo "$name: the two-direction probe line does not follow the motion stop's"; exit 1;
  }
  grep -q '^t,.*,probe_gravity,probe_bias,probe_level,probe_state,probe_leg$' \
    "$OUT/$name.csv"
  # The last five lines: the PD's summary, the first leg's, the second's
  # (the other direction, with the excursion and the gate's finding; each
  # leg's ending with its twist limit), the servos' temperatures, the
  # motion stop's.
  local sign2=-1
  [ "$sign" = -1 ] && sign2=+1
  tail -n 5 "$OUT/$name.csv" | sed -n 1p | grep -q "^# pd_summary: clamped_updates=0 move_started=0 move_t0=-1 engaged=1 engage_t=[0-9.]* "
  tail -n 5 "$OUT/$name.csv" | sed -n 2p | grep -q "^# probe_summary: state=[a-z_]* sign=$sign t_start=[0-9.]* .* q_release=[-0-9.]*\(,[-0-9.]*\)\{6\} twist_limit_counts=\(0\|6\|12\) old_limit_t=[-0-9.]* old_limit_level=[0-9]*\$"
  tail -n 5 "$OUT/$name.csv" | sed -n 3p | grep -q "^# probe_summary2: state=[a-z_]* sign=$sign2 t_start=[-0-9.]* t_ramp=[-0-9.]* t_end=[-0-9.]* steps_held=[0-9]* undetected_nm=[0-9.]* detected_nm=[0-9.]* t_onset=[-0-9.]* pending=\(-1\|0\|1\) t_pending=[-0-9.]* other_joint=-\?[0-9] peak_after_rad=[-0-9.]* gravity_at_ramp_nm=[-0-9.]* q_still=[-0-9.]*\(,[-0-9.]*\)\{6\} q_release=[-0-9.]*\(,[-0-9.]*\)\{6\} excursion_rad=\(nan\|[-0-9.]*\) gate_joint=-\?[0-9] gate_diff=[-0-9.]* twist_limit_counts=\(0\|6\|12\) old_limit_t=[-0-9.]* old_limit_level=[0-9]*\$"
  tail -n 5 "$OUT/$name.csv" | sed -n 4p | grep -q "^$TEMPERATURE\$" || {
    echo "$name: the temperature line is not the emulator's, right before the motion stop's summary"
    tail -n 5 "$OUT/$name.csv" | sed -n 4p; exit 1;
  }
  tail -n 1 "$OUT/$name.csv" | grep -q '^# motion_stop_summary: '
  refused_by_float_modes "$OUT/$name.csv"
  check_legs "$name"
}

# summary2 NAME KEY: a value of the log's "# probe_summary2:" line.
summary2() {
  sed -n 's/^# probe_summary2: //p' "$OUT/$1.csv" | tr ' ' '\n' \
    | sed -n "s/^$2=//p"
}

# check_legs NAME: what the rows show leg by leg (asserted, and printed):
# probe_leg 0 before the engaging row, 1 from it through the row that
# ended the first leg, 2 from the row after it when the second leg
# started; the bias in the first leg's direction only up to that end, none
# from the row after it through the row that began the second staircase,
# the other direction only in the second staircase, none after it.
check_legs() {
  python3 - "$OUT/$1.csv" <<'EOF'
import csv
import sys
lines = open(sys.argv[1]).read().splitlines()
rows = list(csv.DictReader(ln for ln in lines if not ln.startswith("#")))
s1, s2 = (dict(tok.split("=", 1) for tok in next(
    ln for ln in lines if ln.startswith(tag)).split(":", 1)[1].split())
    for tag in ("# probe_summary:", "# probe_summary2:"))
sign = int(s1["sign"])
n = len(rows)
leg = [int(r["probe_leg"]) for r in rows]
state = [int(r["probe_state"]) for r in rows]
bias = [float(r["probe_bias"]) for r in rows]
k_engage = state.index(1)
assert set(leg[:k_engage]) <= {0} and leg[k_engage] == 1, leg[:k_engage + 1]
k_end1 = next((k for k in range(n) if leg[k] == 1 and state[k] > 2), None)
if s2["state"] == "idle":
    assert set(leg[k_engage:]) == {1}, sorted(set(leg[k_engage:]))
    k_ramp2 = k_end2 = None
    between = range((k_end1 if k_end1 is not None else n - 1) + 1, n)
else:
    assert set(leg[k_engage:k_end1 + 1]) == {1}, "leg 1's rows"
    assert set(leg[k_end1 + 1:]) == {2}, "leg 2 from the row after leg 1's end"
    k_ramp2 = next((k for k in range(n) if leg[k] == 2 and state[k] == 2),
                   None)
    k_end2 = next((k for k in range(n) if leg[k] == 2 and state[k] > 2),
                  None)
    between = range(k_end1 + 1, (k_ramp2 if k_ramp2 is not None else n - 1) + 1)
first = [k for k in range(0, (k_end1 if k_end1 is not None else n - 1) + 1)
         if bias[k] != 0.0]
assert all(sign * bias[k] > 0.0 for k in first), "leg 1's bias direction"
assert not [k for k in between if bias[k] != 0.0], "a bias between the legs"
second = []
if k_ramp2 is not None:
    stop = k_end2 if k_end2 is not None else n - 1
    second = [k for k in range(k_ramp2 + 1, stop + 1) if bias[k] != 0.0]
    assert second and all(-sign * bias[k] > 0.0 for k in second), (
        "leg 2's bias direction")
    if k_end2 is not None:
        assert not [k for k in range(k_end2 + 1, n) if bias[k] != 0.0], (
            "a bias after leg 2's end")
print(f"{sys.argv[1].rsplit('/', 1)[-1]}: probe_leg 0 on rows 0..{k_engage - 1}"
      f", 1 from row {k_engage}" + (f", 2 from row {k_end1 + 1}"
                                    if s2["state"] != "idle" else "")
      + f"; {len(first)} rows biased {sign:+d}, none on the {len(between)} "
      f"rows between the legs, {len(second)} rows biased {-sign:+d}; leg 1 "
      f"{s1['state']}, leg 2 {s2['state']}")
EOF
}

# Case 12: both legs to their ceiling, positive first. The default window
# for two staircases at 0.1 Nm is the 40 s minimum (outer deadline 50 s);
# the operator ends the run 9.5 s after the marker.
start_emu "$OUT/tty12" "$OUT/emu12.log"
probe_run2 legs_ceil_pn "$OUT/tty12" positive 9.5 --breakaway-ceiling 0.1
[ "$RC" -eq 0 ] || { echo "legs_ceil_pn failed (exit $RC)"; exit 1; }
echo "$RUN" | grep -q "^elbow BREAKAWAY PROBE on the reply-paced loop, positive then negative direction (outer deadline 50 s).$" || {
  echo "legs_ceil_pn: the default outer deadline is not 50 s"; exit 1;
}
echo "$RUN" | grep -q "^Without a second ENTER the run ends 40.0 s after the first; " || {
  echo "legs_ceil_pn: the default window is not 40 s"; exit 1;
}
for words in \
  "^breakaway probe 1/2 (t=[0-9.]* s): the arm has been still for 2 s; a bias on the elbow starts in the positive direction of joint 3, 0.025 Nm every 0.5 s, up to 0.100 Nm$" \
  "^breakaway probe 1/2 (t=[0-9.]* s): no sustained displacement detected through 0.100 Nm of bias, the ceiling; the bias is removed and the elbow floats; the second direction follows once the arm has been still for 2 s again$" \
  "^breakaway probe 2/2 (t=[0-9.]* s): the arm has been still for 2 s; a bias on the elbow starts in the negative direction of joint 3, 0.025 Nm every 0.5 s, up to 0.100 Nm$" \
  "^breakaway probe 2/2 (t=[0-9.]* s): no sustained displacement detected through 0.100 Nm of bias, the ceiling; the bias is removed and the elbow floats$" \
  "^elbow breakaway probe 1/2, positive direction: no sustained displacement detected through 0.100 Nm, the ceiling (each level held 0.5 s; detection: 3 counts for 5 ms): not a lower bound on the friction$" \
  "^elbow breakaway probe 2/2, negative direction: no sustained displacement detected through 0.100 Nm, the ceiling (each level held 0.5 s; detection: 3 counts for 5 ms): not a lower bound on the friction$" \
  "^  second direction started at t=[0-9.]* s (the first direction's end); its still position of the elbow +0.00 degrees from the first direction's$"; do
  echo "$RUN" | grep -q "$words" || { echo "legs_ceil_pn: missing: $words"; exit 1; }
done
grep -q "; breakaway probe positive then negative: leg 1 none detected through 0.100 Nm, the ceiling (not a lower bound); leg 2 none detected through 0.100 Nm, the ceiling (not a lower bound); leg 2's still position +0.00 degrees from leg 1's; ceiling 0.100 Nm (4 levels);" \
  "$OUT/legs_ceil_pn.check"
# Each leg decides the twist's limit from its own still position (both at
# zero here: 12 counts), each staircase's part of the closing block says
# so, and the verdict names both.
[ "$(echo "$RUN" | grep -cxF "$TWIST_NEAR")" = 2 ] || {
  echo "legs_ceil_pn: the twist's limit is not in both legs' closing parts"; exit 1;
}
grep -q "; upper-arm twist limit: leg 1 12 counts (earlier 6 not passed), leg 2 12 counts (earlier 6 not passed); zero gains: " \
  "$OUT/legs_ceil_pn.check" || {
  echo "legs_ceil_pn: not both legs' twist limits in the verdict"; exit 1;
}
[ "$(summary legs_ceil_pn state)" = ceiling ] && [ "$(summary2 legs_ceil_pn state)" = ceiling ] \
  && [ "$(summary2 legs_ceil_pn steps_held)" = 4 ] \
  && [ "$(summary2 legs_ceil_pn excursion_rad)" = 0.000000 ] \
  && [ "$(summary2 legs_ceil_pn gate_joint)" = -1 ] \
  && [ "$(summary legs_ceil_pn twist_limit_counts)" = 12 ] \
  && [ "$(summary2 legs_ceil_pn twist_limit_counts)" = 12 ] || {
  echo "legs_ceil_pn: summaries $(tail -n 4 "$OUT/legs_ceil_pn.csv" | head -n 2)"; exit 1;
}
# The second leg settles afresh: its staircase 2 s after the first leg's
# end (still arm), its ceiling 4 steps later.
python3 - "$OUT/legs_ceil_pn.csv" <<'EOF'
import sys
lines = open(sys.argv[1]).read().splitlines()
s1, s2 = (dict(tok.split("=", 1) for tok in next(
    ln for ln in lines if ln.startswith(tag)).split(":", 1)[1].split())
    for tag in ("# probe_summary:", "# probe_summary2:"))
assert s2["t_start"] == s1["t_end"], (s1["t_end"], s2["t_start"])
t_end1, t_ramp2, t_end2 = (float(s1["t_end"]), float(s2["t_ramp"]),
                           float(s2["t_end"]))
assert 2.0 - 1e-6 <= t_ramp2 - t_end1 <= 2.0 + 0.012, (t_end1, t_ramp2)
assert 2.0 - 1e-6 <= t_end2 - t_ramp2 <= 2.0 + 0.012, (t_ramp2, t_end2)
print(f"legs_ceil_pn: the second staircase {t_ramp2 - t_end1:.4f} s after "
      f"the first leg's end, its ceiling {t_end2 - t_ramp2:.4f} s later")
EOF

# Case 13: both legs to their ceiling, negative first.
start_emu "$OUT/tty13" "$OUT/emu13.log"
probe_run2 legs_ceil_np "$OUT/tty13" negative 9.5 --breakaway-ceiling 0.1
[ "$RC" -eq 0 ] || { echo "legs_ceil_np failed (exit $RC)"; exit 1; }
echo "$RUN" | grep -q "^breakaway probe 2/2 (t=[0-9.]* s): the arm has been still for 2 s; a bias on the elbow starts in the positive direction of joint 3, 0.025 Nm every 0.5 s, up to 0.100 Nm$" || {
  echo "legs_ceil_np: missing the positive second staircase"; exit 1;
}
grep -q "; breakaway probe negative then positive: leg 1 none detected through 0.100 Nm, the ceiling (not a lower bound); leg 2 none detected through 0.100 Nm, the ceiling (not a lower bound);" \
  "$OUT/legs_ceil_np.check"

# Case 14: a detection in both legs. The elbow (id 5) carried 13 counts
# along the first leg's bias in the middle of its staircase (emulator time
# 6.1 s, about 6.45 s into the run), where it comes to rest; the second
# leg's still window begins when it does, its staircase 2 s later, and the
# elbow is carried back 13 counts in the middle of that one (9.1 s, about
# 9.6 s into the run). Each detection lands about 1 s into a 2 s
# staircase, so a level between 1 and 4 (0.025 to 0.100 Nm) is asserted.
start_emu "$OUT/tty14" "$OUT/emu14.log" --ramp 5:6.1:0.02:0.2 \
  --ramp 5:9.1:-0.02:0.2
probe_run2 legs_onset "$OUT/tty14" positive 10 --breakaway-ceiling 0.1
[ "$RC" -eq 0 ] || { echo "legs_onset failed (exit $RC)"; exit 1; }
echo "$RUN" | grep -q "^breakaway probe 1/2 (t=[0-9.]* s): a sustained displacement of the elbow was detected at 0\.[0-9]* Nm of bias (none detected through 0\.[0-9]* Nm); the bias is removed and the elbow floats; the second direction follows once the arm has been still for 2 s again$" || {
  echo "legs_onset: missing the first detection's line"; exit 1;
}
echo "$RUN" | grep -q "^breakaway probe 2/2 (t=[0-9.]* s): a sustained displacement of the elbow was detected at 0\.[0-9]* Nm of bias (none detected through 0\.[0-9]* Nm); the bias is removed and the elbow floats$" || {
  echo "legs_onset: missing the second detection's line"; exit 1;
}
for leg in "1/2, positive" "2/2, negative"; do
  echo "$RUN" | grep -A 1 "^elbow breakaway probe $leg direction: sustained displacement first detected at 0\.[0-9]* Nm of commanded bias; none detected through 0\.[0-9]* Nm (each level held 0.5 s; detection: 3 counts from the still position for 5 ms)$" \
    | sed -n 2p | grep -q "^  this is the first bias at which motion was DETECTED, not the breakaway torque: a joint sliding slowly can go undetected for a level or more$" || {
    echo "legs_onset: leg $leg: missing the detection's closing line or its caveat"; exit 1;
  }
done
echo "$RUN" | grep -q "^  second direction started at t=[0-9.]* s (the first direction's end); its still position of the elbow +1\.[0-9][0-9] degrees from the first direction's$" || {
  echo "legs_onset: missing the second direction's excursion line"; exit 1;
}
grep -q "; breakaway probe positive then negative: leg 1 sustained displacement first detected at 0\.[0-9]* Nm (none through 0\.[0-9]* Nm); staircase from t=.*; leg 2 sustained displacement first detected at 0\.[0-9]* Nm (none through 0\.[0-9]* Nm); staircase from t=.*; leg 2's still position +1\.[0-9][0-9] degrees from leg 1's;" \
  "$OUT/legs_onset.check"
python3 - "$OUT/legs_onset.csv" <<'EOF'
import sys
lines = open(sys.argv[1]).read().splitlines()
s1, s2 = (dict(tok.split("=", 1) for tok in next(
    ln for ln in lines if ln.startswith(tag)).split(":", 1)[1].split())
    for tag in ("# probe_summary:", "# probe_summary2:"))
for s in (s1, s2):
    assert s["state"] == "onset", s["state"]
    last, onset = float(s["undetected_nm"]), float(s["detected_nm"])
    assert abs(onset - last - 0.025) <= 1e-9, (last, onset)
    assert 0.025 - 1e-9 <= onset <= 0.100 + 1e-9, onset
# the elbow came to rest 12 to 13 counts along the first bias
count = 2 * 3.141592653589793 / 4096
excursion = float(s2["excursion_rad"])
assert 11.5 * count <= excursion <= 13.5 * count, excursion
print(f"legs_onset: leg 1 detected at {s1['detected_nm']} Nm, leg 2 at "
      f"{s2['detected_nm']} Nm; excursion {excursion / count:.1f} counts")
EOF

# Case 15: the first leg ended without a completed observation: the elbow
# carried against its bias during its staircase (reverse). No second leg:
# its summary says idle, every key at its default.
start_emu "$OUT/tty15" "$OUT/emu15.log" --ramp 5:6.1:-0.02:0.2
probe_run2 legs_reverse "$OUT/tty15" positive 6 --breakaway-ceiling 0.1
[ "$RC" -eq 0 ] || { echo "legs_reverse failed (exit $RC)"; exit 1; }
echo "$RUN" | grep -q "^breakaway probe 1/2 ended (t=[0-9.]* s): the elbow moved against the bias at 0\.[0-9]* Nm; the bias is removed; no result; the second direction is not run$" || {
  echo "legs_reverse: missing the reverse line"; exit 1;
}
if echo "$RUN" | grep -q "^breakaway probe 2/2\|^elbow breakaway probe 2/2"; then
  echo "legs_reverse: a second leg"; exit 1
fi
echo "$RUN" | grep -q "^  second direction not run: the first ended without a completed observation$" || {
  echo "legs_reverse: missing the second direction's line"; exit 1;
}
tail -n 3 "$OUT/legs_reverse.csv" | sed -n 1p | grep -q "^# probe_summary2: state=idle sign=-1 t_start=-1 t_ramp=-1 t_end=-1 steps_held=0 undetected_nm=0.000000 detected_nm=0.000000 t_onset=-1 pending=0 t_pending=-1 other_joint=-1 peak_after_rad=0.000000 gravity_at_ramp_nm=0.000000 q_still=0.000000,0.000000,0.000000,0.000000,0.000000,0.000000,0.000000 q_release=0.000000,0.000000,0.000000,0.000000,0.000000,0.000000,0.000000 excursion_rad=nan gate_joint=-1 gate_diff=0.000000 twist_limit_counts=0 old_limit_t=-1 old_limit_level=0$" || {
  echo "legs_reverse: the second summary is not idle at its defaults"; exit 1;
}
grep -q "; upper-arm twist limit: leg 1 12 counts (earlier 6 not passed), leg 2 none (no staircase); zero gains: " \
  "$OUT/legs_reverse.check" || {
  echo "legs_reverse: not leg 1's twist limit and none for leg 2 in the verdict"; exit 1;
}
grep -q "; breakaway probe positive then negative: leg 1 ended at t=[0-9.]* s, the joint moved against the bias at 0\.[0-9]* Nm; no result; leg 2 not run (leg 1 ended without a completed observation); ceiling" \
  "$OUT/legs_reverse.check"

# Case 16: the forearm twist (id 6, joint 4) rolled 4 degrees between the
# legs (emulator time 8.0 s, about 8.45 s into the run, over 0.3 s): the
# second leg's still window completes at another posture, posture_changed,
# and no bias is applied after the first leg.
start_emu "$OUT/tty16" "$OUT/emu16.log" --ramp 6:8.0:0.0698131701:0.3
probe_run2 legs_posture "$OUT/tty16" positive 9.5 --breakaway-ceiling 0.1
[ "$RC" -eq 0 ] || { echo "legs_posture failed (exit $RC)"; exit 1; }
echo "$RUN" | grep -q "^breakaway probe 2/2 not started (t=[0-9.]* s): the posture changed between the two directions (forearm twist by 4\.0[0-9] degrees; tolerance 3 degrees, 0.05 Nm); no bias was applied$" || {
  echo "legs_posture: missing the posture_changed line"; exit 1;
}
echo "$RUN" | grep -q "^elbow breakaway probe 2/2, negative direction: not started: the posture changed between the two directions (forearm twist by 4\.0[0-9] degrees; tolerance 3 degrees, 0.05 Nm); no bias was applied (no result)$" || {
  echo "legs_posture: missing the posture_changed closing line"; exit 1;
}
if echo "$RUN" | grep -q "^breakaway probe 2/2 (t=[0-9.]* s): the arm has been still"; then
  echo "legs_posture: a second staircase"; exit 1
fi
# The second leg decided the twist's limit when its still window completed
# (its still position at zero: 12), though no staircase followed.
[ "$(summary2 legs_posture state)" = posture_changed ] && [ "$(summary2 legs_posture gate_joint)" = 4 ] \
  && [ "$(summary2 legs_posture t_ramp)" = -1 ] \
  && [ "$(summary2 legs_posture twist_limit_counts)" = 12 ] || {
  echo "legs_posture: summary2 $(tail -n 3 "$OUT/legs_posture.csv" | head -n 1)"; exit 1;
}
[ "$(echo "$RUN" | grep -cxF "$TWIST_NEAR")" = 1 ] || {
  echo "legs_posture: the twist's limit not in the first staircase's closing part alone"; exit 1;
}
grep -q "; breakaway probe positive then negative: leg 1 none detected through 0.100 Nm, the ceiling (not a lower bound); leg 2 posture_changed at t=[0-9.]* s, not started (the posture changed between the two directions: forearm twist +4\.0[0-9] degrees); no result;" \
  "$OUT/legs_posture.check"

# Case 17: the second leg never still: the forearm twist turning at
# 0.01 rad/s from about 8.45 s into the run (emulator 8.0 s), past the
# second leg's 8 s deadline (counted from the first leg's end); the
# operator ends the run 13.5 s after the marker.
start_emu "$OUT/tty17" "$OUT/emu17.log" --ramp 6:8.0:0.12:12.0
probe_run2 legs_not_still "$OUT/tty17" negative 13.5 --breakaway-ceiling 0.1
[ "$RC" -eq 0 ] || { echo "legs_not_still failed (exit $RC)"; exit 1; }
echo "$RUN" | grep -q "^breakaway probe 2/2 not started (t=[0-9.]* s): the arm was not still for 2 s within 8 s of the end of the first direction; no bias was applied$" || {
  echo "legs_not_still: missing the second leg's not-started line"; exit 1;
}
echo "$RUN" | grep -q "^  second direction started at t=[0-9.]* s (the first direction's end); it took no still position (no excursion)$" || {
  echo "legs_not_still: missing the no-excursion line"; exit 1;
}
[ "$(summary2 legs_not_still state)" = not_still ] && [ "$(summary2 legs_not_still excursion_rad)" = nan ] \
  && [ "$(summary2 legs_not_still twist_limit_counts)" = 0 ] || {
  echo "legs_not_still: summary2 $(tail -n 3 "$OUT/legs_not_still.csv" | head -n 1)"; exit 1;
}
grep -q "; breakaway probe negative then positive: leg 1 none detected through 0.100 Nm, the ceiling (not a lower bound); leg 2 not started (the arm was not still for 2 s within 8 s of the first leg's end); no result;" \
  "$OUT/legs_not_still.check"

# Case 18: the motion stop during the second leg: the elbow carried 8
# degrees over 1 s from about 8.05 s into the run (emulator 7.6 s), along
# the first leg's bias, while the second leg settles: the stop at its own
# 5 degrees ends the run (exit 1) and the second leg (aborted, no result).
start_emu "$OUT/tty18" "$OUT/emu18.log" --ramp 5:7.6:0.1396263402:1.0
probe_run2 legs_stop "$OUT/tty18" positive none --breakaway-ceiling 0.1
[ "$RC" -eq 1 ] || { echo "legs_stop: expected exit 1 (the motion stop), got $RC"; exit 1; }
echo "$RUN" | grep -q "^MOTION STOP (t=[0-9.]* s): joint 3 moved 5\.[0-9] degrees from where it was at the release marker (limit 5); the run ends and the arm goes limp.$" || {
  echo "legs_stop: missing the MOTION STOP line"; exit 1;
}
echo "$RUN" | grep -q "^elbow breakaway probe 2/2, negative direction: ended at t=[0-9.]* s by the motion stop, at 0.000 Nm of bias (no result)$" || {
  echo "legs_stop: the second leg was not ended by the motion stop"; exit 1;
}
echo "$RUN" | grep -q "^An unsuccessful run (NOT a completed demonstration).$" || {
  echo "legs_stop: missing the unsuccessful verdict"; exit 1;
}
[ "$(summary2 legs_stop state)" = aborted ] || { echo "legs_stop: leg 2 $(summary2 legs_stop state)"; exit 1; }
case "$(summary legs_stop state)" in ceiling|onset) ;; *)
  echo "legs_stop: leg 1 $(summary legs_stop state)"; exit 1;;
esac
grep -q "; leg 2 ended at t=[0-9.]* s by the motion stop at 0.000 Nm of bias; no result; .*MOTION STOP ended the run (a valid log of an unsuccessful run): joint 3 displacement 0.08[0-9]* rad over the limit 0.087266" \
  "$OUT/legs_stop.check"
GOOD2="legs_ceil_pn legs_ceil_np legs_onset legs_reverse legs_posture legs_not_still legs_stop"

# Case 19: tampered copies of the two-direction logs, each refused by --pd
# and each proven to differ from every good log: a probe_leg value changed
# (in the second staircase, while the second leg settles, and on the row
# that ended the first leg: one row early), the second summary's state,
# sign or gate joint changed, a bias sign flipped in the second staircase
# (its request and the next row's applied record kept consistent, so that
# only the rules refuse it), a match_* header value changed, the compare
# key moved before the match_* keys, the legs key
# changed, the second summary removed, the excursion changed (nan where
# defined, defined where nan), the first leg's travel after its end
# changed, and a biased row inside a posture_changed second leg (kept
# consistent the same way).
tamper2() {
  python3 - "$@" <<'EOF'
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
col = {c: i for i, c in enumerate(columns)}
state = [int(r[col["probe_state"]]) for r in rows]
leg = [int(r[col["probe_leg"]]) for r in rows]
k_end1 = next(k for k in range(len(rows)) if leg[k] == 1 and state[k] > 2)


def set_bias(k, value):
    """Row k's bias, kept consistent around it: its request the gravity
    term plus the bias, and the next row's applied record that request at
    the vendor scale (0.810455 on joint 3), its goal count the wire's
    (1.783 Nm/A, 2.69 mA)."""
    r, p = rows[k], rows[k + 1]
    r[col["probe_bias"]] = f"{value:.6f}"
    request = float(r[col["probe_gravity"]]) + value
    r[col["tau_request3"]] = f"{request:.4f}"
    applied = 0.810455 * request
    p[col["tau_applied3"]] = f"{applied:.4f}"
    p[col["goal_cnt3"]] = str(round(applied / 1.783 / 0.00269))


k_ramp2 = next((k for k in range(len(rows)) if leg[k] == 2 and state[k] == 2),
               None)
if what == "leg_in_staircase":
    rows[k_ramp2 + 100][col["probe_leg"]] = "1"
elif what == "leg_while_settling":
    rows[k_end1 + 100][col["probe_leg"]] = "1"
elif what == "leg_switch_early":
    rows[k_end1][col["probe_leg"]] = "2"
elif what == "bias_flipped":
    k = k_ramp2 + 200  # inside the second staircase, its bias nonzero
    assert float(rows[k][col["probe_bias"]]) != 0.0, rows[k][col["t"]]
    set_bias(k, -float(rows[k][col["probe_bias"]]))
elif what == "posture_bias":
    set_bias(k_end1 + 500, -0.025)
else:
    raise SystemExit(f"unknown tampering {what}")
out = lines[:head + 1] + [",".join(r) for r in rows] + lines[tail:]
open(dst, "w").write("\n".join(out) + "\n")
EOF
}
BAD2=""
bad2() {
  tamper2 "$OUT/$2.csv" "$OUT/$1.csv" "$3"
  BAD2="$BAD2 $1"
}
bad2_sed() {
  local name="$1" src="$2"
  shift 2
  sed "$@" "$OUT/$src.csv" >"$OUT/$name.csv"
  BAD2="$BAD2 $name"
}
bad2 bad2_leg_in_staircase legs_onset leg_in_staircase
bad2 bad2_leg_while_settling legs_onset leg_while_settling
bad2 bad2_leg_switch_early legs_ceil_pn leg_switch_early
bad2 bad2_bias_flipped legs_ceil_pn bias_flipped
bad2 bad2_posture_bias legs_posture posture_bias
bad2_sed bad2_summary2_state legs_ceil_pn 's/^\(# probe_summary2:\) state=ceiling /\1 state=onset /'
bad2_sed bad2_summary2_state_onset legs_onset 's/^\(# probe_summary2:\) state=onset /\1 state=ceiling /'
bad2_sed bad2_summary2_sign legs_ceil_pn 's/^\(# probe_summary2:.*\) sign=-1 /\1 sign=+1 /'
bad2_sed bad2_gate_joint legs_posture 's/^\(# probe_summary2: .*\) gate_joint=4 /\1 gate_joint=5 /'
bad2_sed bad2_match_posture legs_ceil_pn 's/ match_posture_rad=0.052360 / match_posture_rad=0.069813 /'
bad2_sed bad2_match_gravity legs_ceil_pn 's/ match_gravity_nm=0.05 / match_gravity_nm=0.1 /'
bad2_sed bad2_match_joints legs_ceil_pn 's/ match_joints=1-5 / match_joints=1-6 /'
# the compare key moved before the posture tolerances (it comes after them,
# right before the twist keys)
bad2_sed bad2_compare_before_match legs_ceil_pn 's/^\(# probe: .*\) legs=2 \(.*\) compare=counts \(twist_.*\)$/\1 legs=2 compare=counts \2 \3/'
# the second leg's twist limit changed (its still position is at zero: 12)
bad2_sed bad2_twist_limit2 legs_ceil_pn 's/^\(# probe_summary2: .*\) twist_limit_counts=12 /\1 twist_limit_counts=6 /'
bad2_sed bad2_legs1 legs_ceil_pn 's/^\(# probe: .*\) legs=2 /\1 legs=1 /'
bad2_sed bad2_no_summary2 legs_ceil_pn '/^# probe_summary2: /d'
bad2_sed bad2_excursion legs_onset 's/^\(# probe_summary2: .*\) excursion_rad=[-0-9.]* /\1 excursion_rad=0.050000 /'
bad2_sed bad2_excursion_nan legs_ceil_pn 's/^\(# probe_summary2: .*\) excursion_rad=[-0-9.]* /\1 excursion_rad=nan /'
bad2_sed bad2_excursion_defined legs_not_still 's/^\(# probe_summary2: .*\) excursion_rad=nan /\1 excursion_rad=0.000000 /'
bad2_sed bad2_peak1 legs_onset 's/^\(# probe_summary: .*\) peak_after_rad=[-0-9.]* /\1 peak_after_rad=0.050000 /'
for b in $BAD2; do
  for good in $GOOD $GOOD2; do
    if cmp -s "$OUT/$good.csv" "$OUT/$b.csv"; then
      echo "$b.csv: the tampering changed nothing"; exit 1
    fi
  done
  if WHY=$(python3 "$CHECK" --pd "$OUT/$b.csv" 2>&1); then
    echo "$b.csv validated with --pd"; exit 1
  fi
  echo "$b.csv refused: $(echo "$WHY" | tail -n 1)"
done
# The flipped bias and the biased posture_changed leg are refused by the
# rules (the bias the probe decided), not by the request's arithmetic.
for pair in "bad2_bias_flipped:probe_bias -\?0\.[0-9]*, the probe decided [-0-9.]* on the row before (leg 2)" \
            "bad2_posture_bias:probe_bias -0.025000, the probe decided 0.000000 on the row before (leg 2)" \
            "bad2_leg_while_settling:the probe's rules give leg 2 settling at level 0, the log says leg 1 settling" \
            "bad2_leg_switch_early:the probe's rules give leg 1 ceiling at level 0, the log says leg 2 ceiling" \
            "bad2_compare_before_match:'legs', 'compare', 'match_posture_rad', 'match_gravity_nm', 'match_joints', 'twist_joint', 'twist_counts', 'twist_range_rad'], expected" \
            "bad2_twist_limit2:probe_summary2 twist_limit_counts=6, the rows give 12"; do
  name=${pair%%:*}
  python3 "$CHECK" --pd "$OUT/$name.csv" 2>&1 | tail -n 1 | grep -q "${pair#*:}" || {
    echo "$name: refused for another reason"; exit 1;
  }
done
echo "tampered two-direction probe logs correctly refused"

# Case 20: a log of the earlier format (one direction, no legs key, no
# compare key, no twist keys or temperature line, no probe_leg column, the
# events line without its probe_leg sentence) made from the ceiling log
# (its copy without the twist's keys and line, case 9): archived hardware
# logs have that format, and it validates as before, with the same verdict
# but for the column count, the words of the radians rules (the same number
# of rows with an undecided comparison: on a still arm no position
# comparison is near its limit) and the twist's.
python3 - "$OUT/ceiling_earlier.csv" "$OUT/old_format.csv" <<'EOF'
import sys
src, dst = sys.argv[1:3]
lines = open(src).read().splitlines()
out = []
for ln in lines:
    if ln.startswith("# probe: "):
        assert ln.endswith(" legs=1 compare=counts"), ln
        ln = ln[:-len(" legs=1 compare=counts")]
    elif ln.startswith("# events per row:"):
        k = ln.index(" probe_leg is the leg")
        ln = ln[:k]
    elif not ln.startswith("#"):
        assert ln.count(",") >= 1
        ln = ln.rsplit(",", 1)[0]
    out.append(ln)
assert out[next(k for k, ln in enumerate(out) if ln.startswith("t,"))].endswith(
    ",probe_state")
open(dst, "w").write("\n".join(out) + "\n")
EOF
python3 "$CHECK" --pd "$OUT/old_format.csv" >"$OUT/old_format.check"
cat "$OUT/old_format.check"
if ! diff <(sed -e 's/ 94 columns, / N columns, /' \
              -e 's/; probe recomputed in encoder counts on \([0-9]*\) rows (\([0-9]*\) with a time comparison /; probe recomputed on \1 rows (\2 with a comparison /' \
              -e 's/; upper-arm twist limit [^;]*; zero gains: /; zero gains: /' \
              "$OUT/ceiling.check") \
          <(sed 's/ 93 columns, / N columns, /' "$OUT/old_format.check"); then
  echo "old_format: another verdict than the ceiling log's"; exit 1
fi
# compare=counts on a line without legs: refused (compare is the last key,
# after legs)
sed '/^# probe: /s/$/ compare=counts/' "$OUT/old_format.csv" >"$OUT/bad_old_format_compare.csv"
refused_for bad_old_format_compare "probe compare=counts in a '# probe:' line without the legs key"
uv run --project tools python tools/rate_limits.py "$OUT/old_format.csv" \
  >"$OUT/rate_old_format.txt" 2>&1 || {
  cat "$OUT/rate_old_format.txt"; echo "rate_limits.py refused the earlier format"; exit 1;
}
uv run --project tools python tools/breakaway.py "$OUT/old_format.csv" \
  >"$OUT/breakaway_old.txt" 2>&1 || {
  cat "$OUT/breakaway_old.txt"; echo "breakaway.py refused the earlier format"; exit 1;
}
grep -q "^$OUT/old_format.csv: joint 3, positive direction, ceiling 0.600 Nm: none detected through 0.600 Nm, the ceiling (not a lower bound)" \
  "$OUT/breakaway_old.txt"
echo "the earlier one-direction format validates and reads as before"

# Case 21: the refusals of two-direction runs before any bus contact: a
# value that is no direction or pair, every refusal of the probe with a
# pair, a default window for two staircases above the reviewed 50 s, and
# an explicit duration below the two-leg default window's minimum; then
# the too-short window's warning for the second staircase.
for v in positive-positive negative-negative positive_negative \
    positive-negative-positive Positive-Negative; do
  refuse "--breakaway must be positive, negative, positive-negative or negative-positive, not $v\$" \
    "$PD" --joint elbow --loop reply --breakaway "$v"
done
refuse "x7_pd --breakaway is offered on the elbow only (--joint elbow), not on the wrist" \
  "$PD" --loop reply --breakaway positive-negative
refuse "x7_pd --breakaway requires --loop reply" \
  "$PD" --joint elbow --loop grid --breakaway negative-positive
refuse "x7_pd --breakaway refuses --level" \
  "$PD" --joint elbow --loop reply --breakaway positive-negative --level 1
refuse "x7_pd --breakaway refuses --move" \
  "$PD" --joint elbow --loop reply --breakaway negative-positive --move
refuse "x7_pd --breakaway refuses --velocity-hysteresis" \
  "$PD" --joint elbow --loop reply --breakaway positive-negative --velocity-hysteresis
refuse "x7_pd --breakaway refuses --feel" \
  "$PD" --joint elbow --loop reply --breakaway positive-negative --feel
refuse "--breakaway given more than once" \
  "$PD" --joint elbow --loop reply --breakaway positive-negative --breakaway negative-positive
refuse "$CEILING_RULE 0.61\$" \
  "$PD" --joint elbow --loop reply --breakaway positive-negative --breakaway-ceiling 0.61
refuse "x7_pd --breakaway positive-negative: two staircases up to 0.825 Nm need a default window of 51 s, above the reviewed 50 s maximum" \
  "$PD" --joint elbow --loop reply --breakaway positive-negative --breakaway-ceiling 0.825
refuse "x7_pd --breakaway negative-positive: two staircases up to 2.000 Nm need a default window of 98 s, above the reviewed 50 s maximum" \
  "$PD" --joint elbow --loop reply --breakaway negative-positive --breakaway-ceiling 2.0
# At the default ceiling (0.6 Nm) two staircases need a 42 s window: an
# explicit duration below its 52 s minimum is refused as ever.
refuse "duration 45.0 s is shorter than the marker deadline + evaluation window + margin (52.0 s minimum)" \
  "$PD" --joint elbow --loop reply --breakaway positive-negative 45
set +e
WHY=$("$PD" --config "$CONFIG" --port /nonexistent-rtctrl-port \
  --log "$OUT/window_warning2.csv" --joint elbow --loop reply \
  --breakaway positive-negative --evaluation-time 30 2>&1 >/dev/null)
RC=$?
set -e
[ "$RC" -ne 0 ] || { echo "the two-leg run on a missing port did not fail"; exit 1; }
echo "$WHY" | sed -n 1p | grep -q "^WARNING: the window of 30 s can end the run before the second staircase reaches its ceiling (needs up to 40 s)$" || {
  echo "the two-leg short window's warning is not the first line on stderr:"
  echo "$WHY"; exit 1;
}
echo "two-direction refusals before any bus contact OK"

# Case 22: the tools read two-direction logs: rate_limits.py and
# pd_phases.py as any probe log; breakaway.py with two entries per log
# ("[leg 1]", "[leg 2]"), the stopped log's banner once, and one line per
# log under "within-launch pairs".
uv run --project tools python tools/rate_limits.py "$OUT/legs_onset.csv" \
  >"$OUT/rate_legs_onset.txt" 2>&1 || {
  cat "$OUT/rate_legs_onset.txt"; echo "rate_limits.py refused legs_onset.csv"; exit 1;
}
grep -q "): normal end " "$OUT/rate_legs_onset.txt" || {
  cat "$OUT/rate_legs_onset.txt"; echo "rate_limits.py: legs_onset not a normal end"; exit 1;
}
uv run --project tools python tools/pd_phases.py "$OUT/legs_onset.csv" \
  >"$OUT/phases_legs_onset.txt" 2>&1 || {
  cat "$OUT/phases_legs_onset.txt"; echo "pd_phases.py refused legs_onset.csv"; exit 1;
}
grep -q "PD on joint 3" "$OUT/phases_legs_onset.txt"
uv run --project tools python tools/breakaway.py "$OUT/legs_onset.csv" \
  "$OUT/legs_ceil_pn.csv" "$OUT/legs_posture.csv" "$OUT/legs_reverse.csv" \
  "$OUT/legs_stop.csv" >"$OUT/breakaway2.txt" 2>&1 || {
  cat "$OUT/breakaway2.txt"; echo "breakaway.py refused the two-direction logs"; exit 1;
}
cat "$OUT/breakaway2.txt"
for words in \
  "^$OUT/legs_onset.csv \[leg 1\]: joint 3, positive direction, ceiling 0.100 Nm: sustained displacement first detected at " \
  "^$OUT/legs_onset.csv \[leg 2\]: joint 3, negative direction, ceiling 0.100 Nm: sustained displacement first detected at " \
  "^  observed inter-leg displacement: leg 2's still position +1\.[0-9][0-9] deg (+1[23]\.[0-9] counts) from leg 1's$" \
  "^within-launch pairs (both directions in one launch):$" \
  "^  $OUT/legs_onset.csv: positive first: positive detected at 0\.[0-9]* Nm, negative detected at 0\.[0-9]* Nm; mean 0\.[0-9]* Nm, half-difference [-+]0\.[0-9]* Nm (not a friction or gravity-error measurement by themselves); inter-leg displacement +1\.[0-9][0-9] deg, gravity term [-+]0\.[0-9]* Nm$" \
  "^  $OUT/legs_ceil_pn.csv: positive first: positive none detected through 0.100 Nm (not a lower bound), negative none detected through 0.100 Nm (not a lower bound): no pair$" \
  "^  $OUT/legs_posture.csv: positive first: positive none detected through 0.100 Nm (not a lower bound); second direction: posture_changed (forearm twist +4\.0[0-9] deg): no pair$" \
  "^  $OUT/legs_reverse.csv: positive first: positive reverse: no result; second direction not run (the first ended without a completed observation): no pair$" \
  "^  $OUT/legs_stop.csv: ended by a stop: excluded pending review$"; do
  grep -q "$words" "$OUT/breakaway2.txt" || { echo "breakaway.py: missing: $words"; exit 1; }
done
[ "$(grep -c '^\*\*\* MOTION STOP' "$OUT/breakaway2.txt")" = 1 ] || {
  echo "breakaway.py: the stopped log's banner is not there once"; exit 1;
}
grep -A 1 "^\*\*\* MOTION STOP" "$OUT/breakaway2.txt" | sed -n 2p | grep -q "^$OUT/legs_stop.csv \[leg 1\]: " || {
  echo "breakaway.py: the banner does not lead the stopped log's first leg"; exit 1;
}
uv run --project tools python tools/breakaway.py --json "$OUT/legs_onset.csv" \
  "$OUT/legs_stop.csv" >"$OUT/breakaway2.json"
python3 - "$OUT/breakaway2.json" <<'EOF'
import json
import sys
out = json.load(open(sys.argv[1]))
runs = out["runs"]
assert [(r["leg"], r["legs"]) for r in runs] == [(1, 2), (2, 2)] * 2, runs
assert runs[0]["included"] and runs[1]["included"], runs[:2]
assert not runs[2]["included"] and not runs[3]["included"], runs[2:]
onset, stop = out["pairs"]
assert onset["paired"] and not stop["paired"], out["pairs"]
assert stop["reason"] == "ended by a stop: excluded pending review", stop
print(f"breakaway.py: legs_onset pair mean {onset['mean_nm']:.4f} Nm, "
      f"half-difference {onset['half_difference_nm']:+.4f} Nm, excursion "
      f"{onset['excursion_deg']:+.2f} deg; legs_stop excluded")
EOF
# The limiter on a leg's LAST biased command (the reviewer's reproduction):
# the app sees that flag one sample after the leg's end, when the result
# already stands. A copy of the two-detection log with the applied record
# of leg 2's last biased command marked clamped, and the footer's count
# with it, is a consistent log (--pd accepts it and counts the row);
# breakaway.py flags the leg, keeps its detection, and gives no pair.
python3 - "$OUT/legs_onset.csv" "$OUT/legs_onset_clamp2.csv" <<'EOF'
import sys
lines = open(sys.argv[1]).read().splitlines()
head = next(i for i, ln in enumerate(lines) if not ln.startswith("#"))
tail = next(i for i in range(head + 1, len(lines)) if lines[i].startswith("#"))
columns = lines[head].split(",")
rows = [ln.split(",") for ln in lines[head + 1:tail]]
col = {name: i for i, name in enumerate(columns)}
sign = next(int(tok.split("=")[1]) for ln in lines if ln.startswith("# probe:")
            for tok in ln.split() if tok.startswith("sign="))
biased = [k for k, r in enumerate(rows)
          if -sign * float(r[col["probe_bias"]]) > 0.0]
k = biased[-1]
# the leg ended on that row (its last biased command had left already)
assert rows[k][col["probe_leg"]] == "2" and rows[k][col["probe_state"]] == "3"
a = next(i for i, r in enumerate(rows)
         if r[col["applied_valid"]] == "1"
         and r[col["applied_seq"]] == rows[k][col["submitted_seq"]])
assert a == k + 1, (k, a)
rows[a][col["clamped3"]] = "1"
footer = [ln.replace(" limiter_clamped_rows=0 ", " limiter_clamped_rows=1 ")
          if ln.startswith("# pd_summary:") else ln for ln in lines[tail:]]
assert footer != lines[tail:]
open(sys.argv[2], "w").write("\n".join(
    lines[:head + 1] + [",".join(r) for r in rows] + footer) + "\n")
EOF
python3 "$CHECK" --pd "$OUT/legs_onset_clamp2.csv" >"$OUT/legs_onset_clamp2.check"
cat "$OUT/legs_onset_clamp2.check"
grep -q "leg 2 sustained displacement first detected at .*limiter on joint 3: 1 clamped rows, 0 gated rows" \
  "$OUT/legs_onset_clamp2.check"
uv run --project tools python tools/breakaway.py "$OUT/legs_onset_clamp2.csv" \
  >"$OUT/breakaway_clamp2.txt"
cat "$OUT/breakaway_clamp2.txt"
[ "$(grep -c '^\*\*\* LIMITER: the current limiter clamped 1 and gated 0 of this leg.s biased commands (first at t=[0-9.]* s; its last biased command among them, a flag the app sees only after the leg.s end): the bias was not delivered as commanded; what the leg recorded is kept and shown below, and excluded from every combination pending review \*\*\*$' "$OUT/breakaway_clamp2.txt")" = 1 ] || {
  echo "breakaway.py: the limiter banner is not there once"; exit 1;
}
grep -A 1 '^\*\*\* LIMITER' "$OUT/breakaway_clamp2.txt" | sed -n 2p | grep -q "^$OUT/legs_onset_clamp2.csv \[leg 2\]: joint 3, negative direction, ceiling 0.100 Nm: sustained displacement first detected at " || {
  echo "breakaway.py: the limiter banner does not lead leg 2's entry"; exit 1;
}
grep -q "^  $OUT/legs_onset_clamp2.csv: limiter event on a biased command (leg 2): excluded pending review$" \
  "$OUT/breakaway_clamp2.txt" || {
  echo "breakaway.py: the clamped launch is not excluded from the pairs"; exit 1;
}
if grep -q "half-difference" "$OUT/breakaway_clamp2.txt"; then
  echo "breakaway.py: a pair from a launch with a limiter flag"; exit 1
fi
grep -q "^  $OUT/legs_onset_clamp2.csv \[leg 2\]: the limiter acted on a biased command (1 clamped, 0 gated)$" \
  "$OUT/breakaway_clamp2.txt" || {
  echo "breakaway.py: the clamped leg is not listed as excluded"; exit 1;
}
# The clean log's legs carry no such line.
if grep -q "LIMITER" "$OUT/breakaway2.txt"; then
  echo "breakaway.py: a limiter banner on a clean log"; exit 1
fi
echo "two-direction cases done in $(( $(date +%s) - TWO_START )) s"
echo "breakaway smoke OK ($MODE) in $(( $(date +%s) - START )) s"
