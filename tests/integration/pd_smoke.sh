#!/usr/bin/env bash
# x7_pd (the wrist PD on x7_float's skeleton) end to end over the dxl_emu
# pty, on one loop per invocation: grid (the 100 Hz loop) or reply (the
# near-1 kHz reply-paced loop), with the vendor-scale config the app
# requires. As in x7_float, no output ever tells the operator to let go.
#  1. a hold at level 1: the release marker (ENTER ~4 s after the launch),
#     then the operator's end 3 s later (exit 0). The console shows READY,
#     the marker's acknowledgement and the PD instructions, and no
#     instruction to let go once the run is live; the log validates with
#     check_float_log.py --pd and is refused, as a wrist-PD log, by every
#     other mode;
#  2. a move at level 3 (--move, --evaluation-time 5 15), one ENTER: the
#     motion starts 2 s after the marker (the console says when), the 5 s
#     window completes after its 2.25 s, the log validates with --pd (the
#     checker follows the reference out and back) and its summary says the
#     motion started. The emulated servos do not move under current
#     commands (current mode mirrors Goal Current into Present Current; the
#     position stays), so the wrist stays at the anchor, the error reaches
#     the full amplitude and the PD sits at its cap: the clamp columns are
#     exercised. The numbers are printed for the record;
#  3. the marker timeout (no ENTER) on a move run: nonzero exit, the void
#     attempt, a log valid under --pd whose motion never started;
#  4. tampered copies of the valid logs, each refused by --pd;
#  5. (grid only) the refusals before any bus contact: x7_pd without
#     --level, with --level 0 or 4, with --feel, with the 10 s acceptance
#     window; x7_float with --level or --move (unknown options). None opens
#     the log (and so never the port, which is opened after it);
#  6. (reply only) tools/rate_limits.py reads both reply-paced PD logs and
#     calls their ends normal.
# The reply-paced phases run alone (RUN_SERIAL in ctest), as the float's do.
# Run from the repo root (models/ and config/ by relative path).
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
case "$MODE" in
  grid) LOOP=(--loop grid) ;;
  reply) LOOP=(--loop reply) ;;
  *) echo "usage: pd_smoke.sh grid|reply EMU X7_PD X7_FLOAT DXL_INSPECT OUT"
     exit 2 ;;
esac
mkdir -p "$OUT"
LINK="$OUT/tty"
# x7_pd creates logs EXCLUSIVELY, so every log of a previous run goes.
rm -f "$LINK" "$OUT"/*.csv "$OUT"/*.txt
if [ "$MODE" = reply ]; then
  # Fast Sync Read needs firmware v45 or later.
  "$EMU" --link "$LINK" --firmware 45 >"$OUT/emu.log" 2>&1 &
else
  "$EMU" --link "$LINK" >"$OUT/emu.log" 2>&1 &
fi
EMU_PID=$!
trap 'kill "$EMU_PID" 2>/dev/null || true' EXIT
for _ in $(seq 1 50); do
  [ -e "$LINK" ] && break
  sleep 0.1
done
[ -e "$LINK" ] || { echo "emulator link never appeared"; exit 1; }
if [ "$MODE" = reply ]; then
  # The bounded read assumes Return Delay Time 0, as on the arm.
  for id in 2 3 4 5 6 7 8 9; do
    "$INSPECT" --port "$LINK" write "$id" return_delay_time 0 >/dev/null
  done
fi

after_switch() {
  sed -n '/^switching to current mode/,$p' | tail -n +2
}

# Every float mode refuses a wrist-PD log, and says to use --pd.
refused_by_float_modes() {
  local log="$1" mode why
  for mode in "" --demo --vendor --feel --reply "--demo --operator-end" \
      "--vendor --operator-end" "--legacy --vendor"; do
    # shellcheck disable=SC2086  # flags in one word; empty is no argument
    if why=$(python3 "$CHECK" $mode "$log" 2>&1); then
      echo "$log validated as '${mode:-phase 1}' float evidence"; exit 1
    fi
    echo "$why" | grep -q "a wrist-PD log (x7_pd, run_mode: wrist-pd) is never float evidence" || {
      echo "'${mode:-phase 1}' refused $log for another reason:"
      echo "$why"; exit 1;
    }
  done
}

# Phase 1: hold, level 1, ended by the operator.
set +e
RUN=$( (sleep 4; echo; sleep 3; echo) | "$PD" --config "$CONFIG" \
  --port "$LINK" "${LOOP[@]}" --level 1 --log "$OUT/pd_hold.csv" 2>&1)
RC=$?
set -e
echo "$RUN"
[ "$RC" -eq 0 ] || { echo "hold run failed (exit $RC)"; exit 1; }
echo "$RUN" | grep -q "^wrist PD DEMONSTRATION.*, level 1 (outer deadline 45 s)" || {
  echo "missing the PD headline"; exit 1;
}
echo "$RUN" | grep -q "^From READY on, the wrist rotation joint (joint 6) is held where it is by a PD controller (level 1: Kp 1.20 Nm/rad, Kd 0.10 Nm s/rad, its torque capped at 0.50 Nm); every other joint floats" || {
  echo "missing the PD instructions"; exit 1;
}
if echo "$RUN" | grep -q "the hand rotates"; then
  echo "a hold run announced a motion"; exit 1
fi
echo "$RUN" | grep -q "^READY (t=0.00 s): " || {
  echo "missing the READY line"; exit 1;
}
echo "$RUN" | grep -q "^release marker recorded (t=" || {
  echo "missing the marker acknowledgement"; exit 1;
}
echo "$RUN" | grep -q "^run ended by the operator at t=.*NOT acceptance evidence" || {
  echo "missing the operator-end message"; exit 1;
}
echo "$RUN" | grep -q "^wrist PD level 1: the 0.50 Nm cap acted in [0-9]* updates; hold" || {
  echo "missing the PD summary"; exit 1;
}
if echo "$RUN" | after_switch | grep -Eqi "$LET_GO"; then
  echo "a line once the run was live tells the operator to let go"; exit 1
fi
python3 "$CHECK" --pd "$OUT/pd_hold.csv" >"$OUT/pd_hold.check"
cat "$OUT/pd_hold.check"
grep -q 'velocity estimate default;' "$OUT/pd_hold.check"
grep -q '^# run_mode: wrist-pd$' "$OUT/pd_hold.csv"
grep -q '^# pd: joint=6 level=1 kp=1.2 kd=0.1 cap_nm=0.5 vel_tau_s=0.003 vel_hyst_rad=0 vel_res_tau_s=0 ramp_s=0.5 motion=hold amplitude_rad=0 peak_speed_rad_s=0.5 move_delay_s=2$' \
  "$OUT/pd_hold.csv"
tail -n 1 "$OUT/pd_hold.csv" | grep -q '^# pd_summary: clamped_updates=[0-9]* move_started=0 move_t0=-1$'
refused_by_float_modes "$OUT/pd_hold.csv"
echo "the wrist-PD hold log validates with --pd and is refused as float evidence"

# Phase 2: move, level 3, one ENTER: the window ends the run.
set +e
RUN=$( (sleep 4; echo) | "$PD" --config "$CONFIG" --port "$LINK" \
  "${LOOP[@]}" --level 3 --move --velocity-hysteresis \
  --log "$OUT/pd_move.csv" --evaluation-time 5 15 2>&1)
RC=$?
set -e
echo "$RUN"
[ "$RC" -eq 0 ] || { echo "move run failed (exit $RC)"; exit 1; }
echo "$RUN" | grep -q "^2 s after your first ENTER the hand rotates about 17 degrees (0.3 rad, in the positive direction of joint 6) out and back, slowly (at most 0.5 rad/s), once" || {
  echo "missing the motion instructions"; exit 1;
}
echo "$RUN" | grep -q "^wrist motion starts at t=[0-9.]* s: " || {
  echo "missing the motion's start line"; exit 1;
}
echo "$RUN" | grep -q "^demonstration window complete (marker at .*NOT acceptance evidence) — done" || {
  echo "missing the completion message"; exit 1;
}
echo "$RUN" | grep -q "^wrist PD level 3 (velocity hysteresis on): .*; reference motion started at t=" || {
  echo "missing the PD summary"; exit 1;
}
if echo "$RUN" | after_switch | grep -Eqi "$LET_GO"; then
  echo "a line once the run was live tells the operator to let go"; exit 1
fi
python3 "$CHECK" --pd "$OUT/pd_move.csv" >"$OUT/pd_move.check"
cat "$OUT/pd_move.check"
grep -q 'velocity estimate with hysteresis;' "$OUT/pd_move.check"
grep -q '^# pd: joint=6 level=3 kp=5 kd=0.25 .* vel_hyst_rad=0.00154932[0-9]* vel_res_tau_s=0.03 .* motion=move amplitude_rad=0.3 ' \
  "$OUT/pd_move.csv"
tail -n 1 "$OUT/pd_move.csv" | grep -q '^# pd_summary: clamped_updates=[0-9]* move_started=1 move_t0=[0-9.]*$'
refused_by_float_modes "$OUT/pd_move.csv"
# For the record: what the emulated wrist and the PD did.
python3 - "$OUT/pd_move.csv" <<'EOF'
import csv
import sys
rows = list(csv.DictReader(
    ln for ln in open(sys.argv[1]) if not ln.startswith("#")))
q = [float(r["q6"]) for r in rows]
ref = [float(r["pd_q_ref"]) for r in rows]
tau = [abs(float(r["pd_tau"])) for r in rows]
clamped = sum(r["pd_clamped"] == "1" for r in rows)
print(f"move run: {len(rows)} rows; q6 range {max(q) - min(q):.6f} rad, "
      f"reference excursion {max(ref) - min(ref):.6f} rad, max |pd_tau| "
      f"{max(tau):.4f} Nm, cap acted on {clamped} rows")
EOF

# Phase 3: no ENTER on a move run: the marker timeout, a void attempt.
set +e
RUN=$("$PD" --config "$CONFIG" --port "$LINK" "${LOOP[@]}" --level 2 \
  --move --log "$OUT/pd_timeout.csv" --evaluation-time 5 15 \
  </dev/null 2>&1)
RC=$?
set -e
echo "$RUN"
[ "$RC" -ne 0 ] || { echo "expected the marker-timeout abort"; exit 1; }
echo "$RUN" | grep -q "^NO release marker within 8 s .*void attempt" || {
  echo "missing the marker-timeout message"; exit 1;
}
if echo "$RUN" | grep -q "^wrist motion starts"; then
  echo "the motion started without a marker"; exit 1
fi
echo "$RUN" | grep -q "^wrist PD level 2: .*; reference motion never started" || {
  echo "missing the PD summary"; exit 1;
}
python3 "$CHECK" --pd "$OUT/pd_timeout.csv"
tail -n 1 "$OUT/pd_timeout.csv" | grep -q '^# pd_summary: clamped_updates=0 move_started=0 move_t0=-1$'

# Phase 4: tampered copies, each refused by --pd. Rows are edited in place
# (header and footer kept where they are).
tamper() {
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
if what == "tau_over_cap":
    rows[len(rows) // 2][col["pd_tau"]] = "0.6000"
elif what == "clamped_flag_set":
    k = next(k for k, r in enumerate(rows)
             if k > 10 and abs(float(r[col["pd_tau"]])) < 0.4)
    rows[k][col["pd_clamped"]] = "1"
elif what == "clamped_flag_cleared":
    # Deep in the saturation, where the law alone refuses it.
    ks = [k for k, r in enumerate(rows) if r[col["pd_clamped"]] == "1"]
    rows[ks[len(ks) // 2]][col["pd_clamped"]] = "0"
elif what == "q_ref_drift":
    for r in rows[len(rows) // 2:]:
        r[col["pd_q_ref"]] = f"{float(r[col['pd_q_ref']]) + 1e-3:.6f}"
elif what == "first_tau":
    rows[0][col["pd_tau"]] = "0.0100"
elif what == "late_move":
    # The reference moves before the marker + 2 s.
    t_marker = next(float(r[col["t"]]) for r in rows
                    if r[col["released"]] == "1")
    k = next(k for k, r in enumerate(rows)
             if float(r[col["t"]]) > t_marker + 1.0)
    rows[k][col["pd_q_ref"]] = f"{float(rows[k][col['pd_q_ref']]) + 0.01:.6f}"
else:
    raise SystemExit(f"unknown tampering {what}")
out = lines[:head + 1] + [",".join(r) for r in rows] + lines[tail:]
open(dst, "w").write("\n".join(out) + "\n")
EOF
}
tamper "$OUT/pd_hold.csv" "$OUT/bad_tau_over_cap.csv" tau_over_cap
tamper "$OUT/pd_hold.csv" "$OUT/bad_clamped_set.csv" clamped_flag_set
tamper "$OUT/pd_move.csv" "$OUT/bad_clamped_cleared.csv" clamped_flag_cleared
tamper "$OUT/pd_hold.csv" "$OUT/bad_q_ref_drift.csv" q_ref_drift
tamper "$OUT/pd_hold.csv" "$OUT/bad_first_tau.csv" first_tau
tamper "$OUT/pd_move.csv" "$OUT/bad_late_move.csv" late_move
sed 's/^# pd: joint=6 level=1 /# pd: joint=6 level=2 /' "$OUT/pd_hold.csv" \
  >"$OUT/bad_level.csv"
sed 's/^\(# pd: .*\) kp=1.2 /\1 kp=1.3 /' "$OUT/pd_hold.csv" \
  >"$OUT/bad_kp.csv"
sed 's/^\(# pd: .*\) cap_nm=0.5 /\1 cap_nm=0.6 /' "$OUT/pd_move.csv" \
  >"$OUT/bad_cap.csv"
sed 's/^\(# pd_summary: .*\) move_started=1 /\1 move_started=0 /' \
  "$OUT/pd_move.csv" >"$OUT/bad_move_started.csv"
sed 's/^# pd_summary: clamped_updates=\([0-9]*\) /# pd_summary: clamped_updates=1\1 /' \
  "$OUT/pd_move.csv" >"$OUT/bad_clamped_count.csv"
grep -v '^# pd_summary: ' "$OUT/pd_move.csv" >"$OUT/bad_no_summary.csv"
sed 's/^# run_mode: wrist-pd$/# run_mode: demonstration/' \
  "$OUT/pd_hold.csv" >"$OUT/bad_run_mode.csv"
# the velocity estimate: an unknown hysteresis, and half of the pair
sed 's/^\(# pd: .*\) vel_hyst_rad=0 /\1 vel_hyst_rad=0.002 /' \
  "$OUT/pd_hold.csv" >"$OUT/bad_hyst.csv"
sed 's/^\(# pd: .*\) vel_res_tau_s=0.03 /\1 vel_res_tau_s=0 /' \
  "$OUT/pd_move.csv" >"$OUT/bad_res_tau.csv"
sed 's/^\(# pd: .*\) vel_res_tau_s=0 / /' \
  "$OUT/pd_hold.csv" >"$OUT/bad_one_key.csv"
for bad in bad_tau_over_cap bad_clamped_set bad_clamped_cleared \
    bad_q_ref_drift bad_first_tau bad_late_move bad_level bad_kp bad_cap \
    bad_move_started bad_clamped_count bad_no_summary bad_run_mode \
    bad_hyst bad_res_tau bad_one_key; do
  for good in pd_hold pd_move; do
    if cmp -s "$OUT/$good.csv" "$OUT/$bad.csv"; then
      echo "$bad.csv: the tampering changed nothing"; exit 1
    fi
  done
  if WHY=$(python3 "$CHECK" --pd "$OUT/$bad.csv" 2>&1); then
    echo "$bad.csv validated with --pd"; exit 1
  fi
  echo "$bad.csv refused: $(echo "$WHY" | tail -n 1)"
done
echo "tampered wrist-PD logs correctly refused"

# A log from before the option (the wrist sitting of 2026-11-30) carries
# neither estimator key: it still validates, as the default estimate.
sed 's/^\(# pd: .*\) vel_hyst_rad=0 vel_res_tau_s=0 /\1 /' \
  "$OUT/pd_hold.csv" >"$OUT/legacy_hold.csv"
if cmp -s "$OUT/pd_hold.csv" "$OUT/legacy_hold.csv"; then
  echo "the legacy header was not produced"; exit 1
fi
python3 "$CHECK" --pd "$OUT/legacy_hold.csv" >"$OUT/legacy_hold.check"
grep -q 'velocity estimate default;' "$OUT/legacy_hold.check"
echo "a wrist-PD log without the estimator keys validates as the default"

if [ "$MODE" = grid ]; then
  # Phase 5: refusals before any bus contact. Each exits before opening its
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
  refuse "x7_pd requires --level N" "$PD"
  refuse "x7_pd requires --level N" "$PD" --move
  refuse "--level must be one of the wrist PD's gain levels 1..3, not 0" \
    "$PD" --level 0
  refuse "--level must be one of the wrist PD's gain levels 1..3, not 4" \
    "$PD" --level 4
  refuse "--level requires a value" "$PD" --level --move
  refuse "x7_pd has no feel-check mode" "$PD" --level 1 --feel
  refuse "x7_pd refuses the 10 s evaluation window" "$PD" --level 1 \
    --evaluation-time 10 30
  refuse "unknown argument: --level" "$FLOAT" --level 1
  refuse "unknown argument: --move" "$FLOAT" --move
  refuse "unknown argument: --velocity-hysteresis" "$FLOAT" \
    --velocity-hysteresis
  echo "x7_pd and x7_float option refusals before any bus contact OK"
else
  # Phase 6: rate_limits.py reads the reply-paced PD logs (five more
  # columns, the summary line after the footer).
  for log in pd_hold pd_move; do
    uv run --project tools python tools/rate_limits.py "$OUT/$log.csv" \
      >"$OUT/rate_$log.txt" 2>&1 || {
      cat "$OUT/rate_$log.txt"; echo "rate_limits.py refused $log.csv"
      exit 1;
    }
    grep -q "): normal end " "$OUT/rate_$log.txt" || {
      cat "$OUT/rate_$log.txt"; echo "rate_limits.py: $log not a normal end"
      exit 1;
    }
  done
  cat "$OUT/rate_pd_move.txt"
fi
echo "pd smoke OK ($MODE)"
