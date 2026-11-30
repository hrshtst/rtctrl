#!/usr/bin/env bash
# x7_pd (the wrist PD on x7_float's skeleton) end to end over the dxl_emu
# pty, on one loop per invocation: grid (the 100 Hz loop) or reply (the
# near-1 kHz reply-paced loop), with the vendor-scale config the app
# requires. As in x7_float, no output ever tells the operator to let go.
# The PD engages at the release marker (the sample after it anchors the
# reference); the logs say anchor=release.
#  1. a hold at level 1: the release marker (ENTER ~4 s after the launch),
#     then the operator's end 3 s later (exit 0). The console shows READY,
#     the marker's acknowledgement and the PD instructions, and no
#     instruction to let go once the run is live; the log validates with
#     check_float_log.py --pd (anchor at release) and is refused, as a
#     wrist-PD log, by every other mode;
#  2. a move (--move, --evaluation-time 5 15), one ENTER: at level 3 with
#     --velocity-hysteresis on the reply loop, at level 1 without it on the
#     grid loop (the only combination the grid loop accepts). The direction
#     (positive, from the anchor at mid-range) is announced in the cycle
#     after the marker, the motion starts 2 s after the marker, the 5 s
#     window completes after its 2.25 s, the log validates with --pd (the
#     checker follows the reference out and back from the anchor) and its
#     summary says the motion started. The emulated servos do not move
#     under current commands (current mode mirrors Goal Current into
#     Present Current; the position stays), so the wrist stays at the
#     anchor and the error reaches the full amplitude: at level 3 the PD
#     sits at its cap (the clamp columns are exercised). The numbers are
#     printed for the record;
#  3. the marker timeout (no ENTER) on a move run: nonzero exit, the void
#     attempt, a log valid under --pd whose PD never engaged and whose
#     motion never started;
#  R. the wrist's limits narrowed on the emulator (dxl_inspect) to
#     +-0.35 rad around its position: too little room either way for the
#     0.3 rad motion plus its 0.1 rad clearance, so at the release the
#     motion is REFUSED (one console line, move_refused=1, move_started=0)
#     and the run completes as a hold (exit 0); the limits are restored;
#  A. the wrist carried by hand while the operator supports the arm: a
#     second emulator (dxl_emu --ramp) turns the wrist 30 degrees, 0.3 s
#     after torque-on in current mode, over 0.8 s, well before the ENTER
#     (~5 s after the launch). The log shows pd_tau == 0 on every row
#     through the engaging row although q6 moved 30 degrees since row 0,
#     and the reference after the engagement is the engaging row's q6;
#     with the upper limit at 0.75 rad, the motion goes NEGATIVE from that
#     anchor (from the first posture it would have gone positive);
#  4. tampered copies of the valid logs, each refused by --pd (including
#     copies breaking the anchor=release rules and copies of a legacy
#     header), and legacy copies (the two earlier header generations)
#     still validating as "anchor at start";
#  5. (grid only) the refusals before any bus contact: x7_pd without
#     --level, with --level 0 or 4, with --feel, with the 10 s acceptance
#     window, without --loop, and on --loop grid with --level 2 or 3 or
#     --velocity-hysteresis; x7_float with --level or --move (unknown
#     options). None opens the log (and so never the port, which is opened
#     after it);
#  6. (reply only) tools/rate_limits.py reads the reply-paced PD logs and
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
  grid)
    LOOP=(--loop grid)
    # The grid loop runs level 1 only, without the hysteresis.
    MOVE_PD=(--level 1)
    MOVE_HEADLINE="wrist PD level 1: "
    MOVE_HEADER='^# pd: joint=6 level=1 kp=1.2 kd=0.1 .* vel_hyst_rad=0 vel_res_tau_s=0 .* motion=move amplitude_rad=0.3 .* anchor=release$'
    MOVE_ESTIMATE='velocity estimate default;'
    TIMEOUT_LEVEL=1
    ;;
  reply)
    LOOP=(--loop reply)
    MOVE_PD=(--level 3 --velocity-hysteresis)
    MOVE_HEADLINE="wrist PD level 3 (velocity hysteresis on): "
    MOVE_HEADER='^# pd: joint=6 level=3 kp=5 kd=0.25 .* vel_hyst_rad=0.00154932[0-9]* vel_res_tau_s=0.03 .* motion=move amplitude_rad=0.3 .* anchor=release$'
    MOVE_ESTIMATE='velocity estimate with hysteresis;'
    TIMEOUT_LEVEL=2
    ;;
  *) echo "usage: pd_smoke.sh grid|reply EMU X7_PD X7_FLOAT DXL_INSPECT OUT"
     exit 2 ;;
esac
mkdir -p "$OUT"
LINK="$OUT/tty"
LINK2="$OUT/tty2"
# x7_pd creates logs EXCLUSIVELY, so every log of a previous run goes.
rm -f "$LINK" "$LINK2" "$OUT"/*.csv "$OUT"/*.txt
EMU_PIDS=""
trap 'for p in $EMU_PIDS; do kill "$p" 2>/dev/null || true; done' EXIT

# start_emu LINK LOG [dxl_emu options]: one emulator on its own pty link.
start_emu() {
  local link="$1" log="$2"
  shift 2
  if [ "$MODE" = reply ]; then
    # Fast Sync Read needs firmware v45 or later.
    "$EMU" --link "$link" --firmware 45 "$@" >"$log" 2>&1 &
  else
    "$EMU" --link "$link" "$@" >"$log" 2>&1 &
  fi
  EMU_PIDS="$EMU_PIDS $!"
  for _ in $(seq 1 50); do
    [ -e "$link" ] && break
    sleep 0.1
  done
  [ -e "$link" ] || { echo "emulator link $link never appeared"; exit 1; }
  if [ "$MODE" = reply ]; then
    # The bounded read assumes Return Delay Time 0, as on the arm.
    for id in 2 3 4 5 6 7 8 9; do
      "$INSPECT" --port "$link" write "$id" return_delay_time 0 >/dev/null
    done
  fi
}
start_emu "$LINK" "$OUT/emu.log"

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

no_let_go() {
  if echo "$1" | after_switch | grep -Eqi "$LET_GO"; then
    echo "a line once the run was live tells the operator to let go"; exit 1
  fi
}

SUMMARY_TAIL='limiter_clamped_rows=[0-9]* limiter_gated_rows=[0-9]*$'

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
echo "$RUN" | grep -q "^From your first ENTER on, the wrist rotation joint (joint 6) is held where it is at that moment by a PD controller (level 1: Kp 1.20 Nm/rad, Kd 0.10 Nm s/rad, its torque capped at 0.50 Nm); until then, and on every other joint throughout, the arm floats" || {
  echo "missing the PD instructions"; exit 1;
}
if echo "$RUN" | grep -q "the hand rotates\|^wrist motion"; then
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
echo "$RUN" | grep -q "^  PD engaged at t=[0-9.]* s (the sample after the release marker)" || {
  echo "missing the engagement in the PD summary"; exit 1;
}
echo "$RUN" | grep -q "^  limiter on joint 6 (not the PD cap): command clamped on [0-9]* rows, soft-limit gate on [0-9]* rows" || {
  echo "missing the limiter counts in the PD summary"; exit 1;
}
no_let_go "$RUN"
python3 "$CHECK" --pd "$OUT/pd_hold.csv" >"$OUT/pd_hold.check"
cat "$OUT/pd_hold.check"
grep -q '(anchor at release, engaged at t=[0-9.]* s; hold; velocity estimate default;' \
  "$OUT/pd_hold.check"
grep -q '^# run_mode: wrist-pd$' "$OUT/pd_hold.csv"
grep -q '^# pd: joint=6 level=1 kp=1.2 kd=0.1 cap_nm=0.5 vel_tau_s=0.003 vel_hyst_rad=0 vel_res_tau_s=0 ramp_s=0.5 motion=hold amplitude_rad=0 peak_speed_rad_s=0.5 move_delay_s=2 anchor=release$' \
  "$OUT/pd_hold.csv"
tail -n 1 "$OUT/pd_hold.csv" | grep -q "^# pd_summary: clamped_updates=[0-9]* move_started=0 move_t0=-1 engaged=1 engage_t=[0-9.]* move_amplitude=0 move_refused=0 $SUMMARY_TAIL"
refused_by_float_modes "$OUT/pd_hold.csv"
echo "the wrist-PD hold log validates with --pd and is refused as float evidence"

# Phase 2: move, one ENTER: the window ends the run.
set +e
RUN=$( (sleep 4; echo) | "$PD" --config "$CONFIG" --port "$LINK" \
  "${LOOP[@]}" "${MOVE_PD[@]}" --move \
  --log "$OUT/pd_move.csv" --evaluation-time 5 15 2>&1)
RC=$?
set -e
echo "$RUN"
[ "$RC" -eq 0 ] || { echo "move run failed (exit $RC)"; exit 1; }
echo "$RUN" | grep -q "^2 s after your first ENTER the hand rotates about 17 degrees (0.3 rad) out and back, slowly (at most 0.5 rad/s), once. The direction is chosen at that ENTER from the room to the joint's limits, and announced then; with too little room either way the motion is refused and the wrist just holds" || {
  echo "missing the motion instructions"; exit 1;
}
echo "$RUN" | grep -q "^wrist motion starts at t=[0-9.]* s: the hand turns about 17 degrees in the positive direction of joint 6 and back, slowly, once" || {
  echo "missing the motion's start line"; exit 1;
}
echo "$RUN" | grep -q "^demonstration window complete (marker at .*NOT acceptance evidence) — done" || {
  echo "missing the completion message"; exit 1;
}
echo "$RUN" | grep -q "^${MOVE_HEADLINE}.*; reference motion started at t=[0-9.]* s, in the positive direction" || {
  echo "missing the PD summary"; exit 1;
}
no_let_go "$RUN"
python3 "$CHECK" --pd "$OUT/pd_move.csv" >"$OUT/pd_move.check"
cat "$OUT/pd_move.check"
grep -q "(anchor at release, engaged at t=[0-9.]* s; move of +0.3 rad from t=.*; $MOVE_ESTIMATE" \
  "$OUT/pd_move.check"
grep -q "$MOVE_HEADER" "$OUT/pd_move.csv"
tail -n 1 "$OUT/pd_move.csv" | grep -q "^# pd_summary: clamped_updates=[0-9]* move_started=1 move_t0=[0-9.]* engaged=1 engage_t=[0-9.]* move_amplitude=0.3 move_refused=0 $SUMMARY_TAIL"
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
RUN=$("$PD" --config "$CONFIG" --port "$LINK" "${LOOP[@]}" \
  --level "$TIMEOUT_LEVEL" --move --log "$OUT/pd_timeout.csv" \
  --evaluation-time 5 15 </dev/null 2>&1)
RC=$?
set -e
echo "$RUN"
[ "$RC" -ne 0 ] || { echo "expected the marker-timeout abort"; exit 1; }
echo "$RUN" | grep -q "^NO release marker within 8 s .*void attempt" || {
  echo "missing the marker-timeout message"; exit 1;
}
if echo "$RUN" | grep -q "^wrist motion"; then
  echo "the motion started or was decided without a marker"; exit 1
fi
echo "$RUN" | grep -q "^wrist PD level $TIMEOUT_LEVEL: .*; reference motion never started" || {
  echo "missing the PD summary"; exit 1;
}
echo "$RUN" | grep -q "^  PD never engaged (no release marker): the wrist floated throughout" || {
  echo "missing the engagement in the PD summary"; exit 1;
}
python3 "$CHECK" --pd "$OUT/pd_timeout.csv" >"$OUT/pd_timeout.check"
cat "$OUT/pd_timeout.check"
grep -q '(anchor at release, never engaged (no marker); move never started;' \
  "$OUT/pd_timeout.check"
tail -n 1 "$OUT/pd_timeout.csv" | grep -q "^# pd_summary: clamped_updates=0 move_started=0 move_t0=-1 engaged=0 engage_t=-1 move_amplitude=0 move_refused=0 $SUMMARY_TAIL"

# Phase R: no room either way at the anchor: the motion is refused. The
# wrist (id 8) sits at 0 rad (2048); its limits become 2048 -+ 228 pulses
# (-+0.350 rad): the start is outside the 0.05 rad margin band, but
# neither 0 + 0.4 nor 0 - 0.4 is inside them. EEPROM: torque is off
# between runs.
"$INSPECT" --port "$LINK" write 8 min_position_limit 1820 >/dev/null
"$INSPECT" --port "$LINK" write 8 max_position_limit 2276 >/dev/null
set +e
RUN=$( (sleep 4; echo) | "$PD" --config "$CONFIG" --port "$LINK" \
  "${LOOP[@]}" --level 1 --move --log "$OUT/pd_refused.csv" \
  --evaluation-time 5 15 2>&1)
RC=$?
set -e
"$INSPECT" --port "$LINK" write 8 min_position_limit 0 >/dev/null
"$INSPECT" --port "$LINK" write 8 max_position_limit 4095 >/dev/null
echo "$RUN"
[ "$RC" -eq 0 ] || { echo "refused-motion run failed (exit $RC)"; exit 1; }
echo "$RUN" | grep -q "^wrist motion refused (t=[0-9.]* s): at the release posture joint 6 is at 0.000 rad, with less than the 0.4 rad the motion needs to its limits \[-0.350, 0.350\] either way; the wrist is held there, with no motion" || {
  echo "missing the refusal line"; exit 1;
}
if echo "$RUN" | grep -q "^wrist motion starts"; then
  echo "a refused motion started"; exit 1
fi
echo "$RUN" | grep -q "^demonstration window complete (marker at .*NOT acceptance evidence) — done" || {
  echo "missing the completion message"; exit 1;
}
echo "$RUN" | grep -q "^wrist PD level 1: .*; reference motion REFUSED (less than the needed room to the joint's limits at the release posture; the wrist was held there)" || {
  echo "missing the PD summary"; exit 1;
}
no_let_go "$RUN"
python3 "$CHECK" --pd "$OUT/pd_refused.csv" >"$OUT/pd_refused.check"
cat "$OUT/pd_refused.check"
grep -q '(anchor at release, engaged at t=[0-9.]* s; move refused (no room either way at the anchor);' \
  "$OUT/pd_refused.check"
tail -n 1 "$OUT/pd_refused.csv" | grep -q "^# pd_summary: clamped_updates=0 move_started=0 move_t0=-1 engaged=1 engage_t=[0-9.]* move_amplitude=0 move_refused=1 $SUMMARY_TAIL"
echo "the motion is refused when the anchor leaves no room either way"

# Phase A: the wrist carried 30 degrees while the arm is supported, on a
# second emulator. Its upper limit is 0.750 rad (2048 + 489 pulses): from
# the first posture (0 rad) the motion would go positive, from the carried
# one (0.523 rad) only negative fits.
start_emu "$LINK2" "$OUT/emu2.log" --ramp 8:0.3:0.5235987756:0.8
grep -q "^ramp on id 8: +0.5236 rad over 0.800 s, 0.300 s after torque-on in current mode" \
  "$OUT/emu2.log"
"$INSPECT" --port "$LINK2" write 8 max_position_limit 2537 >/dev/null
set +e
RUN=$( (sleep 5; echo) | "$PD" --config "$CONFIG" --port "$LINK2" \
  "${LOOP[@]}" --level 1 --move --log "$OUT/pd_carried.csv" \
  --evaluation-time 5 15 2>&1)
RC=$?
set -e
echo "$RUN"
[ "$RC" -eq 0 ] || { echo "carried-wrist run failed (exit $RC)"; exit 1; }
echo "$RUN" | grep -q "^wrist motion starts at t=[0-9.]* s: the hand turns about 17 degrees in the negative direction of joint 6 and back, slowly, once" || {
  echo "missing the negative motion's start line"; exit 1;
}
no_let_go "$RUN"
python3 "$CHECK" --pd "$OUT/pd_carried.csv" >"$OUT/pd_carried.check"
cat "$OUT/pd_carried.check"
grep -q '(anchor at release, engaged at t=[0-9.]* s; move of -0.3 rad from t=' \
  "$OUT/pd_carried.check"
tail -n 1 "$OUT/pd_carried.csv" | grep -q "^# pd_summary: clamped_updates=0 move_started=1 move_t0=[0-9.]* engaged=1 engage_t=[0-9.]* move_amplitude=-0.3 move_refused=0 $SUMMARY_TAIL"
# From the log: no correction at capture although the wrist moved about
# 30 degrees since row 0, and the reference after the engagement is the
# engaging row's q6 until the motion starts.
python3 - "$OUT/pd_carried.csv" <<'EOF'
import csv
import math
import sys
lines = open(sys.argv[1]).read().splitlines()
rows = list(csv.DictReader(ln for ln in lines if not ln.startswith("#")))
summary = dict(tok.split("=") for tok in lines[-1].split(":", 1)[1].split())
k_marker = next(k for k, r in enumerate(rows) if r["released"] == "1")
e = k_marker + 1
t_marker = float(rows[k_marker]["t"])
carried = float(rows[e]["q6"]) - float(rows[0]["q6"])
assert abs(carried - math.radians(30.0)) <= 2e-3, (
    f"q6 moved {carried:.6f} rad between row 0 and the engaging row, not "
    "30 degrees (did the marker come before the ramp ended?)")
moving = [k for k in range(e + 1) if float(rows[k]["pd_tau"]) != 0.0]
assert not moving, f"PD torque before or at the engagement on rows {moving}"
held = [r for r in rows[e:] if float(r["t"]) < float(summary["move_t0"])]
assert len(held) > 10, "too few rows between the engagement and the motion"
stale = [r["t"] for r in held if r["pd_q_ref"] != rows[e]["q6"]]
assert not stale, f"reference not the engaging row's q6 at t={stale[:3]}"
print(f"carried run: q6 moved {carried:.6f} rad "
      f"({math.degrees(carried):.1f} degrees) between row 0 and the "
      f"engaging row (t={rows[e]['t']}, marker {t_marker}); pd_tau 0 on all "
      f"{e + 1} rows through it; reference {rows[e]['q6']} (its q6) on the "
      f"{len(held)} rows until the motion, which went "
      f"{float(summary['move_amplitude']):+g} rad")
EOF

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
footer = lines[tail:]
col = {c: i for i, c in enumerate(columns)}
marker = next((k for k, r in enumerate(rows) if r[col["released"]] == "1"),
              None)
# The middle of the rows the law governs: after the engaging row (the row
# after the marker; every logged run here has a marker and rows after it).
engaged = marker + 2
middle = engaged + (len(rows) - engaged) // 2
if what == "tau_over_cap":
    rows[middle][col["pd_tau"]] = "0.6000"
elif what == "clamped_flag_set":
    k = next(k for k, r in enumerate(rows)
             if k > engaged + 10 and abs(float(r[col["pd_tau"]])) < 0.4)
    rows[k][col["pd_clamped"]] = "1"
elif what == "clamped_flag_cleared":
    # Deep in the saturation, where the law alone refuses it.
    ks = [k for k, r in enumerate(rows) if r[col["pd_clamped"]] == "1"]
    rows[ks[len(ks) // 2]][col["pd_clamped"]] = "0"
elif what == "q_ref_drift":
    for r in rows[middle:]:
        r[col["pd_q_ref"]] = f"{float(r[col['pd_q_ref']]) + 1e-3:.6f}"
elif what == "first_tau":
    rows[0][col["pd_tau"]] = "0.0100"
elif what == "law_off":
    # A feedback torque within the cap that is not the law's, early in the
    # motion (below the cap at every level).
    t0 = float(next(t.split("=")[1] for t in footer[-1].split()
                    if t.startswith("move_t0=")))
    k = next(k for k, r in enumerate(rows) if float(r[col["t"]]) > t0
             and 0.01 < abs(float(r[col["pd_tau"]])) < 0.4)
    rows[k][col["pd_tau"]] = f"{float(rows[k][col['pd_tau']]) + 0.01:.4f}"
elif what == "pre_marker_tau":
    rows[marker // 2][col["pd_tau"]] = "-0.0100"
elif what == "late_move":
    # The reference moves before the marker + 2 s.
    t_marker = float(rows[marker][col["t"]])
    k = next(k for k, r in enumerate(rows)
             if float(r[col["t"]]) > t_marker + 1.0)
    rows[k][col["pd_q_ref"]] = f"{float(rows[k][col['pd_q_ref']]) + 0.01:.6f}"
elif what == "marker_row_tau":
    # Feedback in the marker's own cycle (the PD engages at the next).
    rows[marker][col["pd_tau"]] = "0.0100"
elif what == "engage_row_tau":
    # Feedback at capture: the engaging sample's own correction is zero.
    rows[marker + 1][col["pd_tau"]] = "0.0100"
elif what == "pre_marker_q_ref":
    # A reference other than the row's own position before the release.
    k = marker // 2
    rows[k][col["pd_q_ref"]] = f"{float(rows[k][col['q6']]) + 1e-3:.6f}"
elif what == "stale_anchor":
    # The reference left at the first row's posture (where a PD anchored
    # at the start would hold) after the engaging row.
    for r in rows[marker + 2:]:
        if float(r[col["pd_dq_ref"]]) == 0.0:
            r[col["pd_q_ref"]] = rows[0][col["q6"]]
elif what == "engage_t_late":
    keys = footer[-1].split()
    footer[-1] = " ".join(
        f"engage_t={float(t.split('=')[1]) + 0.01:.6f}"
        if t.startswith("engage_t=") else t for t in keys)
else:
    raise SystemExit(f"unknown tampering {what}")
out = lines[:head + 1] + [",".join(r) for r in rows] + footer
open(dst, "w").write("\n".join(out) + "\n")
EOF
}
GOOD="pd_hold pd_move pd_timeout pd_refused pd_carried"
BAD=""
# bad NAME SOURCE TAMPERING: a tampered copy of SOURCE.csv.
bad() {
  tamper "$OUT/$2.csv" "$OUT/$1.csv" "$3"
  BAD="$BAD $1"
}
# bad_sed NAME SOURCE SED-EXPRESSION...
bad_sed() {
  local name="$1" src="$2"
  shift 2
  sed "$@" "$OUT/$src.csv" >"$OUT/$name.csv"
  BAD="$BAD $name"
}
bad bad_tau_over_cap pd_hold tau_over_cap
bad bad_clamped_set pd_hold clamped_flag_set
if [ "$MODE" = reply ]; then
  # Only level 3 (reply) reaches the cap on the emulator.
  bad bad_clamped_cleared pd_move clamped_flag_cleared
fi
bad bad_q_ref_drift pd_hold q_ref_drift
bad bad_first_tau pd_hold first_tau
bad bad_law_off pd_move law_off
bad bad_late_move pd_move late_move
bad_sed bad_level pd_hold 's/^# pd: joint=6 level=1 /# pd: joint=6 level=2 /'
bad_sed bad_kp pd_hold 's/^\(# pd: .*\) kp=1.2 /\1 kp=1.3 /'
bad_sed bad_cap pd_move 's/^\(# pd: .*\) cap_nm=0.5 /\1 cap_nm=0.6 /'
bad_sed bad_move_started pd_move \
  's/^\(# pd_summary: .*\) move_started=1 /\1 move_started=0 /'
bad_sed bad_clamped_count pd_move \
  's/^# pd_summary: clamped_updates=\([0-9]*\) /# pd_summary: clamped_updates=1\1 /'
bad_sed bad_no_summary pd_move '/^# pd_summary: /d'
bad_sed bad_run_mode pd_hold 's/^# run_mode: wrist-pd$/# run_mode: demonstration/'
# the velocity estimate: an unknown hysteresis, and half of the pair
bad_sed bad_hyst pd_hold 's/^\(# pd: .*\) vel_hyst_rad=0 /\1 vel_hyst_rad=0.002 /'
bad_sed bad_res_only pd_hold \
  's/^\(# pd: .*\) vel_res_tau_s=0 /\1 vel_res_tau_s=0.03 /'
if [ "$MODE" = reply ]; then
  bad_sed bad_res_tau pd_move \
    's/^\(# pd: .*\) vel_res_tau_s=0.03 /\1 vel_res_tau_s=0 /'
fi
bad_sed bad_one_key pd_hold 's/^\(# pd: .*\) vel_res_tau_s=0 /\1 /'
# anchor=release: feedback before or at the engagement, a stale or wrong
# reference, a wrong engagement time, contradictory motion outcomes,
# limiter counts that disagree with the rows, and broken headers
bad bad_pre_marker_tau pd_hold pre_marker_tau
bad bad_marker_row_tau pd_hold marker_row_tau
bad bad_engage_row_tau pd_hold engage_row_tau
bad bad_pre_marker_q_ref pd_hold pre_marker_q_ref
bad bad_stale_anchor pd_carried stale_anchor
bad bad_engage_t pd_hold engage_t_late
bad_sed bad_engaged_cleared pd_hold \
  's/^\(# pd_summary: .*\) engaged=1 /\1 engaged=0 /'
bad_sed bad_engaged_set pd_timeout \
  's/^\(# pd_summary: .*\) engaged=0 /\1 engaged=1 /'
bad_sed bad_refused_and_started pd_move \
  's/^\(# pd_summary: .*\) move_refused=0 /\1 move_refused=1 /'
bad_sed bad_refused_on_hold pd_hold \
  's/^\(# pd_summary: .*\) move_refused=0 /\1 move_refused=1 /'
bad_sed bad_refused_cleared pd_refused \
  's/^\(# pd_summary: .*\) move_refused=1 /\1 move_refused=0 /'
bad_sed bad_refused_started pd_refused \
  's/^\(# pd_summary: .*\) move_started=0 /\1 move_started=1 /'
bad_sed bad_amplitude_flipped pd_move \
  's/^\(# pd_summary: .*\) move_amplitude=0.3 /\1 move_amplitude=-0.3 /'
bad_sed bad_header_signed pd_carried \
  's/^\(# pd: .*\) amplitude_rad=0.3 /\1 amplitude_rad=-0.3 /'
bad_sed bad_limiter_clamped pd_hold \
  's/^\(# pd_summary: .*\) limiter_clamped_rows=\([0-9]*\) /\1 limiter_clamped_rows=1\2 /'
bad_sed bad_limiter_gated pd_hold \
  's/^\(# pd_summary: .*\) limiter_gated_rows=\([0-9]*\)$/\1 limiter_gated_rows=1\2/'
bad_sed bad_anchor_value pd_hold 's/^\(# pd: .*\) anchor=release$/\1 anchor=start/'
bad_sed bad_anchor_no_estimator pd_hold \
  's/^\(# pd: .*\) vel_hyst_rad=0 vel_res_tau_s=0 /\1 /'
bad_sed bad_mixed_generation pd_hold 's/^\(# pd: .*\) anchor=release$/\1/'

# The two earlier header generations (anchor at start: the wrist sittings
# of 2026-11-30, the first without the estimator keys, the second with
# them), made from the hold log: no anchor key, the summary's first three
# keys. On the emulator the wrist never moves, so the hold's rows satisfy
# the anchor-at-start rules too (no feedback anywhere).
LEGACY2=(-e 's/^\(# pd: .*\) anchor=release$/\1/'
         -e 's/^\(# pd_summary: .* move_t0=-1\) engaged=.*$/\1/')
sed "${LEGACY2[@]}" "$OUT/pd_hold.csv" >"$OUT/legacy2_hold.csv"
sed "${LEGACY2[@]}" -e 's/^\(# pd: .*\) vel_hyst_rad=0 vel_res_tau_s=0 /\1 /' \
  "$OUT/pd_hold.csv" >"$OUT/legacy_hold.csv"
for legacy in legacy_hold legacy2_hold; do
  if cmp -s "$OUT/pd_hold.csv" "$OUT/$legacy.csv"; then
    echo "the legacy header was not produced ($legacy)"; exit 1
  fi
  python3 "$CHECK" --pd "$OUT/$legacy.csv" >"$OUT/$legacy.check"
  cat "$OUT/$legacy.check"
  grep -q '(anchor at start; hold; velocity estimate default;' \
    "$OUT/$legacy.check"
done
grep -q '^# pd: joint=6 level=1 kp=1.2 kd=0.1 cap_nm=0.5 vel_tau_s=0.003 ramp_s=0.5 motion=hold amplitude_rad=0 peak_speed_rad_s=0.5 move_delay_s=2$' \
  "$OUT/legacy_hold.csv"
tail -n 1 "$OUT/legacy_hold.csv" | grep -q '^# pd_summary: clamped_updates=[0-9]* move_started=0 move_t0=-1$'
echo "wrist-PD logs of both earlier header generations validate (anchor at start)"
# ... and the anchor-at-start rules still refuse what they refused.
bad bad_legacy_first_tau legacy_hold first_tau
bad bad_legacy_q_ref_drift legacy2_hold q_ref_drift
bad_sed bad_legacy_new_summary legacy_hold \
  's/^\(# pd_summary: .*\)$/\1 engaged=1/'

for b in $BAD; do
  for good in $GOOD legacy_hold legacy2_hold; do
    if cmp -s "$OUT/$good.csv" "$OUT/$b.csv"; then
      echo "$b.csv: the tampering changed nothing"; exit 1
    fi
  done
  if WHY=$(python3 "$CHECK" --pd "$OUT/$b.csv" 2>&1); then
    echo "$b.csv validated with --pd"; exit 1
  fi
  echo "$b.csv refused: $(echo "$WHY" | tail -n 1)"
done
echo "tampered wrist-PD logs correctly refused"

if [ "$MODE" = grid ]; then
  # Phase 5: refusals before any bus contact. Each exits before opening its
  # log (the port is opened after it): no log file, no "bus:" line; and the
  # port named is one that does not exist. Cases about another option name
  # their loop, so that each is refused for its own reason.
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
  refuse "x7_pd requires --level N" "$PD" --loop grid
  refuse "x7_pd requires --level N" "$PD" --loop grid --move
  refuse "--level must be one of the wrist PD's gain levels 1..3, not 0" \
    "$PD" --loop grid --level 0
  refuse "--level must be one of the wrist PD's gain levels 1..3, not 4" \
    "$PD" --loop grid --level 4
  refuse "--level requires a value" "$PD" --loop grid --level --move
  refuse "x7_pd has no feel-check mode" "$PD" --loop grid --level 1 --feel
  refuse "x7_pd refuses the 10 s evaluation window" "$PD" --loop grid \
    --level 1 --evaluation-time 10 30
  # The loop is required, and the grid loop runs level 1 only, without the
  # hysteresis (the reply loop's runs above accept level 3 with it).
  refuse "x7_pd requires --loop grid or --loop reply" "$PD" --level 1
  refuse "x7_pd requires --loop grid or --loop reply" "$PD" --level 3 \
    --move --velocity-hysteresis
  refuse "x7_pd --loop grid runs --level 1 only, not --level 2" "$PD" \
    --loop grid --level 2
  refuse "x7_pd --loop grid runs --level 1 only, not --level 3" "$PD" \
    --loop grid --level 3 --move
  refuse "x7_pd --loop grid refuses --velocity-hysteresis" "$PD" \
    --loop grid --level 1 --velocity-hysteresis
  refuse "unknown argument: --level" "$FLOAT" --level 1
  refuse "unknown argument: --move" "$FLOAT" --move
  refuse "unknown argument: --velocity-hysteresis" "$FLOAT" \
    --velocity-hysteresis
  echo "x7_pd and x7_float option refusals before any bus contact OK"
else
  # Phase 6: rate_limits.py reads the reply-paced PD logs (five more
  # columns, the summary line after the footer).
  for log in pd_hold pd_move pd_refused pd_carried; do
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
