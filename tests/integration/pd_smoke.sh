#!/usr/bin/env bash
# x7_pd (a joint PD on x7_float's skeleton: the wrist, or with --joint elbow
# the elbow; phase J, the joints mode, the other joints; phase W, the all
# mode, every arm joint at once) end to end over the
# dxl_emu pty, on one loop per invocation: grid (the 100 Hz loop) or reply
# (the near-1 kHz reply-paced loop), with the vendor-scale config the app
# requires; joints runs phase J alone, on the reply-paced loop, and all
# phase W alone, on the same loop. As in x7_float, no output ever
# tells the operator to let go. The PD engages at the release marker (the
# sample after it anchors the reference); the logs say anchor=release, and
# carry the motion stop's lines (a "# motion_stop:" header line, a
# "# motion_stop_summary:" last line): every clean phase below says
# stopped=0, armed=1 (armed=0 without a marker).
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
#  E. (reply only) the elbow (--joint elbow): a hold at level 1 ended by the
#     operator, and a move at level 3 with the elbow's own upper limit
#     narrowed to 0.25 rad (too little for its 0.2 rad motion plus the
#     0.1 rad clearance), so the direction chosen from the anchor and the
#     elbow's limits is NEGATIVE (the wrist's limits would give positive).
#     The console names the elbow (joint 3, servo ID 5) and the forearm's
#     swing; the logs say elbow-pd and joint=3 and validate with --pd;
#  S. the motion stop, with good communications, each on its own emulator
#     (dxl_emu --ramp: a hand carrying a FLOATING joint after the release
#     marker; the ramp starts 5.5 s of emulator time after torque-on, which
#     runs no faster than the wall clock, the ENTER 4 s after the launch):
#     joint 4 carried 40 degrees over 2 s (0.35 rad/s, far below the speed
#     limit) stops the run on displacement at 30 degrees; joint 2 moved
#     0.4 rad in 0.1 s (inside 30 degrees) stops it on speed. Each run
#     prints the closing block naming the joint (and, on the reply loop
#     only, one MOTION STOP line in the tripping cycle: the grid loop
#     writes none there), exits 1, and its log validates with --pd (the
#     timing section too) and says stopped=1 with that kind and joint. On
#     the reply loop the displacement case runs the elbow PD, the speed
#     case the wrist's;
#  L. a soft limit crossed between the startup posture check and the
#     release marker (gate-2 review): the wrist carried as in A, its upper
#     limit at 0.350 rad, so the anchor (0.523 rad) is outside it. The
#     motion is REFUSED although the inward direction has room at its far
#     end (its return leg would end outside the limit); the run completes
#     as a hold;
#  B. the motion stop with a stalled console (gate-2 review):
#     stalled_reader.py stops reading at the marker's acknowledgement and
#     fills the pipe; S's displacement then trips the stop. The log's
#     closing summary, written after the verified shutdown, must appear
#     while the console is still unread; no DEADMAN, no shutdown fault;
#  C. (reply only) the elbow's candidate A (--joint elbow --level A:
#     elbow_pd::kCandidateA, Kp 8 and Kd 0.25 outside the ladder, with its
#     own 1.0 Nm cap), each run on a fresh emulator:
#     C1. a hold ended by the operator's second ENTER (exit 0, the verified
#         shutdown), with the arm placed where the elbow's gravity term is
#         large: before the run the elbow (id 5) is driven in position mode
#         (dxl_inspect) to -pi/2 (the forearm horizontal, every other joint
#         at 0; a gravity term of 1.16 to 1.33 Nm). A hand carries the
#         FLOATING elbow from 1.5 s after torque-on (dxl_emu --ramp, +0.5
#         rad over 5 s, through the release marker and the gain ramp), and
#         then back, -0.65 rad over 2 s from 7.5 s: from the anchor (the
#         engaging row's q3, about 0.18 rad along the first ramp) the elbow
#         is carried beyond +-0.125 rad, where Kp times the error passes the
#         cap, on either side. The console's headline, gains, cap and A's
#         two sentences, the "# pd:" line (level=A kp=8 kd=0.25 cap_nm=1)
#         and the checker's verdict name candidate A (the ladder's elbow
#         hold above still says 0.50 Nm and cap 0.5). From the rows: no
#         feedback through the engaging row, the reference at the engaging
#         row's q3 from then on, the feedback scaled in over the 0.5 s ramp,
#         pd_tau exactly +1.0000 and -1.0000 with pd_clamped where Kp x
#         error + Kd x velocity passes 1.0 Nm and that law between, the
#         gravity term (tau_request3 - pd_tau) at least 1.0 Nm on every
#         saturated row, and the limiter leaving g +- 1.0 alone: clamped3
#         and gated3 0 on every row, limiter_clamped_rows=0
#         limiter_gated_rows=0, and each goal_cnt3 the wire's conversion of
#         the total request it applies, below the elbow's configured
#         current limit (config/crane_x7_vendor_scale.toml and the servo's
#         Current Limit register, as CraneX7::limitCurrents applies them);
#         the elbow stays inside its position limits (-161 to 0 degrees);
#     C1d. the step on the encoder grid (--velocity-hysteresis
#         --rest-on-grid --step positive, the elbow never moved) with
#         --gains kp=12,kd=0.3,cap=1.5: the console says the elbow runs with
#         its OWN gains, gives them and names candidate A's they replace,
#         and never quotes candidate A's figures as the run's; "# pd:"
#         carries them at level=A and ends with gains=own after
#         ref_grid_rad; pd_tau reaches the run's 1.5 Nm cap and no more; the
#         checker names the run's own gains, pd_phases.py reads the step
#         and pd_step.py measures it with no figure (exit 4, NONE);
#     C2. the motion stop at A, as S2 does it with the ladder: the elbow
#         itself moved 0.4 rad in 0.1 s after the release (4 rad/s) stops
#         the run on speed, with the MOTION STOP line, the closing block,
#         the verified shutdown and exit 1;
#     C3. C1's run and row checks with the elbow's gravity term NEGATIVE
#         (the headroom with the gravity compensation added in either
#         direction): the shoulder tilt (id 3) placed at +pi/2 and the
#         elbow at -0.199 rad, so the forearm points the other way (a
#         gravity term of -1.10 to -1.32 Nm), the ramps mirrored (-0.4 rad
#         over 4 s from 2.0 s, then +0.55 rad over 2 s from 7.5 s), q3
#         within -0.60 and -0.05 rad;
#  D. (reply only) candidate A's reference step (--joint elbow --level A
#     --step positive|negative: elbow_pd::kCandidateAStepRad, 10 degrees,
#     all at once, kCandidateAStepDelayS = 8 s after the marker), each run
#     on a fresh emulator with the elbow placed at -pi/2 unless said
#     otherwise. Every run's console carries A's two sentences and the
#     step's five (the step, the forearm's swing or the PD pushing on, hands
#     off until it rests, the refusal with too little room, and the step
#     taken only if the elbow stayed within 1 count of where it was at the
#     first ENTER for the last 0.5 s before it), and its log the "# pd:"
#     line with motion=step amplitude_rad=0.174532925 ... move_delay_s=8 and
#     validates with --pd:
#     D1. positive, the second ENTER 12 s after the first: a hand
#         (dxl_emu --ramp) carries the elbow +0.17 rad over 0.2 s from
#         about 0.1 s after the step. From the rows: pd_tau exactly 0
#         through the engaging row, the law in the hold, pd_q_ref the
#         anchor until the first row whose run time (by the feedback
#         stamps) is after the marker's + 8 s and anchor + 10 degrees from
#         that row on, pd_dq_ref 0, pd_tau +1.0000 with pd_clamped from that
#         row while the elbow stays and until Kp x error less Kd x speed
#         comes within the cap, then the law to the end (at the cap again on
#         a few rows where the velocity estimate's encoder-count flicker
#         takes the law past it, never once the error is within the cap's
#         0.125 rad); one step line in
#         that row's cycle, the summary's move_started=1
#         move_amplitude=0.174532925 move_refused=0, the limiter never on
#         the elbow, the operator's end (exit 0) and the checker's "step of
#         +0.174533 rad";
#     D2. negative, the elbow never moved: -1.0000 with pd_clamped on every
#         row from the step to the operator's end (exit 0);
#     D3. refused: the elbow's upper limit at 0 rad and the elbow at -8
#         degrees (within 15 degrees of it), so a positive step has no room:
#         the refusal line, move_refused=1, the reference at the anchor on
#         every row, "step refused" in the checker's verdict;
#     D4. the motion stop after the step (the elbow moved 0.4 rad in 0.1 s
#         from about 0.1 s after it): the step's line, then the MOTION STOP
#         line, the closing block, the verified shutdown, exit 1, and the
#         checker's verdict;
#     D5 to D7: the step's rest check (JointPd::startStep, reviewer
#         2026-12-03: taken only when every reading of the elbow in the
#         0.5 s up to and including the deciding update lay within 1 count
#         of the anchor's), each positive and ended by the operator (exit
#         0). D1 to D4 above are at rest on the anchor at the step, so each
#         is taken (or refused before it) as before;
#     D5. still but off the anchor: the elbow carried +0.0874 rad (57
#         counts, 5 degrees) about 2 s after the release and left there,
#         at rest long before the step's time. The step is NOT taken: one
#         console line "elbow reference step NOT taken at t=... s: the
#         elbow was not within 1 count of where it was at your first ENTER
#         for the 0.5 s before (57 counts away at the step's time); it is
#         held there, with no step", no step line, the closing summary in
#         words; pd_q_ref
#         the anchor on every row, pd_tau the hold's law on every row (8 x
#         57 counts = -0.6995 Nm, never capped, the same string on every row
#         from before the window to the end: no jump at the step's time),
#         move_started=0 move_refused=2 with the step's time and signed
#         step, and the checker's "step not taken (not at rest: 57 counts
#         away)";
#     D6. moving at the step's time: the elbow on its anchor's count until a
#         slow ramp (2.5 counts per 0.1 s) began about 0.3 s before the
#         step's time (asserted from the stamps: within its 0.5 s window),
#         still moving at it: D5's record, with the line's count the
#         deciding row's distance;
#     D7. back in the band in time: the elbow carried 5 counts off early
#         and back onto the anchor's count about 1.4 s before the step's
#         time (asserted: more than 0.5 s), then carried as in D1 after the
#         step: the step IS taken, with D1's console, summary, rows and
#         verdict;
#     T. (reply only) candidate A following a recorded motion (--level A
#         --track FILE.zvs, the fixtures written by track_fixture into OUT),
#         each run on a fresh emulator whose servos do not move under
#         current. Its logs are read here (track_rows: greps and Python),
#         then each accepted by check_float_log.py --pd with its outcome in
#         the summary line and read by pd_phases.py (the phases from
#         pd_track_state) and pd_track.py (its outcome line), through uv;
#         they stay out of GOOD;
#     T1. the elbow placed on the first frame, the motion within 10 degrees
#         of it: the console's track lines in order (set, home move, waiting,
#         motion started, motion over), the operator's end; "# track:" and
#         "# track_summary:" (state 5, no arrival or loss joint), the nine
#         columns with pd_track_state 0, 1, 2, 3, 4, 5 in order,
#         pd_tau_applied the bounded sum of pd_tau and pd_tau_ff and
#         pd_tau_ff the bounded sum of its terms on every row, and every
#         other joint's tau_request C1's hold at the same posture;
#     T2. placed 8 degrees off: NOT ARRIVED (position, state 6), the
#         reference the deciding row's reading from it on; with joint 4
#         carried 35 degrees slowly after the release (T6b): no motion stop;
#     T3. the motion 40 degrees away: TRACK LOST during it (state 7), the
#         feedback at its cap and the feedforward on top of it before the
#         hold (inside the effort limit), the reference the deciding row's
#         reading from it on;
#     T4. placed 30 degrees off: TRACK LOST during the home move;
#     T5. refused at the marker, held, no track: the anchor outside the
#         servo's soft limits (an upper limit register set to -60 degrees,
#         the elbow carried 40 degrees before the release), and a window too
#         short for the home move (the smallest the CLI accepts, from its
#         own refusal, the elbow 30 degrees off);
#     T5c. refused right after the activation: the elbow's upper limit
#         register at -74.97 degrees, less than 10 degrees above the
#         column's top: "(the servo's)" in the refusal, exit 1, no switch to
#         current mode and no row, every servo in position mode with torque
#         off afterwards;
#     T6a. --speed-stop 2 and the elbow moved at 4 rad/s during the rest:
#         the speed stop (exit 1, the closing block), the track's own limits
#         in the instructions and the header;
#     T7. tampered copies of T1's log, each refused by --pd for its own
#         reason: pd_tau_applied or pd_tau_ff 1e-6 off on one row, a rest
#         row put back to pending (an illegal pd_track_state change),
#         displacement_rad=1 on the motion stop's line, the "# track:" line
#         removed, effort_limit_nm=2, ff_friction_nm=0.3 (neither the
#         setting nor its earlier value), ff_friction_nm=0.5 (the earlier
#         value, which the rows then contradict), and the summary's
#         motion_t0 10 ms late;
#  4. tampered copies of the valid logs, each refused by --pd (including
#     copies breaking the anchor=release rules, the motion stop's lines and
#     its recomputation from the rows, the elbow's table, candidate A's
#     header (cap_nm=0.5, kp=1.5, joint 6 as the elbow's log, the elbow's
#     gains and cap as the wrist's candidate A, motion=move, level=4, and a
#     ladder log relabelled level=A),
#     candidate A's step log (relabelled level 3 or the wrist's level 1,
#     amplitude_rad=0.2, move_delay_s=2, the stepped rows one row early or
#     late, a row put back at the anchor, a drift, the summary's sign
#     flipped, motion=hold, and a refused step's log whose reference steps
#     anyway), the step's rest check (D1's log with one reading 2 counts
#     off within the 0.5 s before the step, D5's with every reading on the
#     anchor, D5's relabelled move_refused=1, D1's relabelled
#     move_refused=2, and candidate A's hold relabelled move_refused=2),
#     gains=own on the wrist's level 1 hold (x7_pd --gains is candidate
#     A's only), each for its own reason, and copies of a legacy header),
#     and
#     legacy copies (the three earlier header generations) still
#     validating: "anchor at start" for the first two, "anchor at release"
#     without the motion stop for the third;
#  5. (grid only) the refusals before any bus contact: x7_pd without
#     --level, with --level 0 or 4, with --feel, with the 10 s acceptance
#     window, without --loop, and on --loop grid with --level 2 or 3 or
#     --velocity-hysteresis; --joint with another value, without one or
#     twice; --joint elbow on the grid loop or without a loop, with
#     --velocity-hysteresis at a ladder level, with --level 4 or with
#     --feel; --level A with --move (on the wrist and the elbow), with
#     --breakaway, or on the grid loop (the wrist's and the
#     elbow's), and --level a or AA on the elbow; --step at --level 1, 2,
#     3 or without a level (on the elbow and at the wrist's level 1), on
#     the wrist's grid loop, with --move, with --breakaway, with another
#     word, without one, or twice; --track with --step, --move
#     or --breakaway, at a gain level or without one (on the elbow and at
#     the wrist's level 1), on the grid loop (the wrist's and the elbow's),
#     without a value or twice, a missing file, frames not evenly
#     spaced, the elbow's column within 10 degrees of a limit, a reference
#     faster than half the speed stop (the default's and --speed-stop
#     1.5's), a window too short; --speed-stop without --track, out of
#     [0.5, 4], not a number, without a value or twice; --gains twice,
#     without a value, with an empty list, an item without '=' or an empty
#     one, an unknown key, a key twice, a value that is not a finite number
#     or outside the joint's bounds (kp, kd and cap on a large and a small
#     joint, ff_friction and effort in a track, ff_lift on the tilt's
#     track), at a gain level (the elbow's and the wrist's on the grid
#     loop), with --breakaway, ff_friction, effort, ff_lift or ff_lower
#     without --track, ff_lift on a small joint's track (not offered), a
#     track's effort limit below the cap (not given, and given), and a list
#     that changes nothing;
#     --lift-only without --step (a hold, a move, a gain level), on the
#     elbow and the pan, with --track, with --breakaway, with a gain
#     level's step, or twice; x7_float with --level, --move, --joint,
#     --step, --track, --speed-stop, --gains or --lift-only (unknown
#     options). None opens the log (and so never the port, which is opened
#     after it); two valid --gains commands (a hold, and a step on the grid
#     with the hysteresis) and two valid --lift-only commands (the tilt's
#     step either way, the negative one with the hysteresis, the grid and
#     --gains) reach the port;
#  6. (reply only) tools/rate_limits.py reads the reply-paced PD logs (the
#     elbow's and candidate A's holds too) and calls their ends normal, and
#     tools/pd_phases.py reads candidate A's C1 and C2 logs (the stopped
#     one's MOTION STOP line); tools/pd_phases.py, pd_hold.py and
#     pd_step.py read D1 to D7's step logs.
#  J. (joints only: nothing above runs in this mode) candidate A on every
#     arm joint but the elbow (x7_pd --joint pan, tilt, twist, forearm,
#     flex or wrist --level A: the joint's row of arm_pd::kJoints), on the
#     reply-paced loop, each run on a fresh emulator whose servos do not
#     move under current. Per joint:
#     J1. a hold ended by the operator 8 s after the first ENTER;
#     J2. a positive --step of the joint's own size (10 degrees on the
#         tilt, 5 on the other five), the joint never moved: the
#         feedback at Kp times the step, bounded by the cap, from the step
#         to the operator's end 13 s after the first ENTER;
#     J2b. on the pan only, the negative --step with
#         --velocity-hysteresis --rest-on-grid: the stepped reference 57
#         encoder counts from the anchor, the log read by the checker,
#         pd_phases.py and pd_step.py;
#     J2c. on the pan only, the hold with --gains kd=0.125
#         --velocity-hysteresis: the console says the pan runs with its OWN
#         gains, gives them and names candidate A's they replace (never
#         quoting candidate A's as the run's), "# pd:" ends with gains=own,
#         the checker names the run's own gains, pd_phases.py and
#         pd_hold.py read the log;
#     J3. a --track of a small recorded motion of the joint's own column
#         (joint_track_fixture: from -22.5 degrees, 8 degrees up and back,
#         at least 67 degrees from every joint's limits), the servo placed
#         on its first frame: followed to its end (COMPLETED);
#     J3b. on the pan only, J3's track with --gains
#         kp=16,cap=2,ff_friction=0.4,effort=3: as J2c, the effort limit the
#         console quotes the run's, "# track:" carrying the friction level
#         and the effort limit in force, the checker replaying them, and
#         pd_track.py reading the log (COMPLETED);
#     J3c. on the tilt only, J3's track with --gains
#         ff_friction=0.05,ff_lift=0.4,ff_lower=0.27 (the friction level
#         that follows the load): the emulated tilt stays on its first
#         frame, so its gravity term stays far from 0 while the reference
#         goes up and back and both shares act; the console names the
#         shares, "# track:" ends with them, the checker recomputes every
#         row's level from its gravity term (tau_request1 - pd_tau_applied)
#         and names them, and a check of the rows here finds both shares
#         acting (COMPLETED).
#     Each run's console names the joint (its part, and its servo ID but
#     on the wrist, whose texts never named it), its candidate A's gains
#     and cap, and what a step does; "# run_mode:" is <name>-pd, "# pd:"
#     carries the joint and its table's gains and cap, "# track:" its four
#     feedforward figures; each log is accepted by check_float_log.py --pd
#     with the outcome in its verdict, refused as float evidence by every
#     float mode, and read by pd_phases.py (the joint named) and the
#     fitting tool: pd_hold.py scores the wrist and gives a joint without
#     pass figures no verdict (exit 4, NONE), pd_step.py gives none on any
#     of the six, pd_track.py reports the outcome naming the joint;
#     J4. the tilt placed 8 degrees off its first frame: NOT ARRIVED, the
#         tilt held, through the checker, pd_phases.py and pd_track.py;
#     J6. the tilt's --step positive --lift-only, the whole arm placed at
#         two recorded release postures: forward (the step lifts against
#         gravity at the engagement and at its time: set and taken, "# pd:"
#         ending with lift_only=1, "# pd_lift:" with both decisions a lift,
#         the checker tying them to the engaging and the deciding row) and
#         backward (one refusal line with the reading, +43.7 degrees, and
#         the gravity term, -0.51 Nm, both the engaging row's;
#         move_refused=1, no step, the step's time not evaluated), each
#         read by the checker, pd_hold.py, pd_phases.py, pd_step.py and
#         pd_osc.py; forward again with --gains, the hysteresis and the
#         grid (the three optional "# pd:" keys in their order, the
#         checker's lift on a log with its own gains); and two steps set as
#         lifts at the engagement but dropped at their time as not a lift
#         (the reviewer's re-evaluation, 2026-12-08: move_refused=3, one
#         "NOT taken" line with both values, no step row), each through the
#         checker and the four tools: the tilt one count below zero
#         (forward arm, gravity term about +1.28 Nm) carried one count up
#         to zero by dxl_emu --ramp before the rest window (at rest: one
#         count is inside the band), and the tilt 6 counts forward with the
#         forearm swung from in front of the tilt's axis to behind it by a
#         ramp of the upper-arm twist (80.4 to 100.4 degrees: its gravity
#         term from about +0.23 to -0.21 Nm). Every J6 instruction text
#         has the sentence that the lift is checked again at the step's
#         time;
#     J5. tampered copies of the forearm's logs, each refused by --pd with
#         its own whole message: kp=6, ff_friction_nm=0.06, the elbow's
#         earlier ff_friction_nm=0.5 (accepted on the elbow only), the pan's
#         gains and cap, the pan's four feedforward figures, run_mode
#         flex-pd, the large joints' 10 degree step, and level=1 (the
#         forearm has no ladder); and of the pan's: J2c's log without
#         gains=own, J1's with it (nothing changed), J2c's with kd=1.5
#         (beyond the bounds), J3b's with effort_limit_nm=1.5 (below its
#         cap), and J2c's with gains=own not the line's last key; of the
#         load shares: J3c's with the two shares swapped and with both
#         removed (its rows then not the level the header says), with one
#         removed, with ff_load_lift=0.65 (beyond the bounds), J3's tilt log
#         (no --gains) with a share of 0.4, and the forearm's J3 log made
#         gains=own with a share (not offered), while J3's tilt log and
#         J3b's pan log without the two keys (as before 2026-12-09) are
#         accepted with the shares 0; and with
#         lift_only: on J2's pan step, on J1's tilt hold, after gains=own
#         and with another value on J6's forward log; J6's forward log with
#         the engaging row and its recorded reading moved to the other side
#         of zero (a set step whose engagement was not a lift), without its
#         "# pd_lift:" line, with step_lift flipped, and with step_tau_g_nm
#         changed; J6's one-count log with lift_only removed (move_refused=3
#         without the option, its pd_lift line removed too) and J2's tilt
#         step with a "# pd_lift:" line added (without the option); and the
#         boundary, on edited copies of J6's forward log: both recorded
#         gravity terms 4e-05 Nm with the rows printing 0.0000 is accepted
#         (the logged doubles decide), the same with -4e-05 is refused as
#         not a lift.
#  W. (all only: nothing above runs in this mode) x7_pd --joint all: every
#     arm joint under candidate A at once, on the reply-paced loop, each run
#     on a fresh emulator whose servos do not move under current. Each log
#     is checked twice: by this phase's own checks (all_log_checked), and
#     by check_float_log.py --pd (all_verified: run_mode arm-pd, a track's
#     against its recorded motion with --track-motion, the verdict naming
#     the outcome and its joint). The runs print the console's loop timing
#     lines (the wider row's cost) into the test's output.
#     W0. refused before any bus contact (--port /nonexistent-rtctrl-port,
#         no log created), each with its own line naming the option:
#         --breakaway, --breakaway-ceiling, --step, --lift-only, --move,
#         --rest-on-grid, --feel, a level other than A or none, --loop grid
#         or none; --gains without a NAME:, with an unknown name, naming a
#         joint twice, with ff_lift (a track) or effort (a hold), without a
#         value; a track whose flex column keeps less than 10 degrees from
#         the model's limit, whose twist is faster than half the speed
#         stop, or that needs a longer window; while a single joint's second
#         --gains is still refused where it stands. A hold and the W2 track
#         command pass every check and fail only at the port;
#     W1. a hold (the elbow placed at -90 degrees), ended by the operator
#         8 s after the first ENTER: the instructions name the seven joints
#         with their table figures, every joint is held on its engaging
#         reading, "# pd:" says motion=hold, seven "# pd_joint:" lines with
#         gains=table, 119 fields per row, no track column or line;
#     W2. a track of a quiet motion of every joint's column (all_fixture
#         quiet: -22.5 degrees, the elbow -90, each joint 1.5 to 3 degrees
#         out and back over 3 s: on the emulator's still servos no joint's
#         feedback reaches its cap, which the stall watch would end), every
#         servo placed on its first frame, with --gains on five joints (the
#         pan's and the twist's Kd, the tilt's Kp, Kd, cap and effort, the
#         forearm's and the flex's friction level), --velocity-hysteresis
#         and --speed-stop 2: followed to its end (state 5, stall_joint=-1),
#         RUN OVER; the console's per-joint figures marking the five, the
#         instructions with the TRACK STALLED sentence, the track lines with
#         "arm" and the shortest home move, 148 fields per row, the
#         "# track:" line with the stall watch's figures, the
#         "# pd_joint:" lines with the figures in force, every
#         "# pd_joint_summary:" with clamped_updates=0;
#     W3. the small track (all_fixture small: each joint 4 to 10 degrees
#         out and back), table figures, the tilt placed 8 degrees off its
#         first frame: the home move set by the tilt, NOT ARRIVED naming the
#         tilt (state 6, arrival_joint=1, stall_joint=-1), every joint held,
#         the operator's end and RUN OVER;
#     W4. the stall watch in the motion: every column still but one joint's,
#         which goes out over 1 s, stays 2 s and comes back (all_fixture
#         stall_tilt: the tilt 14 degrees down; stall_flex: the flex 12
#         degrees up). On its still emulated servo that joint's feedback
#         sits at its cap for more than 1 s, less than 20 degrees off its
#         reference (the loss watch cannot see it): TRACK STALLED naming the
#         joint and the degrees, the summary's headline, state 7 with
#         loss_joint=-1 and stall_joint naming it, stall_t - stall_since at
#         least 1 s and |stall_progress| below 0.5 degrees, every arm joint
#         held where it reads, powered until the operator's end, RUN OVER.
#         From the rows: the joint's cap in every row from the one before
#         stall_since (where the stretch at the cap began) through the one
#         before stall_t, the hold in the first row at or after stall_since +
#         1 s, every joint's reference constant on its reading from then on,
#         and no other joint at its cap;
#     W5. the stall watch in the home move: the elbow placed off its first
#         frame, every other servo on it, the quiet motion. W5a, 12 degrees
#         (a 1.58 s home move): the elbow's feedback reaches its cap past
#         the move's middle, for less than 1 s of the move, and stays there
#         through the rest, where the watch does not run: NOT ARRIVED first
#         (state 6, stall_joint=-1) although the stretch at the cap lasts
#         more than 1 s in all. W5b, 18 degrees (a 2.36 s home move): at the
#         cap for more than 1 s within the move: TRACK STALLED in the home
#         move (states 0 1 2 7, no motion), before any arrival decision;
#     W6. the swapped pair: all_fixture pair_a and pair_b, the quiet motion
#         but the pan's column out faster than back and the twist's that
#         column run backwards, B the two exchanged (each column's figures
#         alike in both). B with the table's figures, every servo on its
#         first frame: followed to its end, its log accepted against B;
#     W7. tampered copies, each refused by check_float_log.py --pd with the
#         joint or the key at fault in its message: the elbow's references
#         10 ms early and the forearm's 2e-4 rad off on the motion's rows
#         (W2), the tilt's cap flag cleared on a rest row and its
#         clamped_updates one more (W3), the forearm's "# pd_joint:" line
#         removed, gains=own taken off "# pd:", the elbow's table kd changed
#         (W2), the stall recorded on the twist, its start 0.1 s late, the
#         stall rewritten as the motion's end, the tilt's cap flag cleared
#         halfway through its stretch (W4 tilt), the gripper's request
#         changed on the last row, a field removed from one row, the
#         summary's bad_sample=0 made 1 on the completed run (the motion
#         gives finite values where it ended: the reviewer's finding on
#         the implementation, 2026-12-10) (W2); W2's
#         log against the small motion and without --track-motion; and W6's
#         log given A's identity (file_sha256 and the two columns' figures):
#         every check but the replay passes (--test-skip-replay, exit 3: no
#         verdict), and the replay against A refuses it on the pan and the
#         twist.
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
    # The motion stop's runs: the wrist, the only joint the grid loop runs.
    STOP_DISP_PD=(--level 1)
    STOP_SPEED_PD=(--level 1)
    # The grid loop writes no line in the tripping cycle.
    STOP_LINES=0
    ;;
  reply)
    LOOP=(--loop reply)
    MOVE_PD=(--level 3 --velocity-hysteresis)
    MOVE_HEADLINE="wrist PD level 3 (velocity hysteresis on): "
    MOVE_HEADER='^# pd: joint=6 level=3 kp=5 kd=0.25 .* vel_hyst_rad=0.00154932[0-9]* vel_res_tau_s=0.03 .* motion=move amplitude_rad=0.3 .* anchor=release$'
    MOVE_ESTIMATE='velocity estimate with hysteresis;'
    TIMEOUT_LEVEL=2
    # The motion stop's runs: the elbow PD (displacement), the wrist's
    # (speed).
    STOP_DISP_PD=(--joint elbow --level 2)
    STOP_SPEED_PD=(--level 3)
    STOP_LINES=1
    ;;
  joints)
    # Every arm joint but the elbow, candidate A on the reply-paced loop
    # (phase J, below; nothing else runs in this mode).
    LOOP=(--loop reply)
    ;;
  all)
    # Every arm joint under candidate A at once, x7_pd --joint all, on the
    # reply-paced loop (phase W, below; nothing else runs in this mode).
    LOOP=(--loop reply)
    ;;
  *) echo "usage: pd_smoke.sh grid|reply|joints|all EMU X7_PD X7_FLOAT DXL_INSPECT OUT"
     exit 2 ;;
esac
mkdir -p "$OUT"
LINK="$OUT/tty"
LINK2="$OUT/tty2"
LINK3="$OUT/tty3"
LINK4="$OUT/tty4"
LINK5="$OUT/tty5"
LINK6="$OUT/tty6"
LINK7="$OUT/tty7"
LINK8="$OUT/tty8"
LINK9="$OUT/tty9"
LINK10="$OUT/tty10"
LINK11="$OUT/tty11"
LINK12="$OUT/tty12"
LINK13="$OUT/tty13"
LINK14="$OUT/tty14"
LINK15="$OUT/tty15"
LINK16="$OUT/tty16"
LINK17="$OUT/tty17"
LINK18="$OUT/tty18"
LINK19="$OUT/tty19"
LINK20="$OUT/tty20"
LINK21="$OUT/tty21"
LINK22="$OUT/tty22"
LINK23="$OUT/tty23"
LINK24="$OUT/tty24"
STALLED="$(dirname "$0")/stalled_reader.py"
# x7_pd creates logs EXCLUSIVELY, so every log of a previous run goes.
rm -f "$LINK" "$LINK2" "$LINK3" "$LINK4" "$LINK5" "$LINK6" "$LINK7" \
  "$LINK8" "$LINK9" "$LINK10" "$LINK11" "$LINK12" "$LINK13" "$LINK14" \
  "$LINK15" "$LINK16" "$LINK17" "$LINK18" "$LINK19" "$LINK20" "$LINK21" \
  "$LINK22" "$LINK23" "$LINK24" "$OUT"/tty_* "$OUT"/*.csv "$OUT"/*.txt
EMU_PIDS=""
trap 'for p in $EMU_PIDS; do kill "$p" 2>/dev/null || true; done' EXIT

# start_emu LINK LOG [dxl_emu options]: one emulator on its own pty link.
start_emu() {
  local link="$1" log="$2"
  shift 2
  if [ "$MODE" != grid ]; then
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
  if [ "$MODE" != grid ]; then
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

# Every float mode refuses a PD log (the wrist's, or with a second argument
# naming its joint another joint's: x7_pd --joint's name), and says to use
# --pd.
refused_by_float_modes() {
  local log="$1" mode why
  local expect="a wrist-PD log (x7_pd, run_mode: wrist-pd) is never float evidence"
  if [ "${2:-}" = elbow ]; then
    expect="an elbow-PD log (x7_pd --joint elbow, run_mode: elbow-pd) is never float evidence"
  elif [ -n "${2:-}" ] && [ "$2" != wrist ]; then
    expect="a $2-PD log (x7_pd --joint $2, run_mode: $2-pd) is never float evidence"
  fi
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

no_let_go() {
  if echo "$1" | after_switch | grep -Eqi "$LET_GO"; then
    echo "a line once the run was live tells the operator to let go"; exit 1
  fi
}

SUMMARY_TAIL='limiter_clamped_rows=[0-9]* limiter_gated_rows=[0-9]*$'
# The motion stop's lines: the header line (the owner's limits), the
# summary of a run it did not end, and the largest values' lists.
STOP_HEADER='^# motion_stop: displacement_rad=0.523599 speed_rad_s=2 speed_window_s=0.05 joints=0-6 from=release$'
STOP_NONE='stopped=0 kind=none joint=-1 value=0.000000 limit=0.000000 t=-1'
STOP_MAX='max_displacement_rad=[0-9.]*\(,[0-9.]*\)\{6\} max_speed_rad_s=[0-9.]*\(,[0-9.]*\)\{6\}$'
STOP_SENTENCE='^The run ends by itself, arm limp, if any arm joint moves more than 30 degrees from where it is at your first ENTER or faster than 2 rad/s.$'
# The PD's summary line (the last but one, x7_pd --lift-only's
# "# pd_lift:" line aside) and the motion stop's (the last); pd_lift_of: the
# lift's line (the last but one in a --lift-only log).
pd_summary_of() { grep -v "^# pd_lift:" "$1" | tail -n 2 | head -n 1; }
pd_lift_of() { tail -n 2 "$1" | head -n 1; }
# bounded_read_said CONSOLE WHAT: the reply summary's line of the port's
# bounded-read counters is there, with no malformed reply and no servo
# error, and its timeouts account for every read failure the line before
# it counts (on this host the emulator's reply now and then comes after
# the budget: a timeout, one read failure, one recovery; the port also
# counts the reads before the loop, so it may count more).
bounded_read_said() {
  local run="$1" what="$2" line failures timeouts
  line=$(echo "$run" | grep "^  bounded read: [0-9]* reads, [0-9]* timeouts, 0 malformed (last fault: none), 0 servo errors, [0-9]* recoveries, [0-9]* guard waits$") || {
    echo "$what: the reply summary lacks the bounded read's counters"; exit 1;
  }
  failures=$(echo "$run" | sed -n 's/^  read failures \([0-9]*\) .*/\1/p')
  timeouts=$(echo "$line" | sed -n 's/^  bounded read: [0-9]* reads, \([0-9]*\) timeouts, .*/\1/p')
  [ -n "$failures" ] && [ -n "$timeouts" ] && [ "$failures" -le "$timeouts" ] || {
    echo "$what: read failures $failures, but the bounded read counts $timeouts timeouts and no malformed reply"; exit 1;
  }
}
stop_summary_of() { tail -n 1 "$1"; }
# track_fixture FILE KIND: a recorded motion for x7_pd --track, written
# here (lines "0.01 8 ( ... )", 100 frames per second, 301 frames: 3 s, and
# 3.4 s with the spline's rests): every joint at the emulator's default (0
# rad) but the elbow, whose first frame is -pi/2 (1024 pulses). KIND: small
# (8 degrees up and back over 3 s: 1 - cos), far (40 degrees up over 1.5 s,
# minimum jerk, then held), fast (60 degrees up over 0.6 s, then held:
# about 3 rad/s), uneven (small with one frame 0.02 s after the one
# before), near (the elbow held at -5 degrees, 5 from its upper limit).
track_fixture() {
  python3 - "$1" "$2" <<'EOF'
import math
import sys

path, kind = sys.argv[1], sys.argv[2]
DT, FRAMES, Q0 = 0.01, 301, -math.pi / 2


def min_jerk(u):
    u = min(max(u, 0.0), 1.0)
    return u ** 3 * (10.0 - 15.0 * u + 6.0 * u * u)


def elbow(k):
    t = k * DT
    if kind in ("small", "uneven"):
        return Q0 + math.radians(8.0) * (1.0 - math.cos(2.0 * math.pi * t / 3.0)) / 2.0
    if kind == "far":
        return Q0 + math.radians(40.0) * min_jerk(t / 1.5)
    if kind == "fast":
        return Q0 + math.radians(60.0) * min_jerk(t / 0.6)
    if kind == "near":
        return math.radians(-5.0)
    raise SystemExit(f"unknown fixture kind {kind}")


with open(path, "w") as out:
    for k in range(FRAMES):
        q = [0.0] * 8
        q[3] = elbow(k)
        dt = 0.02 if kind == "uneven" and k == 10 else DT
        out.write(f"{dt} 8 ( " + " ".join(repr(v) for v in q) + " )\n")
EOF
}

# place_servo LINK ID PULSES: before a run, servo ID driven in position
# mode to PULSES (dxl_inspect), then torque off; the emulator keeps a
# position with torque off, so the run starts from it.
place_servo() {
  local link="$1" id="$2" goal="$3" now=""
  "$INSPECT" --port "$link" write "$id" torque_enable 1 >/dev/null
  "$INSPECT" --port "$link" write "$id" goal_position "$goal" >/dev/null
  for _ in $(seq 1 30); do
    now=$("$INSPECT" --port "$link" read "$id" present_position)
    [ "$now" = "$goal" ] && break
    sleep 0.1
  done
  "$INSPECT" --port "$link" write "$id" torque_enable 0 >/dev/null
  [ "$now" = "$goal" ] || {
    echo "servo id $id did not reach $goal before the run (at $now)"
    exit 1;
  }
}
# tool_status TOOL LOG STATUS [PATTERN...]: the tool's exit status on the
# log and, with it, each PATTERN (grep) in its output.
#
# One exception, said aloud when it applies: the tools call a log with
# more than 2 ms between two rows of their window INDETERMINATE (exit
# status 2), and this host, not a real-time one, now and then holds the
# emulated loop that long (5.2 ms once in a hold's window, 2026-12-03).
# Where a verdict was expected (status 0 or 1) and the tool answers
# INDETERMINATE with missing rows as its ONLY reason, the verdict and
# the patterns are not asserted for that log: the tool said the right
# thing about a log this test cannot make gap-free. Any other reason
# fails as before.
#
# The exception is never made where the verdict itself is the regression
# under test (reviewer, 2026-12-03): TOOL_STRICT=1 asserts the status and
# the patterns whatever the host did. pd_step.py on the step ended by
# the motion stop is such a case: a recorded stop is a miss on C3 with
# or without missing rows, and a host stall must not waive that.
tool_status() {
  local tool="$1" log="$2" want="$3" got=0 out pat
  shift 3
  out="$OUT/${tool}_$log.txt"
  uv run --project tools python "tools/$tool.py" "$OUT/$log.csv" \
    >"$out" 2>&1 || got=$?
  if [ "${TOOL_STRICT:-0}" -eq 0 ] &&
     [ "$got" -eq 2 ] && [ "$want" -ne 2 ] &&
     grep -q "^verdict: INDETERMINATE" "$out" &&
     grep -q "^  why: rows missing " "$out" &&
     ! grep "^  why: " "$out" | grep -qv "^  why: rows missing "; then
    grep "^  why: " "$out"
    echo "NOTE: $tool.py on $log.csv: rows more than 2 ms apart on this host; its verdict is not asserted in this run"
    return 0
  fi
  [ "$got" -eq "$want" ] || {
    cat "$out"
    echo "$tool.py on $log.csv: exit status $got, expected $want"; exit 1
  }
  for pat in "$@"; do
    grep -q -- "$pat" "$out" || {
      cat "$out"
      echo "$tool.py on $log.csv: no line matching: $pat"; exit 1
    }
  done
}

# Phase J (joints mode only, phase J in the header): candidate A on every
# arm joint but the elbow, on the reply-paced loop; the run is over after
# it (nothing else runs in this mode).
if [ "$MODE" = joints ]; then
  JOINTS_T0=$(date +%s)
  # joint_spec NAME: x7_pd --joint NAME's joint as the log prints its
  # figures (arm_pd::kJoints with %g: kp, cap and the track's four
  # feedforward figures) and as the console names it (float_app.cpp's
  # PdJointSpec: its part and servo ID, what moves, what a positive step
  # does, the step's line); the console's %.2f figures with a 2 suffix.
  joint_spec() {
    J_NAME="$1"
    J_PEAK=0
    case "$1" in
      pan) J=0; J_ID=2; J_PART="shoulder pan joint"; J_MOVING="whole arm"
           J_STEP_LINE="the whole arm swings about the base"
           J_STEP_DOES="the whole arm swings counterclockwise seen from above" ;;
      tilt) J=1; J_ID=3; J_PART="shoulder tilt joint"; J_MOVING="upper arm"
            J_STEP_LINE="the upper arm tilts and the whole arm with it"
            J_STEP_DOES="the upper arm tilts in the joint's positive direction" ;;
      twist) J=2; J_ID=4; J_PART="upper-arm twist joint"; J_MOVING="forearm"
             J_STEP_LINE="the forearm swings about the upper arm"
             J_STEP_DOES="the forearm swings about the upper arm in the joint's positive direction" ;;
      forearm) J=4; J_ID=6; J_PART="forearm twist joint"; J_MOVING="hand"
               J_STEP_LINE="the hand rolls about the forearm"
               J_STEP_DOES="the hand rolls about the forearm in the joint's positive direction" ;;
      flex) J=5; J_ID=7; J_PART="wrist flex joint"; J_MOVING="hand"
            J_STEP_LINE="the hand bends at the wrist"
            J_STEP_DOES="the hand bends at the wrist in the joint's positive direction" ;;
      wrist) J=6; J_ID=8; J_PART="wrist rotation joint"; J_MOVING="hand"
             J_STEP_LINE="the hand turns"; J_PEAK=0.5
             J_STEP_DOES="the hand rotates in the joint's positive direction" ;;
      *) echo "joint_spec: no joint $1"; exit 1 ;;
    esac
    # (the reference step: 10 degrees on the tilt, 5 on the other five,
    # as "# pd:" prints it, as the checker's verdict prints it, the room it
    # needs with its 10 degree clearance, and the feedback while the
    # emulated joint stays put: the cap on the tilt, Kp x 5 degrees under
    # the cap on the others)
    case "$J" in
      0|1|2) J_KP=8; J_CAP=1; J_ROTOR=0.02; J_FFL=1; J_EFF=1.5 ;;
      *) J_KP=5; J_CAP=0.5; J_ROTOR=0.01; J_FFL=0.5; J_EFF=1 ;;
    esac
    case "$J" in
      1) J_STEP_DEG=10; J_STEP9=0.174532925; J_STEP6=0.174533
         J_STEP_ROOM=20; J_STEP_TAU4=1.0000 ;;
      0|2) J_STEP_DEG=5; J_STEP9=0.0872664626; J_STEP6=0.0872665
           J_STEP_ROOM=15; J_STEP_TAU4=0.6981 ;;
      *) J_STEP_DEG=5; J_STEP9=0.0872664626; J_STEP6=0.0872665
         J_STEP_ROOM=15; J_STEP_TAU4=0.4363 ;;
    esac
    case "$J" in
      0|2) J_FRICTION=0.1 ;;
      1) J_FRICTION=0.2 ;;
      *) J_FRICTION=0.05 ;;
    esac
    J_KP2=$(printf '%.2f' "$J_KP")
    J_CAP2=$(printf '%.2f' "$J_CAP")
    J_CAP4=$(printf '%.4f' "$J_CAP")
    J_FFL2=$(printf '%.2f' "$J_FFL")
    J_EFF2=$(printf '%.2f' "$J_EFF")
    # The console's title for the joint (the wrist's never names its
    # servo), and pd_phases.py's (the wrist by number only).
    if [ "$J" -eq 6 ]; then
      J_TITLE="the $J_PART (joint $J)"
      J_PHASES="joint $J"
    else
      J_TITLE="the $J_PART (joint $J, servo ID $J_ID)"
      J_PHASES="joint $J ($J_NAME)"
    fi
  }
  # joint_track_fixture FILE JOINT: the small motion of track_fixture on
  # another joint's column: every joint at the emulator's default (0 rad)
  # but JOINT, whose first frame is -pi/8 (-22.5 degrees, 1792 pulses)
  # and which goes 8 degrees up and back over 3 s (1 - cos), 301 frames
  # 0.01 s apart: at least 67 degrees from every joint's limits (the
  # flex's +-90 degrees the nearest).
  joint_track_fixture() {
    python3 - "$1" "$2" <<'EOF'
import math
import sys

path, joint = sys.argv[1], int(sys.argv[2])
DT, FRAMES, Q0 = 0.01, 301, -math.pi / 8
with open(path, "w") as out:
    for k in range(FRAMES):
        q = [0.0] * 8
        q[joint] = Q0 + math.radians(8.0) * (
            1.0 - math.cos(2.0 * math.pi * k * DT / 3.0)) / 2.0
        out.write(f"{DT} 8 ( " + " ".join(repr(v) for v in q) + " )\n")
EOF
  }
  J_FIRST_PULSES=1792
  # joint_run LOG LINK FEED [x7_pd options]: one run of the joint's
  # candidate A, the operator's ENTERs fed by FEED (bash); RUN and RC are
  # its result, its console also in LOG.txt.
  joint_run() {
    local log="$1" link="$2" feed="$3"
    shift 3
    set +e
    RUN=$(bash -c "$feed" | "$PD" --config "$CONFIG" --port "$link" \
      "${LOOP[@]}" --joint "$J_NAME" --level A "$@" \
      --log "$OUT/$log.csv" 2>&1)
    RC=$?
    set -e
    echo "$RUN"
    echo "$RUN" >"$OUT/$log.txt"
    no_let_go "$RUN"
  }
  # joint_said PATTERN...: each a line of the run's console.
  joint_said() {
    local line
    for line in "$@"; do
      echo "$RUN" | grep -q -- "$line" || {
        echo "$J_NAME: missing the console line $line"; exit 1;
      }
    done
  }
  # joint_clean LOG: exit 0, the operator's end and the verified shutdown,
  # nothing else ending the run, no ladder level named, the limiter never
  # on the joint; the log's run mode, end and motion stop summary.
  joint_clean() {
    local log="$1"
    [ "$RC" -eq 0 ] || { echo "$log: the run failed (exit $RC)"; exit 1; }
    joint_said "^run ended by the operator at t=.*NOT acceptance evidence" \
      "^RUN OVER: the verified shutdown completed; torque is off and the arm is limp$" \
      "^  limiter on joint $J (not the PD cap): command clamped on 0 rows, soft-limit gate on 0 rows$"
    if echo "$RUN" | grep -q "MOTION STOP\|DEADMAN\|SHUTDOWN FAULT\|INCOMPLETE\|PD level\|, level [0-9]\|(level [0-9]"; then
      echo "$log: the run did not end cleanly, or named a gain level"; exit 1
    fi
    grep -q "^# run_mode: $J_NAME-pd$" "$OUT/$log.csv" || {
      echo "$log: not run_mode $J_NAME-pd"; exit 1;
    }
    grep -q '^# reply_paced: .* operator_end=1 ' "$OUT/$log.csv"
    stop_summary_of "$OUT/$log.csv" | grep -q "^# motion_stop_summary: $STOP_NONE armed=1 $STOP_MAX"
  }
  # joint_checked LOG PATTERN: check_float_log.py --pd accepts the log
  # (exit 0) with PATTERN in its verdict, and every float mode refuses it
  # as this joint's PD log.
  joint_checked() {
    local log="$1" said="$2"
    python3 "$CHECK" --pd "$OUT/$log.csv" >"$OUT/$log.check" 2>&1 || {
      cat "$OUT/$log.check"
      echo "check_float_log.py --pd refused $log.csv"; exit 1;
    }
    cat "$OUT/$log.check"
    grep -q -- "$said" "$OUT/$log.check" || {
      echo "check_float_log.py --pd on $log.csv: no \"$said\""; exit 1;
    }
    refused_by_float_modes "$OUT/$log.csv" "$J_NAME"
  }
  # The instructions' sentences every candidate A run of the joint has.
  joint_named() {
    joint_said "^From your first ENTER on, $J_TITLE is held where it is at that moment by a PD controller (candidate A: Kp $J_KP2 Nm/rad, Kd 0.25 Nm s/rad, its torque capped at $J_CAP2 Nm); until then, and on every other joint throughout, the arm floats.$" \
      "^Candidate A's feedback can reach $J_CAP2 Nm and returns the $J_MOVING quickly once it moves (how fast is not yet known on this joint).$"
  }
  J_HOLD_RULE="^  rule 2026-12-04: H1 and H2 decide; H3 is recorded, with no figure$"
  for name in pan tilt twist forearm flex wrist; do
    joint_spec "$name"
    joint_track_fixture "$OUT/track_$name.zvs" "$J"
    # J1: a hold, ended by the operator 8 s after the first ENTER (past
    # pd_hold.py's window, 1 to 7 s after the engagement).
    start_emu "$OUT/tty_${name}_hold" "$OUT/emu_${name}_hold.log"
    joint_run "${name}_hold" "$OUT/tty_${name}_hold" \
      "sleep 4; echo; sleep 8; echo" --evaluation-time 25 35
    joint_clean "${name}_hold"
    joint_named
    joint_said "^$name PD DEMONSTRATION on the reply-paced loop, candidate A (outer deadline 35 s).$" \
      "^A return that fast can trip the motion stop (2 rad/s averaged over 50 ms, 30 degrees), which ends the run with the whole arm limp.$" \
      "$STOP_SENTENCE" \
      "^$name PD candidate A: the $J_CAP2 Nm cap acted in [0-9]* updates; hold (no reference motion)$"
    grep -q "^# pd: joint=$J level=A kp=$J_KP kd=0.25 cap_nm=$J_CAP vel_tau_s=0.003 vel_hyst_rad=0 vel_res_tau_s=0 ramp_s=0.5 motion=hold amplitude_rad=0 peak_speed_rad_s=$J_PEAK move_delay_s=2 anchor=release$" \
      "$OUT/${name}_hold.csv" || {
      echo "${name}_hold: not the joint's \"# pd:\" line"; exit 1;
    }
    pd_summary_of "$OUT/${name}_hold.csv" | grep -q "^# pd_summary: clamped_updates=[0-9]* move_started=0 move_t0=-1 engaged=1 engage_t=[0-9.]* move_amplitude=0 move_refused=0 limiter_clamped_rows=0 limiter_gated_rows=0$"
    joint_checked "${name}_hold" \
      "^$name-PD log ok: .*, ended by the operator [0-9.]* s later, .*, $name PD candidate A verified (anchor at release, engaged at t=[0-9.]* s; hold; velocity estimate default; max |pd_tau| [0-9.]* Nm, cap $J_CAP Nm acted on [0-9]* rows; limiter on joint $J: 0 clamped rows, 0 gated rows; motion stop armed, not tripped"
    tool_status pd_phases "${name}_hold" 0 \
      ": PD on $J_PHASES; peak / final displacement per phase \[deg\]$" \
      "^  supported " "^  released "
    if [ "$J" -eq 6 ]; then
      tool_status pd_hold "${name}_hold" 0 "^verdict: PASS$" "$J_HOLD_RULE"
    else
      tool_status pd_hold "${name}_hold" 4 \
        ": PD hold on joint $J ($name), level=A kp=$J_KP kd=0.25 cap_nm=$J_CAP " \
        "^verdict: NONE (no pass figures are set for the $name (joint $J): H1 to H3's figures were chosen for the elbow's candidate A" \
        "^  H1 encoder: .* (no figure on the $name)$" \
        "^  H2 answer: .* (no figure on the $name)$"
    fi
    echo "$name: candidate A's hold names $J_TITLE, its log validates as the $name's"

    # J1b: the same hold with --velocity-hysteresis (offered with candidate
    # A on every joint): the instructions and the headline say so, the
    # "# pd:" line declares the tuning table's two values, and the checker
    # reads the estimate as the hysteresis one.
    start_emu "$OUT/tty_${name}_hyst" "$OUT/emu_${name}_hyst.log"
    joint_run "${name}_hyst" "$OUT/tty_${name}_hyst" \
      "sleep 4; echo; sleep 3; echo" --velocity-hysteresis \
      --evaluation-time 25 35
    joint_clean "${name}_hyst"
    joint_said "^From your first ENTER on, $J_TITLE is held where it is at that moment by a PD controller (candidate A: Kp $J_KP2 Nm/rad, Kd 0.25 Nm s/rad, its torque capped at $J_CAP2 Nm, velocity hysteresis on); until then, and on every other joint throughout, the arm floats.$" \
      "^$name PD candidate A (velocity hysteresis on): the $J_CAP2 Nm cap acted in [0-9]* updates; hold (no reference motion)$"
    grep -q "^# pd: joint=$J level=A kp=$J_KP kd=0.25 cap_nm=$J_CAP vel_tau_s=0.003 vel_hyst_rad=0.00154932[0-9]* vel_res_tau_s=0.03 ramp_s=0.5 motion=hold amplitude_rad=0 peak_speed_rad_s=$J_PEAK move_delay_s=2 anchor=release$" \
      "$OUT/${name}_hyst.csv" || {
      echo "${name}_hyst: not the joint's \"# pd:\" line with the hysteresis"; exit 1;
    }
    joint_checked "${name}_hyst" \
      "^$name-PD log ok: .*, $name PD candidate A verified (anchor at release, engaged at t=[0-9.]* s; hold; velocity estimate with hysteresis; "
    echo "$name: candidate A's hold with the velocity hysteresis validates as the $name's"

    # J2: a positive step of the joint's own size, the joint never moved
    # (the emulated servo holds its position in current mode): the feedback
    # at Kp times the step, bounded by the cap, from the step to the
    # operator's end 13 s after the first ENTER (past pd_step.py's window,
    # 4 s from the step).
    start_emu "$OUT/tty_${name}_step" "$OUT/emu_${name}_step.log"
    joint_run "${name}_step" "$OUT/tty_${name}_step" \
      "sleep 4; echo; sleep 13; echo" --step positive --evaluation-time 25 35
    joint_clean "${name}_step"
    joint_named
    joint_said "^$name PD DEMONSTRATION on the reply-paced loop, candidate A (outer deadline 35 s).$" \
      "^8 s after your first ENTER the program moves the $name's reference by $J_STEP_DEG degrees in the positive direction of joint $J ($J_STEP_DOES), all at once.$" \
      "^With less than $J_STEP_ROOM degrees of room to the joint's limit on that side at your first ENTER, the step is refused and the $name just holds.$" \
      "^The step is taken only if the $name has stayed within 1 count of where it was at your first ENTER for the last 0.5 s before it; otherwise there is no step and the $name just holds.$" \
      "^$name PD candidate A: the $J_CAP2 Nm cap acted in [0-9]* updates; reference step of $J_STEP_DEG degrees in the positive direction, in effect from t=[0-9.]* s$"
    [ "$(echo "$RUN" | grep -c "^$name reference step at t=[0-9.]* s: $J_STEP_DEG degrees in the positive direction of joint $J, all at once; $J_STEP_LINE$")" -eq 1 ] || {
      echo "${name}_step: not one step line"; exit 1;
    }
    grep -q "^# pd: joint=$J level=A kp=$J_KP kd=0.25 cap_nm=$J_CAP vel_tau_s=0.003 vel_hyst_rad=0 vel_res_tau_s=0 ramp_s=0.5 motion=step amplitude_rad=$J_STEP9 peak_speed_rad_s=$J_PEAK move_delay_s=8 anchor=release$" \
      "$OUT/${name}_step.csv" || {
      echo "${name}_step: not the joint's \"# pd:\" line"; exit 1;
    }
    pd_summary_of "$OUT/${name}_step.csv" | grep -q "^# pd_summary: clamped_updates=[0-9]* move_started=1 move_t0=[0-9.]* engaged=1 engage_t=[0-9.]* move_amplitude=$J_STEP9 move_refused=0 limiter_clamped_rows=0 limiter_gated_rows=0$"
    joint_checked "${name}_step" \
      "^$name-PD log ok: .*, ended by the operator [0-9.]* s later, .*, $name PD candidate A verified (anchor at release, engaged at t=[0-9.]* s; step of +$J_STEP6 rad at t=[0-9.]* s, in force from the row at t=[0-9.]* s; velocity estimate default; max |pd_tau| $J_STEP_TAU4 Nm, cap $J_CAP Nm acted on [0-9]* rows; limiter on joint $J: 0 clamped rows, 0 gated rows; motion stop armed, not tripped"
    tool_status pd_phases "${name}_step" 0 \
      ": PD on $J_PHASES; peak / final displacement per phase \[deg\]$" \
      "^  step  "
    # (no joint but the elbow has pass figures for its step: the wrist's
    # log too is measured, not scored)
    tool_status pd_step "${name}_step" 4 \
      ": reference-step response of a PD step run on joint $J ($name), level=A kp=$J_KP kd=0.25 cap_nm=$J_CAP ramp_s=0.5 amplitude_rad=$(printf '%g' "$J_STEP9") " \
      "^verdict: NONE (no pass figures are set for the $name (joint $J): C1 to C4's figures were chosen for the elbow's candidate A" \
      "^  C1 started: .* (no figure on the $name)$" \
      "^  C4 overshoot: .* (no figure on the $name)$"
    if grep -q "did not start\|PASS\|MISS\|INDETERMINATE" "$OUT/pd_step_${name}_step.txt"; then
      cat "$OUT/pd_step_${name}_step.txt"
      echo "pd_step.py scored the $name's step"; exit 1
    fi
    echo "$name: candidate A's step moves the $name's reference, its log validates as the $name's"

    # J2b (the pan only: the joint the option was made for): the negative
    # step with --velocity-hysteresis --rest-on-grid. The console names
    # both options, the "# pd:" line ends with ref_grid_rad, the stepped
    # reference is the anchor minus 57 counts (5 degrees are 56.89), the
    # checker says so, and pd_phases.py and pd_step.py read the log.
    if [ "$name" = pan ]; then
      start_emu "$OUT/tty_${name}_grid" "$OUT/emu_${name}_grid.log"
      joint_run "${name}_grid" "$OUT/tty_${name}_grid" \
        "sleep 4; echo; sleep 13; echo" --velocity-hysteresis \
        --rest-on-grid --step negative --evaluation-time 25 35
      joint_clean "${name}_grid"
      joint_said "^From your first ENTER on, $J_TITLE is held where it is at that moment by a PD controller (candidate A: Kp $J_KP2 Nm/rad, Kd 0.25 Nm s/rad, its torque capped at $J_CAP2 Nm, velocity hysteresis on, references at rest on the encoder grid); until then, and on every other joint throughout, the arm floats.$" \
        "^$name PD candidate A (velocity hysteresis on, references at rest on the encoder grid): the $J_CAP2 Nm cap acted in [0-9]* updates; reference step of $J_STEP_DEG degrees in the negative direction, in effect from t=[0-9.]* s$"
      bounded_read_said "$RUN" "${name}_grid"
      grep -q "^# pd: joint=$J level=A kp=$J_KP kd=0.25 cap_nm=$J_CAP vel_tau_s=0.003 vel_hyst_rad=0.00154932[0-9]* vel_res_tau_s=0.03 ramp_s=0.5 motion=step amplitude_rad=$J_STEP9 peak_speed_rad_s=$J_PEAK move_delay_s=8 anchor=release ref_grid_rad=0.00153398079$" \
        "$OUT/${name}_grid.csv" || {
        echo "${name}_grid: not the joint's \"# pd:\" line on the grid"; exit 1;
      }
      python3 - "$OUT/${name}_grid.csv" <<'GRIDEOF'
import csv, math, sys
grid = 2.0 * math.pi / 4096.0
with open(sys.argv[1]) as f:
    rows = list(csv.DictReader(ln for ln in f if not ln.startswith("#")))
refs = [float(r["pd_q_ref"]) for r in rows if r["released"] == "1"]
anchor, last = refs[0], refs[-1]
assert len(set(refs)) == 2, f"references in the released rows: {sorted(set(refs))}"
counts = (last - anchor) / grid
assert abs(counts + 57.0) <= 2e-3, f"the step is {counts:.4f} counts, not -57"
print(f"the stepped reference is the anchor {counts:+.3f} counts ({last - anchor:+.9f} rad; 5 degrees are {0.0872664626 / grid:.3f} counts)")
GRIDEOF
      joint_checked "${name}_grid" \
        "^$name-PD log ok: .*, $name PD candidate A verified (anchor at release, engaged at t=[0-9.]* s; step of -$J_STEP6 rad at t=[0-9.]* s, in force from the row at t=[0-9.]* s; velocity estimate with hysteresis; references at rest on the encoder grid; "
      tool_status pd_phases "${name}_grid" 0 \
        ": PD on $J_PHASES; peak / final displacement per phase \[deg\]$" \
        "^  step  "
      tool_status pd_step "${name}_grid" 4 \
        "step -5.0098 deg to pd_q_ref " \
        "^verdict: NONE (no pass figures are set for the $name (joint $J): C1 to C4's figures were chosen for the elbow's candidate A"
      echo "$name: candidate A's step on the encoder grid lands 57 counts from the anchor, its log validates and is read by the tools"

      # J2c (the pan only): the hold with --gains kd=0.125
      # --velocity-hysteresis (x7_pd --gains: the pan runs with its own
      # gains, candidate A's damping halved). The console says plainly that
      # the gains are its own, gives them and names candidate A's they
      # replace (and never quotes candidate A's figures as the run's); the
      # "# pd:" line carries them with level=A and ends with gains=own; the
      # checker names the run's own gains; pd_phases.py and pd_hold.py read
      # the log.
      start_emu "$OUT/tty_${name}_gains_hold" "$OUT/emu_${name}_gains_hold.log"
      joint_run "${name}_gains_hold" "$OUT/tty_${name}_gains_hold" \
        "sleep 4; echo; sleep 8; echo" --gains kd=0.125 \
        --velocity-hysteresis --evaluation-time 25 35
      joint_clean "${name}_gains_hold"
      joint_said "^$name PD DEMONSTRATION on the reply-paced loop, with its own gains (outer deadline 35 s).$" \
        "^From your first ENTER on, $J_TITLE is held where it is at that moment by a PD controller with its OWN gains, not candidate A's (Kp $J_KP Nm/rad, Kd 0.125 Nm s/rad, its torque capped at $J_CAP Nm, velocity hysteresis on); until then, and on every other joint throughout, the arm floats.$" \
        "^These gains were set for this run with --gains: Kd 0.125 Nm s/rad in place of candidate A's Kd 0.25 Nm s/rad.$" \
        "^With these gains the feedback can reach $J_CAP2 Nm and may return the $J_MOVING quickly once it moves (how fast is not known with these gains).$" \
        "^A fast return can trip the motion stop (2 rad/s averaged over 50 ms, 30 degrees), which ends the run with the whole arm limp.$" \
        "$STOP_SENTENCE" \
        "^$name PD with its own gains (Kd 0.125 Nm s/rad in place of candidate A's Kd 0.25 Nm s/rad; velocity hysteresis on): the $J_CAP2 Nm cap acted in [0-9]* updates; hold (no reference motion)$"
      if echo "$RUN" | grep -q "(candidate A: Kp\|Candidate A's feedback\|PD candidate A\|A return that fast"; then
        echo "${name}_gains_hold: candidate A's figures quoted as the run's"; exit 1
      fi
      grep -q "^# pd: joint=$J level=A kp=$J_KP kd=0.125 cap_nm=$J_CAP vel_tau_s=0.003 vel_hyst_rad=0.00154932[0-9]* vel_res_tau_s=0.03 ramp_s=0.5 motion=hold amplitude_rad=0 peak_speed_rad_s=$J_PEAK move_delay_s=2 anchor=release gains=own$" \
        "$OUT/${name}_gains_hold.csv" || {
        echo "${name}_gains_hold: not the joint's \"# pd:\" line with gains=own"; exit 1;
      }
      joint_checked "${name}_gains_hold" \
        "^$name-PD log ok: .*, ended by the operator [0-9.]* s later, .*, $name PD with its own gains (kp=$J_KP kd=0.125 cap_nm=$J_CAP; candidate A: kp=$J_KP kd=0.25 cap_nm=$J_CAP) verified (anchor at release, engaged at t=[0-9.]* s; hold; velocity estimate with hysteresis; max |pd_tau| [0-9.]* Nm, cap $J_CAP Nm acted on [0-9]* rows; limiter on joint $J: 0 clamped rows, 0 gated rows; motion stop armed, not tripped"
      if grep -q "candidate A verified" "$OUT/${name}_gains_hold.check"; then
        echo "${name}_gains_hold: the checker called it candidate A's"; exit 1
      fi
      tool_status pd_phases "${name}_gains_hold" 0 \
        ": PD on $J_PHASES; peak / final displacement per phase \[deg\]$" \
        "^  supported " "^  released "
      tool_status pd_hold "${name}_gains_hold" 4 \
        ": PD hold on joint $J ($name), level=A kp=$J_KP kd=0.125 cap_nm=$J_CAP " \
        "^verdict: NONE (no pass figures are set for the $name (joint $J): "
      echo "$name: the hold with its own gains says so, its log validates as its own"
    fi

    # J3: the small motion on the joint's own column, the servo placed on
    # its first frame (1792 pulses): followed to its end, the operator's
    # end 10 s after the first ENTER.
    start_emu "$OUT/tty_${name}_track" "$OUT/emu_${name}_track.log"
    place_servo "$OUT/tty_${name}_track" "$J_ID" "$J_FIRST_PULSES"
    joint_run "${name}_track" "$OUT/tty_${name}_track" \
      "sleep 4; echo; sleep 10; echo" --track "$OUT/track_$name.zvs" \
      --evaluation-time 12 25
    joint_clean "${name}_track"
    joint_named
    joint_said "^$name PD DEMONSTRATION on the reply-paced loop, candidate A, following a recorded motion (outer deadline 25 s).$" \
      "^track: 301 frames 0.01 s apart (3.400 s with its rests), the $name from -22.50 to -14.5[0-9] degrees (first -22.50, last -22.50), peak speed 0.1[0-9]* rad/s, peak acceleration 0.[0-9]* rad/s^2; sha256 [0-9a-f]\{64\}$" \
      "^3 s after your first ENTER the $name moves by itself, slowly (at most 0.25 rad/s), from where it is to the first posture of the recorded motion (joint $J at -22.5 degrees), and rests there for 1 s.$" \
      "^Then it follows the recorded motion for 3.4 s (joint $J between -22.5 and -14.5 degrees, at up to 0.15 rad/s) and holds the motion's last posture until the run ends.$" \
      "^The other six joints only float.$" \
      "^NOT ARRIVED: if in the last 0.5 s of that rest the $name is more than 5 degrees from the first posture, or moves faster than 0.5 rad/s, the motion does not start; the $name stays powered and holds where it is.$" \
      "^TRACK LOST: if on the way to the first posture or during the motion the $name stays more than 20 degrees off its moving reference for 0.5 s, the track ends there; the $name stays powered and holds where it is.$" \
      "^The motion's feedforward adds up to $J_FFL2 Nm outside the feedback's cap, and the two together are bounded at $J_EFF2 Nm.$" \
      "^With the $name outside its limits at your first ENTER, or a move to the first posture too long for the window, the track is refused and the $name just holds.$" \
      "^The run ends by itself, arm limp, if any arm joint moves faster than 4.0 rad/s averaged over 50 ms; nothing in this run stops it on how far a joint moves from where it is at your first ENTER.$" \
      "^$name track set (t=[0-9.]* s): a home move of 0.0 degrees to the motion's first posture, over [0-9.]* s from t=[0-9.]* s; the motion would start at t=[0-9.]* s$" \
      "^$name motion started at t=[0-9.]* s (the $name read [-+]0.00 degrees from its first posture): it follows the recorded motion for 3.40 s$" \
      "^$name motion over at t=[0-9.]* s: the $name holds the motion's last posture$" \
      "^$name PD candidate A: the $J_CAP2 Nm cap acted in [0-9]* updates; recorded motion followed from t=[0-9.]* s to its end, then its last posture held$" \
      "^  track: home move of [0-9.]* s from t=[0-9.]* s; the feedforward's $J_FFL2 Nm bound acted in [0-9]* updates, the $J_EFF2 Nm effort limit in [0-9]*$"
    grep -q "^# pd: joint=$J level=A kp=$J_KP kd=0.25 cap_nm=$J_CAP vel_tau_s=0.003 vel_hyst_rad=0 vel_res_tau_s=0 ramp_s=0.5 motion=track amplitude_rad=[0-9.e-]* peak_speed_rad_s=[0-9.e-]* move_delay_s=3 anchor=release$" \
      "$OUT/${name}_track.csv" || {
      echo "${name}_track: not the joint's \"# pd:\" line"; exit 1;
    }
    grep -q "^# track: .* first_rad=-0.392699082 last_rad=-0.392699082 .* ff_model=1 ff_rotor_kgm2=$J_ROTOR ff_friction_nm=$J_FRICTION ff_blend_rad_s=0.02 ff_limit_nm=$J_FFL effort_limit_nm=$J_EFF speed_stop_rad_s=4 tail_s=1 ff_load_lift=0 ff_load_lower=0$" \
      "$OUT/${name}_track.csv" || {
      echo "${name}_track: not the joint's \"# track:\" line"; exit 1;
    }
    joint_checked "${name}_track" \
      "^$name-PD log ok: .*, ended by the operator [0-9.]* s later, .*, $name PD candidate A verified (anchor at release, .*; motion followed from t=[0-9.]* s to its end, its last posture held;"
    tool_status pd_phases "${name}_track" 0 \
      ": PD on $J_PHASES; peak / final displacement per phase \[deg\]$" \
      "^  waiting  " "^  home  " "^  rest  " "^  motion  " "^  after  "
    tool_status pd_track "${name}_track" 0 "^outcome: COMPLETED$" \
      ": x7_pd --track on the $name (q$J); " \
      "the $name's peak 10 ms encoder speed "
    echo "$name: candidate A follows a recorded motion of the $name's column to its end"

    # J3b (the pan only): J3's track with --gains
    # kp=16,cap=2,ff_friction=0.4,effort=3 (x7_pd --gains with --track: the
    # pan's own gains, cap, friction level and effort limit), the same
    # setup. The console says so and names candidate A's figures they
    # replace, the effort limit it quotes is the run's; the "# pd:" line
    # ends with gains=own and the "# track:" line carries the friction
    # level and the effort limit in force; the checker replays them and
    # names them; pd_phases.py and pd_track.py read the log.
    if [ "$name" = pan ]; then
      start_emu "$OUT/tty_${name}_gains_track" "$OUT/emu_${name}_gains_track.log"
      place_servo "$OUT/tty_${name}_gains_track" "$J_ID" "$J_FIRST_PULSES"
      joint_run "${name}_gains_track" "$OUT/tty_${name}_gains_track" \
        "sleep 4; echo; sleep 10; echo" --track "$OUT/track_$name.zvs" \
        --gains kp=16,cap=2,ff_friction=0.4,effort=3 --evaluation-time 12 25
      joint_clean "${name}_gains_track"
      J_OWN="Kp 16 Nm/rad, cap 2 Nm, friction feedforward 0.4 Nm, effort limit 3 Nm in place of candidate A's Kp $J_KP Nm/rad, cap $J_CAP Nm, friction feedforward $J_FRICTION Nm, effort limit $J_EFF Nm"
      joint_said "^$name PD DEMONSTRATION on the reply-paced loop, with its own gains, following a recorded motion (outer deadline 25 s).$" \
        "^From your first ENTER on, $J_TITLE is held where it is at that moment by a PD controller with its OWN gains, not candidate A's (Kp 16 Nm/rad, Kd 0.25 Nm s/rad, its torque capped at 2 Nm); until then, and on every other joint throughout, the arm floats.$" \
        "^These gains were set for this run with --gains: $J_OWN.$" \
        "^With these gains the feedback can reach 2.00 Nm and may return the $J_MOVING quickly once it moves (how fast is not known with these gains).$" \
        "^The motion's feedforward adds up to $J_FFL2 Nm outside the feedback's cap, and the two together are bounded at 3.00 Nm.$" \
        "^To end the run, do NOT take hold of the arm first. The $name may still be pushing with up to 3.00 Nm (towards a posture it could not reach), and a touch can set the $J_MOVING moving.$" \
        "^$name motion over at t=[0-9.]* s: the $name holds the motion's last posture$" \
        "^$name PD with its own gains ($J_OWN): the 2.00 Nm cap acted in [0-9]* updates; recorded motion followed from t=[0-9.]* s to its end, then its last posture held$" \
        "^  track: home move of [0-9.]* s from t=[0-9.]* s; the feedforward's $J_FFL2 Nm bound acted in [0-9]* updates, the 3.00 Nm effort limit in [0-9]*$"
      if echo "$RUN" | grep -q "(candidate A: Kp\|Candidate A's feedback\|PD candidate A\|bounded at $J_EFF2 Nm\|up to $J_EFF2 Nm"; then
        echo "${name}_gains_track: candidate A's figures quoted as the run's"; exit 1
      fi
      grep -q "^# pd: joint=$J level=A kp=16 kd=0.25 cap_nm=2 vel_tau_s=0.003 vel_hyst_rad=0 vel_res_tau_s=0 ramp_s=0.5 motion=track amplitude_rad=[0-9.e-]* peak_speed_rad_s=[0-9.e-]* move_delay_s=3 anchor=release gains=own$" \
        "$OUT/${name}_gains_track.csv" || {
        echo "${name}_gains_track: not the joint's \"# pd:\" line with gains=own"; exit 1;
      }
      grep -q "^# track: .* first_rad=-0.392699082 last_rad=-0.392699082 .* ff_model=1 ff_rotor_kgm2=$J_ROTOR ff_friction_nm=0.4 ff_blend_rad_s=0.02 ff_limit_nm=$J_FFL effort_limit_nm=3 speed_stop_rad_s=4 tail_s=1 ff_load_lift=0 ff_load_lower=0$" \
        "$OUT/${name}_gains_track.csv" || {
        echo "${name}_gains_track: not the \"# track:\" line in force"; exit 1;
      }
      joint_checked "${name}_gains_track" \
        "^$name-PD log ok: .*, ended by the operator [0-9.]* s later, .*, $name PD with its own gains (kp=16 kd=0.25 cap_nm=2 ff_friction_nm=0.4 effort_limit_nm=3 ff_load_lift=0 ff_load_lower=0; candidate A: kp=$J_KP kd=0.25 cap_nm=$J_CAP ff_friction_nm=$J_FRICTION effort_limit_nm=$J_EFF ff_load_lift=0 ff_load_lower=0) verified (anchor at release, .*; motion followed from t=[0-9.]* s to its end, its last posture held;"
      if grep -q "candidate A verified" "$OUT/${name}_gains_track.check"; then
        echo "${name}_gains_track: the checker called it candidate A's"; exit 1
      fi
      tool_status pd_phases "${name}_gains_track" 0 \
        ": PD on $J_PHASES; peak / final displacement per phase \[deg\]$" \
        "^  waiting  " "^  home  " "^  rest  " "^  motion  " "^  after  "
      tool_status pd_track "${name}_gains_track" 0 "^outcome: COMPLETED$" \
        ": x7_pd --track on the $name (q$J); " \
        "the $name's peak 10 ms encoder speed "
      echo "$name: the track with its own gains, friction level and effort limit says so, its log validates as its own"
    fi

    # J3c (the tilt only): J3's track with --gains
    # ff_friction=0.05,ff_lift=0.4,ff_lower=0.27, the same setup: the
    # friction level 0.05 Nm plus 0.4 of the tilt's gravity term while the
    # reference lifts and 0.27 of it while it lowers. The emulated tilt
    # stays on its first frame (-22.5 degrees, the other joints at 0), its
    # gravity term far from 0, while the reference goes 8 degrees up and
    # back: both shares act. The console names them, "# track:" ends with
    # them, the checker recomputes each row's level from the row's gravity
    # term and names them, and the rows show both shares at work.
    if [ "$name" = tilt ]; then
      start_emu "$OUT/tty_${name}_load_track" "$OUT/emu_${name}_load_track.log"
      place_servo "$OUT/tty_${name}_load_track" "$J_ID" "$J_FIRST_PULSES"
      joint_run "${name}_load_track" "$OUT/tty_${name}_load_track" \
        "sleep 4; echo; sleep 10; echo" --track "$OUT/track_$name.zvs" \
        --gains ff_friction=0.05,ff_lift=0.4,ff_lower=0.27 \
        --evaluation-time 12 25
      joint_clean "${name}_load_track"
      J_OWN="friction feedforward 0.05 Nm, friction load share lifting 0.4, friction load share lowering 0.27 in place of candidate A's friction feedforward $J_FRICTION Nm, friction load share lifting 0, friction load share lowering 0"
      joint_said "^These gains were set for this run with --gains: $J_OWN.$" \
        "^$name motion over at t=[0-9.]* s: the $name holds the motion's last posture$" \
        "^$name PD with its own gains ($J_OWN): the $J_CAP2 Nm cap acted in [0-9]* updates; recorded motion followed from t=[0-9.]* s to its end, then its last posture held$"
      grep -q "^# pd: joint=$J level=A kp=$J_KP kd=0.25 cap_nm=$J_CAP vel_tau_s=0.003 vel_hyst_rad=0 vel_res_tau_s=0 ramp_s=0.5 motion=track amplitude_rad=[0-9.e-]* peak_speed_rad_s=[0-9.e-]* move_delay_s=3 anchor=release gains=own$" \
        "$OUT/${name}_load_track.csv" || {
        echo "${name}_load_track: not the joint's \"# pd:\" line with gains=own"; exit 1;
      }
      grep -q "^# track: .* first_rad=-0.392699082 last_rad=-0.392699082 .* ff_model=1 ff_rotor_kgm2=$J_ROTOR ff_friction_nm=0.05 ff_blend_rad_s=0.02 ff_limit_nm=$J_FFL effort_limit_nm=$J_EFF speed_stop_rad_s=4 tail_s=1 ff_load_lift=0.4 ff_load_lower=0.27$" \
        "$OUT/${name}_load_track.csv" || {
        echo "${name}_load_track: not the \"# track:\" line in force"; exit 1;
      }
      joint_checked "${name}_load_track" \
        "^$name-PD log ok: .*, ended by the operator [0-9.]* s later, .*, $name PD with its own gains (kp=$J_KP kd=0.25 cap_nm=$J_CAP ff_friction_nm=0.05 effort_limit_nm=$J_EFF ff_load_lift=0.4 ff_load_lower=0.27; candidate A: kp=$J_KP kd=0.25 cap_nm=$J_CAP ff_friction_nm=$J_FRICTION effort_limit_nm=$J_EFF ff_load_lift=0 ff_load_lower=0) verified (anchor at release, .*; motion followed from t=[0-9.]* s to its end, its last posture held;"
      # Both shares at work: the motion's rows with the reference moving
      # (|pd_dq_ref| > 0.05 rad/s) both lift and lower, the gravity term
      # (tau_request1 - pd_tau_applied) at least 0.3 Nm in size on each,
      # and pd_ff_friction the level of the row's direction times
      # tanh(pd_dq_ref / 0.02), within the prints.
      python3 - "$OUT/${name}_load_track.csv" "$J" <<'EOF'
import csv
import math
import sys

path, j = sys.argv[1], int(sys.argv[2])
with open(path) as f:
    rows = list(csv.DictReader(ln for ln in f if not ln.startswith("#")))
lifting = lowering = 0
for r in rows:
    dq = float(r["pd_dq_ref"])
    if r["pd_track_state"] != "4" or abs(dq) <= 0.05:
        continue
    g = float(r[f"tau_request{j}"]) - float(r["pd_tau_applied"])
    assert abs(g) >= 0.3, (r["t"], g)
    share = 0.4 if dq * g > 0.0 else 0.27
    if dq * g > 0.0:
        lifting += 1
    else:
        lowering += 1
    want = (0.05 + share * abs(g)) * math.tanh(dq / 0.02)
    assert abs(float(r["pd_ff_friction"]) - want) <= 1e-4, (
        r["t"], r["pd_ff_friction"], want)
assert lifting > 500 and lowering > 500, (lifting, lowering)
print(f"the tilt's load shares: {lifting} lifting and {lowering} lowering "
      "rows, each at its level")
EOF
      tool_status pd_track "${name}_load_track" 0 "^outcome: COMPLETED$" \
        ": x7_pd --track on the $name (q$J); "
      echo "$name: the track with the friction level following the load says so, its log validates with both shares at work"
    fi
  done

  # J4: a track not completed on a new joint: the tilt placed 8 degrees
  # off its first frame (1883 pulses, the positive side): the home move
  # takes the reference there, the tilt stays: NOT ARRIVED (by position)
  # at the end of the rest, held at the deciding reading.
  joint_spec tilt
  start_emu "$OUT/tty_tilt_track_far" "$OUT/emu_tilt_track_far.log"
  place_servo "$OUT/tty_tilt_track_far" 3 1883
  joint_run tilt_track_far "$OUT/tty_tilt_track_far" \
    "sleep 4; echo; sleep 7; echo" --track "$OUT/track_tilt.zvs" \
    --evaluation-time 12 25
  joint_clean tilt_track_far
  joint_said "^tilt track set (t=[0-9.]* s): a home move of 8.0 degrees in the negative direction of joint 1 (the upper arm tilts in the joint's negative direction) to the motion's first posture, over [0-9.]* s from t=[0-9.]* s; the motion would start at t=[0-9.]* s$" \
    "^tilt NOT ARRIVED at t=[0-9.]* s: the tilt read +[0-9.]* degrees from the motion's first posture at t=[0-9.]* s (more than the 5 degrees allowed); there is no motion, and the tilt keeps holding where it is, powered$" \
    "^tilt PD candidate A: the 1.00 Nm cap acted in [0-9]* updates; NOT ARRIVED (too far from the first posture at t=[0-9.]* s), no motion; the tilt was held where it was$"
  if echo "$RUN" | grep -q "^tilt motion started"; then
    echo "tilt_track_far: the motion started"; exit 1
  fi
  joint_checked tilt_track_far \
    "^tilt-PD log ok: .*, tilt PD candidate A verified (anchor at release, .*; NOT ARRIVED (position +0\.[0-9]* at t=[0-9.]* s), held at the deciding reading;"
  tool_status pd_phases tilt_track_far 0 "^  home  " "^  rest  " "^  held  "
  if grep -q "^  motion  " "$OUT/pd_phases_tilt_track_far.txt"; then
    echo "pd_phases.py found a motion phase in the tilt's NOT ARRIVED log"
    exit 1
  fi
  tool_status pd_track tilt_track_far 0 "^outcome: NOT ARRIVED$" \
    "^  the arrival watch broke at t=[0-9.]* s: position +0\.[0-9]* rad (+[0-9.]* deg) off the first frame; the tilt held at the deciding reading$"
  cat "$OUT/pd_track_tilt_track_far.txt"
  echo "a track whose first posture the tilt never reaches: NOT ARRIVED, the tilt held, powered"

  # J6: x7_pd --step positive --lift-only (the tilt's step only; reviewer,
  # 2026-12-08), the whole arm placed at a recorded release posture of
  # sitting 15 (degrees, joints 0 to 7, as encoder counts from 2048; ids 2
  # to 9). Forward, (-5.098,-28.828,6.855,-88.594,-2.109,-2.373,7.207,
  # -1.846): the step lifts the upper arm against gravity, so it is set and
  # taken; "# pd:" ends with lift_only=1, "# pd_lift:" records both
  # decisions as lifts (the engagement's and JointPd's at the step's time,
  # on the same reading and gravity term: the emulated arm does not move),
  # and the checker ties them to the engaging and the deciding row.
  # Backward, (-3.604,43.682,0.879,-101.602,-1.143,-0.352,12.744,-1.670),
  # the posture whose positive step went with gravity on the arm: one
  # refusal line with the reading (+43.7 degrees) and the gravity term
  # (negative; -0.51 Nm, as on the arm), the summary's REFUSED with both,
  # move_refused=1, no step, the step's time not evaluated; the checker,
  # pd_hold.py, pd_phases.py and pd_step.py read it as a refused step. Both
  # runs' console figures are the engaging row's (q1, and tau_request1 -
  # pd_tau, pd_tau being 0 there).
  joint_spec tilt
  J_LIFT_SAID="^With --lift-only the step is also refused unless at your first ENTER the tilt leans forward (a negative reading) and its gravity term is positive: the step must lift the arm against gravity; otherwise the tilt just holds.$"
  J_LIFT_AGAIN="^The same is checked again when the step's time comes, and a step that would no longer lift the arm is not taken: the tilt keeps holding.$"
  # lift_line LOG PATTERN: the log's "# pd_lift:" line (the last but one),
  # printed, matches PATTERN.
  lift_line() {
    local line
    line=$(pd_lift_of "$OUT/$1.csv")
    echo "$1: $line"
    echo "$line" | grep -q -- "$2" || {
      echo "$1: not the \"# pd_lift:\" line expected: $2"; exit 1;
    }
  }
  # lift_place LINK PULSES...: servo IDs 2, 3, ... placed at PULSES.
  lift_place() {
    local link="$1" id=2 pulses
    shift
    for pulses in "$@"; do
      place_servo "$link" "$id" "$pulses"
      id=$((id + 1))
    done
  }
  # lift_row LOG [CONSOLE-DEGREES CONSOLE-NM]: the engaging row's reading
  # in degrees and gravity term in Nm printed; with the console's figures
  # (%+.1f and %+.2f of the app's values), each within its print's
  # rounding of the row's (q1 prints %.6f rad, tau_request1 and pd_tau
  # %.4f Nm).
  lift_row() {
    python3 - "$OUT/$1.csv" "${2:-}" "${3:-}" <<'LIFTEOF'
import csv, math, sys
with open(sys.argv[1]) as f:
    rows = list(csv.DictReader(ln for ln in f if not ln.startswith("#")))
k = next(i for i, r in enumerate(rows) if r["released"] == "1") + 1
r = rows[k]
assert float(r["pd_tau"]) == 0.0, f"pd_tau {r['pd_tau']} on the engaging row"
q = math.degrees(float(r["q1"]))
g = float(r["tau_request1"]) - float(r["pd_tau"])
print(f"engaging row t={r['t']}: q1 {r['q1']} rad ({q:+.4f} degrees), "
      f"gravity term tau_request1 - pd_tau {g:+.4f} Nm")
if sys.argv[2]:
    said_q, said_g = float(sys.argv[2]), float(sys.argv[3])
    assert abs(said_q - q) <= 0.05 + 1e-4, (said_q, q)
    assert abs(said_g - g) <= 0.005 + 5e-5, (said_g, g)
    print(f"the console's {sys.argv[2]} degrees and {sys.argv[3]} Nm are "
          "the engaging row's")
LIFTEOF
  }
  start_emu "$OUT/tty_tilt_lift" "$OUT/emu_tilt_lift.log"
  lift_place "$OUT/tty_tilt_lift" 1990 1720 2126 1040 2024 2021 2130 2027
  joint_run tilt_lift "$OUT/tty_tilt_lift" "sleep 4; echo; sleep 13; echo" \
    --step positive --lift-only --evaluation-time 25 35
  joint_clean tilt_lift
  joint_named
  joint_said "^8 s after your first ENTER the program moves the tilt's reference by 10 degrees in the positive direction of joint 1 (the upper arm tilts in the joint's positive direction), all at once.$" \
    "^With less than 20 degrees of room to the joint's limit on that side at your first ENTER, the step is refused and the tilt just holds.$" \
    "$J_LIFT_SAID" "$J_LIFT_AGAIN" \
    "^tilt PD candidate A: the 1.00 Nm cap acted in [0-9]* updates; reference step of 10 degrees in the positive direction, in effect from t=[0-9.]* s$"
  [ "$(echo "$RUN" | grep -c "^tilt reference step at t=[0-9.]* s: 10 degrees in the positive direction of joint 1, all at once; the upper arm tilts and the whole arm with it$")" -eq 1 ] || {
    echo "tilt_lift: not one step line"; exit 1;
  }
  if echo "$RUN" | grep -q "^tilt step refused\|REFUSED"; then
    echo "tilt_lift: the step was refused"; exit 1
  fi
  grep -q "^# pd: joint=1 level=A kp=8 kd=0.25 cap_nm=1 vel_tau_s=0.003 vel_hyst_rad=0 vel_res_tau_s=0 ramp_s=0.5 motion=step amplitude_rad=0.174532925 peak_speed_rad_s=0 move_delay_s=8 anchor=release lift_only=1$" \
    "$OUT/tilt_lift.csv" || {
    echo "tilt_lift: not the tilt's \"# pd:\" line with lift_only=1"; exit 1;
  }
  pd_summary_of "$OUT/tilt_lift.csv" | grep -q "^# pd_summary: clamped_updates=[0-9]* move_started=1 move_t0=[0-9.]* engaged=1 engage_t=[0-9.]* move_amplitude=0.174532925 move_refused=0 limiter_clamped_rows=0 limiter_gated_rows=0$"
  # both decisions a lift, on the forward posture's reading (1720 pulses)
  # and its gravity term (+2.25 Nm), the step's time's the engagement's
  J_FWD_LIFT="^# pd_lift: engage_checked=1 engage_q_rad=-0\\.50314569842649026 engage_tau_g_nm=2\\.251[0-9]* engage_lift=1 step_checked=1 step_q_rad=-0\\.50314569842649026 step_tau_g_nm=2\\.251[0-9]* step_lift=1 sign=+1$"
  lift_line tilt_lift "$J_FWD_LIFT"
  lift_row tilt_lift
  joint_checked tilt_lift \
    "^tilt-PD log ok: .*, ended by the operator [0-9.]* s later, .*, tilt PD candidate A verified (anchor at release, engaged at t=[0-9.]* s; step of +0.174533 rad at t=[0-9.]* s, in force from the row at t=[0-9.]* s; velocity estimate default; lift only: a lift at the engaging row (q1 -28.8 degrees, gravity term +2.251[0-9]* Nm), a lift at the step's time (q1 -28.8 degrees, gravity term +2.251[0-9]* Nm); max |pd_tau| 1.0000 Nm, cap 1 Nm acted on [0-9]* rows; limiter on joint 1: 0 clamped rows, 0 gated rows; motion stop armed, not tripped"
  tool_status pd_phases tilt_lift 0 \
    ": PD on joint 1 (tilt); peak / final displacement per phase \[deg\]$" \
    "^  step  "
  tool_status pd_step tilt_lift 4 \
    ": reference-step response of a PD step run on joint 1 (tilt), level=A kp=8 kd=0.25 cap_nm=1 ramp_s=0.5 amplitude_rad=0.174533 " \
    "^  step row t=[0-9.]* s: " \
    "^verdict: NONE (no pass figures are set for the tilt (joint 1): "
  tool_status pd_hold tilt_lift 4 \
    "^  step run: pd_q_ref steps by +10.0000 deg at t=[0-9.]* s; the window lies before the step" \
    "^verdict: NONE (no pass figures are set for the tilt (joint 1): "
  # (pd_osc.py flags the step the emulated tilt never follows: the cap
  # acting from the step on)
  tool_status pd_osc tilt_lift 1 "^step row at [0-9.]* s ([0-9.]* s after the marker)$" \
    "^FLAG at-the-cap: step: "
  echo "the tilt's lifting step from the forward release posture: set and taken, its log validates"

  # ... and the same posture with every option of a run sheet's command at
  # once (--gains kp=12,cap=2 --velocity-hysteresis --rest-on-grid --step
  # positive --lift-only): the "# pd:" line carries the three optional keys
  # in their order (ref_grid_rad, lift_only, gains=own), the instructions
  # have the option's sentence beside the run's own gains, and the checker
  # recomputes the lift on a log with its own gains.
  start_emu "$OUT/tty_tilt_lift_own" "$OUT/emu_tilt_lift_own.log"
  lift_place "$OUT/tty_tilt_lift_own" 1990 1720 2126 1040 2024 2021 2130 2027
  joint_run tilt_lift_own "$OUT/tty_tilt_lift_own" \
    "sleep 4; echo; sleep 13; echo" --gains kp=12,cap=2 \
    --velocity-hysteresis --rest-on-grid --step positive --lift-only \
    --evaluation-time 25 35
  joint_clean tilt_lift_own
  joint_said "^From your first ENTER on, the shoulder tilt joint (joint 1, servo ID 3) is held where it is at that moment by a PD controller with its OWN gains, not candidate A's (Kp 12 Nm/rad, Kd 0.25 Nm s/rad, its torque capped at 2 Nm, velocity hysteresis on, references at rest on the encoder grid); until then, and on every other joint throughout, the arm floats.$" \
    "^These gains were set for this run with --gains: Kp 12 Nm/rad, cap 2 Nm in place of candidate A's Kp 8 Nm/rad, cap 1 Nm.$" \
    "$J_LIFT_SAID" "$J_LIFT_AGAIN" \
    "^tilt reference step at t=[0-9.]* s: 10 degrees in the positive direction of joint 1, all at once; the upper arm tilts and the whole arm with it$"
  if echo "$RUN" | grep -q "^tilt step refused\|REFUSED"; then
    echo "tilt_lift_own: the step was refused"; exit 1
  fi
  grep -q "^# pd: joint=1 level=A kp=12 kd=0.25 cap_nm=2 vel_tau_s=0.003 vel_hyst_rad=0.00154932[0-9]* vel_res_tau_s=0.03 ramp_s=0.5 motion=step amplitude_rad=0.174532925 peak_speed_rad_s=0 move_delay_s=8 anchor=release ref_grid_rad=0.00153398079 lift_only=1 gains=own$" \
    "$OUT/tilt_lift_own.csv" || {
    echo "tilt_lift_own: not the \"# pd:\" line with ref_grid_rad, lift_only=1 and gains=own in that order"; exit 1;
  }
  lift_line tilt_lift_own "$J_FWD_LIFT"
  lift_row tilt_lift_own
  joint_checked tilt_lift_own \
    "^tilt-PD log ok: .*, tilt PD with its own gains (kp=12 kd=0.25 cap_nm=2; candidate A: kp=8 kd=0.25 cap_nm=1) verified (anchor at release, engaged at t=[0-9.]* s; step of +0.17[0-9]* rad at t=[0-9.]* s, in force from the row at t=[0-9.]* s; velocity estimate with hysteresis; references at rest on the encoder grid; lift only: a lift at the engaging row (q1 -28.8 degrees, gravity term +2.251[0-9]* Nm), a lift at the step's time (q1 -28.8 degrees, gravity term +2.251[0-9]* Nm); max |pd_tau| 2.0000 Nm, cap 2 Nm acted on [0-9]* rows; limiter on joint 1: 0 clamped rows, 0 gated rows; motion stop armed, not tripped"
  echo "the tilt's lifting step with its own gains, the hysteresis and the grid: the three optional keys in order, its log validates"

  start_emu "$OUT/tty_tilt_lift_refused" "$OUT/emu_tilt_lift_refused.log"
  lift_place "$OUT/tty_tilt_lift_refused" 2007 2545 2058 892 2035 2044 2193 2029
  joint_run tilt_lift_refused "$OUT/tty_tilt_lift_refused" \
    "sleep 4; echo; sleep 13; echo" --step positive --lift-only \
    --evaluation-time 25 35
  joint_clean tilt_lift_refused
  joint_named
  joint_said "$J_LIFT_SAID" "$J_LIFT_AGAIN" \
    "^tilt step refused (t=[0-9.]* s): with --lift-only the step must lift the arm against gravity, and at the release posture joint 1 reads +43.7 degrees (a positive step lifts only from a negative reading) with a gravity term of -[0-9.]* Nm (it must be positive); the tilt is held there, with no step$" \
    "^tilt PD candidate A: the 1.00 Nm cap acted in 0 updates; reference step REFUSED (with --lift-only: at the release posture joint 1 read +43.7 degrees with a gravity term of -[0-9.]* Nm, so the positive step would not have lifted the arm against gravity; the tilt was held there)$"
  [ "$(echo "$RUN" | grep -c "^tilt step refused (t=")" -eq 1 ] || {
    echo "tilt_lift_refused: not one refusal line"; exit 1;
  }
  if echo "$RUN" | grep -q "^tilt reference step at"; then
    echo "tilt_lift_refused: a step was taken"; exit 1
  fi
  LIFT_REFUSED=$(echo "$RUN" | grep "^tilt step refused (t=")
  LIFT_Q=$(echo "$LIFT_REFUSED" | sed 's/.* joint 1 reads \([-+][0-9.]*\) degrees .*/\1/')
  LIFT_G=$(echo "$LIFT_REFUSED" | sed 's/.* with a gravity term of \([-+][0-9.]*\) Nm .*/\1/')
  echo "the app printed for the backward release posture: joint 1 $LIFT_Q degrees, gravity term $LIFT_G Nm (on the arm, sitting 15: +43.68 degrees, -0.512 Nm)"
  [ "$LIFT_Q" = "+43.7" ] && [ "$LIFT_G" = "-0.51" ] || {
    echo "tilt_lift_refused: not +43.7 degrees and -0.51 Nm"; exit 1;
  }
  grep -q "^# pd: joint=1 level=A kp=8 kd=0.25 cap_nm=1 vel_tau_s=0.003 vel_hyst_rad=0 vel_res_tau_s=0 ramp_s=0.5 motion=step amplitude_rad=0.174532925 peak_speed_rad_s=0 move_delay_s=8 anchor=release lift_only=1$" \
    "$OUT/tilt_lift_refused.csv" || {
    echo "tilt_lift_refused: not the tilt's \"# pd:\" line with lift_only=1"; exit 1;
  }
  pd_summary_of "$OUT/tilt_lift_refused.csv" | grep -q "^# pd_summary: clamped_updates=0 move_started=0 move_t0=-1 engaged=1 engage_t=[0-9.]* move_amplitude=0 move_refused=1 limiter_clamped_rows=0 limiter_gated_rows=0$"
  # refused at the engagement (not a lift: 497 pulses, +43.7 degrees, with
  # a negative gravity term), never evaluated at the step's time
  lift_line tilt_lift_refused "^# pd_lift: engage_checked=1 engage_q_rad=0\\.76238845157916368 engage_tau_g_nm=-0\\.51[0-9]* engage_lift=0 step_checked=0 step_q_rad=0 step_tau_g_nm=0 step_lift=0 sign=+1$"
  lift_row tilt_lift_refused "$LIFT_Q" "$LIFT_G"
  joint_checked tilt_lift_refused \
    "^tilt-PD log ok: .*, ended by the operator [0-9.]* s later, .*, tilt PD candidate A verified (anchor at release, engaged at t=[0-9.]* s; step refused; velocity estimate default; lift only: NOT a lift at the engaging row (q1 +43.7 degrees, gravity term -0.51[0-9]* Nm), not evaluated at the step's time; max |pd_tau| 0.0000 Nm, cap 1 Nm acted on 0 rows; limiter on joint 1: 0 clamped rows, 0 gated rows; motion stop armed, not tripped"
  tool_status pd_hold tilt_lift_refused 4 \
    "^  step run: the step was refused (move_refused=1); scored as a hold$" \
    "^verdict: NONE (no pass figures are set for the tilt (joint 1): "
  tool_status pd_phases tilt_lift_refused 0 "^  supported " "^  released "
  if grep -q "^  step  " "$OUT/pd_phases_tilt_lift_refused.txt"; then
    echo "pd_phases.py found a step phase in the refused step's log"; exit 1
  fi
  tool_status pd_step tilt_lift_refused 4 \
    "^  the measures lack: the step was refused (move_refused=1: no room to the joint's limit, or with --lift-only not a lift against gravity): pd_q_ref stays at the anchor; the run is a plain hold (pd_hold.py scores it)$"
  # (pd_osc.py flags a step run without a step row, refused or not taken)
  tool_status pd_osc tilt_lift_refused 1 "^FLAG step-missing: no step row$"
  echo "the tilt's step from the backward release posture: refused with the reading and the gravity term, held, its log validates as a refused step"

  # The reviewer's re-evaluation (2026-12-08): JointPd decides the lift
  # again in the update that would take the step, on that update's reading
  # and gravity term. Two runs whose step is set as a lift at the
  # engagement and dropped at its time as not a lift (move_refused=3), each
  # carried there by dxl_emu --ramp (from the switch to current mode: about
  # 2.5 s after the engagement, 4 s before the rest window). The run must
  # not refuse at the engagement, must write exactly one "NOT taken" line
  # with the reading and the gravity term JointPd decided on (those of the
  # "# pd_lift:" line, as printed), must never step the reference, and its
  # log must pass the checker and read as a step not taken in every tool.
  # lift_dropped LOG DEGREES NM LIFT-LINE VERDICT-WORDS: those assertions,
  # DEGREES and NM the console's figures, LIFT-LINE the "# pd_lift:" line's
  # pattern, VERDICT-WORDS the checker's lift words.
  lift_dropped() {
    local log="$1" deg="$2" nm="$3" lift="$4" words="$5" tool
    joint_clean "$log"
    joint_named
    joint_said "$J_LIFT_SAID" "$J_LIFT_AGAIN" \
      "^tilt reference step NOT taken (t=[0-9.]* s): with --lift-only the step must lift the arm against gravity, and at the step's time joint 1 reads $deg degrees (a positive step lifts only from a negative reading) with a gravity term of $nm Nm (it must be positive); the tilt stays held where it was at your first ENTER$" \
      "^tilt PD candidate A: the 1.00 Nm cap acted in 0 updates; reference step of 10 degrees in the positive direction NOT taken at t=[0-9.]* s: with --lift-only it must lift the arm against gravity, and at the step's time joint 1 read $deg degrees with a gravity term of $nm Nm, so the positive step would not have lifted it; the tilt was held where it was at the first ENTER, with no step$"
    [ "$(echo "$RUN" | grep -c "^tilt reference step NOT taken (t=")" -eq 1 ] || {
      echo "$log: not one NOT-taken line"; exit 1;
    }
    if echo "$RUN" | grep -q "^tilt step refused\|REFUSED"; then
      echo "$log: the step was refused at the engagement"; exit 1
    fi
    if echo "$RUN" | grep -q "^tilt reference step at"; then
      echo "$log: a step was taken"; exit 1
    fi
    grep -q "^# pd: joint=1 level=A kp=8 kd=0.25 cap_nm=1 vel_tau_s=0.003 vel_hyst_rad=0 vel_res_tau_s=0 ramp_s=0.5 motion=step amplitude_rad=0.174532925 peak_speed_rad_s=0 move_delay_s=8 anchor=release lift_only=1$" \
      "$OUT/$log.csv" || {
      echo "$log: not the tilt's \"# pd:\" line with lift_only=1"; exit 1;
    }
    pd_summary_of "$OUT/$log.csv" | grep -q "^# pd_summary: clamped_updates=0 move_started=0 move_t0=[0-9.]* engaged=1 engage_t=[0-9.]* move_amplitude=0.174532925 move_refused=3 limiter_clamped_rows=0 limiter_gated_rows=0$" || {
      echo "$log: not move_refused=3 with the step set"; exit 1;
    }
    lift_line "$log" "$lift"
    # the console's figures are the line's step values, as printed (%+.1f
    # degrees, %+.2f Nm), and no row steps the reference from the
    # engaging row on
    python3 - "$OUT/$log.csv" "$deg" "$nm" <<'DROPEOF'
import csv, math, sys
with open(sys.argv[1]) as f:
    text = f.read().splitlines()
lift = dict(tok.split("=", 1) for tok in next(
    ln for ln in text if ln.startswith("# pd_lift:")).split()[2:])
deg = f"{math.degrees(float(lift['step_q_rad'])):+.1f}"
nm = f"{float(lift['step_tau_g_nm']):+.2f}"
assert (deg, nm) == (sys.argv[2], sys.argv[3]), (deg, nm, sys.argv[2:])
rows = list(csv.DictReader(ln for ln in text if not ln.startswith("#")))
k = next(i for i, r in enumerate(rows) if r["released"] == "1") + 1
refs = {r["pd_q_ref"] for r in rows[k:]}
assert refs == {rows[k]["pd_q_ref"]}, refs
print(f"step's time: q1 {lift['step_q_rad']} rad ({deg} degrees), gravity "
      f"term {lift['step_tau_g_nm']} Nm ({nm}), the console's; pd_q_ref "
      f"{rows[k]['pd_q_ref']} on all {len(rows) - k} rows from the "
      "engaging row on: no step row")
DROPEOF
    joint_checked "$log" \
      "^tilt-PD log ok: .*, ended by the operator [0-9.]* s later, .*, tilt PD candidate A verified (anchor at release, engaged at t=[0-9.]* s; step not taken (not a lift at its time), decided at the row t=[0-9.]* s, the step of +0.174533 rad set for t=[0-9.]* s; velocity estimate default; $words; max |pd_tau| [0-9.]* Nm, cap 1 Nm acted on 0 rows; limiter on joint 1: 0 clamped rows, 0 gated rows; motion stop armed, not tripped"
    tool_status pd_step "$log" 4 \
      "^  the measures lack: the step was not taken: with --lift-only it would not have lifted the arm against gravity when its time came, the tilt at rest on its anchor (move_refused=3); the run is a plain hold (pd_hold.py scores it)$"
    tool_status pd_hold "$log" 4 \
      "^  step run: the step was not taken (move_refused=3: with --lift-only not a lift against gravity when its time came); scored as a hold$" \
      "^verdict: NONE (no pass figures are set for the tilt (joint 1): "
    tool_status pd_phases "$log" 0 "^  supported " "^  released "
    if grep -q "^  step  " "$OUT/pd_phases_$log.txt"; then
      echo "pd_phases.py found a step phase in $log's log"; exit 1
    fi
    tool_status pd_osc "$log" 1 "^FLAG step-missing: no step row$"
    for tool in pd_step pd_hold pd_phases pd_osc; do
      if grep -q "not at rest" "$OUT/${tool}_$log.txt"; then
        echo "$tool.py calls $log's step not at rest"; exit 1
      fi
    done
  }
  # (a) the tilt one count below zero (2047 pulses) on the forward arm
  # (its gravity term about +1.28 Nm): a lift at the engagement; ramped one
  # count up to zero (2048) at 6 s, inside the rest band (one count): at
  # rest at the step's time, its reading zero, not a lift.
  start_emu "$OUT/tty_tilt_lift_count" "$OUT/emu_tilt_lift_count.log" \
    --ramp 3:6:0.0015339807878856412:0.1
  lift_place "$OUT/tty_tilt_lift_count" 1990 2047 2126 1040 2024 2021 2130 2027
  joint_run tilt_lift_count "$OUT/tty_tilt_lift_count" \
    "sleep 4; echo; sleep 13; echo" --step positive --lift-only \
    --evaluation-time 25 35
  lift_dropped tilt_lift_count +0.0 +1.27 \
    "^# pd_lift: engage_checked=1 engage_q_rad=-0\.0015339807878856412 engage_tau_g_nm=1\.27[0-9]* engage_lift=1 step_checked=1 step_q_rad=0 step_tau_g_nm=1\.27[0-9]* step_lift=0 sign=+1$" \
    "lift only: a lift at the engaging row (q1 -0.1 degrees, gravity term +1.27[0-9]* Nm), NOT a lift at the step's time (q1 +0.0 degrees, gravity term +1.27[0-9]* Nm)"
  echo "the tilt one count below zero, carried to zero before the step: a lift at the engagement, dropped at its time as not a lift, held, its log validates"
  # (b) the tilt 6 counts forward (2042, -0.53 degrees), the elbow bent
  # 88.6 degrees, the upper-arm twist at 80.4 degrees (2963): the forearm
  # in front of the tilt's axis, its gravity term about +0.23 Nm, a lift
  # at the engagement; the floating twist ramped by 228 counts to 100.4
  # degrees (3191) over 1 s from 6 s (0.35 rad/s, 20 degrees: within the
  # motion stop's 2 rad/s and 30 degrees): the forearm behind the axis,
  # the gravity term about -0.21 Nm at the step's time, the tilt at rest
  # on its anchor: not a lift.
  start_emu "$OUT/tty_tilt_lift_twist" "$OUT/emu_tilt_lift_twist.log" \
    --ramp 4:6:0.34974761963792619:1
  lift_place "$OUT/tty_tilt_lift_twist" 1990 2042 2963 1040 2024 2021 2130 2027
  joint_run tilt_lift_twist "$OUT/tty_tilt_lift_twist" \
    "sleep 4; echo; sleep 13; echo" --step positive --lift-only \
    --evaluation-time 25 35
  lift_dropped tilt_lift_twist -0.5 -0.21 \
    "^# pd_lift: engage_checked=1 engage_q_rad=-0\.0092038847273138[0-9]* engage_tau_g_nm=0\.23[0-9]* engage_lift=1 step_checked=1 step_q_rad=-0\.0092038847273138[0-9]* step_tau_g_nm=-0\.21[0-9]* step_lift=0 sign=+1$" \
    "lift only: a lift at the engaging row (q1 -0.5 degrees, gravity term +0.23[0-9]* Nm), NOT a lift at the step's time (q1 -0.5 degrees, gravity term -0.21[0-9]* Nm)"
  echo "the tilt held slightly forward while the floating twist swings the forearm behind its axis: a lift at the engagement, dropped at its time as not a lift, held, its log validates"

  # J5: tampered copies of the forearm's logs, each refused by --pd with
  # its own message (the whole last line): a wrong gain, a wrong friction,
  # the elbow's earlier friction (accepted on the elbow only), the pan's
  # gains and cap, the pan's four feedforward figures, a run mode of
  # another joint, the large joints' step size, and a gain level on a joint
  # without a ladder.
  # joint_refused NAME SOURCE REASON SED-EXPRESSION...: SOURCE.csv edited
  # by sed into NAME.csv, which must differ and be refused with REASON.
  joint_refused() {
    local name="$1" src="$2" reason="$3" why
    shift 3
    sed "$@" "$OUT/$src.csv" >"$OUT/$name.csv"
    if cmp -s "$OUT/$src.csv" "$OUT/$name.csv"; then
      echo "$name.csv: the tampering changed nothing"; exit 1
    fi
    if why=$(python3 "$CHECK" --pd "$OUT/$name.csv" 2>&1); then
      echo "$name.csv validated with --pd"; exit 1
    fi
    echo "$name.csv refused: $(echo "$why" | tail -n 1)"
    [ "$(echo "$why" | tail -n 1)" = "AssertionError: $reason" ] || {
      echo "$name.csv refused for another reason than: $reason"; exit 1;
    }
  }
  joint_refused joints_bad_kp forearm_hold \
    "--pd: candidate A declares kp=6, the tuning table says 5" \
    's/^\(# pd: .*\) kp=5 /\1 kp=6 /'
  joint_refused joints_bad_friction forearm_track \
    "--pd: track ff_friction_nm=0.06, the setting is 0.05" \
    's/^\(# track: .*\) ff_friction_nm=0\.05 /\1 ff_friction_nm=0.06 /'
  joint_refused joints_bad_elbow_friction forearm_track \
    "--pd: track ff_friction_nm=0.5, the setting is 0.05" \
    's/^\(# track: .*\) ff_friction_nm=0\.05 /\1 ff_friction_nm=0.5 /'
  joint_refused joints_bad_pan_gains forearm_hold \
    "--pd: candidate A declares kp=8, the tuning table says 5" \
    's/^\(# pd: .*\) kp=5 kd=0\.25 cap_nm=0\.5 /\1 kp=8 kd=0.25 cap_nm=1 /'
  joint_refused joints_bad_pan_track forearm_track \
    "--pd: track ff_rotor_kgm2=0.02, the setting is 0.01" \
    -e 's/^\(# track: .*\) ff_rotor_kgm2=0\.01 ff_friction_nm=0\.05 /\1 ff_rotor_kgm2=0.02 ff_friction_nm=0.1 /' \
    -e 's/^\(# track: .*\) ff_limit_nm=0\.5 effort_limit_nm=1 /\1 ff_limit_nm=1 effort_limit_nm=1.5 /'
  grep -q "^# track: .* ff_rotor_kgm2=0.02 ff_friction_nm=0.1 ff_blend_rad_s=0.02 ff_limit_nm=1 effort_limit_nm=1.5 " \
    "$OUT/joints_bad_pan_track.csv"
  joint_refused joints_bad_mode forearm_hold \
    "--pd: the PD is on joint 4, not the wrist flex joint 5 (run_mode flex-pd)" \
    's/^# run_mode: forearm-pd$/# run_mode: flex-pd/'
  joint_refused joints_bad_step forearm_step \
    "--pd: a step of amplitude_rad=0.174532925, candidate A's step is 0.0872664626 rad (5 degrees, unsigned)" \
    's/^\(# pd: .*\) amplitude_rad=0\.0872664626 /\1 amplitude_rad=0.174532925 /'
  joint_refused joints_bad_level forearm_hold \
    "--pd: level=1 on the forearm twist joint 4: the forearm PD has no gain levels (candidate A only: level=A)" \
    's/^# pd: joint=4 level=A /# pd: joint=4 level=1 /'
  echo "tampered logs of the forearm correctly refused, each for its own reason"
  # x7_pd --gains, tampered copies of the pan's logs: the key removed (the
  # run's own kd then declared as candidate A's), the key added to a table
  # run (nothing changed), a value beyond the option's bounds, an effort
  # limit below the cap in a track log, and the key not the line's last.
  joint_refused joints_gains_removed pan_gains_hold \
    "--pd: candidate A declares kd=0.125, the tuning table says 0.25" \
    's/^\(# pd: .*\) gains=own$/\1/'
  joint_refused joints_gains_added pan_hold \
    "--pd: gains=own but every figure is candidate A's on the shoulder pan joint 0 (kp=8 kd=0.25 cap_nm=1): --gains must change something" \
    's/^\(# pd: .*\)$/\1 gains=own/'
  joint_refused joints_gains_beyond pan_gains_hold \
    "--pd: gains=own declares kd=1.5, outside the pan's bounds for --gains, 0.05 to 1" \
    's/^\(# pd: .*\) kd=0\.125 /\1 kd=1.5 /'
  joint_refused joints_gains_effort pan_gains_track \
    "--pd: gains=own with track effort_limit_nm=1.5 below cap_nm=2 (the effort limit is at least the cap)" \
    's/^\(# track: .*\) effort_limit_nm=3 /\1 effort_limit_nm=1.5 /'
  joint_refused joints_gains_not_last pan_gains_hold \
    "--pd: gains=own is not the '# pd:' line's last key" \
    -e 's/^\(# pd: .*\) gains=own$/\1/' \
    -e 's/^# pd: joint=0 level=A /# pd: joint=0 level=A gains=own /'
  echo "tampered logs of the pan's runs with their own gains correctly refused, each for its own reason"
  # The friction level's load shares (the "# track:" line's last two keys):
  # tampered copies of J3c's log, of J3's tilt log and of the forearm's,
  # each refused for its own reason; a row's message holds the row's
  # numbers, so PART (a fixed string) is looked for in it.
  # joint_refused_part NAME SOURCE PART SED-EXPRESSION...: as
  # joint_refused, PART somewhere in the refusal's last line.
  joint_refused_part() {
    local name="$1" src="$2" part="$3" why
    shift 3
    sed "$@" "$OUT/$src.csv" >"$OUT/$name.csv"
    if cmp -s "$OUT/$src.csv" "$OUT/$name.csv"; then
      echo "$name.csv: the tampering changed nothing"; exit 1
    fi
    if why=$(python3 "$CHECK" --pd "$OUT/$name.csv" 2>&1); then
      echo "$name.csv validated with --pd"; exit 1
    fi
    echo "$name.csv refused: $(echo "$why" | tail -n 1)"
    echo "$why" | tail -n 1 | grep -qF -- "$part" || {
      echo "$name.csv refused for another reason than: $part"; exit 1;
    }
  }
  joint_refused_part joints_load_swapped tilt_load_track \
    " is not the level (0.05 + ff_load_" \
    's/^\(# track: .*\) ff_load_lift=0\.4 ff_load_lower=0\.27$/\1 ff_load_lift=0.27 ff_load_lower=0.4/'
  joint_refused_part joints_load_removed tilt_load_track \
    " is not 0.05 x tanh(pd_dq_ref " \
    's/^\(# track: .*\) ff_load_lift=0\.4 ff_load_lower=0\.27$/\1/'
  joint_refused_part joints_load_one tilt_load_track \
    "in that order (or, in a log before 2026-12-09, without the last two)" \
    's/^\(# track: .*\) ff_load_lower=0\.27$/\1/'
  joint_refused joints_load_beyond tilt_load_track \
    "--pd: track ff_load_lift=0.65, outside the tilt's bounds for --gains, 0 to 0.6" \
    's/^\(# track: .*\) ff_load_lift=0\.4 /\1 ff_load_lift=0.65 /'
  joint_refused joints_load_no_gains tilt_track \
    "--pd: track ff_load_lift=0.4, the setting is 0 (only --gains sets a load share)" \
    's/^\(# track: .*\) ff_load_lift=0 /\1 ff_load_lift=0.4 /'
  joint_refused joints_load_small forearm_track \
    "--pd: track ff_load_lower=0.1, outside the forearm's bounds for --gains, 0 to 0 (the load shares are not offered on this joint)" \
    -e 's/^\(# pd: .*\)$/\1 gains=own/' \
    -e 's/^\(# track: .*\) ff_load_lower=0$/\1 ff_load_lower=0.1/'
  # ... and logs without the two keys (as x7_pd wrote them before
  # 2026-12-09) accepted, the shares 0: J3's tilt log, and J3b's pan log
  # with its own gains (the verdict naming no share).
  # joint_older NAME SOURCE PATTERN: SOURCE.csv without the "# track:"
  # line's two load shares (both 0) as NAME.csv, accepted by --pd with
  # PATTERN in its verdict.
  joint_older() {
    local name="$1" src="$2" said="$3"
    sed 's/^\(# track: .*\) ff_load_lift=0 ff_load_lower=0$/\1/' \
      "$OUT/$src.csv" >"$OUT/$name.csv"
    if cmp -s "$OUT/$src.csv" "$OUT/$name.csv"; then
      echo "$name.csv: the edit changed nothing"; exit 1
    fi
    python3 "$CHECK" --pd "$OUT/$name.csv" >"$OUT/$name.check" 2>&1 || {
      cat "$OUT/$name.check"
      echo "check_float_log.py --pd refused $name.csv (a log before the load shares)"; exit 1;
    }
    grep -q -- "$said" "$OUT/$name.check" || {
      cat "$OUT/$name.check"
      echo "check_float_log.py --pd on $name.csv: no \"$said\""; exit 1;
    }
  }
  joint_older joints_load_older_tilt tilt_track \
    "^tilt-PD log ok: .*, tilt PD candidate A verified (anchor at release, .*; motion followed from t=[0-9.]* s to its end, its last posture held;"
  joint_older joints_load_older_pan pan_gains_track \
    "^pan-PD log ok: .*, pan PD with its own gains (kp=16 kd=0.25 cap_nm=2 ff_friction_nm=0.4 effort_limit_nm=3; candidate A: kp=8 kd=0.25 cap_nm=1 ff_friction_nm=0.1 effort_limit_nm=1.5) verified (anchor at release, .*; motion followed from t=[0-9.]* s to its end, its last posture held;"
  echo "tampered logs with the friction level's load shares correctly refused, each for its own reason; logs without the shares accepted as before"
  # x7_pd --lift-only, tampered copies: lift_only=1 on another joint's step
  # log (J2's pan step), on the tilt's hold log, after gains=own, with
  # another value; then the "# pd_lift:" line's (below).
  joint_refused joints_lift_pan pan_step \
    "--pd: lift_only=1 on the shoulder pan joint 0: --lift-only is offered on the shoulder tilt joint 1 only" \
    's/^\(# pd: .*\)$/\1 lift_only=1/'
  joint_refused joints_lift_hold tilt_hold \
    "--pd: lift_only=1 with motion=hold: --lift-only is a step's option (motion=step)" \
    's/^\(# pd: .*\)$/\1 lift_only=1/'
  joint_refused joints_lift_after_gains tilt_lift \
    "--pd: lift_only=1 is not where x7_pd writes it (the '# pd:' line's last key, or the last but one before gains=own)" \
    's/^\(# pd: .*\) lift_only=1$/\1 gains=own lift_only=1/'
  joint_refused joints_lift_value tilt_lift \
    "--pd: lift_only=0 (1 is the only value; without --lift-only the key is absent)" \
    's/^\(# pd: .*\) lift_only=1$/\1 lift_only=0/'
  # The "# pd_lift:" line (x7_pd --lift-only: each decision's values at
  # full precision). Its values on J6's forward log, for the messages:
  FWD_LIFT=$(pd_lift_of "$OUT/tilt_lift.csv")
  FWD_EQ=$(echo "$FWD_LIFT" | sed 's/.* engage_q_rad=\([^ ]*\) .*/\1/')
  FWD_EG=$(echo "$FWD_LIFT" | sed 's/.* engage_tau_g_nm=\([^ ]*\) .*/\1/')
  FWD_SQ=$(echo "$FWD_LIFT" | sed 's/.* step_q_rad=\([^ ]*\) .*/\1/')
  FWD_SG=$(echo "$FWD_LIFT" | sed 's/.* step_tau_g_nm=\([^ ]*\) .*/\1/')
  # ... a set step whose engagement was not a lift: on a copy of J6's
  # forward log, the engaging row's reading moved to the other side of
  # zero (q1, and pd_q_ref with it: the row's own position there) and the
  # recorded engage_q_rad with it, engage_lift=0 as stepIsLift says on
  # them (the gravity term left positive): the step was set all the same.
  python3 - "$OUT/tilt_lift.csv" "$OUT/joints_lift_row.csv" <<'FLIPEOF'
import sys
lines = open(sys.argv[1]).read().split("\n")
head = next(i for i, ln in enumerate(lines) if ln and not ln.startswith("#"))
cols = lines[head].split(",")
iq, iref = cols.index("q1"), cols.index("pd_q_ref")
irel = cols.index("released")
data = [i for i in range(head + 1, len(lines))
        if lines[i] and not lines[i].startswith("#")]
k = next(n for n, i in enumerate(data)
         if lines[i].split(",")[irel] == "1") + 1
cells = lines[data[k]].split(",")
assert cells[iq].startswith("-") and cells[iref] == cells[iq], cells
cells[iq] = cells[iref] = cells[iq][1:]
lines[data[k]] = ",".join(cells)
k_lift = next(i for i, ln in enumerate(lines) if ln.startswith("# pd_lift:"))
assert " engage_q_rad=-" in lines[k_lift] and " engage_lift=1 " in lines[k_lift]
lines[k_lift] = (lines[k_lift].replace(" engage_q_rad=-", " engage_q_rad=")
                 .replace(" engage_lift=1 ", " engage_lift=0 "))
open(sys.argv[2], "w").write("\n".join(lines))
FLIPEOF
  if why=$(python3 "$CHECK" --pd "$OUT/joints_lift_row.csv" 2>&1); then
    echo "joints_lift_row.csv validated with --pd"; exit 1
  fi
  echo "joints_lift_row.csv refused: $(echo "$why" | tail -n 1)"
  [ "$(echo "$why" | tail -n 1)" = "AssertionError: --pd: pd_lift engage_lift=0 (at the engagement engage_q_rad=${FWD_EQ#-} with engage_tau_g_nm=$FWD_EG is not a lift for a positive step), but the step was not refused there (move_refused=0): x7_pd refuses it (move_refused=1)" ] || {
    echo "joints_lift_row.csv refused for another reason than the lift"; exit 1;
  }
  # ... J6's forward log without its "# pd_lift:" line, with step_lift
  # flipped (the logged values a lift), and with step_tau_g_nm changed by
  # 1e-3 Nm (still a lift, but not the deciding row's gravity term within
  # the rows' print, 1e-4 Nm)
  joint_refused joints_lift_no_line tilt_lift \
    "--pd: lift_only=1 but no '# pd_lift:' line (x7_pd --lift-only writes one, right after the '# pd_summary:' line)" \
    '/^# pd_lift:/d'
  joint_refused joints_lift_step_flip tilt_lift \
    "--pd: pd_lift step_lift=0, but step_q_rad=$FWD_SQ with step_tau_g_nm=$FWD_SG is a lift for a step of sign +1 (it needs a negative reading and a gravity term of the step's sign, both strictly)" \
    's/^\(# pd_lift: .*\) step_lift=1 /\1 step_lift=0 /'
  sed 's/^\(# pd_lift: .*\) step_tau_g_nm=2\.251/\1 step_tau_g_nm=2.252/' \
    "$OUT/tilt_lift.csv" >"$OUT/joints_lift_step_tau.csv"
  if cmp -s "$OUT/tilt_lift.csv" "$OUT/joints_lift_step_tau.csv"; then
    echo "joints_lift_step_tau.csv: the tampering changed nothing"; exit 1
  fi
  if why=$(python3 "$CHECK" --pd "$OUT/joints_lift_step_tau.csv" 2>&1); then
    echo "joints_lift_step_tau.csv validated with --pd"; exit 1
  fi
  echo "joints_lift_step_tau.csv refused: $(echo "$why" | tail -n 1)"
  echo "$why" | tail -n 1 | grep -q "^AssertionError: --pd: pd_lift step_tau_g_nm=2\.252[0-9]* is not row [0-9]* (t=[0-9.]*)'s gravity term tau_request1 - pd_tau = [-0-9.]* - [-0-9.]* within their print (0\.0001 Nm) (the deciding row: the step in force from it)$" || {
    echo "joints_lift_step_tau.csv refused for another reason than the step's gravity term"; exit 1;
  }
  # ... a step dropped as not a lift (move_refused=3) in a log without
  # lift_only=1 (J6's one-count log, the key and its pd_lift line
  # removed), and a "# pd_lift:" line added to a log without the option
  # (J2's tilt step)
  joint_refused joints_lift_dropped_no_option tilt_lift_count \
    "--pd: pd_summary move_refused=3 (a step dropped as not a lift) in a log without lift_only=1: only x7_pd --lift-only drops a step as not a lift" \
    -e 's/^\(# pd: .*\) lift_only=1$/\1/' -e '/^# pd_lift:/d'
  joint_refused joints_lift_line_added tilt_step \
    "--pd: a '# pd_lift:' line in a log whose '# pd:' line does not carry lift_only=1 (x7_pd writes it with --lift-only only)" \
    '/^# pd_summary:/a # pd_lift: engage_checked=0 engage_q_rad=0 engage_tau_g_nm=0 engage_lift=0 step_checked=0 step_q_rad=0 step_tau_g_nm=0 step_lift=0 sign=+1'
  # The boundary, no emulator: edited copies of J6's forward log whose
  # engaging row prints a gravity term of 0.0000 (tau_request1 0.0000,
  # pd_tau 0.0000) and whose deciding row's tau_request1 is its pd_tau
  # (the next rows' applied torque and goal count the scaled request, as
  # the reply loop pairs them), both recorded gravity terms 4e-05 Nm:
  # accepted, the logged doubles deciding the lift where the rows print
  # zero; the same with -4e-05 Nm is refused as not a lift.
  # lift_boundary DST TAU: the edited copy of tilt_lift.csv as DST.csv.
  lift_boundary() {
    python3 - "$OUT/tilt_lift.csv" "$OUT/$1.csv" "$2" <<'BOUNDEOF'
import sys
src, dst, tau_g = sys.argv[1], sys.argv[2], sys.argv[3]
SCALE1, KT1, LSB = 0.669167, 2.409, 0.00269  # the tilt's vendor scale,
# torque constant [Nm/A] and current LSB [A], as the checker's
lines = open(src).read().split("\n")
head = next(i for i, ln in enumerate(lines) if ln and not ln.startswith("#"))
cols = lines[head].split(",")
c = {name: cols.index(name) for name in (
    "released", "tau_request1", "tau_applied1", "goal_cnt1", "pd_q_ref",
    "pd_tau")}
data = [i for i in range(head + 1, len(lines))
        if lines[i] and not lines[i].startswith("#")]
cells = [lines[i].split(",") for i in data]
k_e = next(n for n, r in enumerate(cells) if r[c["released"]] == "1") + 1
k_s = next(n for n in range(k_e + 1, len(cells))
           if cells[n][c["pd_q_ref"]] != cells[k_e][c["pd_q_ref"]])
assert cells[k_e][c["pd_tau"]] in ("0.0000", "-0.0000"), cells[k_e]


def request(n, text):
    cells[n][c["tau_request1"]] = text
    applied = SCALE1 * float(text)
    cells[n + 1][c["tau_applied1"]] = f"{applied:.4f}"
    cells[n + 1][c["goal_cnt1"]] = str(round(applied / KT1 / LSB))


request(k_e, "0.0000")
request(k_s, cells[k_s][c["pd_tau"]])
for n, i in enumerate(data):
    lines[i] = ",".join(cells[n])
k_lift = next(i for i, ln in enumerate(lines) if ln.startswith("# pd_lift:"))
tokens = lines[k_lift].split(" ")
for n, tok in enumerate(tokens):
    if tok.startswith(("engage_tau_g_nm=", "step_tau_g_nm=")):
        tokens[n] = tok.split("=")[0] + "=" + tau_g
lines[k_lift] = " ".join(tokens)
open(dst, "w").write("\n".join(lines))
print(f"{dst}: the engaging row t={cells[k_e][0]} and the deciding row "
      f"t={cells[k_s][0]} print a gravity term of 0.0000, the pd_lift line "
      f"records {tau_g}")
BOUNDEOF
  }
  lift_boundary joints_lift_bound_pos 4e-05
  python3 "$CHECK" --pd "$OUT/joints_lift_bound_pos.csv" \
    >"$OUT/joints_lift_bound_pos.check" 2>&1 || {
    cat "$OUT/joints_lift_bound_pos.check"
    echo "check_float_log.py --pd refused joints_lift_bound_pos.csv"; exit 1;
  }
  cat "$OUT/joints_lift_bound_pos.check"
  grep -q "; lift only: a lift at the engaging row (q1 -28.8 degrees, gravity term +0.0000 Nm), a lift at the step's time (q1 -28.8 degrees, gravity term +0.0000 Nm); " \
    "$OUT/joints_lift_bound_pos.check" || {
    echo "joints_lift_bound_pos.csv: not accepted as a lift at 4e-05 Nm"; exit 1;
  }
  lift_boundary joints_lift_bound_neg -4e-05
  if why=$(python3 "$CHECK" --pd "$OUT/joints_lift_bound_neg.csv" 2>&1); then
    echo "joints_lift_bound_neg.csv validated with --pd"; exit 1
  fi
  echo "joints_lift_bound_neg.csv refused: $(echo "$why" | tail -n 1)"
  [ "$(echo "$why" | tail -n 1)" = "AssertionError: --pd: pd_lift engage_lift=1, but engage_q_rad=$FWD_EQ with engage_tau_g_nm=-4e-05 is not a lift for a step of sign +1 (it needs a negative reading and a gravity term of the step's sign, both strictly)" ] || {
    echo "joints_lift_bound_neg.csv refused for another reason than not a lift"; exit 1;
  }
  echo "tampered logs of the tilt's lifting step correctly refused, each for its own reason"
  echo "phase J took $(( $(date +%s) - JOINTS_T0 )) s"
  echo "pd smoke OK ($MODE)"
  exit 0
fi

# Phase W (all mode only, phase W in the header): x7_pd --joint all, every
# arm joint under candidate A at once, on the reply-paced loop; the run is
# over after it (nothing else runs in this mode). Each log is checked by
# this phase's own checks (all_log_checked) and by check_float_log.py --pd
# (all_verified, a track's against its recorded motion); W7's tampered
# copies are refused by the latter.
if [ "$MODE" = all ]; then
  ALL_T0=$(date +%s)
  # all_fixture FILE KIND: a recorded motion of every arm joint's column,
  # 301 frames 0.01 s apart (3 s, 3.4 s with the spline's rests): joints
  # 0, 1, 2, 4, 5 and 6 from -pi/8 (-22.5 degrees, 1792 pulses), the elbow
  # from -pi/2 (-90 degrees, 1024 pulses), each joint J going 4 + J degrees
  # out and back (1 - cos), positive on the even joints and negative on the
  # odd ones, and the gripper at 0: at least 47 degrees from every joint's
  # limits, at most 0.19 rad/s. KIND: small (that motion), near (the flex
  # held at 82 degrees, 8 from its limit), fast (the twist 60 degrees up
  # over 0.6 s, minimum jerk, then held: about 3.3 rad/s), quiet (each
  # joint J 1.5 + J/4 degrees, so at most 3: the feedback of a still
  # servo stays well inside every cap, 0.1 rad at the least), stall_tilt
  # and stall_flex (501 frames, 5 s: every column still on the first
  # frame but the tilt's, 14 degrees down, or the flex's, 12 degrees up,
  # each out over 1 s from 0.5 s, minimum jerk, held, and back over 1 s
  # from 3.5 s: about 0.46 and 0.39 rad/s at the most), pair_a and pair_b
  # (quiet, but the pan's column out faster than back, 1.5 degrees with a
  # lopsided (1 - cos)(1 + sin/2)/2, and the twist's that column run
  # backwards; pair_b the two exchanged: each column has the same first and
  # last frame, range, peak speed and peak acceleration in both, so only
  # the motion itself tells the pair apart).
  all_fixture() {
    python3 - "$1" "$2" <<'EOF'
import math
import sys

path, kind = sys.argv[1], sys.argv[2]
OUT = {"stall_tilt": (1, -14.0), "stall_flex": (5, 12.0)}
PAIR = ("pair_a", "pair_b")
DT, FRAMES = 0.01, 501 if kind in OUT else 301
Q0 = [-math.pi / 8] * 7 + [0.0]
Q0[3] = -math.pi / 2
AMP = [4.0 + j for j in range(7)]
if kind == "quiet" or kind in PAIR:
    AMP = [1.5 + 0.25 * j for j in range(7)]
elif kind in OUT:
    AMP = [0.0] * 7
SIGN = [1 if j % 2 == 0 else -1 for j in range(7)]


def min_jerk(u):
    u = min(max(u, 0.0), 1.0)
    return u ** 3 * (10.0 - 15.0 * u + 6.0 * u * u)


def lopsided(u):
    c, s = math.cos(2.0 * math.pi * u), math.sin(2.0 * math.pi * u)
    return (1.0 - c) / 2.0 * (1.0 + 0.5 * s)


if kind in PAIR:
    pan = [Q0[0] + math.radians(AMP[0]) * lopsided(k / (FRAMES - 1))
           for k in range(FRAMES)]
    twist = pan[::-1]
    if kind == "pair_b":
        pan, twist = twist, pan
with open(path, "w") as out:
    for k in range(FRAMES):
        t = k * DT
        q = list(Q0)
        for j in range(7):
            q[j] += SIGN[j] * math.radians(AMP[j]) * (
                1.0 - math.cos(2.0 * math.pi * t / 3.0)) / 2.0
        if kind == "near":
            q[5] = math.radians(82.0)
        elif kind == "fast":
            q[2] = Q0[2] + math.radians(60.0) * min_jerk(t / 0.6)
        elif kind in OUT:
            j, deg = OUT[kind]
            q[j] = Q0[j] + math.radians(deg) * (
                min_jerk(t - 0.5) - min_jerk(t - 3.5))
        elif kind in PAIR:
            q[0], q[2] = pan[k], twist[k]
        elif kind not in ("small", "quiet"):
            raise SystemExit(f"unknown fixture kind {kind}")
        out.write(f"{DT} 8 ( " + " ".join(repr(v) for v in q) + " )\n")
EOF
  }
  for kind in small near fast quiet stall_tilt stall_flex pair_a pair_b; do
    all_fixture "$OUT/all_$kind.zvs" "$kind"
  done
  ALL_TRACK="$OUT/all_small.zvs"
  ALL_QUIET="$OUT/all_quiet.zvs"
  # place_all LINK [OFF_ID OFF_PULSES]: every arm servo on the fixture's
  # first frame (IDs 2..8), but OFF_ID at OFF_PULSES when given.
  place_all() {
    local link="$1" id goal
    for id in 2 3 4 5 6 7 8; do
      goal=1792
      [ "$id" -eq 5 ] && goal=1024
      [ "$id" = "${2:-}" ] && goal="$3"
      place_servo "$link" "$id" "$goal"
    done
  }

  # W0: refusals before any bus contact, the whole console compared (one
  # line), and no log created (each case its own log name). As refuse()
  # below: the command first (the binary and its options), then the config,
  # the port and the log.
  ALL_N=0
  all_refuse() {
    local expect="$1" log why
    shift
    ALL_N=$((ALL_N + 1))
    log="$OUT/all_never_$ALL_N.csv"
    if why=$("$@" --config "$CONFIG" --port /nonexistent-rtctrl-port \
        --log "$log" 2>&1); then
      echo "accepted: $*"; exit 1
    fi
    [ "$why" = "$expect" ] || {
      echo "refused for another reason: $*"; echo "$why"
      echo "(expected: $expect)"; exit 1;
    }
    [ ! -e "$log" ] || { echo "reached the log: $*"; exit 1; }
    echo "refused: $*"
    echo "  $why"
  }
  # all_refuse_like PATTERN ARGS...: the same, the one line matching PATTERN
  # (a figure computed from the motion).
  all_refuse_like() {
    local pattern="$1" log why
    shift
    ALL_N=$((ALL_N + 1))
    log="$OUT/all_never_$ALL_N.csv"
    if why=$("$@" --config "$CONFIG" --port /nonexistent-rtctrl-port \
        --log "$log" 2>&1); then
      echo "accepted: $*"; exit 1
    fi
    if [ "$(echo "$why" | wc -l)" -ne 1 ] ||
        ! echo "$why" | grep -q -- "$pattern"; then
      echo "refused for another reason: $*"; echo "$why"
      echo "(expected: $pattern)"; exit 1
    fi
    [ ! -e "$log" ] || { echo "reached the log: $*"; exit 1; }
    echo "refused: $*"
    echo "  $why"
  }
  # all_reaches_port ARGS...: every check before the bus passes; the run
  # fails at the port. RUN is its console.
  all_reaches_port() {
    local log
    ALL_N=$((ALL_N + 1))
    log="$OUT/all_reaches_$ALL_N.csv"
    if RUN=$("$@" --config "$CONFIG" --port /nonexistent-rtctrl-port \
        --log "$log" 2>&1); then
      echo "ran without a port: $*"; exit 1
    fi
    echo "$RUN" | grep -q "cannot open /nonexistent-rtctrl-port" || {
      echo "refused before the port: $*"; echo "$RUN"; exit 1;
    }
    echo "reaches the port: $*"
  }
  A=(--joint all --loop reply --level A)
  all_refuse "x7_pd --joint all refuses --breakaway: the breakaway probe runs on the elbow alone (--joint elbow)" \
    "$PD" "${A[@]}" --breakaway positive
  all_refuse "x7_pd --joint all refuses --breakaway-ceiling: it is the breakaway probe's, which runs on the elbow alone (--joint elbow)" \
    "$PD" "${A[@]}" --breakaway-ceiling 0.6
  all_refuse "x7_pd --joint all refuses --step: the reference step is offered with one joint under the PD only (--joint NAME)" \
    "$PD" "${A[@]}" --step positive
  all_refuse "x7_pd --joint all refuses --lift-only: it is the tilt's step's, with one joint under the PD (--joint tilt --step)" \
    "$PD" "${A[@]}" --lift-only
  all_refuse "x7_pd --joint all refuses --move: the reference motion is the wrist's and the elbow's, at a gain level, with one joint under the PD" \
    "$PD" "${A[@]}" --move
  all_refuse "x7_pd --joint all refuses --rest-on-grid: references at rest on the encoder grid are offered with one joint under the PD only (--joint NAME)" \
    "$PD" "${A[@]}" --rest-on-grid
  all_refuse "x7_pd --joint all refuses --feel: x7_pd has no feel-check mode (--feel is x7_float's), and an all-joint PD run is a demonstration" \
    "$PD" "${A[@]}" --feel
  all_refuse "x7_pd --joint all refuses --step: the reference step is offered with one joint under the PD only (--joint NAME)" \
    "$PD" "${A[@]}" --track "$ALL_TRACK" --step negative
  all_refuse "x7_pd --joint all requires --level A: candidate A on every arm joint (the gain ladders are the wrist's and the elbow's alone) (given: --level 1)" \
    "$PD" --joint all --loop reply --level 1
  all_refuse "x7_pd --joint all requires --level A: candidate A on every arm joint (the gain ladders are the wrist's and the elbow's alone)" \
    "$PD" --joint all --loop reply
  all_refuse "x7_pd --joint all requires --loop reply: every arm joint's PD runs on the reply-paced loop only (given: --loop grid)" \
    "$PD" --joint all --loop grid --level A
  all_refuse "x7_pd --joint all requires --loop reply: every arm joint's PD runs on the reply-paced loop only" \
    "$PD" --level A --joint all
  # --gains with --joint all: NAME:KEY=VALUE, once per joint, no load
  # shares, the track's keys with --track only (parsePdGainsAll)
  all_refuse "x7_pd --gains: \"kd=0.3\" names no joint: with --joint all each --gains is NAME:KEY=VALUE[,KEY=VALUE...], NAME one of pan, tilt, twist, elbow, forearm, flex or wrist" \
    "$PD" "${A[@]}" --gains kd=0.3
  all_refuse "x7_pd --gains: \"shoulder:kd=0.3\" names no arm joint (\"shoulder\"): with --joint all each --gains is NAME:KEY=VALUE[,KEY=VALUE...], NAME one of pan, tilt, twist, elbow, forearm, flex or wrist" \
    "$PD" "${A[@]}" --gains shoulder:kd=0.3
  all_refuse "x7_pd --gains: the pan is named by more than one --gains (\"pan:kd=0.3\" and \"pan:kp=9\"); give its keys in one value" \
    "$PD" "${A[@]}" --gains pan:kd=0.3 --gains tilt:kp=9 --gains pan:kp=9
  all_refuse "x7_pd --gains on the tilt: ff_lift is not offered with --joint all (the friction level's share of the gravity term, ff_lift and ff_lower, is offered with one joint under the PD, --joint NAME, only)" \
    "$PD" "${A[@]}" --track "$ALL_TRACK" --gains tilt:ff_lift=0.3
  all_refuse "x7_pd --gains on the tilt: effort applies to --track only (the track's bound on feedback and feedforward together)" \
    "$PD" "${A[@]}" --gains tilt:effort=2.5
  all_refuse "--gains requires a value (with --joint all NAME:KEY=VALUE[,KEY=VALUE...], once per joint; the keys are kp, kd, cap, ff_friction and effort)" \
    "$PD" --gains --joint all --loop reply --level A
  # ... while one joint's second --gains is refused where it stands, as
  # before (the option is once per run there)
  all_refuse "--gains given more than once" \
    "$PD" --joint pan --loop reply --level A --gains kd=0.3 --gains kp=9
  # each column checked before the bus, the refusal naming its joint, and
  # the window with the shortest home move
  all_refuse "x7_pd --track refuses this motion: the motion takes the flex to 82.00 degrees (1.4312 rad), above 80.00 degrees (1.3963 rad): its upper limit of 90.00 degrees (the model's) less the 10 degrees of clearance a track keeps" \
    "$PD" "${A[@]}" --track "$OUT/all_near.zvs"
  all_refuse_like "^x7_pd --track refuses this motion: the motion's peak twist speed is 3\.[0-9]* rad/s, above 2\.0000 rad/s: half the speed stop of 4 rad/s$" \
    "$PD" "${A[@]}" --track "$OUT/all_fast.zvs"
  all_refuse "x7_pd --track: this motion needs an evaluation window of at least 8.6 s (the 3 s wait after the first ENTER, a home move of at least 0.2 s, the 1 s rest, the motion's 3.4 s and 1 s after it), more than the 8 s given" \
    "$PD" "${A[@]}" --track "$ALL_TRACK" --evaluation-time 8 20
  # what W1 and W2 run passes every check before the bus
  all_reaches_port "$PD" "${A[@]}"
  all_reaches_port "$PD" "${A[@]}" --track "$ALL_QUIET" \
    --gains pan:kd=0.375 --gains tilt:kp=12,kd=0.5,cap=2,effort=2.5 \
    --gains twist:kd=0.3125 --gains forearm:ff_friction=0.02 \
    --gains flex:ff_friction=0.08 --velocity-hysteresis --speed-stop 2 \
    --evaluation-time 12 25
  echo "$RUN" | grep -q "^track: 301 frames 0.01 s apart (3.400 s with its rests), every arm joint's column; sha256 [0-9a-f]\{64\}$" || {
    echo "W0: no track line before the bus"; echo "$RUN"; exit 1;
  }
  [ "$(echo "$RUN" | grep -c "^  the .* (joint [0-6], servo ID [2-8]): from -[0-9.]* to -[0-9.]* degrees (first -[0-9.]*, last -[0-9.]*), peak speed 0\.[0-9]* rad/s, peak acceleration 0\.[0-9]* rad/s^2$")" -eq 7 ] || {
    echo "W0: not seven column lines before the bus"; echo "$RUN"; exit 1;
  }
  echo "W0: every option offered with one joint only, a bad --gains and a bad column are refused before the bus"

  # all_run LOG LINK FEED [x7_pd options]: one --joint all run, the
  # operator's ENTERs fed by FEED (bash); RUN and RC are its result, its
  # console also in LOG.txt.
  all_run() {
    local log="$1" link="$2" feed="$3"
    shift 3
    set +e
    RUN=$(bash -c "$feed" | "$PD" --config "$CONFIG" --port "$link" \
      "${LOOP[@]}" --joint all --level A "$@" --log "$OUT/$log.csv" 2>&1)
    RC=$?
    set -e
    echo "$RUN"
    echo "$RUN" >"$OUT/$log.txt"
    no_let_go "$RUN"
  }
  # all_said PATTERN...: each a line of the run's console (grep).
  all_said() {
    local line
    for line in "$@"; do
      echo "$RUN" | grep -q -- "$line" || {
        echo "missing the console line $line"; exit 1;
      }
    done
  }
  # all_said_exactly LINE...: each a whole line of the run's console, as is.
  all_said_exactly() {
    local line
    for line in "$@"; do
      echo "$RUN" | grep -Fxq -- "$line" || {
        echo "missing the console line: $line"; exit 1;
      }
    done
  }
  # all_clean LOG: exit 0, the operator's end and the verified shutdown,
  # nothing else ending the run, no gain level named, the port's bounded
  # read clean; and the loop's timing lines, printed here for the record
  # (the row is wider than any single joint's).
  all_clean() {
    local log="$1" timing
    [ "$RC" -eq 0 ] || { echo "$log: the run failed (exit $RC)"; exit 1; }
    all_said "^run ended by the operator at t=.*NOT acceptance evidence" \
      "^RUN OVER: the verified shutdown completed; torque is off and the arm is limp$" \
      "^release marker recorded (t=[0-9.]* s): to end the run press ENTER again WITHOUT touching the arm (it requests shutdown; treat the arm as powered until RUN OVER confirms torque-off); without it a timeout requests shutdown at t=[0-9.]* s$" \
      "^  PD engaged at t=[0-9.]* s (the sample after the release marker)$"
    if echo "$RUN" | grep -q "MOTION STOP\|DEADMAN\|SHUTDOWN FAULT\|INCOMPLETE\|PD level\|, level [0-9]\|(level [0-9]\|NOTE: the controller's home move"; then
      echo "$log: the run did not end cleanly, named a gain level, or a home move differed"; exit 1
    fi
    bounded_read_said "$RUN" "$log"
    timing=$(echo "$RUN" | grep "^reply-paced loop: \|^  feedback intervals: \|^  reply to write: ") || true
    [ "$(echo "$timing" | grep -c "^reply-paced loop: [0-9]* cycles, mean [0-9.]* Hz\|^  feedback intervals: \|^  reply to write: mean [0-9.]* ms, max [0-9.]* ms; write to next read: max [0-9.]* ms$")" -eq 3 ] || {
      echo "$log: the loop's timing lines are missing"; exit 1;
    }
    echo "$timing" | sed "s/^/$log timing: /"
  }
  # all_log_checked LOG KIND [FIXTURE JOINT]: the log's header (every line
  # with its keys and values: the seven "# pd_joint:" lines with the figures
  # in force and the fixture's columns), its column header exactly, every
  # row's field count, the references (each joint on its own reading until
  # the engagement; a hold on the engaging reading after it; NOT ARRIVED
  # and a stall on the deciding reading), the track's states in order and
  # the common home move recomputed from the engaging readings, the flags
  # against the per-joint summaries, and the summary lines. KIND: hold
  # (W1), track (W2: its --gains, --velocity-hysteresis, --speed-stop 2,
  # completed, no joint ever at its cap), track_off (W3, W5a: table
  # figures, NOT ARRIVED on JOINT; W5a's home_off also checks the stretch
  # at JOINT's cap, less than 1 s in the home move, more in all), stall
  # (W4: TRACK STALLED on JOINT in the motion) or home_stall (W5b: in the
  # home move).
  all_log_checked() {
    python3 - "$OUT/$1.csv" "$2" "${3:-}" "${4:-}" <<'EOF'
import csv
import hashlib
import math
import re
import sys

path, kind, fixture, joint = sys.argv[1], sys.argv[2], sys.argv[3], sys.argv[4]
track = kind != "hold"
J = int(joint) if joint else -1
assert kind in ("hold", "track", "track_off", "home_off", "stall",
                "home_stall"), kind
assert (J >= 0) == (kind not in ("hold", "track")), (kind, joint)
stalled = kind in ("stall", "home_stall")
NAMES = ["pan", "tilt", "twist", "elbow", "forearm", "flex", "wrist"]
# arm_pd::kJoints as the log prints it (%.9g): kp, kd, cap_nm,
# ff_rotor_kgm2, ff_friction_nm, ff_limit_nm, effort_limit_nm
TABLE = {
    "pan": ("8", "0.25", "1", "0.02", "0.1", "1", "1.5"),
    "tilt": ("8", "0.25", "1", "0.02", "0.2", "1", "1.5"),
    "twist": ("8", "0.25", "1", "0.02", "0.1", "1", "1.5"),
    "elbow": ("8", "0.25", "1", "0.02", "0.2", "1", "1.5"),
    "forearm": ("5", "0.25", "0.5", "0.01", "0.05", "0.5", "1"),
    "flex": ("5", "0.25", "0.5", "0.01", "0.05", "0.5", "1"),
    "wrist": ("5", "0.25", "0.5", "0.01", "0.05", "0.5", "1"),
}
# W2's --gains: the five joints' figures in force
OWN = {
    "pan": ("8", "0.375", "1", "0.02", "0.1", "1", "1.5"),
    "tilt": ("12", "0.5", "2", "0.02", "0.2", "1", "2.5"),
    "twist": ("8", "0.3125", "1", "0.02", "0.1", "1", "1.5"),
    "forearm": ("5", "0.25", "0.5", "0.01", "0.02", "0.5", "1"),
    "flex": ("5", "0.25", "0.5", "0.01", "0.08", "0.5", "1"),
}
own = OWN if kind == "track" else {}
# the fixture's frames as written ("0.01 8 ( ... )"): each column's first,
# last, least and largest value and its largest step over 0.01 s
frames = []
if track:
    with open(fixture) as f:
        for ln in f:
            m = re.fullmatch(r"0\.01 8 \( (.*) \)\n", ln)
            assert m, ln
            frames.append([float(v) for v in m.group(1).split(" ")])
    assert len(frames) > 1, fixture

with open(path) as f:
    text = f.read()
assert text.endswith("\n"), "the log does not end with a newline"
lines = text[:-1].split("\n")
heads = [ln for ln in lines if ln.startswith("#")]


def one(prefix):
    found = [ln for ln in heads if ln.startswith(prefix)]
    assert len(found) == 1, f"{len(found)} lines start with {prefix!r}"
    return found[0]


assert one("# run_mode:") == "# run_mode: arm-pd", one("# run_mode:")
pd_line = one("# pd: ")
if kind == "hold":
    want = ("# pd: joints=0-6 level=A vel_tau_s=0.003 vel_hyst_rad=0 "
            "vel_res_tau_s=0 ramp_s=0.5 motion=hold move_delay_s=2 "
            "anchor=release")
    assert pd_line == want, pd_line
elif kind == "track":
    assert re.fullmatch(
        r"# pd: joints=0-6 level=A vel_tau_s=0\.003 "
        r"vel_hyst_rad=0\.00154932[0-9]* vel_res_tau_s=0\.03 ramp_s=0\.5 "
        r"motion=track move_delay_s=3 anchor=release gains=own",
        pd_line), pd_line
else:
    want = ("# pd: joints=0-6 level=A vel_tau_s=0.003 vel_hyst_rad=0 "
            "vel_res_tau_s=0 ramp_s=0.5 motion=track move_delay_s=3 "
            "anchor=release")
    assert pd_line == want, pd_line
at = lines.index(pd_line)
assert len([ln for ln in heads if ln.startswith("# pd_joint:")]) == 7
first = [0.0] * 7
for j, name in enumerate(NAMES):
    ln = lines[at + 1 + j]
    fig = own.get(name, TABLE[name])
    head = (f"# pd_joint: joint={j} name={name} kp={fig[0]} kd={fig[1]} "
            f"cap_nm={fig[2]} gains={'own' if name in own else 'table'}")
    if not track:
        assert ln == head, ln
        continue
    m = re.fullmatch(
        re.escape(head) + r" first_rad=(\S+) last_rad=(\S+) min_rad=(\S+) "
        r"max_rad=(\S+) peak_speed_rad_s=(\S+) peak_accel_rad_s2=(\S+) "
        + re.escape(f"ff_rotor_kgm2={fig[3]} ff_friction_nm={fig[4]} "
                    f"ff_limit_nm={fig[5]} effort_limit_nm={fig[6]}"), ln)
    assert m, ln
    f0, f1, lo, hi, speed, _ = (float(v) for v in m.groups())
    col = [fr[j] for fr in frames]
    amp = max(col) - min(col)
    peak = max(abs(b - a) for a, b in zip(col, col[1:])) / 0.01
    assert abs(f0 - col[0]) < 1e-8 and abs(f1 - col[-1]) < 1e-8, ln
    assert abs(lo - min(col)) < 2e-3, ln
    assert abs(hi - max(col)) < 2e-3, ln
    assert abs(speed - peak) <= 0.05 * amp + 1e-9, ln
    first[j] = f0
if track:
    tr = one("# track: ")
    kv = dict(item.split("=", 1) for item in tr[len("# track: "):].split(" "))
    keys = [item.split("=", 1)[0] for item in tr[len("# track: "):].split(" ")]
    assert keys == [
        "file_sha256", "frames", "frame_dt_s", "duration_s", "speed",
        "smooth_window", "smooth_passes", "rest_frames", "start_delay_s",
        "home_peak_speed_rad_s", "home_peak_accel_rad_s2", "home_rest_s",
        "arrival_tol_rad", "arrival_dwell_s", "arrival_speed_rad_s",
        "loss_error_rad", "loss_time_s", "stall_time_s", "stall_progress_rad",
        "ff_model", "ff_blend_rad_s", "speed_stop_rad_s", "tail_s"], keys
    with open(fixture, "rb") as f:
        assert kv["file_sha256"] == hashlib.sha256(f.read()).hexdigest(), tr
    assert kv["frames"] == str(len(frames)) and kv["frame_dt_s"] == "0.01", tr
    # the frames' span and the spline's two rests of 0.2 s
    assert abs(float(kv["duration_s"]) - ((len(frames) - 1) * 0.01 + 0.4)) < 1e-9, tr
    assert kv["start_delay_s"] == "3" and kv["home_rest_s"] == "1", tr
    assert kv["home_peak_speed_rad_s"] == "0.25", tr
    assert kv["home_peak_accel_rad_s2"] == "1", tr
    assert kv["arrival_dwell_s"] == "0.5", tr
    assert kv["arrival_speed_rad_s"] == "0.5" and kv["loss_time_s"] == "0.5"
    assert abs(float(kv["arrival_tol_rad"]) - math.radians(5.0)) < 1e-9, tr
    assert abs(float(kv["loss_error_rad"]) - math.radians(20.0)) < 1e-9, tr
    # the stall watch: 1 s at the cap without coming 0.5 degrees closer
    assert kv["stall_time_s"] == "1", tr
    assert kv["stall_progress_rad"] == "0.00872664626", tr
    assert kv["ff_model"] == "1" and kv["ff_blend_rad_s"] == "0.02", tr
    assert kv["tail_s"] == "1", tr
    stop = "2" if kind == "track" else "4"
    assert kv["speed_stop_rad_s"] == stop, tr
    assert one("# motion_stop:") == (
        f"# motion_stop: displacement_rad=none speed_rad_s={stop} "
        "speed_window_s=0.05 joints=0-6 from=release"), one("# motion_stop:")
else:
    assert not any(ln.startswith("# track") for ln in heads), "a track line"
    assert one("# motion_stop:") == (
        "# motion_stop: displacement_rad=0.523599 speed_rad_s=2 "
        "speed_window_s=0.05 joints=0-6 from=release"), one("# motion_stop:")

cols = ("t,feedback_time,feedback_seq,submitted_seq,submission_time,"
        "accepted,applied_valid,applied_seq,latest_apply_time,"
        "feedback_minus_latest_apply,released,operator_event").split(",")
for i in range(8):
    cols += [f"{k}{i}" for k in ("q", "dqservo", "tau_meas", "tau_request",
                                 "tau_applied", "clamped", "gated",
                                 "goal_cnt", "present_cnt")]
for j in range(7):
    cols += [f"pd_q_ref{j}", f"pd_dq_ref{j}", f"pd_v{j}", f"pd_tau{j}"]
    if track:
        cols += [f"pd_ddq_ref{j}", f"pd_ff_model{j}", f"pd_tau_ff{j}",
                 f"pd_tau_applied{j}"]
    cols.append(f"pd_flags{j}")
if track:
    cols.append("pd_track_state")
assert len(cols) == (148 if track else 119), len(cols)
body = [ln for ln in lines if not ln.startswith("#")]
assert body[0] == ",".join(cols), "not the column header:\n" + body[0]
data = body[1:]
for n, ln in enumerate(data):
    assert ln.count(",") + 1 == len(cols), f"row {n}: {ln.count(',') + 1} fields"
rows = list(csv.DictReader(body))
assert len(rows) == len(data) and rows, "no rows"
bytes_per_row = sum(len(ln) + 1 for ln in data) / len(data)

# the engagement: the marker's row, then the engaging one
marker = next(n for n, r in enumerate(rows) if r["released"] == "1")
engage = marker + 1
for r in rows[:engage + 1]:
    for j in range(7):
        assert r[f"pd_q_ref{j}"] == r[f"q{j}"], (r["t"], j)
anchor = [float(rows[engage][f"q{j}"]) for j in range(7)]
if kind == "hold":
    for r in rows[engage:]:
        for j in range(7):
            assert r[f"pd_q_ref{j}"] == rows[engage][f"q{j}"], (r["t"], j)

# the flags and the per-joint summaries
tail = lines[lines.index(data[-1]) + 1:]
assert tail[0].startswith("# reply_paced: cycles="), tail[0]
assert tail[1].startswith("# reply_paced: end="), tail[1]
assert re.fullmatch(r"# pd_summary: engaged=1 engage_t=[0-9.]+", tail[2]), tail[2]
# (the row's t has four decimals, engage_t six)
assert abs(float(tail[2].split("engage_t=")[1]) - float(rows[engage]["t"])) <= 5.1e-5
for j in range(7):
    m = re.fullmatch(
        rf"# pd_joint_summary: joint={j} clamped_updates=(\d+) "
        r"ff_clamped_updates=(\d+) effort_clamped_updates=(\d+) "
        r"limiter_clamped_rows=(\d+) limiter_gated_rows=(\d+)", tail[3 + j])
    assert m, tail[3 + j]
    cap, ff, effort, lim_c, lim_g = (int(v) for v in m.groups())
    flags = [int(r[f"pd_flags{j}"]) for r in rows]
    assert all(0 <= f <= 7 for f in flags), j
    assert sum(1 for f in flags if f & 1) == cap, (j, cap)
    assert sum(1 for f in flags if f & 2) == ff, (j, ff)
    assert sum(1 for f in flags if f & 4) == effort, (j, effort)
    assert sum(1 for r in rows if r[f"clamped{j}"] == "1") == lim_c, j
    assert sum(1 for r in rows if r[f"gated{j}"] == "1") == lim_g, j
    if not track:
        assert ff == 0 and effort == 0, j
    capnm = float(own.get(NAMES[j], TABLE[NAMES[j]])[2])
    tol = 1e-9 if track else 5e-5
    for r in rows:
        tau = abs(float(r[f"pd_tau{j}"]))
        assert tau <= capnm + tol, (r["t"], j, tau)
        if int(r[f"pd_flags{j}"]) & 1:
            assert abs(tau - capnm) <= tol, (r["t"], j, tau)
    # W2's motion keeps every still servo inside its cap; in W4 and W5 no
    # joint but the one off its reference reaches it
    if kind == "track" or (J >= 0 and kind != "track_off" and j != J):
        assert cap == 0, (j, cap)
    print(f"  joint {j} ({NAMES[j]}): cap acted in {cap} updates, ff bound "
          f"{ff}, effort limit {effort}; limiter {lim_c} clamped, {lim_g} "
          "gated rows")
rest = tail[10:]
if track:
    ts = rest[0]
    assert ts.startswith("# track_summary: "), ts
    items = ts[len("# track_summary: "):].split(" ")
    assert [it.split("=", 1)[0] for it in items] == [
        "set", "refused", "state", "t_start", "home_T", "motion_t0",
        "arrival_joint", "arrival_by_speed", "arrival_value", "arrival_t",
        "loss_joint", "loss_error", "loss_since", "loss_t", "stall_joint",
        "stall_progress", "stall_error", "stall_since", "stall_t",
        "bad_sample"], ts
    sv = dict(it.split("=", 1) for it in items)
    assert sv["set"] == "1" and sv["refused"] == "0", ts
    assert sv["bad_sample"] == "0", ts
    rest = rest[1:]
assert len(rest) == 1 and rest[0].startswith(
    "# motion_stop_summary: stopped=0 kind=none joint=-1 value=0.000000 "
    "limit=0.000000 t=-1 armed=1 "), rest

if track:
    states = [int(r["pd_track_state"]) for r in rows]
    seq = [s for n, s in enumerate(states) if n == 0 or s != states[n - 1]]
    want = {"track": [0, 1, 2, 3, 4, 5], "track_off": [0, 1, 2, 3, 6],
            "home_off": [0, 1, 2, 3, 6], "stall": [0, 1, 2, 3, 4, 7],
            "home_stall": [0, 1, 2, 7]}[kind]
    assert seq == want, seq
    assert int(rows[engage]["pd_track_state"]) == 0
    assert f" state={want[-1]} " in ts, ts
    assert sv["loss_joint"] == "-1" and sv["loss_since"] == "-1", ts
    assert (sv["motion_t0"] == "-1") == (4 not in want), ts
    if stalled:
        assert sv["arrival_joint"] == "-1", ts
    else:
        # no stall: every stall key says none
        assert (sv["stall_joint"], sv["stall_progress"], sv["stall_error"],
                sv["stall_since"], sv["stall_t"]) == (
                    "-1", "0.000000", "0.000000", "-1", "-1"), ts
    # the common home move from the engaging readings, as JointPd and
    # decideCommonTrackStart compute it (the readings as logged, %.6f)
    home = 0.2
    for j in range(7):
        d = abs(first[j] - anchor[j])
        home = max(home, (15.0 / 8.0) * d / 0.25,
                   math.sqrt((10.0 / math.sqrt(3.0)) * d / 1.0))
    home_T = float(re.search(r" home_T=([0-9.]+) ", ts).group(1))
    assert abs(home_T - home) < 1e-4, (home_T, home)
    tr_t = [float(r["t"]) for r in rows]
    if kind == "track":
        assert " arrival_joint=-1 " in ts and " loss_joint=-1 " in ts, ts
        assert abs(home_T - 0.2) < 1e-9, ts
        for r in rows[states.index(5):]:
            for j in range(7):
                assert abs(float(r[f"pd_q_ref{j}"]) - first[j]) < 1e-6
    elif not stalled:
        assert f" arrival_joint={J} arrival_by_speed=0 " in ts, ts
        held = states.index(6)
        for r in rows[held:]:
            for j in range(7):
                assert r[f"pd_q_ref{j}"] == rows[held][f"q{j}"], (r["t"], j)
        if kind == "home_off":
            # JOINT at its cap from part-way through the home move through
            # the last update of the rest (the deciding one holds it where
            # it reads): less than 1 s of that in the home move, where the
            # stall watch runs, more than 1 s in all
            bit = [int(r[f"pd_flags{J}"]) & 1 for r in rows]
            moving = [n for n, s in enumerate(states) if s == 2]
            resting = [n for n, s in enumerate(states) if s == 3]
            start = next(n for n in moving if bit[n])
            assert not bit[start - 1], rows[start - 1]["t"]
            assert all(bit[start:resting[-1] + 1]), rows[start]["t"]
            assert not bit[held], rows[held]["t"]
            in_move = tr_t[moving[-1]] - tr_t[start]
            in_all = tr_t[resting[-1]] - tr_t[start]
            assert in_move < 1.0 and in_all > 1.0, (in_move, in_all)
            print(f"  joint {J} at its cap from t={rows[start]['t']}: "
                  f"{in_move:.4f} s of the home move, {in_all:.4f} s up to "
                  "the deciding update; NOT ARRIVED, no stall")
    else:
        assert sv["stall_joint"] == str(J), ts
        since, t_st = float(sv["stall_since"]), float(sv["stall_t"])
        progress = float(sv["stall_progress"])
        error = float(sv["stall_error"])
        # (the summary's times have six decimals, the rows' four)
        assert t_st - since >= 1.0 - 1e-6, ts
        assert abs(progress) < 0.00872664626, ts
        held = states.index(7)
        assert abs(tr_t[held] - t_st) <= 5.1e-5, (rows[held]["t"], t_st)
        start = min(range(len(rows)), key=lambda n: abs(tr_t[n] - since))
        assert abs(tr_t[start] - since) <= 5.1e-5, (rows[start]["t"], since)
        # the first update at or after the watch's start plus 1 s holds
        assert tr_t[held - 1] - since < 1.0 + 5.1e-5, (rows[held - 1]["t"], ts)
        # the watch started in the update after the stretch's first at the
        # cap, and the cap acted in every update from there to the hold's
        bit = [int(r[f"pd_flags{J}"]) & 1 for r in rows]
        assert not bit[start - 2], rows[start - 2]["t"]
        gaps = [rows[n]["t"] for n in range(start - 1, held) if not bit[n]]
        assert not gaps, gaps[:5]
        # (the hold's update: on its reading, nothing for the cap to act on)
        assert not bit[held], rows[held]["t"]
        # the reading of that update less that update's moving reference
        # (not in the row, which shows the hold): the row before's, which
        # W4's motion holds still there and W5b's home move moves less
        # than 0.25 rad/s from
        before = float(rows[held - 1][f"pd_q_ref{J}"])
        assert abs(error - (float(rows[held][f"q{J}"]) - before)) < 1e-3, ts
        assert 0.1 < abs(error) < math.radians(20.0), ts
        # every joint from then on: its reading, at rest, for good, and
        # powered until the operator's end (more than 2 s of rows after)
        assert tr_t[-1] - tr_t[held] > 2.0, (rows[-1]["t"], t_st)
        for r in rows[held:]:
            for j in range(7):
                assert r[f"pd_q_ref{j}"] == rows[held][f"q{j}"], (r["t"], j)
                assert r[f"pd_q_ref{j}"] == r[f"q{j}"], (r["t"], j)
                assert float(r[f"pd_dq_ref{j}"]) == 0.0, (r["t"], j)
                assert float(r[f"pd_ddq_ref{j}"]) == 0.0, (r["t"], j)
        print(f"  joint {J} at its cap from t={rows[start - 1]['t']} (row), "
              f"watched from {since:.6f}, held at {t_st:.6f} "
              f"({t_st - since:.6f} s later), {held - start + 1} rows at "
              f"the cap; progress {progress:+.6f} rad, error {error:+.6f} rad; "
              f"{len(rows) - held} rows held")
    print(f"  states {' '.join(str(s) for s in seq)}; home move {home_T:.6f} s "
          f"(from the engaging readings {home:.6f} s)")
print(f"{path}: {len(rows)} rows of {len(cols)} fields, "
      f"{bytes_per_row:.0f} bytes per row on average; the engaging row at "
      f"t={rows[engage]['t']}")
EOF
  }
  # all_verified LOG MOTION SAID...: check_float_log.py --pd accepts the
  # log (a track's against its recorded motion MOTION, --track-motion; a
  # hold with MOTION empty), its verdict line with each SAID (a fixed
  # string).
  all_verified() {
    local log="$1" motion="$2" said verdict
    local with=()
    shift 2
    [ -n "$motion" ] && with=(--track-motion "$motion")
    verdict=$(python3 "$CHECK" --pd "$OUT/$log.csv" "${with[@]}" 2>&1) || {
      echo "check_float_log.py --pd refused $log.csv"; echo "$verdict"; exit 1;
    }
    echo "$verdict"
    echo "$verdict" | grep -q "^arm-PD log ok: " || {
      echo "check_float_log.py --pd on $log.csv: no arm-PD verdict"; exit 1;
    }
    for said in "$@"; do
      echo "$verdict" | grep -qF -- "$said" || {
        echo "check_float_log.py --pd on $log.csv: no \"$said\""; exit 1;
      }
    done
  }

  # W1: a hold of every arm joint, the elbow placed at -90 degrees (off its
  # upper limit), ended by the operator 8 s after the first ENTER.
  start_emu "$OUT/tty_all_hold" "$OUT/emu_all_hold.log"
  place_servo "$OUT/tty_all_hold" 5 1024
  all_run all_hold "$OUT/tty_all_hold" "sleep 4; echo; sleep 8; echo" \
    --evaluation-time 25 35
  all_clean all_hold
  all_said_exactly \
    "all-joint PD DEMONSTRATION on the reply-paced loop, candidate A on all seven arm joints (outer deadline 35 s)." \
    "From your first ENTER on, all seven arm joints are held where they are at that moment, each by its own PD controller (candidate A); until then the arm floats, and the gripper floats throughout. Each joint's figures:" \
    "  the shoulder pan joint (joint 0, servo ID 2): Kp 8 Nm/rad, Kd 0.25 Nm s/rad, cap 1 Nm" \
    "  the shoulder tilt joint (joint 1, servo ID 3): Kp 8 Nm/rad, Kd 0.25 Nm s/rad, cap 1 Nm" \
    "  the upper-arm twist joint (joint 2, servo ID 4): Kp 8 Nm/rad, Kd 0.25 Nm s/rad, cap 1 Nm" \
    "  the elbow (joint 3, servo ID 5): Kp 8 Nm/rad, Kd 0.25 Nm s/rad, cap 1 Nm" \
    "  the forearm twist joint (joint 4, servo ID 6): Kp 5 Nm/rad, Kd 0.25 Nm s/rad, cap 0.5 Nm" \
    "  the wrist flex joint (joint 5, servo ID 7): Kp 5 Nm/rad, Kd 0.25 Nm s/rad, cap 0.5 Nm" \
    "  the wrist rotation joint (joint 6, servo ID 8): Kp 5 Nm/rad, Kd 0.25 Nm s/rad, cap 0.5 Nm" \
    "Each joint's feedback can reach its cap and may return the joint quickly once it moves (how fast is not known with every arm joint under the PD)." \
    "A fast return can trip the motion stop (2 rad/s averaged over 50 ms, 30 degrees), which ends the run with the whole arm limp." \
    "Keep your hands off the arm from the first ENTER on." \
    "To end the run, do NOT take hold of the arm first. Every arm joint may still be pushing, with up to its cap (towards where it was at your first ENTER), and a touch can set the arm moving." \
    "all-joint PD, candidate A on all seven arm joints: hold (no reference motion)" \
    "  the shoulder pan joint (joint 0, servo ID 2): the 1.00 Nm cap acted in 0 updates; limiter (not the PD cap): command clamped on 0 rows, soft-limit gate on 0 rows" \
    "  the wrist rotation joint (joint 6, servo ID 8): the 0.50 Nm cap acted in 0 updates; limiter (not the PD cap): command clamped on 0 rows, soft-limit gate on 0 rows"
  all_said "$STOP_SENTENCE"
  [ "$(echo "$RUN" | grep -c "^  the .* (joint [0-6], servo ID [2-8]): the [0-9.]* Nm cap acted in 0 updates; limiter (not the PD cap): command clamped on 0 rows, soft-limit gate on 0 rows$")" -eq 7 ] || {
    echo "all_hold: not seven per-joint summary lines"; exit 1;
  }
  if echo "$RUN" | after_switch | grep -q "track\|TRACK\|ARRIVED"; then
    echo "all_hold: a track line in a hold"; exit 1
  fi
  all_log_checked all_hold hold
  all_verified all_hold "" "arm PD candidate A verified (anchor at release, engaged at t=" "; hold; "
  echo "W1: every arm joint held on its engaging reading, its log as specified"

  # W2: the quiet motion on every joint's column, every servo placed on its
  # first frame, with the figures of the all-joint design (--gains on five
  # joints), the hysteresis and the 2 rad/s speed stop: followed to its end
  # with no joint's feedback ever at its cap (the emulated servos do not
  # move: on the small motion's 8 to 10 degrees the small joints' feedback
  # sat at the cap for more than 1 s, which the stall watch ends), the
  # operator's end 10 s after the first ENTER.
  start_emu "$OUT/tty_all_track" "$OUT/emu_all_track.log"
  place_all "$OUT/tty_all_track"
  all_run all_track "$OUT/tty_all_track" "sleep 4; echo; sleep 10; echo" \
    --track "$ALL_QUIET" --gains pan:kd=0.375 \
    --gains tilt:kp=12,kd=0.5,cap=2,effort=2.5 --gains twist:kd=0.3125 \
    --gains forearm:ff_friction=0.02 --gains flex:ff_friction=0.08 \
    --velocity-hysteresis --speed-stop 2 --evaluation-time 12 25
  all_clean all_track
  all_said_exactly \
    "all-joint PD DEMONSTRATION on the reply-paced loop, candidate A on all seven arm joints, 5 of them with their own gains, following a recorded motion (outer deadline 25 s)." \
    "From your first ENTER on, all seven arm joints are held where they are at that moment, each by its own PD controller (candidate A; velocity hysteresis on); until then the arm floats, and the gripper floats throughout. Each joint's figures (with the motion's friction feedforward and its bound, and the effort limit: the bound on feedback and feedforward together):" \
    "  the shoulder pan joint (joint 0, servo ID 2): Kp 8 Nm/rad, Kd 0.375 Nm s/rad, cap 1 Nm, friction feedforward 0.1 Nm (bound 1 Nm), effort limit 1.5 Nm; its own gains (--gains): Kd 0.375 Nm s/rad in place of candidate A's Kd 0.25 Nm s/rad" \
    "  the shoulder tilt joint (joint 1, servo ID 3): Kp 12 Nm/rad, Kd 0.5 Nm s/rad, cap 2 Nm, friction feedforward 0.2 Nm (bound 1 Nm), effort limit 2.5 Nm; its own gains (--gains): Kp 12 Nm/rad, Kd 0.5 Nm s/rad, cap 2 Nm, effort limit 2.5 Nm in place of candidate A's Kp 8 Nm/rad, Kd 0.25 Nm s/rad, cap 1 Nm, effort limit 1.5 Nm" \
    "  the upper-arm twist joint (joint 2, servo ID 4): Kp 8 Nm/rad, Kd 0.3125 Nm s/rad, cap 1 Nm, friction feedforward 0.1 Nm (bound 1 Nm), effort limit 1.5 Nm; its own gains (--gains): Kd 0.3125 Nm s/rad in place of candidate A's Kd 0.25 Nm s/rad" \
    "  the elbow (joint 3, servo ID 5): Kp 8 Nm/rad, Kd 0.25 Nm s/rad, cap 1 Nm, friction feedforward 0.2 Nm (bound 1 Nm), effort limit 1.5 Nm" \
    "  the forearm twist joint (joint 4, servo ID 6): Kp 5 Nm/rad, Kd 0.25 Nm s/rad, cap 0.5 Nm, friction feedforward 0.02 Nm (bound 0.5 Nm), effort limit 1 Nm; its own gains (--gains): friction feedforward 0.02 Nm in place of candidate A's friction feedforward 0.05 Nm" \
    "  the wrist flex joint (joint 5, servo ID 7): Kp 5 Nm/rad, Kd 0.25 Nm s/rad, cap 0.5 Nm, friction feedforward 0.08 Nm (bound 0.5 Nm), effort limit 1 Nm; its own gains (--gains): friction feedforward 0.08 Nm in place of candidate A's friction feedforward 0.05 Nm" \
    "  the wrist rotation joint (joint 6, servo ID 8): Kp 5 Nm/rad, Kd 0.25 Nm s/rad, cap 0.5 Nm, friction feedforward 0.05 Nm (bound 0.5 Nm), effort limit 1 Nm" \
    "Each joint's feedback can reach its cap and may return the joint quickly once it moves (how fast is not known with every arm joint under the PD)." \
    "3 s after your first ENTER all seven arm joints move by themselves, together and slowly, from where they are to the first posture of the recorded motion, and rest there for 1 s. That move takes as long as the joint farthest from its first posture needs at no more than 0.25 rad/s (and 1 rad/s^2), so its length is known only at your first ENTER, and it is printed then." \
    "Keep your hands off the arm from the first ENTER on." \
    "NOT ARRIVED: if in the last 0.5 s of that rest any arm joint is more than 5 degrees from its first posture, or moves faster than 0.5 rad/s, the motion does not start; every arm joint stays powered and holds where it is." \
    "TRACK LOST: if on the way to the first posture or during the motion any arm joint stays more than 20 degrees off its moving reference for 0.5 s, the track ends there; every arm joint stays powered and holds where it is." \
    "TRACK STALLED: if on the way to the first posture or during the motion any arm joint's feedback stays at its cap for 1 s without the joint coming 0.5 degrees closer to its moving reference, the track ends there; every arm joint stays powered and holds where it is." \
    "On each joint the motion's feedforward adds up to its bound outside the feedback's cap, and the two together are bounded at the joint's effort limit." \
    "With any arm joint outside its limits at your first ENTER, or a move to the first posture too long for the window, the track is refused and every arm joint just holds." \
    "The run ends by itself, arm limp, if any arm joint moves faster than 2.0 rad/s averaged over 50 ms; nothing in this run stops it on how far a joint moves from where it is at your first ENTER." \
    "To end the run, do NOT take hold of the arm first. Every arm joint may still be pushing, with up to its effort limit (towards a posture it could not reach), and a touch can set the arm moving." \
    "all-joint PD, candidate A on all seven arm joints, some with their own gains (velocity hysteresis on): recorded motion followed from t=$(echo "$RUN" | sed -n 's/^all-joint PD, .*recorded motion followed from t=\([0-9.]*\) s to its end.*/\1/p') s to its end, then its last posture held"
  all_said "^Then they follow the recorded motion for 3.4 s (the fastest joint, the wrist rotation joint (joint 6, servo ID 8), at up to 0.05 rad/s) and hold the motion's last posture until the run ends.$" \
    "^track: 301 frames 0.01 s apart (3.400 s with its rests), every arm joint's column; sha256 [0-9a-f]\{64\}$" \
    "^arm track set (t=[0-9.]* s): one home move of all seven arm joints to the motion's first posture, over 0.20 s from t=[0-9.]* s, the shortest move (the farthest joint, the .* (joint [0-6], servo ID [2-8]), is 0.0 degrees from its first posture); the motion would start at t=[0-9.]* s$" \
    "^arm home move started at t=[0-9.]* s: all seven arm joints to the motion's first posture over 0.20 s (the farthest, the .* (joint [0-6], servo ID [2-8]), 0.0 degrees)$" \
    "^arm references on the motion's first posture at t=[0-9.]* s: all seven arm joints wait 1 s at rest before the motion$" \
    "^arm motion started at t=[0-9.]* s (the farthest from its first posture, the .* (joint [0-6], servo ID [2-8]), read [-+]0.00 degrees from it): all seven arm joints follow the recorded motion for 3.40 s$" \
    "^arm motion over at t=[0-9.]* s: all seven arm joints hold the motion's last posture$" \
    "^  track: one home move of 0.20 s from t=[0-9.]* s for all seven arm joints, the shortest move (the farthest, the .* (joint [0-6], servo ID [2-8]), 0.0 degrees from its first posture)$" \
    "^  the shoulder tilt joint (joint 1, servo ID 3), own gains: the 2.00 Nm cap acted in 0 updates, the feedforward's 1.00 Nm bound in [0-9]*, the 2.50 Nm effort limit in [0-9]*; limiter (not the PD cap): command clamped on 0 rows, soft-limit gate on 0 rows$" \
    "^  the elbow (joint 3, servo ID 5): the 1.00 Nm cap acted in 0 updates, the feedforward's 1.00 Nm bound in [0-9]*, the 1.50 Nm effort limit in [0-9]*; limiter (not the PD cap): command clamped on 0 rows, soft-limit gate on 0 rows$"
  # no joint's feedback at its cap in any update
  [ "$(echo "$RUN" | grep -c "^  the .* (joint [0-6], servo ID [2-8])\(, own gains\)\?: the [0-9.]* Nm cap acted in 0 updates, the feedforward's [0-9.]* Nm bound in [0-9]*, the [0-9.]* Nm effort limit in [0-9]*; limiter (not the PD cap): command clamped on 0 rows, soft-limit gate on 0 rows$")" -eq 7 ] || {
    echo "all_track: not seven per-joint summary lines with the cap never acting"; exit 1;
  }
  if echo "$RUN" | grep -q "^arm TRACK STALLED at\|^arm TRACK LOST at\|^arm NOT ARRIVED at"; then
    echo "all_track: the track did not complete"; exit 1
  fi
  [ "$(echo "$RUN" | grep -c "^  the .*, own gains: ")" -eq 5 ] || {
    echo "all_track: not five joints marked with their own gains"; exit 1;
  }
  all_log_checked all_track track "$ALL_QUIET"
  all_verified all_track "$ALL_QUIET" \
    "arm PD candidate A, some joints with their own gains verified" \
    " to its end, its last posture held; every joint's references on the "
  echo "W2: every arm joint follows the motion to its end with the design's figures, never at its cap, its log as specified"

  # W3: the small motion with the table's figures, the tilt placed 8 degrees
  # off its first frame (1883 pulses, +91 counts): the common home move is
  # the tilt's (1.05 s), the emulated tilt stays, NOT ARRIVED names it, and
  # every joint holds where it is until the operator's end. (The tilt's
  # feedback reaches its cap only near the move's end, then stays there
  # through the rest, where the stall watch does not run.)
  start_emu "$OUT/tty_all_off" "$OUT/emu_all_off.log"
  place_all "$OUT/tty_all_off" 3 1883
  all_run all_track_off "$OUT/tty_all_off" "sleep 4; echo; sleep 10; echo" \
    --track "$ALL_TRACK" --evaluation-time 12 25
  all_clean all_track_off
  all_said_exactly \
    "all-joint PD DEMONSTRATION on the reply-paced loop, candidate A on all seven arm joints, following a recorded motion (outer deadline 25 s)."
  all_said "^arm track set (t=[0-9.]* s): one home move of all seven arm joints to the motion's first posture, over 1.05 s from t=[0-9.]* s, as long as the shoulder tilt joint (joint 1, servo ID 3) needs for its 8.0 degrees; the motion would start at t=[0-9.]* s$" \
    "^arm home move started at t=[0-9.]* s: all seven arm joints to the motion's first posture over 1.05 s (the farthest, the shoulder tilt joint (joint 1, servo ID 3), 8.0 degrees)$" \
    "^arm references on the motion's first posture at t=[0-9.]* s: all seven arm joints wait 1 s at rest before the motion$" \
    "^arm NOT ARRIVED at t=[0-9.]* s: the shoulder tilt joint (joint 1, servo ID 3) read +8.00 degrees from the motion's first posture at t=[0-9.]* s (more than the 5 degrees allowed); there is no motion, and every arm joint keeps holding where it is, powered$" \
    "^all-joint PD, candidate A on all seven arm joints: NOT ARRIVED (the shoulder tilt joint (joint 1, servo ID 3), too far from its first posture at t=[0-9.]* s), no motion; every arm joint was held where it was$" \
    "^  track: one home move of 1.05 s from t=[0-9.]* s for all seven arm joints, as long as the shoulder tilt joint (joint 1, servo ID 3) needed for its 8.0 degrees$"
  if echo "$RUN" | grep -q "^arm motion started\|^arm motion over\|own gains"; then
    echo "all_track_off: a motion line after NOT ARRIVED, or own gains"; exit 1
  fi
  all_log_checked all_track_off track_off "$ALL_TRACK" 1
  all_verified all_track_off "$ALL_TRACK" "; NOT ARRIVED (the tilt (joint 1)'s position "
  echo "W3: NOT ARRIVED on the tilt names it, every arm joint held where it was, the operator's end, RUN OVER"

  # all_stall_said LOG JOINT TITLE DEGREES: the console of a run that the
  # stall watch ended on JOINT (TITLE, as the app names it) DEGREES off its
  # reference: the live line and the summary's headline, each with the
  # times the log's summary records (to the console's 0.01 s, the log's
  # six decimals rounded once more), no motion's end after it, no loss, no
  # arrival failure and no own gains.
  all_stall_said() {
    local log="$1" joint="$2" title="$3" deg="$4" ts line head
    ts=$(grep "^# track_summary: " "$OUT/$log.csv")
    echo "$ts" | grep -q " stall_joint=$joint " || {
      echo "$log: no stall on joint $joint in the log's summary: $ts"; exit 1;
    }
    line="^arm TRACK STALLED at t=\([0-9.]*\) s: $title pushed at its feedback cap since t=\([0-9.]*\) s without coming 0.5 degrees closer to its moving reference ($deg degrees off it); the track ends, and every arm joint keeps holding where it is, powered$"
    head="^all-joint PD, candidate A on all seven arm joints: TRACK STALLED at t=\([0-9.]*\) s ($title, at its feedback cap since t=\([0-9.]*\) s without coming closer, $deg degrees off its reference); every arm joint was held where it was$"
    all_said "$line" "$head"
    python3 - "$ts" "$(echo "$RUN" | sed -n "s/$line/\1 \2/p")" \
      "$(echo "$RUN" | sed -n "s/$head/\1 \2/p")" <<'EOF'
import sys

ts, said = sys.argv[1], sys.argv[2:]
sv = dict(it.split("=", 1) for it in ts.split(" ")[2:])
t_st, since = float(sv["stall_t"]), float(sv["stall_since"])
for s in said:
    t, s0 = (float(v) for v in s.split(" "))
    assert abs(t - t_st) <= 0.005 + 1e-6 and abs(s0 - since) <= 0.005 + 1e-6, (
        s, t_st, since)
EOF
    if echo "$RUN" | grep -q "^arm motion over\|^arm TRACK LOST at\|^arm NOT ARRIVED at\|own gains"; then
      echo "$log: a motion's end, a loss or NOT ARRIVED after the stall, or own gains"; exit 1
    fi
  }

  # W4: the stall watch in the motion. Every servo on its first frame, the
  # table's figures; one joint's column goes out over 1 s and stays 2 s,
  # its still emulated servo does not follow: its feedback reaches the cap
  # part-way out (the tilt's 1 Nm at about 7 degrees, the flex's 0.5 Nm at
  # about 5) and stays there, 14 or 12 degrees off (less than the loss
  # watch's 20), without coming any closer: TRACK STALLED 1 s after the
  # watch starts, every arm joint held where it reads until the operator's
  # end. The tilt's push is negative (its reference goes down), the flex's
  # positive.
  for stall in "tilt 1 3 the shoulder tilt joint (joint 1, servo ID 3) 14.0" \
               "flex 5 7 the wrist flex joint (joint 5, servo ID 7) 12.0"; do
    read -r name joint sid title_and_deg <<<"$stall"
    deg=${title_and_deg##* }
    title=${title_and_deg% *}
    start_emu "$OUT/tty_all_st_$name" "$OUT/emu_all_st_$name.log"
    place_all "$OUT/tty_all_st_$name"
    all_run "all_stall_$name" "$OUT/tty_all_st_$name" \
      "sleep 4; echo; sleep 10; echo" \
      --track "$OUT/all_stall_$name.zvs" --evaluation-time 12 25
    all_clean "all_stall_$name"
    all_said_exactly \
      "all-joint PD DEMONSTRATION on the reply-paced loop, candidate A on all seven arm joints, following a recorded motion (outer deadline 25 s)." \
      "TRACK STALLED: if on the way to the first posture or during the motion any arm joint's feedback stays at its cap for 1 s without the joint coming 0.5 degrees closer to its moving reference, the track ends there; every arm joint stays powered and holds where it is."
    all_said "^track: 501 frames 0.01 s apart (5.400 s with its rests), every arm joint's column; sha256 [0-9a-f]\{64\}$" \
      "^arm motion started at t=[0-9.]* s (the farthest from its first posture, the .* (joint [0-6], servo ID [2-8]), read [-+]0.00 degrees from it): all seven arm joints follow the recorded motion for 5.40 s$"
    all_stall_said "all_stall_$name" "$joint" "$title" "$deg"
    all_log_checked "all_stall_$name" stall "$OUT/all_stall_$name.zvs" "$joint"
    all_verified "all_stall_$name" "$OUT/all_stall_$name.zvs" \
      " during the motion (the $name (joint $joint) at its cap since t="
    echo "W4 ($name, servo ID $sid): TRACK STALLED in the motion names it, every arm joint held where it was, powered until the operator's end, RUN OVER"
  done

  # W5: the stall watch in the home move, the elbow (servo ID 5) placed off
  # its first frame (-90 degrees, 1024 pulses), every other servo on it,
  # the quiet motion and the table's figures. Its still servo leaves the
  # elbow's error growing with the home move's progress; the 1 Nm cap
  # acts from about 7 degrees on (less with the reference's rate).
  #  W5a, 137 pulses up (12.04 degrees): a 1.58 s home move, the cap from
  #   about 0.84 s into it, so about 0.74 s at the cap while the watch
  #   runs; the rest (1 s), where it does not, keeps it there. NOT
  #   ARRIVED comes first: 1.74 s at the cap in all, no stall.
  #  W5b, 205 pulses up (18.02 degrees): a 2.36 s home move, the cap from
  #   about 1.02 s into it: TRACK STALLED about 2.02 s into the move, 17.6
  #   degrees off (the loss watch's 20 are never reached), before the rest.
  start_emu "$OUT/tty_all_home_off" "$OUT/emu_all_home_off.log"
  place_all "$OUT/tty_all_home_off" 5 1161
  all_run all_home_off "$OUT/tty_all_home_off" "sleep 4; echo; sleep 10; echo" \
    --track "$ALL_QUIET" --evaluation-time 12 25
  all_clean all_home_off
  all_said "^arm track set (t=[0-9.]* s): one home move of all seven arm joints to the motion's first posture, over 1.58 s from t=[0-9.]* s, as long as the elbow (joint 3, servo ID 5) needs for its 12.0 degrees; the motion would start at t=[0-9.]* s$" \
    "^arm references on the motion's first posture at t=[0-9.]* s: all seven arm joints wait 1 s at rest before the motion$" \
    "^arm NOT ARRIVED at t=[0-9.]* s: the elbow (joint 3, servo ID 5) read +12.04 degrees from the motion's first posture at t=[0-9.]* s (more than the 5 degrees allowed); there is no motion, and every arm joint keeps holding where it is, powered$" \
    "^all-joint PD, candidate A on all seven arm joints: NOT ARRIVED (the elbow (joint 3, servo ID 5), too far from its first posture at t=[0-9.]* s), no motion; every arm joint was held where it was$"
  if echo "$RUN" | grep -q "^arm motion started\|^arm TRACK STALLED at\|^arm TRACK LOST at"; then
    echo "all_home_off: a motion, a stall or a loss before or after NOT ARRIVED"; exit 1
  fi
  all_log_checked all_home_off home_off "$ALL_QUIET" 3
  all_verified all_home_off "$ALL_QUIET" "; NOT ARRIVED (the elbow (joint 3)'s position "
  echo "W5a: the elbow 12 degrees off: at its cap for less than 1 s of the home move, NOT ARRIVED first, no stall, RUN OVER"

  start_emu "$OUT/tty_all_home_st" "$OUT/emu_all_home_st.log"
  place_all "$OUT/tty_all_home_st" 5 1229
  all_run all_home_stall "$OUT/tty_all_home_st" "sleep 4; echo; sleep 10; echo" \
    --track "$ALL_QUIET" --evaluation-time 12 25
  all_clean all_home_stall
  all_said "^arm track set (t=[0-9.]* s): one home move of all seven arm joints to the motion's first posture, over 2.36 s from t=[0-9.]* s, as long as the elbow (joint 3, servo ID 5) needs for its 18.0 degrees; the motion would start at t=[0-9.]* s$"
  if echo "$RUN" | grep -q "^arm references on the motion's first posture\|^arm motion started"; then
    echo "all_home_stall: the rest or the motion after a stall in the home move"; exit 1
  fi
  # (the degrees off: the log's stall_error, which the log's check below
  # recomputes from the rows)
  deg=$(grep "^# track_summary: " "$OUT/all_home_stall.csv" | sed -n 's/.* stall_error=\([-0-9.]*\) .*/\1/p')
  deg=$(awk -v e="$deg" 'BEGIN { if (e < 0) e = -e; printf "%.1f", e * 180 / 3.14159265358979 }')
  all_stall_said all_home_stall 3 "the elbow (joint 3, servo ID 5)" "$deg"
  all_log_checked all_home_stall home_stall "$ALL_QUIET" 3
  all_verified all_home_stall "$ALL_QUIET" \
    " during the home move (the elbow (joint 3) at its cap since t="
  echo "W5b: the elbow 18 degrees off: TRACK STALLED in the home move, before the rest, every arm joint held where it was, RUN OVER"

  # W6: the swapped pair (all_fixture's pair_a and pair_b). B runs with the
  # table's figures, every servo on its first frame, and is followed to its
  # end; its log is accepted against B. W7 gives a copy A's identity and
  # finds that only the replay tells it from A.
  start_emu "$OUT/tty_all_pair" "$OUT/emu_all_pair.log"
  place_all "$OUT/tty_all_pair"
  all_run all_pair_b "$OUT/tty_all_pair" "sleep 4; echo; sleep 10; echo" \
    --track "$OUT/all_pair_b.zvs" --evaluation-time 12 25
  all_clean all_pair_b
  if echo "$RUN" | grep -q "^arm TRACK STALLED at\|^arm TRACK LOST at\|^arm NOT ARRIVED at"; then
    echo "all_pair_b: the track did not complete"; exit 1
  fi
  all_verified all_pair_b "$OUT/all_pair_b.zvs" \
    " to its end, its last posture held; every joint's references on the "
  echo "W6: pair B followed to its end, its log accepted against B"

  # W7: tampered copies of W2's, W3's, W4's (the tilt) and W6's logs, each
  # refused by --pd with the joint or the key at fault named: the elbow's
  # references 10 ms early on the motion's rows, the forearm's 2e-4 rad
  # off, the tilt's cap flag cleared on a rest row where its feedback is at
  # the cap, the tilt's clamped_updates one more, the forearm's "# pd_joint:"
  # line removed, gains=own taken off the "# pd:" line, the elbow's table
  # kd changed, the stall recorded on the twist, its start 0.1 s late, the
  # stall rewritten as the motion's end (every held row done, the summary's
  # stall keys cleared), the tilt's cap flag cleared halfway through its
  # stretch, the gripper's request changed on the last row, one field
  # removed from one row, the completed run's bad_sample=0 made 1 (that
  # key relaxes the check of the motion's length, so the replay must find
  # a value that is not finite where the track ended, and finds none);
  # W2's log against another motion and without one;
  # and the swapped pair: W6's log given A's identity (file_sha256, and the
  # pan's and the twist's column figures recomputed from A as the app prints
  # them, which B's equal) passes every check but the replay
  # (--test-skip-replay: exit 3, no verdict) and is refused by the replay
  # against A on the pan and the twist.
  # all_tamper SRC DST WHAT [ARGS]: an edit of $OUT/SRC.csv as $OUT/DST.csv.
  all_tamper() {
    python3 - "$OUT/$1.csv" "$OUT/$2.csv" "${@:3}" <<'EOF'
import hashlib
import sys

src, dst, what, args = sys.argv[1], sys.argv[2], sys.argv[3], sys.argv[4:]
lines = open(src).read().splitlines()
head = next(i for i, ln in enumerate(lines) if not ln.startswith("#"))
col = {c: i for i, c in enumerate(lines[head].split(","))}
body = [i for i in range(head + 1, len(lines))
        if not lines[i].startswith("#")]
cells = {i: lines[i].split(",") for i in body}
edited = []


def line_of(prefix):
    return next(i for i, ln in enumerate(lines) if ln.startswith(prefix))


def key_of(i, key):
    return next(w.split("=", 1)[1] for w in lines[i].split(" ")
                if w.startswith(key + "="))


def set_key(i, key, value):
    words = lines[i].split(" ")
    k = next(n for n, w in enumerate(words) if w.startswith(key + "="))
    words[k] = f"{key}={value}"
    lines[i] = " ".join(words)


def state(i):
    return cells[i][col["pd_track_state"]]


if what == "shift":
    # joint J's references on the motion's rows taken from the row 10 ms
    # later (by the feedback stamps)
    j = args[0]
    fb = {i: float(cells[i][col["feedback_time"]]) for i in body}
    motion = [i for i in body if state(i) == "4"]
    for i in motion:
        m = next((m for m in motion if fb[m] >= fb[i] + 0.01), None)
        if m is not None:
            for name in (f"pd_q_ref{j}", f"pd_dq_ref{j}", f"pd_ddq_ref{j}"):
                cells[i][col[name]] = cells[m][col[name]]
            edited.append(i)
elif what == "offset":
    # joint J's reference on the motion's rows D rad off
    c, d = col[f"pd_q_ref{args[0]}"], float(args[1])
    for i in body:
        if state(i) == "4":
            cells[i][c] = f"{float(cells[i][c]) + d:.6f}"
            edited.append(i)
elif what in ("flag", "flag_stretch"):
    # bit 0 of joint J's flags cleared: on the middle row of those in state
    # S with it set, or on the row halfway through the stall's stretch
    # (track_summary stall_since..stall_t, run times)
    c = col[f"pd_flags{args[0]}"]
    if what == "flag":
        capped = [i for i in body
                  if state(i) == args[1] and int(cells[i][c]) & 1]
        i = capped[len(capped) // 2]
    else:
        k = line_of("# track_summary: ")
        mid = (float(key_of(k, "stall_since"))
               + float(key_of(k, "stall_t"))) / 2
        i = min(body, key=lambda i: abs(float(cells[i][col["t"]]) - mid))
    assert int(cells[i][c]) & 1, (i, cells[i][c])
    cells[i][c] = str(int(cells[i][c]) & ~1)
    edited.append(i)
elif what == "count":
    # a "# pd_joint_summary:" count of joint J moved by D
    k = line_of(f"# pd_joint_summary: joint={args[0]} ")
    set_key(k, args[1], int(key_of(k, args[1])) + int(args[2]))
elif what == "drop_joint":
    del lines[line_of(f"# pd_joint: joint={args[0]} ")]
elif what == "no_own":
    k = line_of("# pd: ")
    assert lines[k].endswith(" gains=own"), lines[k]
    lines[k] = lines[k][:-len(" gains=own")]
elif what == "joint_key":
    set_key(line_of(f"# pd_joint: joint={args[0]} "), args[1], args[2])
elif what == "summary":
    set_key(line_of("# track_summary: "), args[0], args[1])
elif what == "summary_add":
    k = line_of("# track_summary: ")
    set_key(k, args[0], f"{float(key_of(k, args[0])) + float(args[1]):.6f}")
elif what == "done":
    # the stall rewritten as the motion's end
    for i in body:
        if state(i) == "7":
            cells[i][col["pd_track_state"]] = "5"
            edited.append(i)
    k = line_of("# track_summary: ")
    for key, value in (("state", "5"), ("stall_joint", "-1"),
                       ("stall_progress", "0.000000"),
                       ("stall_error", "0.000000"), ("stall_since", "-1"),
                       ("stall_t", "-1")):
        set_key(k, key, value)
elif what == "gripper":
    # the gripper's request on the last row D Nm off
    i, c = body[-1], col["tau_request7"]
    cells[i][c] = f"{float(cells[i][c]) + float(args[0]):.4f}"
    edited.append(i)
elif what == "drop_field":
    i = body[len(body) // 2]
    cells[i].pop()
    edited.append(i)
elif what == "as_motion":
    # another motion's identity (args: its file, track_motion.py's
    # directory): its file_sha256, and the pan's and the twist's column
    # figures recomputed with the track's settings, printed as the app
    # prints them (%.9g)
    motion, here = args
    sys.path.insert(0, here)
    import track_motion
    k = line_of("# track: ")
    spline, _, _ = track_motion.from_zvs(
        motion, float(key_of(k, "speed")), int(key_of(k, "smooth_window")),
        int(key_of(k, "smooth_passes")), int(key_of(k, "rest_frames")))
    with open(motion, "rb") as f:
        set_key(k, "file_sha256", hashlib.sha256(f.read()).hexdigest())
    for j in (0, 2):
        for key, value in spline.column(j).items():
            set_key(line_of(f"# pd_joint: joint={j} "), key, f"{value:.9g}")
else:
    raise SystemExit(f"unknown tampering {what}")
for i in edited:
    lines[i] = ",".join(cells[i])
open(dst, "w").write("\n".join(lines) + "\n")
EOF
  }
  # all_refused LOG SRC MOTION SAID...: the copy LOG differs from SRC (no
  # comparison with SRC empty) and check_float_log.py --pd (against MOTION,
  # --track-motion, unless empty) refuses it (exit 1), its message with
  # each SAID (a fixed string).
  all_refused() {
    local log="$1" src="$2" motion="$3" said why rc
    local with=()
    shift 3
    if [ -n "$src" ] && cmp -s "$OUT/$src.csv" "$OUT/$log.csv"; then
      echo "$log.csv: the tampering changed nothing"; exit 1
    fi
    [ -n "$motion" ] && with=(--track-motion "$motion")
    set +e
    why=$(python3 "$CHECK" --pd "$OUT/$log.csv" "${with[@]}" 2>&1)
    rc=$?
    set -e
    [ "$rc" -eq 1 ] || {
      echo "$log.csv: exit $rc, not refused (1)"; echo "$why"; exit 1;
    }
    why=$(echo "$why" | tail -n 1)
    echo "$log.csv refused: $why"
    for said in "$@"; do
      echo "$why" | grep -qF -- "$said" || {
        echo "$log.csv refused for another reason than: $said"; exit 1;
      }
    done
  }
  REPLAYED="the recorded motion (--track-motion) replayed "
  all_tamper all_track all_bad_shift shift 3
  all_refused all_bad_shift all_track "$ALL_QUIET" "$REPLAYED" \
    "the elbow (joint 3)'s pd_q_ref3 "
  all_tamper all_track all_bad_offset offset 4 2e-4
  all_refused all_bad_offset all_track "$ALL_QUIET" "$REPLAYED" \
    "the forearm (joint 4)'s pd_q_ref4 "
  all_tamper all_track_off all_bad_flag flag 1 3
  all_refused all_bad_flag all_track_off "$ALL_TRACK" \
    "pd_track_state 3): the tilt (joint 1)'s cap acted, pd_flags1 0 says not (bit 0)"
  all_tamper all_track_off all_bad_count count 1 clamped_updates 1
  all_refused all_bad_count all_track_off "$ALL_TRACK" \
    "pd_joint_summary of the tilt (joint 1): clamped_updates="
  all_tamper all_track all_bad_no_joint drop_joint 4
  all_refused all_bad_no_joint all_track "$ALL_QUIET" \
    "--pd: 6 '# pd_joint:' lines, 7 expected (one per arm joint); none for the forearm (joint 4)"
  all_tamper all_track all_bad_no_own no_own
  all_refused all_bad_no_own all_track "$ALL_QUIET" \
    "--pd: the pan (joint 0), the tilt (joint 1), the twist (joint 2), the forearm (joint 4), the flex (joint 5) gains=own on its '# pd_joint:' line, but the '# pd:' line does not end with gains=own"
  all_tamper all_track all_bad_table_kd joint_key 3 kd 0.3
  all_refused all_bad_table_kd all_track "$ALL_QUIET" \
    "--pd: the elbow (joint 3) has gains=table with kd=0.3, the table says 0.25"
  STALLED="$OUT/all_stall_tilt.zvs"
  all_tamper all_stall_tilt all_bad_stall_joint summary stall_joint 2
  all_refused all_bad_stall_joint all_stall_tilt "$STALLED" \
    "the tilt (joint 1)'s feedback has been at its cap" \
    "before the twist (joint 2), which track_summary records (stall_joint=2)"
  all_tamper all_stall_tilt all_bad_stall_since summary_add stall_since 0.1
  all_refused all_bad_stall_since all_stall_tilt "$STALLED" \
    "track_summary stall_since=" \
    ", the stall watch that fires on the tilt (joint 1) in row "
  all_tamper all_stall_tilt all_bad_stall_done done
  all_refused all_bad_stall_done all_stall_tilt "$STALLED" \
    "pd_track_state 5): the tilt (joint 1)'s feedback has been at its cap" \
    "JointPd's stall watch holds the track here (7)"
  all_tamper all_stall_tilt all_bad_stall_flag flag_stretch 1
  all_refused all_bad_stall_flag all_stall_tilt "$STALLED" \
    "the track held (7) as stalled on the tilt (joint 1) (track_summary stall_joint=1), but JointPd's stall watch does not fire on it here"
  all_tamper all_track all_bad_gripper gripper 0.01
  all_refused all_bad_gripper all_track "$ALL_QUIET" \
    "the gripper's request (joint 7, no PD) is not its gravity term alone"
  all_tamper all_track all_bad_field drop_field
  all_refused all_bad_field all_track "$ALL_QUIET" \
    " fields, 148 expected (a field missing or added)"
  all_tamper all_track all_bad_sample summary bad_sample 1
  all_refused all_bad_sample all_track "$ALL_QUIET" \
    "track_summary bad_sample=1, but the recorded motion (--track-motion) gives every arm joint finite values " \
    "JointPd ends a track on a bad sample only on a value that is not finite"
  all_refused all_track "" "$ALL_TRACK" "--pd: --track-motion " \
    "(not the motion this run followed)"
  all_refused all_track "" "" \
    "--pd: an arm-PD track log is checked only against its recorded motion"
  all_tamper all_pair_b all_pair_as_a as_motion "$OUT/all_pair_a.zvs" \
    "$(dirname "$0")"
  set +e
  RUN=$(python3 "$CHECK" --pd "$OUT/all_pair_as_a.csv" \
    --track-motion "$OUT/all_pair_a.zvs" --test-skip-replay 2>&1)
  RC=$?
  set -e
  if [ "$RC" -ne 3 ] || ! echo "$RUN" | grep -q "^arm-PD log checked WITHOUT the replay of its references (--test-skip-replay): every other check passed; NOT a verdict, "; then
    echo "all_pair_as_a.csv without the replay: exit $RC, not every other check passed (3)"
    echo "$RUN"; exit 1
  fi
  echo "all_pair_as_a.csv without the replay (exit 3): $RUN"
  all_refused all_pair_as_a all_pair_b "$OUT/all_pair_a.zvs" "$REPLAYED" \
    "the pan (joint 0)'s pd_q_ref0 " "the twist (joint 2)'s pd_q_ref2 "
  echo "W7: every tampered copy refused, the joint or the key at fault named; the swapped pair told apart by the replay alone"

  echo "phase W took $(( $(date +%s) - ALL_T0 )) s"
  echo "pd smoke OK ($MODE)"
  exit 0
fi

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
echo "$RUN" | grep -q "$STOP_SENTENCE" || {
  echo "missing the motion stop's sentence in the instructions"; exit 1;
}
if echo "$RUN" | grep -q "MOTION STOP"; then
  echo "a clean hold run reported a motion stop"; exit 1
fi
no_let_go "$RUN"
python3 "$CHECK" --pd "$OUT/pd_hold.csv" >"$OUT/pd_hold.check"
cat "$OUT/pd_hold.check"
grep -q '(anchor at release, engaged at t=[0-9.]* s; hold; velocity estimate default;' \
  "$OUT/pd_hold.check"
grep -q '; motion stop armed, not tripped (largest displacement ' \
  "$OUT/pd_hold.check"
grep -q '^# run_mode: wrist-pd$' "$OUT/pd_hold.csv"
grep -q '^# pd: joint=6 level=1 kp=1.2 kd=0.1 cap_nm=0.5 vel_tau_s=0.003 vel_hyst_rad=0 vel_res_tau_s=0 ramp_s=0.5 motion=hold amplitude_rad=0 peak_speed_rad_s=0.5 move_delay_s=2 anchor=release$' \
  "$OUT/pd_hold.csv"
grep -A 1 '^# pd: ' "$OUT/pd_hold.csv" | tail -n 1 | grep -q "$STOP_HEADER"
pd_summary_of "$OUT/pd_hold.csv" | grep -q "^# pd_summary: clamped_updates=[0-9]* move_started=0 move_t0=-1 engaged=1 engage_t=[0-9.]* move_amplitude=0 move_refused=0 $SUMMARY_TAIL"
stop_summary_of "$OUT/pd_hold.csv" | grep -q "^# motion_stop_summary: $STOP_NONE armed=1 $STOP_MAX"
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
pd_summary_of "$OUT/pd_move.csv" | grep -q "^# pd_summary: clamped_updates=[0-9]* move_started=1 move_t0=[0-9.]* engaged=1 engage_t=[0-9.]* move_amplitude=0.3 move_refused=0 $SUMMARY_TAIL"
stop_summary_of "$OUT/pd_move.csv" | grep -q "^# motion_stop_summary: $STOP_NONE armed=1 $STOP_MAX"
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
grep -q '; motion stop never armed (no engaging row)' "$OUT/pd_timeout.check"
pd_summary_of "$OUT/pd_timeout.csv" | grep -q "^# pd_summary: clamped_updates=0 move_started=0 move_t0=-1 engaged=0 engage_t=-1 move_amplitude=0 move_refused=0 $SUMMARY_TAIL"
# Never armed: the largest values are all zero.
stop_summary_of "$OUT/pd_timeout.csv" | grep -q "^# motion_stop_summary: $STOP_NONE armed=0 max_displacement_rad=0.000000\(,0.000000\)\{6\} max_speed_rad_s=0.0000\(,0.0000\)\{6\}$"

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
grep -q '(anchor at release, engaged at t=[0-9.]* s; move refused;' \
  "$OUT/pd_refused.check"
pd_summary_of "$OUT/pd_refused.csv" | grep -q "^# pd_summary: clamped_updates=0 move_started=0 move_t0=-1 engaged=1 engage_t=[0-9.]* move_amplitude=0 move_refused=1 $SUMMARY_TAIL"
stop_summary_of "$OUT/pd_refused.csv" | grep -q "^# motion_stop_summary: $STOP_NONE armed=1 $STOP_MAX"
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
pd_summary_of "$OUT/pd_carried.csv" | grep -q "^# pd_summary: clamped_updates=0 move_started=1 move_t0=[0-9.]* engaged=1 engage_t=[0-9.]* move_amplitude=-0.3 move_refused=0 $SUMMARY_TAIL"
# The wrist was carried 30 degrees before the release: the motion stop
# measures from the release posture, so it never trips.
stop_summary_of "$OUT/pd_carried.csv" | grep -q "^# motion_stop_summary: $STOP_NONE armed=1 $STOP_MAX"
# From the log: no correction at capture although the wrist moved about
# 30 degrees since row 0, and the reference after the engagement is the
# engaging row's q6 until the motion starts.
python3 - "$OUT/pd_carried.csv" <<'EOF'
import csv
import math
import sys
lines = open(sys.argv[1]).read().splitlines()
rows = list(csv.DictReader(ln for ln in lines if not ln.startswith("#")))
# The PD's summary, the last line but the motion stop's.
summary = dict(tok.split("=") for tok in lines[-2].split(":", 1)[1].split())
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

GOOD="pd_hold pd_move pd_timeout pd_refused pd_carried"
if [ "$MODE" = reply ]; then
  # Phase E1: the elbow, a hold at level 1 ended by the operator.
  set +e
  RUN=$( (sleep 4; echo; sleep 3; echo) | "$PD" --config "$CONFIG" \
    --port "$LINK" "${LOOP[@]}" --joint elbow --level 1 \
    --log "$OUT/elbow_hold.csv" 2>&1)
  RC=$?
  set -e
  echo "$RUN"
  [ "$RC" -eq 0 ] || { echo "elbow hold run failed (exit $RC)"; exit 1; }
  echo "$RUN" | grep -q "^elbow PD DEMONSTRATION on the reply-paced loop, level 1 (outer deadline 45 s)" || {
    echo "missing the elbow PD headline"; exit 1;
  }
  echo "$RUN" | grep -q "^From your first ENTER on, the elbow (joint 3, servo ID 5) is held where it is at that moment by a PD controller (level 1: Kp 0.60 Nm/rad, Kd 0.15 Nm s/rad, its torque capped at 0.50 Nm); until then, and on every other joint throughout, the arm floats" || {
    echo "missing the elbow PD instructions"; exit 1;
  }
  echo "$RUN" | grep -q "$STOP_SENTENCE" || {
    echo "missing the motion stop's sentence in the elbow instructions"; exit 1;
  }
  if echo "$RUN" | grep -q "wrist\|the hand\|^elbow motion"; then
    echo "an elbow hold run named the wrist or announced a motion"; exit 1
  fi
  echo "$RUN" | grep -q "^run ended by the operator at t=.*NOT acceptance evidence" || {
    echo "missing the operator-end message"; exit 1;
  }
  echo "$RUN" | grep -q "^elbow PD level 1: the 0.50 Nm cap acted in [0-9]* updates; hold" || {
    echo "missing the elbow PD summary"; exit 1;
  }
  echo "$RUN" | grep -q "^  limiter on joint 3 (not the PD cap): command clamped on [0-9]* rows, soft-limit gate on [0-9]* rows" || {
    echo "missing the elbow's limiter counts in the PD summary"; exit 1;
  }
  no_let_go "$RUN"
  python3 "$CHECK" --pd "$OUT/elbow_hold.csv" >"$OUT/elbow_hold.check"
  cat "$OUT/elbow_hold.check"
  grep -q '^elbow-PD log ok: .*, elbow PD level 1 verified (anchor at release, engaged at t=[0-9.]* s; hold; velocity estimate default;.*; limiter on joint 3: .*; motion stop armed, not tripped' \
    "$OUT/elbow_hold.check"
  # The ladder keeps its 0.5 Nm cap (candidate A's own is phase C's).
  grep -q '; max |pd_tau| [0-9.]* Nm, cap 0.5 Nm acted on [0-9]* rows;' \
    "$OUT/elbow_hold.check"
  grep -q '^# run_mode: elbow-pd$' "$OUT/elbow_hold.csv"
  grep -q '^# pd: joint=3 level=1 kp=0.6 kd=0.15 cap_nm=0.5 vel_tau_s=0.003 vel_hyst_rad=0 vel_res_tau_s=0 ramp_s=0.5 motion=hold amplitude_rad=0 peak_speed_rad_s=0.3 move_delay_s=2 anchor=release$' \
    "$OUT/elbow_hold.csv"
  grep -A 1 '^# pd: ' "$OUT/elbow_hold.csv" | tail -n 1 | grep -q "$STOP_HEADER"
  pd_summary_of "$OUT/elbow_hold.csv" | grep -q "^# pd_summary: clamped_updates=[0-9]* move_started=0 move_t0=-1 engaged=1 engage_t=[0-9.]* move_amplitude=0 move_refused=0 $SUMMARY_TAIL"
  stop_summary_of "$OUT/elbow_hold.csv" | grep -q "^# motion_stop_summary: $STOP_NONE armed=1 $STOP_MAX"
  refused_by_float_modes "$OUT/elbow_hold.csv" elbow
  echo "the elbow-PD hold log validates with --pd and is refused as float evidence"

  # Phase E2: the elbow, a move at level 3. The elbow (id 5) sits at 0 rad;
  # its upper limit becomes 2048 + 163 pulses (0.250 rad): 0 + 0.2 + 0.1
  # does not fit, 0 - 0.3 does, so the motion goes NEGATIVE. With the
  # wrist's limits (left wide) it would have gone positive. EEPROM: torque
  # is off between runs.
  "$INSPECT" --port "$LINK" write 5 max_position_limit 2211 >/dev/null
  set +e
  RUN=$( (sleep 4; echo) | "$PD" --config "$CONFIG" --port "$LINK" \
    "${LOOP[@]}" --joint elbow --level 3 --move \
    --log "$OUT/elbow_move.csv" --evaluation-time 5 15 2>&1)
  RC=$?
  set -e
  "$INSPECT" --port "$LINK" write 5 max_position_limit 4095 >/dev/null
  echo "$RUN"
  [ "$RC" -eq 0 ] || { echo "elbow move run failed (exit $RC)"; exit 1; }
  echo "$RUN" | grep -q "^2 s after your first ENTER the forearm swings about 11 degrees (0.2 rad) out and back, slowly (at most 0.3 rad/s), once. The direction is chosen at that ENTER from the room to the joint's limits, and announced then; with too little room either way the motion is refused and the elbow just holds" || {
    echo "missing the elbow motion instructions"; exit 1;
  }
  echo "$RUN" | grep -q "^elbow motion starts at t=[0-9.]* s: the forearm swings about 11 degrees in the negative direction of joint 3 and back, slowly, once" || {
    echo "missing the elbow motion's (negative) start line"; exit 1;
  }
  echo "$RUN" | grep -q "^demonstration window complete (marker at .*NOT acceptance evidence) — done" || {
    echo "missing the completion message"; exit 1;
  }
  echo "$RUN" | grep -q "^elbow PD level 3: .*; reference motion started at t=[0-9.]* s, in the negative direction" || {
    echo "missing the elbow PD summary"; exit 1;
  }
  no_let_go "$RUN"
  python3 "$CHECK" --pd "$OUT/elbow_move.csv" >"$OUT/elbow_move.check"
  cat "$OUT/elbow_move.check"
  grep -q '(anchor at release, engaged at t=[0-9.]* s; move of -0.2 rad from t=.*; velocity estimate default;' \
    "$OUT/elbow_move.check"
  grep -q '^# pd: joint=3 level=3 kp=1.5 kd=0.25 cap_nm=0.5 vel_tau_s=0.003 vel_hyst_rad=0 vel_res_tau_s=0 ramp_s=0.5 motion=move amplitude_rad=0.2 peak_speed_rad_s=0.3 move_delay_s=2 anchor=release$' \
    "$OUT/elbow_move.csv"
  pd_summary_of "$OUT/elbow_move.csv" | grep -q "^# pd_summary: clamped_updates=[0-9]* move_started=1 move_t0=[0-9.]* engaged=1 engage_t=[0-9.]* move_amplitude=-0.2 move_refused=0 $SUMMARY_TAIL"
  stop_summary_of "$OUT/elbow_move.csv" | grep -q "^# motion_stop_summary: $STOP_NONE armed=1 $STOP_MAX"
  refused_by_float_modes "$OUT/elbow_move.csv" elbow
  echo "the elbow's motion direction comes from its own anchor and limits"
  GOOD="$GOOD elbow_hold elbow_move"
fi

# Phase S: the motion stop, with good communications. A hand carries a
# FLOATING joint after the release marker (dxl_emu --ramp, each on a fresh
# emulator: the ramp runs once). The ramp starts 5.5 s of emulator time
# after torque-on in current mode; emulator time runs no faster than the
# wall clock, and the ENTER comes 4 s after the launch (the marker about
# 3.5 s into the run), so the joint moves only after the release posture
# was taken. Long windows: the stop, not the window, must end each run.
# stop_run NAME LINK [x7_pd options]: one run; RUN and RC are its result.
stop_run() {
  local name="$1" link="$2"
  shift 2
  set +e
  RUN=$( (sleep 4; echo) | "$PD" --config "$CONFIG" --port "$link" \
    "${LOOP[@]}" "$@" --log "$OUT/$name.csv" --evaluation-time 25 35 2>&1)
  RC=$?
  set -e
  echo "$RUN"
  [ "$RC" -eq 1 ] || { echo "$name: expected exit 1 (the motion stop), got $RC"; exit 1; }
  echo "$RUN" | grep -q "^  The PD and the gravity support are off: torque is off on every servo and the arm is limp.$" || {
    echo "$name: missing the closing block's shutdown line"; exit 1;
  }
  echo "$RUN" | grep -q "^  The log $OUT/$name.csv is kept; its last row is the sample that tripped the stop, and its last line the motion_stop_summary.$" || {
    echo "$name: missing the closing block's log line"; exit 1;
  }
  echo "$RUN" | grep -q "^An unsuccessful run (NOT a completed demonstration).$" || {
    echo "$name: missing the closing block's verdict"; exit 1;
  }
  echo "$RUN" | grep -q "^RUN OVER: the verified shutdown completed; torque is off and the arm is limp$" || {
    echo "$name: missing the verified shutdown"; exit 1;
  }
  if echo "$RUN" | grep -q "window complete\|^run ended by the operator\|INCOMPLETE"; then
    echo "$name: the run ended otherwise than by the motion stop"; exit 1
  fi
  # The line in the tripping cycle: once on the reply loop (the
  # non-blocking console), never on the grid loop (whose stdio write could
  # wait and hold back the stop); the closing block once on both.
  [ "$(echo "$RUN" | grep -c "^MOTION STOP (t=")" -eq "$STOP_LINES" ] || {
    echo "$name: not $STOP_LINES MOTION STOP line(s) in the tripping cycle"
    exit 1;
  }
  [ "$(echo "$RUN" | grep -c "^MOTION STOP ended this run at t=")" -eq 1 ] || {
    echo "$name: not exactly one closing MOTION STOP line"; exit 1;
  }
  no_let_go "$RUN"
  python3 "$CHECK" --pd "$OUT/$name.csv" >"$OUT/$name.check"
  cat "$OUT/$name.check"
  grep -q ", ended by the motion stop [0-9.]* s later" "$OUT/$name.check"
  if [ "$MODE" = reply ]; then
    # The loop's timing section passed with the stop as the run's end.
    grep -q ", reply-paced loop verified ([0-9]* cycles, end observer_veto, arm stop none, " \
      "$OUT/$name.check"
  fi
}
# S1: joint 4 (id 6) carried 40 degrees over 2 s: the displacement trips at
# 30 degrees, at 0.35 rad/s (far below the speed limit).
start_emu "$LINK3" "$OUT/emu3.log" --ramp 6:5.5:0.6981317008:2.0
grep -q "^ramp on id 6: +0.6981 rad over 2.000 s, 5.500 s after torque-on in current mode" \
  "$OUT/emu3.log"
stop_run pd_stop_disp "$LINK3" "${STOP_DISP_PD[@]}"
if [ "$MODE" = reply ]; then
  echo "$RUN" | grep -q "^MOTION STOP (t=[0-9.]* s): joint 4 moved 30\.[0-9] degrees from where it was at the release marker (limit 30); the run ends and the arm goes limp.$" || {
    echo "missing the displacement stop's line"; exit 1;
  }
fi
echo "$RUN" | grep -q "^MOTION STOP ended this run at t=[0-9.]* s, [0-9.]* s after the release marker: joint 4 moved 30\.[0-9] degrees from where it was at the release posture (limit 30 degrees).$" || {
  echo "missing the displacement stop's closing line"; exit 1;
}
grep -q "; MOTION STOP ended the run (a valid log of an unsuccessful run): joint 4 displacement 0.52[0-9]* rad over the limit 0.523599 at t=" \
  "$OUT/pd_stop_disp.check"
stop_summary_of "$OUT/pd_stop_disp.csv" | grep -q "^# motion_stop_summary: stopped=1 kind=displacement joint=4 value=0.52[0-9]* limit=0.523599 t=[0-9.]* armed=1 $STOP_MAX"
# S2: joint 2 (id 4) moved 0.4 rad in 0.1 s: 4 rad/s, inside 30 degrees.
start_emu "$LINK4" "$OUT/emu4.log" --ramp 4:5.5:0.4:0.1
grep -q "^ramp on id 4: +0.4000 rad over 0.100 s, 5.500 s after torque-on in current mode" \
  "$OUT/emu4.log"
stop_run pd_stop_speed "$LINK4" "${STOP_SPEED_PD[@]}"
if [ "$MODE" = reply ]; then
  echo "$RUN" | grep -q "^MOTION STOP (t=[0-9.]* s): joint 2 moved at [0-9.]* rad/s over 50 ms (limit 2.0 rad/s); the run ends and the arm goes limp.$" || {
    echo "missing the speed stop's line"; exit 1;
  }
fi
echo "$RUN" | grep -q "^MOTION STOP ended this run at t=[0-9.]* s, [0-9.]* s after the release marker: joint 2 moved at [0-9.]* rad/s over at least 50 ms (limit 2.0 rad/s).$" || {
  echo "missing the speed stop's closing line"; exit 1;
}
grep -q "; MOTION STOP ended the run (a valid log of an unsuccessful run): joint 2 speed [0-9.]* rad/s over the limit 2 at t=" \
  "$OUT/pd_stop_speed.check"
stop_summary_of "$OUT/pd_stop_speed.csv" | grep -q "^# motion_stop_summary: stopped=1 kind=speed joint=2 value=[0-9.]* limit=2.000000 t=[0-9.]* armed=1 $STOP_MAX"
echo "the motion stop ends the run on a floating joint's displacement and speed"
GOOD="$GOOD pd_stop_disp pd_stop_speed"

# Phase L: a soft limit crossed between the startup posture check and the
# release marker (gate-2 review). As in phase A the wrist is carried 30
# degrees (to 0.523 rad) while the arm is supported, but its upper limit is
# 0.350 rad (2048 + 228 pulses): the start (0 rad) passes the posture
# check, the anchor is outside the limit. The inward direction has room at
# its far end (0.523 - 0.4 rad), yet the motion would return to the anchor,
# outside the limit: it is refused and the wrist holds.
start_emu "$LINK5" "$OUT/emu5.log" --ramp 8:0.3:0.5235987756:0.8
"$INSPECT" --port "$LINK5" write 8 max_position_limit 2276 >/dev/null
set +e
RUN=$( (sleep 5; echo) | "$PD" --config "$CONFIG" --port "$LINK5" \
  "${LOOP[@]}" --level 1 --move --log "$OUT/pd_crossed.csv" \
  --evaluation-time 5 15 2>&1)
RC=$?
set -e
echo "$RUN"
[ "$RC" -eq 0 ] || { echo "crossed-limit run failed (exit $RC)"; exit 1; }
echo "$RUN" | grep -q "^wrist motion refused (t=[0-9.]* s): at the release posture joint 6 is at 0.52[0-9] rad, outside its limits \[-3.14[0-9], 0.350\]; the wrist is held there, with no motion$" || {
  echo "missing the refusal line for an anchor outside the limits"; exit 1;
}
if echo "$RUN" | grep -q "^wrist motion starts"; then
  echo "a motion started from an anchor outside the soft limits"; exit 1
fi
echo "$RUN" | grep -q "^wrist PD level 1: .*; reference motion REFUSED " || {
  echo "missing the PD summary"; exit 1;
}
no_let_go "$RUN"
python3 "$CHECK" --pd "$OUT/pd_crossed.csv" >"$OUT/pd_crossed.check"
cat "$OUT/pd_crossed.check"
grep -q '(anchor at release, engaged at t=[0-9.]* s; move refused;' \
  "$OUT/pd_crossed.check"
pd_summary_of "$OUT/pd_crossed.csv" | grep -q "^# pd_summary: clamped_updates=0 move_started=0 move_t0=-1 engaged=1 engage_t=[0-9.]* move_amplitude=0 move_refused=1 $SUMMARY_TAIL"
# From the log: the wrist was inside the limit on row 0 and outside it at
# the engagement, and the reference never left the anchor.
python3 - "$OUT/pd_crossed.csv" <<'EOF'
import csv
import sys
lines = open(sys.argv[1]).read().splitlines()
rows = list(csv.DictReader(ln for ln in lines if not ln.startswith("#")))
k_marker = next(k for k, r in enumerate(rows) if r["released"] == "1")
e = k_marker + 1
limit = 228 * 2 * 3.141592653589793 / 4096
q0, anchor = float(rows[0]["q6"]), float(rows[e]["q6"])
assert q0 < limit - 0.05, f"row 0: q6 {q0} not inside the limit {limit:.4f}"
assert anchor > limit, f"the anchor {anchor} is not outside {limit:.4f}"
moved = [r["t"] for r in rows[e:] if r["pd_q_ref"] != rows[e]["q6"]]
assert not moved, f"the reference left the anchor at t={moved[:3]}"
print(f"crossed-limit run: q6 {q0:.3f} rad on row 0, anchor {anchor:.6f} "
      f"rad outside the upper limit {limit:.4f}; the reference stayed at "
      f"the anchor on all {len(rows) - e} rows from the engagement")
EOF
echo "the motion is refused when the anchor is outside the soft limits"
GOOD="$GOOD pd_crossed"

# Phase B: the motion stop with a console nobody reads (gate-2 review).
# stalled_reader.py reads the console up to the marker's acknowledgement,
# then stops reading and fills the pipe, so that from then on a blocking
# console write waits and a non-blocking one is refused. The same
# displacement as S1 trips the stop about 3.5 s later. The log's closing
# motion_stop_summary is written only after the verified shutdown has
# returned: it must appear while the reader is still stalled. Only then is
# the console read again, and the run's closing block follows.
start_emu "$LINK6" "$OUT/emu6.log" --ramp 6:5.5:0.6981317008:2.0
set +e
RUN=$(python3 "$STALLED" --enter-after 4 \
  --stall-at '^release marker recorded \(t=' \
  --wait-file "$OUT/pd_stalled.csv" \
  --wait-line '^# motion_stop_summary: stopped=1 kind=displacement joint=4 ' \
  --timeout 15 -- "$PD" --config "$CONFIG" --port "$LINK6" "${LOOP[@]}" \
  --level 1 --log "$OUT/pd_stalled.csv" --evaluation-time 25 35 2>&1)
RC=$?
set -e
echo "$RUN"
echo "$RUN" | grep -q "^stalled reader: PASS: " || {
  echo "the verified shutdown did not complete while the console was stalled"
  exit 1;
}
[ "$RC" -eq 1 ] || { echo "stalled-console run: expected exit 1, got $RC"; exit 1; }
if echo "$RUN" | grep -q "DEADMAN\|SHUTDOWN FAULT\|INCOMPLETE"; then
  echo "stalled-console run: the run did not end by the verified shutdown"
  exit 1
fi
echo "$RUN" | grep -q "^RUN OVER: the verified shutdown completed; torque is off and the arm is limp$" || {
  echo "stalled-console run: missing the verified shutdown"; exit 1;
}
echo "$RUN" | grep -q "^MOTION STOP ended this run at t=[0-9.]* s, [0-9.]* s after the release marker: joint 4 moved 30\.[0-9] degrees from where it was at the release posture (limit 30 degrees).$" || {
  echo "stalled-console run: missing the closing block"; exit 1;
}
# No line of the tripping cycle reached the console on either loop: the
# grid loop writes none, the reply loop's was refused and counted.
if echo "$RUN" | grep -q "^MOTION STOP (t="; then
  echo "stalled-console run: a line was written into a full console"; exit 1
fi
python3 "$CHECK" --pd "$OUT/pd_stalled.csv" >"$OUT/pd_stalled.check"
cat "$OUT/pd_stalled.check"
grep -q ", ended by the motion stop [0-9.]* s later" "$OUT/pd_stalled.check"
if [ "$MODE" = reply ]; then
  grep -q "^# reply_paced: .* console_lines_dropped=1$" "$OUT/pd_stalled.csv" || {
    echo "stalled-console run: the refused line was not counted"; exit 1;
  }
fi
echo "the motion stop ends the run by the verified shutdown with the console stalled"
GOOD="$GOOD pd_stalled"

if [ "$MODE" = reply ]; then
  # Phase C: the elbow's candidate A (--level A: Kp 8, Kd 0.25, its own
  # 1.0 Nm cap; elbow_pd::kCandidateA), on the reply-paced loop (the elbow's
  # only loop), each run on a fresh emulator.
  A_HEADER='^# pd: joint=3 level=A kp=8 kd=0.25 cap_nm=1 vel_tau_s=0.003 vel_hyst_rad=0 vel_res_tau_s=0 ramp_s=0.5 motion=hold amplitude_rad=0 peak_speed_rad_s=0.3 move_delay_s=2 anchor=release$'
  A_SUMMARY='^elbow PD candidate A: the 1.00 Nm cap acted in [0-9]* updates; hold (no reference motion)$'
  # (place_servo, which places a servo before a run, is with the helpers
  # at the top: phase J uses it too.)
  # a_rows LOG REGISTER P3 P5 GSIGN: (b), (c) and (d) from the rows of a
  # candidate A hold whose shoulder tilt (id 3) was placed at P3 pulses and
  # elbow (id 5) at P5, every other joint at 0, so that the elbow's gravity
  # term has the sign GSIGN (+1 or -1) and a magnitude of at least 1 Nm;
  # REGISTER is the elbow servo's Current Limit register.
  a_rows() {
    python3 - "$1" "$CONFIG" "$2" "$3" "$4" "$5" <<'EOF'
import csv
import math
import sys
import tomllib

log, config, register = sys.argv[1], sys.argv[2], int(sys.argv[3])
p3, p5, gsign = int(sys.argv[4]), int(sys.argv[5]), int(sys.argv[6])
lines = open(log).read().splitlines()
rows = list(csv.DictReader(ln for ln in lines if not ln.startswith("#")))
# The PD's summary, the last line but the motion stop's.
summary = dict(tok.split("=") for tok in lines[-2].split(":", 1)[1].split())
scales = next(ln for ln in lines if ln.startswith("# command_torque_scale:"))
scale = float(scales.split(":", 1)[1].split()[3])
KP, KD, CAP, RAMP_S = 8.0, 0.25, 1.0, 0.5  # elbow_pd::kCandidateA, its cap
LAW_TOL = 3e-4  # check_float_log.py's PD_LAW_TOL
# The wire's conversion (check_float_log.py's KT_NOMINAL[3], CURRENT_LSB_A
# and CNT_TOL; dxl::torqueConstant and kCurrentUnitAmps): goal counts =
# scale * tau_request / (kt * LSB), rounded to a count.
KT, LSB, CNT_TOL = 1.783, 0.00269, 0.52
REPLY_TORQUE_TOL = 2e-4  # check_float_log.py's: two %.4f roundings
# The elbow's current limit as CraneX7::limitCurrents applies it: the
# smaller of effort_limit / kt and the servo's Current Limit register, less
# current_limit_margin.
joint = next(j for j in tomllib.load(open(config, "rb"))["joint"]
             if j["id"] == 5)
assert joint["model"] == "XM430-W350", joint["model"]
imax = min(joint["effort_limit"] / KT, register * LSB) \
    - joint["current_limit_margin"]
limit_cnt = imax / LSB
# The elbow's position limits (models/crane_x7/crane_x7.ztk: -161 to 0.001
# degrees): its travel on the emulator stays inside them.
Q3_MIN, Q3_MAX = math.radians(-161.0), math.radians(0.001)


def pulses_to_rad(p):
    """dxl::pulseToRad: 4096 counts per turn, 0 rad at 2048."""
    return (p - 2048) * 2.0 * math.pi / 4096.0


# The placed posture: the shoulder tilt (q1) and the elbow (q3) as placed,
# every other arm joint at 0.
placed = {1: pulses_to_rad(p3), 3: pulses_to_rad(p5)}
for j in range(7):
    assert abs(float(rows[0][f"q{j}"]) - placed.get(j, 0.0)) <= 1e-6, (
        f"row 0: q{j} {rows[0][f'q{j}']}, placed {placed.get(j, 0.0):.6f}")
outside = [r["t"] for r in rows if not Q3_MIN <= float(r["q3"]) <= Q3_MAX]
assert not outside, f"the elbow outside its position limits at t={outside[:3]}"
k_marker = next(k for k, r in enumerate(rows) if r["released"] == "1")
e = k_marker + 1
t_e = float(summary["engage_t"])
assert abs(float(rows[e]["t"]) - t_e) <= 1e-4, (rows[e]["t"], t_e)
anchor = rows[e]["q3"]
# (b) Deferred engagement: through the engaging row no feedback, the
# reference the row's own q3, and the elbow floating on its gravity term
# alone (large at this posture) while the hand carries it.
early = [k for k in range(e + 1)
         if float(rows[k]["pd_tau"]) != 0.0 or rows[k]["pd_clamped"] != "0"
         or float(rows[k]["pd_dq_ref"]) != 0.0
         or rows[k]["pd_q_ref"] != rows[k]["q3"]]
assert not early, f"PD feedback or a reference before engaging: {early[:5]}"
weak = [k for k in range(e + 1)
        if gsign * float(rows[k]["tau_request3"]) < 1.0]
assert not weak, (
    f"the elbow's gravity term not {gsign:+d} Nm or beyond at rows {weak[:5]}")
carried = float(anchor) - float(rows[0]["q3"])
assert abs(carried) > 0.02, (
    f"the elbow moved only {carried} rad before engaging")
# The reference stays at the engaging row's q3 (a hold).
stale = [k for k in range(e, len(rows)) if rows[k]["pd_q_ref"] != anchor
         or float(rows[k]["pd_dq_ref"]) != 0.0]
assert not stale, f"the reference left the anchor at rows {stale[:5]}"


def law(r):
    """The unramped, uncapped law on a row: Kp x error + Kd x velocity."""
    return KP * (float(anchor) - float(r["q3"])) + KD * (0.0 - float(r["pd_v"]))


# The gain ramp: over 0.5 s from the engaging sample the feedback is the
# law scaled by the elapsed fraction.
scaled = 0
probe = {}
for r in rows[e + 1:]:
    s = float(r["t"]) - t_e
    if s >= RAMP_S:
        break
    want = max(-CAP, min(CAP, s / RAMP_S * law(r)))
    assert abs(float(r["pd_tau"]) - want) <= LAW_TOL, (
        f"t={r['t']}: pd_tau {r['pd_tau']} is not the ramped law's "
        f"{want:.4f}")
    if abs(law(r)) >= 0.05 and abs(float(r["pd_tau"])) <= abs(law(r)) - 0.01:
        scaled += 1
    for mark in (0.1, 0.25, 0.4):
        if mark not in probe and s >= mark:
            probe[mark] = (s, float(r["pd_tau"]), law(r))
assert scaled >= 100, f"only {scaled} visibly scaled rows in the ramp"
# (c) After the ramp: the cap where the law passes it (exactly +-1.0000,
# pd_clamped set), the law itself where it does not.
sat = {1: [], -1: []}
for k in range(e + 1, len(rows)):
    r = rows[k]
    if float(r["t"]) - t_e < RAMP_S:
        continue
    full = law(r)
    if abs(full) > CAP + LAW_TOL:
        sign = 1 if full > 0 else -1
        assert r["pd_tau"] == ("1.0000" if sign > 0 else "-1.0000") \
            and r["pd_clamped"] == "1", (
            f"t={r['t']}: law {full:.4f}, pd_tau {r['pd_tau']} pd_clamped "
            f"{r['pd_clamped']}")
        sat[sign].append(k)
    elif abs(full) < CAP - LAW_TOL:
        assert abs(float(r["pd_tau"]) - full) <= LAW_TOL \
            and r["pd_clamped"] == "0", (
            f"t={r['t']}: pd_tau {r['pd_tau']} is not the law's {full:.4f}")
for sign in (1, -1):
    assert len(sat[sign]) >= 500, (
        f"only {len(sat[sign])} rows at {sign:+d}.0 Nm")
error = {s: max(abs(float(anchor) - float(rows[k]["q3"])) for k in sat[s])
         for s in (1, -1)}
assert min(error.values()) > CAP / KP, error
# (d) The gravity term (tau_request3 - pd_tau) on the saturated rows, and
# the limiter: never on the elbow, and each applied goal current the wire's
# conversion of the saturated total it applies.
gravity = [float(rows[k]["tau_request3"]) - float(rows[k]["pd_tau"])
           for s in (1, -1) for k in sat[s]]
assert min(gsign * g for g in gravity) >= 1.0, (
    f"a gravity term of {min(gravity, key=abs)} Nm on a saturated row, not "
    f"{gsign:+d} Nm or beyond")
flagged = [k for k, r in enumerate(rows)
           if r["clamped3"] != "0" or r["gated3"] != "0"]
assert not flagged, f"the limiter flagged the elbow at rows {flagged[:5]}"
assert summary["limiter_clamped_rows"] == "0" \
    and summary["limiter_gated_rows"] == "0", summary
by_seq = {r["submitted_seq"]: r for r in rows}
applied = {1: 0, -1: 0}
largest = 0
total = {1: [], -1: []}
for r in rows:
    src = by_seq.get(r["applied_seq"]) if r["applied_valid"] == "1" else None
    if src is None or src["pd_clamped"] != "1":
        continue
    sign = 1 if float(src["pd_tau"]) > 0 else -1
    request = float(src["tau_request3"])
    assert abs(float(r["tau_applied3"]) - scale * request) \
        <= REPLY_TORQUE_TOL, (r["t"], r["tau_applied3"], request)
    want = scale * request / (KT * LSB)
    assert abs(int(r["goal_cnt3"]) - want) <= CNT_TOL, (
        f"t={r['t']}: goal_cnt3 {r['goal_cnt3']}, the conversion of "
        f"{request} Nm is {want:.2f}")
    applied[sign] += 1
    total[sign].append(request)
    largest = max(largest, abs(int(r["goal_cnt3"])))
assert min(applied.values()) >= 500, applied
assert largest < limit_cnt, (largest, limit_cnt)
ramp_text = "; ".join(f"{s:.3f} s: pd_tau {tau:+.4f} of the law's {full:+.4f}"
                      for s, tau, full in probe.values())
q3s = [float(r["q3"]) for r in rows]
print(f"candidate A, placed posture q1 = {placed[1]:.6f}, q3 = "
      f"{placed[3]:.6f} rad (others 0): the elbow's gravity term "
      f"{min(gravity):.4f}..{max(gravity):.4f} Nm on the saturated rows; "
      f"q3 within {min(q3s):.4f}..{max(q3s):.4f} rad; carried {carried:+.4f} "
      f"rad before the engagement (t={rows[e]['t']}), anchor {anchor}; gain "
      f"ramp ({scaled} visibly scaled rows): {ramp_text}")
print(f"candidate A, cap: pd_tau +1.0000 on {len(sat[1])} rows (error up to "
      f"{error[1]:.4f} rad), -1.0000 on {len(sat[-1])} rows (error up to "
      f"{error[-1]:.4f} rad), all with pd_clamped; total request "
      f"{min(total[1]):.4f}..{max(total[1]):.4f} Nm (g + 1) and "
      f"{min(total[-1]):.4f}..{max(total[-1]):.4f} Nm (g - 1)")
print(f"candidate A, limiter: clamped3 and gated3 0 on all {len(rows)} rows; "
      f"{applied[1]} + {applied[-1]} applied saturated goals equal the "
      f"conversion (scale {scale}); largest |goal_cnt3| {largest} counts "
      f"({largest * LSB:.4f} A), under the limit {limit_cnt:.1f} counts "
      f"(min({joint['effort_limit']} Nm / {KT} Nm/A, {register} x {LSB} A) "
      f"- {joint['current_limit_margin']} A = {imax:.4f} A)")
EOF
  }

  # C1: a hold at A ended by the operator, the elbow placed at -pi/2 (1024
  # pulses: the forearm horizontal), carried +0.5 rad over 5 s from 1.5 s
  # after torque-on (through the marker and the gain ramp: the anchor is
  # about 0.18 rad along it), then -0.65 rad over 2 s from 7.5 s. The second
  # ENTER comes 10 s after the first, well after the last ramp.
  start_emu "$LINK7" "$OUT/emu7.log" --ramp 5:1.5:0.5:5.0 \
    --ramp 5:7.5:-0.65:2.0
  grep -q "^ramp on id 5: +0.5000 rad over 5.000 s, 1.500 s after torque-on in current mode" \
    "$OUT/emu7.log"
  grep -q "^ramp on id 5: -0.6500 rad over 2.000 s, 7.500 s after torque-on in current mode" \
    "$OUT/emu7.log"
  place_servo "$LINK7" 5 1024
  # The elbow servo's Current Limit register, which CraneX7 reads at
  # activation (the emulator's XM430-W350 default).
  CURRENT_LIMIT5=$("$INSPECT" --port "$LINK7" read 5 current_limit)
  set +e
  RUN=$( (sleep 4; echo; sleep 10; echo) | "$PD" --config "$CONFIG" \
    --port "$LINK7" "${LOOP[@]}" --joint elbow --level A \
    --log "$OUT/elbow_a.csv" --evaluation-time 25 35 2>&1)
  RC=$?
  set -e
  echo "$RUN"
  [ "$RC" -eq 0 ] || { echo "candidate A hold run failed (exit $RC)"; exit 1; }
  # (a) the selection, by name, with its gains and cap, and A's two
  # sentences; the motion stop's sentence as on the ladder.
  echo "$RUN" | grep -q "^elbow PD DEMONSTRATION on the reply-paced loop, candidate A (outer deadline 35 s).$" || {
    echo "missing candidate A's headline"; exit 1;
  }
  echo "$RUN" | grep -q "^From your first ENTER on, the elbow (joint 3, servo ID 5) is held where it is at that moment by a PD controller (candidate A: Kp 8.00 Nm/rad, Kd 0.25 Nm s/rad, its torque capped at 1.00 Nm); until then, and on every other joint throughout, the arm floats.$" || {
    echo "missing candidate A's PD instructions"; exit 1;
  }
  echo "$RUN" | grep -q "^Unlike the gain levels, candidate A's feedback can reach 1.00 Nm and returns the forearm quickly once it moves (up to about 2 rad/s in simulation).$" || {
    echo "missing candidate A's first sentence"; exit 1;
  }
  echo "$RUN" | grep -q "^A return that fast can trip the motion stop (2 rad/s averaged over 50 ms, 30 degrees), which ends the run with the whole arm limp.$" || {
    echo "missing candidate A's second sentence"; exit 1;
  }
  echo "$RUN" | grep -q "$STOP_SENTENCE" || {
    echo "missing the motion stop's sentence in candidate A's instructions"
    exit 1;
  }
  if echo "$RUN" | grep -q "PD level\|, level [0-9]\|(level [0-9]"; then
    echo "candidate A's run named a ladder level"; exit 1
  fi
  echo "$RUN" | grep -q "$A_SUMMARY" || {
    echo "missing candidate A's PD summary"; exit 1;
  }
  echo "$RUN" | grep -q "^  limiter on joint 3 (not the PD cap): command clamped on 0 rows, soft-limit gate on 0 rows$" || {
    echo "candidate A: the limiter acted on the elbow"; exit 1;
  }
  # (e) the normal end: the operator's second ENTER, the verified shutdown.
  echo "$RUN" | grep -q "^run ended by the operator at t=.*NOT acceptance evidence" || {
    echo "missing the operator-end message"; exit 1;
  }
  echo "$RUN" | grep -q "^RUN OVER: the verified shutdown completed; torque is off and the arm is limp$" || {
    echo "candidate A: missing the verified shutdown"; exit 1;
  }
  if echo "$RUN" | grep -q "MOTION STOP\|DEADMAN\|SHUTDOWN FAULT\|INCOMPLETE"; then
    echo "candidate A's hold run did not end cleanly"; exit 1
  fi
  # a hold keeps its end: the arm taken hold of, then the second ENTER
  # (only a step run is ended with the arm untouched)
  echo "$RUN" | grep -q "^To end the run, take hold of the arm again and then press ENTER a second time: the arm goes limp in your hands (an ENTER within 1 s of another is ignored).$" || {
    echo "candidate A's hold: missing the hold's end-of-run sentence"; exit 1;
  }
  echo "$RUN" | grep -q "^release marker recorded (t=[0-9.]* s): to end the run, hold the arm and press ENTER again; without it the run ends at t=[0-9.]* s and the arm goes limp$" || {
    echo "candidate A's hold: missing the hold's marker line"; exit 1;
  }
  if echo "$RUN" | grep -q "WITHOUT touching\|do NOT take hold"; then
    echo "candidate A's hold: the step run's end-of-run words"; exit 1
  fi
  no_let_go "$RUN"
  python3 "$CHECK" --pd "$OUT/elbow_a.csv" >"$OUT/elbow_a.check"
  cat "$OUT/elbow_a.check"
  grep -q '^elbow-PD log ok: .*, ended by the operator [0-9.]* s later, .*, elbow PD candidate A verified (anchor at release, engaged at t=[0-9.]* s; hold; velocity estimate default; max |pd_tau| 1.0000 Nm, cap 1 Nm acted on [0-9]* rows; limiter on joint 3: 0 clamped rows, 0 gated rows; motion stop armed, not tripped' \
    "$OUT/elbow_a.check"
  grep -q '^# run_mode: elbow-pd$' "$OUT/elbow_a.csv"
  grep -q "$A_HEADER" "$OUT/elbow_a.csv"
  grep -q '^# reply_paced: .* operator_end=1 ' "$OUT/elbow_a.csv"
  pd_summary_of "$OUT/elbow_a.csv" | grep -q "^# pd_summary: clamped_updates=[0-9]* move_started=0 move_t0=-1 engaged=1 engage_t=[0-9.]* move_amplitude=0 move_refused=0 limiter_clamped_rows=0 limiter_gated_rows=0$"
  stop_summary_of "$OUT/elbow_a.csv" | grep -q "^# motion_stop_summary: $STOP_NONE armed=1 $STOP_MAX"
  refused_by_float_modes "$OUT/elbow_a.csv" elbow
  # (b), (c) and (d) from the rows.
  a_rows "$OUT/elbow_a.csv" "$CURRENT_LIMIT5" 2048 1024 1
  echo "candidate A: selected by name, engaged at the release, ramped in, capped at 1.0 Nm both ways, unclamped by the limiter on a gravity term over 1 Nm"

  # C1b: candidate A's hold with --velocity-hysteresis (offered with
  # candidate A on every joint; the six joints without the elbow's ladder
  # run it in joints mode, J1b), the elbow never moved: the instructions
  # and the headline say so, the "# pd:" line declares the tuning table's
  # two values, and the checker reads the estimate as the hysteresis one.
  start_emu "$OUT/tty_a_hyst" "$OUT/emu_a_hyst.log"
  place_servo "$OUT/tty_a_hyst" 5 1024
  set +e
  RUN=$( (sleep 4; echo; sleep 3; echo) | "$PD" --config "$CONFIG" \
    --port "$OUT/tty_a_hyst" "${LOOP[@]}" --joint elbow --level A \
    --velocity-hysteresis --log "$OUT/elbow_a_hyst.csv" \
    --evaluation-time 25 35 2>&1)
  RC=$?
  set -e
  echo "$RUN"
  [ "$RC" -eq 0 ] || {
    echo "candidate A's hold with the hysteresis failed (exit $RC)"; exit 1;
  }
  echo "$RUN" | grep -q "^From your first ENTER on, the elbow (joint 3, servo ID 5) is held where it is at that moment by a PD controller (candidate A: Kp 8.00 Nm/rad, Kd 0.25 Nm s/rad, its torque capped at 1.00 Nm, velocity hysteresis on); until then, and on every other joint throughout, the arm floats.$" || {
    echo "candidate A with the hysteresis: missing the PD instructions"; exit 1;
  }
  echo "$RUN" | grep -q "^elbow PD candidate A (velocity hysteresis on): the 1.00 Nm cap acted in [0-9]* updates; hold (no reference motion)$" || {
    echo "candidate A with the hysteresis: missing the PD summary"; exit 1;
  }
  echo "$RUN" | grep -q "^RUN OVER: the verified shutdown completed; torque is off and the arm is limp$" || {
    echo "candidate A with the hysteresis: missing the verified shutdown"; exit 1;
  }
  if echo "$RUN" | grep -q "MOTION STOP\|DEADMAN\|SHUTDOWN FAULT\|INCOMPLETE"; then
    echo "candidate A's hold with the hysteresis did not end cleanly"; exit 1
  fi
  no_let_go "$RUN"
  grep -q '^# pd: joint=3 level=A kp=8 kd=0.25 cap_nm=1 vel_tau_s=0.003 vel_hyst_rad=0.00154932[0-9]* vel_res_tau_s=0.03 ramp_s=0.5 motion=hold amplitude_rad=0 peak_speed_rad_s=0.3 move_delay_s=2 anchor=release$' \
    "$OUT/elbow_a_hyst.csv" || {
    echo "candidate A with the hysteresis: not its \"# pd:\" line"; exit 1;
  }
  python3 "$CHECK" --pd "$OUT/elbow_a_hyst.csv" >"$OUT/elbow_a_hyst.check"
  cat "$OUT/elbow_a_hyst.check"
  grep -q '^elbow-PD log ok: .*, elbow PD candidate A verified (anchor at release, engaged at t=[0-9.]* s; hold; velocity estimate with hysteresis; ' \
    "$OUT/elbow_a_hyst.check"
  refused_by_float_modes "$OUT/elbow_a_hyst.csv" elbow
  echo "candidate A: the hold with the velocity hysteresis says so and validates"

  # C1c: candidate A's step with --velocity-hysteresis --rest-on-grid, the
  # elbow never moved (the emulated servo holds its position in current
  # mode): the instructions and the headline name both options, the
  # "# pd:" line carries ref_grid_rad, the stepped reference is the anchor
  # plus 114 counts (10 degrees are 113.78), and the checker says so. The
  # console's summary also has the bounded read's own counters, whose
  # timeouts account for the run's read failures.
  start_emu "$OUT/tty_a_grid" "$OUT/emu_a_grid.log"
  place_servo "$OUT/tty_a_grid" 5 1024
  set +e
  RUN=$( (sleep 4; echo; sleep 11; echo) | "$PD" --config "$CONFIG" \
    --port "$OUT/tty_a_grid" "${LOOP[@]}" --joint elbow --level A \
    --velocity-hysteresis --rest-on-grid --step positive \
    --log "$OUT/elbow_a_grid.csv" --evaluation-time 25 35 2>&1)
  RC=$?
  set -e
  echo "$RUN"
  [ "$RC" -eq 0 ] || { echo "candidate A's step on the grid failed (exit $RC)"; exit 1; }
  echo "$RUN" | grep -q "^From your first ENTER on, the elbow (joint 3, servo ID 5) is held where it is at that moment by a PD controller (candidate A: Kp 8.00 Nm/rad, Kd 0.25 Nm s/rad, its torque capped at 1.00 Nm, velocity hysteresis on, references at rest on the encoder grid); until then, and on every other joint throughout, the arm floats.$" || {
    echo "candidate A on the grid: the instructions do not name both options"; exit 1;
  }
  echo "$RUN" | grep -q "^elbow PD candidate A (velocity hysteresis on, references at rest on the encoder grid): the 1.00 Nm cap acted in [0-9]* updates; reference step of 10 degrees in the positive direction, in effect from t=[0-9.]* s$" || {
    echo "candidate A on the grid: the headline does not name both options"; exit 1;
  }
  bounded_read_said "$RUN" "candidate A on the grid"
  echo "$RUN" | grep -q "^RUN OVER: the verified shutdown completed; torque is off and the arm is limp$" || {
    echo "candidate A on the grid: missing the verified shutdown"; exit 1;
  }
  if echo "$RUN" | grep -q "MOTION STOP\|DEADMAN\|SHUTDOWN FAULT\|INCOMPLETE\|step refused\|NOT taken"; then
    echo "candidate A's step on the grid did not end cleanly"; exit 1
  fi
  grep -q '^# pd: joint=3 level=A kp=8 kd=0.25 cap_nm=1 vel_tau_s=0.003 vel_hyst_rad=0.00154932[0-9]* vel_res_tau_s=0.03 ramp_s=0.5 motion=step amplitude_rad=0.174532925 peak_speed_rad_s=0.3 move_delay_s=8 anchor=release ref_grid_rad=0.00153398079$' \
    "$OUT/elbow_a_grid.csv" || {
    echo "candidate A on the grid: not its \"# pd:\" line"; exit 1;
  }
  python3 - "$OUT/elbow_a_grid.csv" <<'GRIDEOF'
import csv, math, sys
grid = 2.0 * math.pi / 4096.0
with open(sys.argv[1]) as f:
    rows = list(csv.DictReader(ln for ln in f if not ln.startswith("#")))
refs = [float(r["pd_q_ref"]) for r in rows if r["released"] == "1"]
anchor, last = refs[0], refs[-1]
values = sorted(set(round(x, 6) for x in refs))
assert len(values) == 2, f"references in the released rows: {values}"
counts = (last - anchor) / grid
assert abs(counts - 114.0) <= 2e-3, f"the step is {counts:.4f} counts, not 114"
assert abs((last - anchor) - 0.174532925) <= 0.5 * grid, "more than half a count from 10 degrees"
print(f"the stepped reference is the anchor + {counts:.3f} counts ({last - anchor:.9f} rad; 10 degrees are {0.174532925 / grid:.3f} counts)")
GRIDEOF
  python3 "$CHECK" --pd "$OUT/elbow_a_grid.csv" >"$OUT/elbow_a_grid.check"
  cat "$OUT/elbow_a_grid.check"
  grep -q '^elbow-PD log ok: .*, elbow PD candidate A verified (anchor at release, engaged at t=[0-9.]* s; step of +0.174533 rad at t=[0-9.]* s, in force from the row at t=[0-9.]* s; velocity estimate with hysteresis; references at rest on the encoder grid; ' \
    "$OUT/elbow_a_grid.check"
  refused_by_float_modes "$OUT/elbow_a_grid.csv" elbow
  echo "candidate A: the step on the encoder grid says so, lands 114 counts from the anchor and validates"

  # C1d: C1c's step with --gains kp=12,kd=0.3,cap=1.5 (x7_pd --gains: the
  # elbow runs with its own gains, candidate A's figures set for the run),
  # the elbow never moved: the console says plainly that the gains are its
  # own, gives them and names candidate A's they replace (and never quotes
  # candidate A's figures as the run's), the "# pd:" line carries them with
  # level=A and ends with gains=own after ref_grid_rad, the feedback is
  # capped at the run's 1.5 Nm, the checker names the run's own gains,
  # pd_phases.py reads the step and pd_step.py measures it with no figure
  # (NONE, exit 4: the figures are candidate A's).
  start_emu "$OUT/tty_a_gains" "$OUT/emu_a_gains.log"
  place_servo "$OUT/tty_a_gains" 5 1024
  set +e
  RUN=$( (sleep 4; echo; sleep 11; echo) | "$PD" --config "$CONFIG" \
    --port "$OUT/tty_a_gains" "${LOOP[@]}" --joint elbow --level A \
    --gains kp=12,kd=0.3,cap=1.5 --velocity-hysteresis --rest-on-grid \
    --step positive --log "$OUT/elbow_a_gains.csv" \
    --evaluation-time 25 35 2>&1)
  RC=$?
  set -e
  echo "$RUN"
  echo "$RUN" >"$OUT/elbow_a_gains.txt"
  [ "$RC" -eq 0 ] || { echo "the step with its own gains failed (exit $RC)"; exit 1; }
  for line in \
      "^elbow PD DEMONSTRATION on the reply-paced loop, with its own gains (outer deadline 35 s).$" \
      "^From your first ENTER on, the elbow (joint 3, servo ID 5) is held where it is at that moment by a PD controller with its OWN gains, not candidate A's (Kp 12 Nm/rad, Kd 0.3 Nm s/rad, its torque capped at 1.5 Nm, velocity hysteresis on, references at rest on the encoder grid); until then, and on every other joint throughout, the arm floats.$" \
      "^These gains were set for this run with --gains: Kp 12 Nm/rad, Kd 0.3 Nm s/rad, cap 1.5 Nm in place of candidate A's Kp 8 Nm/rad, Kd 0.25 Nm s/rad, cap 1 Nm.$" \
      "^With these gains the feedback can reach 1.50 Nm and may return the forearm quickly once it moves (how fast is not known with these gains).$" \
      "^A fast return can trip the motion stop (2 rad/s averaged over 50 ms, 30 degrees), which ends the run with the whole arm limp.$" \
      "fast (how fast is not known with these gains), or does not move at all if the joint's friction holds it: the PD then keeps pushing with 1.5 Nm until the run ends" \
      "^To end the run, do NOT take hold of the arm first. The elbow may still be pushing with up to 1.50 Nm (a step it could not follow, or a step not taken with the elbow off its place), and a touch can set the forearm moving.$" \
      "^elbow PD with its own gains (Kp 12 Nm/rad, Kd 0.3 Nm s/rad, cap 1.5 Nm in place of candidate A's Kp 8 Nm/rad, Kd 0.25 Nm s/rad, cap 1 Nm; velocity hysteresis on, references at rest on the encoder grid): the 1.50 Nm cap acted in [0-9]* updates; reference step of 10 degrees in the positive direction, in effect from t=[0-9.]* s$" \
      "^RUN OVER: the verified shutdown completed; torque is off and the arm is limp$"; do
    echo "$RUN" | grep -q -- "$line" || {
      echo "the step with its own gains: missing the console line $line"; exit 1;
    }
  done
  if echo "$RUN" | grep -q "(candidate A: Kp\|candidate A's feedback\|PD candidate A\|up to about 2 rad/s in simulation\|MOTION STOP\|DEADMAN\|SHUTDOWN FAULT\|INCOMPLETE\|step refused\|NOT taken"; then
    echo "the step with its own gains quoted candidate A's figures as its own, or did not end cleanly"; exit 1
  fi
  bounded_read_said "$RUN" "the step with its own gains"
  no_let_go "$RUN"
  grep -q '^# pd: joint=3 level=A kp=12 kd=0.3 cap_nm=1.5 vel_tau_s=0.003 vel_hyst_rad=0.00154932[0-9]* vel_res_tau_s=0.03 ramp_s=0.5 motion=step amplitude_rad=0.174532925 peak_speed_rad_s=0.3 move_delay_s=8 anchor=release ref_grid_rad=0.00153398079 gains=own$' \
    "$OUT/elbow_a_gains.csv" || {
    echo "the step with its own gains: not its \"# pd:\" line"; exit 1;
  }
  # the feedback while the elbow stays put: 12 x 114 counts, capped at 1.5
  python3 - "$OUT/elbow_a_gains.csv" <<'GAINSEOF'
import csv, sys
with open(sys.argv[1]) as f:
    rows = list(csv.DictReader(ln for ln in f if not ln.startswith("#")))
taus = [float(r["pd_tau"]) for r in rows if r["released"] == "1"]
assert max(taus) == 1.5, f"the largest pd_tau is {max(taus)}, not the run's cap 1.5"
assert all(abs(x) <= 1.5 for x in taus), "pd_tau beyond the run's cap"
print(f"its own gains: pd_tau up to {max(taus):.4f} Nm, the run's cap (candidate A's is 1 Nm)")
GAINSEOF
  python3 "$CHECK" --pd "$OUT/elbow_a_gains.csv" >"$OUT/elbow_a_gains.check"
  cat "$OUT/elbow_a_gains.check"
  grep -q '^elbow-PD log ok: .*, elbow PD with its own gains (kp=12 kd=0.3 cap_nm=1.5; candidate A: kp=8 kd=0.25 cap_nm=1) verified (anchor at release, engaged at t=[0-9.]* s; step of +0.174533 rad at t=[0-9.]* s, in force from the row at t=[0-9.]* s; velocity estimate with hysteresis; references at rest on the encoder grid; max |pd_tau| 1.5000 Nm, cap 1.5 Nm acted on [0-9]* rows; ' \
    "$OUT/elbow_a_gains.check" || {
    echo "the step with its own gains: not the checker's verdict"; exit 1;
  }
  if grep -q "candidate A verified" "$OUT/elbow_a_gains.check"; then
    echo "the checker called the run with its own gains candidate A's"; exit 1
  fi
  refused_by_float_modes "$OUT/elbow_a_gains.csv" elbow
  tool_status pd_phases elbow_a_gains 0 \
    ": PD on joint 3; peak / final displacement per phase \[deg\]$" "^  step  "
  tool_status pd_step elbow_a_gains 4 \
    ": reference-step response of a PD step run on joint 3 (elbow), level=A kp=12 kd=0.3 cap_nm=1.5 ramp_s=0.5 amplitude_rad=0.174533 move_delay_s=8 gains=own$" \
    "^verdict: NONE (no pass figures are set for a run with its own gains (x7_pd --gains, gains=own) on the elbow (joint 3): C1 to C4's figures were chosen for candidate A's gains on the elbow" \
    "^  C1 started: .* (no figure with its own gains)$" \
    "^  C4 overshoot: .* (no figure with its own gains)$"
  if grep -q "did not start\|PASS\|MISS\|INDETERMINATE" "$OUT/pd_step_elbow_a_gains.txt"; then
    cat "$OUT/pd_step_elbow_a_gains.txt"
    echo "pd_step.py scored the step with its own gains"; exit 1
  fi
  echo "x7_pd --gains: the elbow's step with its own gains says so, is capped at its own cap, validates as its own and is measured, not scored"

  # C2: the motion stop at A: the elbow itself moved 0.4 rad in 0.1 s after
  # the release (4 rad/s), as S2 moves joint 2; it stops the run on speed.
  start_emu "$LINK8" "$OUT/emu8.log" --ramp 5:5.5:0.4:0.1
  grep -q "^ramp on id 5: +0.4000 rad over 0.100 s, 5.500 s after torque-on in current mode" \
    "$OUT/emu8.log"
  stop_run elbow_a_stop "$LINK8" --joint elbow --level A
  echo "$RUN" | grep -q "^elbow PD DEMONSTRATION on the reply-paced loop, candidate A (outer deadline 35 s).$" || {
    echo "missing candidate A's headline"; exit 1;
  }
  echo "$RUN" | grep -q "^MOTION STOP (t=[0-9.]* s): joint 3 moved at [0-9.]* rad/s over 50 ms (limit 2.0 rad/s); the run ends and the arm goes limp.$" || {
    echo "missing the elbow's speed stop line"; exit 1;
  }
  echo "$RUN" | grep -q "^MOTION STOP ended this run at t=[0-9.]* s, [0-9.]* s after the release marker: joint 3 moved at [0-9.]* rad/s over at least 50 ms (limit 2.0 rad/s).$" || {
    echo "missing the elbow's speed stop closing line"; exit 1;
  }
  echo "$RUN" | grep -q "$A_SUMMARY" || {
    echo "missing candidate A's PD summary"; exit 1;
  }
  grep -q "$A_HEADER" "$OUT/elbow_a_stop.csv"
  grep -q ", elbow PD candidate A verified (anchor at release, engaged at t=[0-9.]* s; hold; " \
    "$OUT/elbow_a_stop.check"
  grep -q "; MOTION STOP ended the run (a valid log of an unsuccessful run): joint 3 speed [0-9.]* rad/s over the limit 2 at t=" \
    "$OUT/elbow_a_stop.check"
  stop_summary_of "$OUT/elbow_a_stop.csv" | grep -q "^# motion_stop_summary: stopped=1 kind=speed joint=3 value=[0-9.]* limit=2.000000 t=[0-9.]* armed=1 $STOP_MAX"
  echo "the motion stop ends a candidate A run by the verified shutdown, exit 1"

  # C3: as C1 with the elbow's gravity term NEGATIVE (the headroom with the
  # gravity compensation added in either direction). The shoulder tilt
  # (id 3) is placed at +pi/2 (3072 pulses: the upper arm horizontal, inside
  # its 92-degree limit) and the elbow near straight at -0.199 rad (1918
  # pulses), so the forearm points the other way from C1's: a gravity term
  # of about -1.30 Nm. The ramps mirror C1's within the elbow's limits (-161
  # to 0 degrees): -0.4 rad over 4 s from 2.0 s (through the marker and the
  # gain ramp), then +0.55 rad over 2 s from 7.5 s; q3 stays within -0.60
  # and -0.05 rad, and the elbow is carried beyond +-0.125 rad from the
  # anchor on either side.
  start_emu "$LINK9" "$OUT/emu9.log" --ramp 5:2.0:-0.4:4.0 \
    --ramp 5:7.5:0.55:2.0
  grep -q "^ramp on id 5: -0.4000 rad over 4.000 s, 2.000 s after torque-on in current mode" \
    "$OUT/emu9.log"
  grep -q "^ramp on id 5: +0.5500 rad over 2.000 s, 7.500 s after torque-on in current mode" \
    "$OUT/emu9.log"
  place_servo "$LINK9" 3 3072
  place_servo "$LINK9" 5 1918
  CURRENT_LIMIT5=$("$INSPECT" --port "$LINK9" read 5 current_limit)
  set +e
  RUN=$( (sleep 4; echo; sleep 10; echo) | "$PD" --config "$CONFIG" \
    --port "$LINK9" "${LOOP[@]}" --joint elbow --level A \
    --log "$OUT/elbow_a_neg.csv" --evaluation-time 25 35 2>&1)
  RC=$?
  set -e
  echo "$RUN"
  [ "$RC" -eq 0 ] || {
    echo "candidate A hold run (negative gravity term) failed (exit $RC)"
    exit 1;
  }
  echo "$RUN" | grep -q "^elbow PD DEMONSTRATION on the reply-paced loop, candidate A (outer deadline 35 s).$" || {
    echo "missing candidate A's headline"; exit 1;
  }
  echo "$RUN" | grep -q "$A_SUMMARY" || {
    echo "missing candidate A's PD summary"; exit 1;
  }
  echo "$RUN" | grep -q "^  limiter on joint 3 (not the PD cap): command clamped on 0 rows, soft-limit gate on 0 rows$" || {
    echo "candidate A (negative gravity term): the limiter acted on the elbow"
    exit 1;
  }
  echo "$RUN" | grep -q "^run ended by the operator at t=.*NOT acceptance evidence" || {
    echo "missing the operator-end message"; exit 1;
  }
  echo "$RUN" | grep -q "^RUN OVER: the verified shutdown completed; torque is off and the arm is limp$" || {
    echo "candidate A (negative gravity term): missing the verified shutdown"
    exit 1;
  }
  if echo "$RUN" | grep -q "MOTION STOP\|DEADMAN\|SHUTDOWN FAULT\|INCOMPLETE"; then
    echo "candidate A's hold run (negative gravity term) did not end cleanly"
    exit 1
  fi
  no_let_go "$RUN"
  python3 "$CHECK" --pd "$OUT/elbow_a_neg.csv" >"$OUT/elbow_a_neg.check"
  cat "$OUT/elbow_a_neg.check"
  grep -q '^elbow-PD log ok: .*, ended by the operator [0-9.]* s later, .*, elbow PD candidate A verified (anchor at release, engaged at t=[0-9.]* s; hold; velocity estimate default; max |pd_tau| 1.0000 Nm, cap 1 Nm acted on [0-9]* rows; limiter on joint 3: 0 clamped rows, 0 gated rows; motion stop armed, not tripped' \
    "$OUT/elbow_a_neg.check"
  grep -q "$A_HEADER" "$OUT/elbow_a_neg.csv"
  grep -q '^# reply_paced: .* operator_end=1 ' "$OUT/elbow_a_neg.csv"
  pd_summary_of "$OUT/elbow_a_neg.csv" | grep -q "^# pd_summary: clamped_updates=[0-9]* move_started=0 move_t0=-1 engaged=1 engage_t=[0-9.]* move_amplitude=0 move_refused=0 limiter_clamped_rows=0 limiter_gated_rows=0$"
  stop_summary_of "$OUT/elbow_a_neg.csv" | grep -q "^# motion_stop_summary: $STOP_NONE armed=1 $STOP_MAX"
  a_rows "$OUT/elbow_a_neg.csv" "$CURRENT_LIMIT5" 3072 1918 -1
  echo "candidate A: capped at 1.0 Nm both ways, unclamped by the limiter on a gravity term below -1 Nm"
  GOOD="$GOOD elbow_a elbow_a_neg elbow_a_stop elbow_a_hyst elbow_a_grid"

  # Phase D: candidate A's reference step (--level A --step positive|
  # negative: elbow_pd::kCandidateAStepRad, 10 degrees, all at once,
  # kCandidateAStepDelayS = 8 s after the marker), each run on a fresh
  # emulator with the elbow placed at -pi/2 (1024 pulses, as in C1) unless
  # said otherwise. The step's ramps start 10.95 s of emulator time after
  # torque-on: the step takes effect about 11.45 s into the run (the marker
  # about 3.45 s in), and emulator time runs about 5.3 to 5.7 % slower than
  # the run's (about 11.53 s of run time), so the elbow moves only after the
  # step, about 0.07 to 0.13 s after it (step_rows checks the order and
  # prints the interval).
  STEP_HEADER='^# pd: joint=3 level=A kp=8 kd=0.25 cap_nm=1 vel_tau_s=0.003 vel_hyst_rad=0 vel_res_tau_s=0 ramp_s=0.5 motion=step amplitude_rad=0.174532925 peak_speed_rad_s=0.3 move_delay_s=8 anchor=release$'
  # step_said RUN DIRECTION: the console of a step run in DIRECTION: the
  # headline, A's instructions and two sentences, the step's five (with the
  # rest condition), the end of the run with the arm untouched (two
  # sentences and the marker's line), and the motion stop's sentence; never
  # a ladder level, never the hold's "take hold of the arm" end.
  step_said() {
    local run="$1" dir="$2" does line
    does="the elbow straightens"
    [ "$dir" = negative ] && does="the elbow bends further"
    for line in \
      "^elbow PD DEMONSTRATION on the reply-paced loop, candidate A (outer deadline 35 s).$" \
      "^From your first ENTER on, the elbow (joint 3, servo ID 5) is held where it is at that moment by a PD controller (candidate A: Kp 8.00 Nm/rad, Kd 0.25 Nm s/rad, its torque capped at 1.00 Nm); until then, and on every other joint throughout, the arm floats.$" \
      "^Unlike the gain levels, candidate A's feedback can reach 1.00 Nm and returns the forearm quickly once it moves (up to about 2 rad/s in simulation).$" \
      "^A return that fast can trip the motion stop (2 rad/s averaged over 50 ms, 30 degrees), which ends the run with the whole arm limp.$" \
      "^8 s after your first ENTER the program moves the elbow's reference by 10 degrees in the $dir direction of joint 3 ($does), all at once.$" \
      "^The forearm then swings about 10 degrees that way by itself, fast (up to about 2 rad/s in simulation), or does not move at all if the joint's friction holds it: the PD then keeps pushing with 1.0 Nm until the run ends, and the forearm may swing when it is touched.$" \
      "^Keep your hands off the arm from your first ENTER until the run is over.$" \
      "^With less than 20 degrees of room to the joint's limit on that side at your first ENTER, the step is refused and the elbow just holds.$" \
      "^The step is taken only if the elbow has stayed within 1 count of where it was at your first ENTER for the last 0.5 s before it; otherwise there is no step and the elbow just holds.$" \
      "^To end the run, do NOT take hold of the arm first. The elbow may still be pushing with up to 1.00 Nm (a step it could not follow, or a step not taken with the elbow off its place), and a touch can set the forearm moving.$" \
      "^Press ENTER a second time with the arm untouched: this asks the program to end the run and switch the torque off, and the whole arm goes limp when it does, normally within a moment, so stay ready for it. Only RUN OVER confirms that the torque is off: handle the arm freely only after it is printed, and treat the arm as powered if the program reports a shutdown fault instead (an ENTER within 1 s of another is ignored).$" \
      "^Without a second ENTER the run ends [0-9.]* s after the first; without any ENTER it ends 8 s after the start. A timeout also requests shutdown. Treat the arm as powered until RUN OVER confirms torque-off.$" \
      "^release marker recorded (t=[0-9.]* s): to end the run press ENTER again WITHOUT touching the arm (it requests shutdown; treat the arm as powered until RUN OVER confirms torque-off); without it a timeout requests shutdown at t=[0-9.]* s$" \
      "$STOP_SENTENCE"; do
      echo "$run" | grep -q -- "$line" || {
        echo "step run ($dir): missing the console line $line"; exit 1;
      }
    done
    # a step run is ended with the arm untouched (reviewer, 2026-12-03: the
    # elbow may still be pushed by the PD at the end): never the hold's
    # "take hold of the arm, then ENTER"
    if echo "$run" | grep -q "take hold of the arm again\|hold the arm and press ENTER again\|limp in your hands"; then
      echo "step run ($dir): told to take hold of the arm before the second ENTER"
      exit 1
    fi
    # the second ENTER asks for the shutdown; only RUN OVER confirms that
    # the torque is off (reviewer, 2026-12-04): never "limp at once"
    if echo "$run" | grep -q "limp at once\|[Cc]atch it then\|stay ready to catch\|is off only once"; then
      echo "step run ($dir): the second ENTER presented as torque-off"
      exit 1
    fi
    if echo "$run" | grep -q "PD level\|, level [0-9]\|(level [0-9]\|hold (no reference motion)\|reference motion"; then
      echo "step run ($dir): a ladder level, a hold's or a motion's words"
      exit 1
    fi
  }
  # step_rows LOG CONSOLE SIGN KIND: the rows of a step run against what
  # the console said and what the emulator did. KIND: swing (the elbow
  # carried +0.17 rad over 0.2 s after the step), still (never moved), stop
  # (moved fast after the step: the motion stop), refused (the step refused
  # at the engaging row), returned (moved a few counts off its anchor after
  # the engagement and back onto the anchor's count more than 0.5 s before
  # the step: the step taken, then as swing).
  step_rows() {
    python3 - "$@" <<'EOF'
import csv
import math
import re
import sys

log, console, sign, kind = sys.argv[1], sys.argv[2], int(sys.argv[3]), \
    sys.argv[4]
lines = open(log).read().splitlines()
rows = list(csv.DictReader(ln for ln in lines if not ln.startswith("#")))
# The PD's summary, the last line but the motion stop's.
summary = dict(tok.split("=") for tok in lines[-2].split(":", 1)[1].split())
said = open(console).read().splitlines()
KP, KD, CAP, RAMP_S = 8.0, 0.25, 1.0, 0.5  # elbow_pd::kCandidateA, its cap
STEP, DELAY = math.radians(10.0), 8.0  # kCandidateAStepRad, ...DelayS
LAW_TOL = 3e-4  # check_float_log.py's PD_LAW_TOL
STAMP_TOL = 2e-6  # check_float_log.py's: %.6f stamps, one rounding each
Q_TOL = 2e-6  # two %.6f roundings
n = len(rows)
k_marker = next(k for k, r in enumerate(rows) if r["released"] == "1")
e = k_marker + 1
t_marker = float(rows[k_marker]["t"])
t_e = float(summary["engage_t"])
assert abs(float(rows[e]["t"]) - t_e) <= 1e-4, (rows[e]["t"], t_e)
anchor = rows[e]["q3"]
a = float(anchor)
q_start = rows[0]["q3"]
# No feedback through the engaging row (pd_tau exactly 0), the reference
# speed 0 on every row, and the limiter never on the elbow.
early = [k for k in range(e + 1) if float(rows[k]["pd_tau"]) != 0.0
         or rows[k]["pd_clamped"] != "0"]
assert not early, f"PD feedback through the engaging row: {early[:5]}"
moving = [k for k, r in enumerate(rows) if float(r["pd_dq_ref"]) != 0.0]
assert not moving, f"a reference speed on rows {moving[:5]}"
flagged = [k for k, r in enumerate(rows)
           if r["clamped3"] != "0" or r["gated3"] != "0"]
assert not flagged, f"the limiter flagged the elbow at rows {flagged[:5]}"
assert summary["limiter_clamped_rows"] == "0" \
    and summary["limiter_gated_rows"] == "0", summary
# The law on every row after the engaging one (ramped over 0.5 s from it),
# from the row's own reference: the cap (exactly +-1.0000, pd_clamped) where
# it passes 1.0 Nm, the law itself below.
for k in range(e + 1, n):
    r = rows[k]
    ramp = min(1.0, (float(r["t"]) - t_e) / RAMP_S)
    raw = ramp * (KP * (float(r["pd_q_ref"]) - float(r["q3"]))
                  + KD * (0.0 - float(r["pd_v"])))
    if abs(raw) > CAP + LAW_TOL:
        assert r["pd_tau"] == ("1.0000" if raw > 0 else "-1.0000") \
            and r["pd_clamped"] == "1", (
            f"t={r['t']}: law {raw:.4f}, pd_tau {r['pd_tau']} pd_clamped "
            f"{r['pd_clamped']}")
    elif abs(raw) < CAP - LAW_TOL:
        assert abs(float(r["pd_tau"]) - raw) <= LAW_TOL \
            and r["pd_clamped"] == "0", (
            f"t={r['t']}: pd_tau {r['pd_tau']} is not the law's {raw:.4f}")
clamped = sum(r["pd_clamped"] == "1" for r in rows)
assert int(summary["clamped_updates"]) == clamped, (summary, clamped)
step_lines = [ln for ln in said if re.match(r"elbow reference step at", ln)]
if kind == "refused":
    # Refused at the engaging row: the anchor on every row from it on, the
    # elbow (never moved) within 15 degrees of its upper limit (0 rad), no
    # step line, no feedback (the elbow sits at the anchor).
    assert summary["move_started"] == "0" and summary["move_t0"] == "-1" \
        and summary["move_amplitude"] == "0" \
        and summary["move_refused"] == "1", summary
    off = [k for k in range(e, n) if rows[k]["pd_q_ref"] != anchor]
    assert not off, f"the reference left the anchor at rows {off[:5]}"
    assert all(r["q3"] == q_start for r in rows), "the elbow moved"
    assert -math.radians(15.0) < a < 0.0, a
    assert not step_lines, step_lines
    assert clamped == 0, clamped
    print(f"step refused: anchor {anchor} rad ({math.degrees(a):.2f} "
          f"degrees, {math.degrees(-a):.2f} from the upper limit 0); the "
          f"reference at the anchor on all {n - e} rows from the engaging one")
    raise SystemExit(0)
# The step: set at the engaging row for the marker + 8 s, signed in the
# summary, in force from the first row whose run time is after that (by the
# feedback stamps: a row within their rounding of the step time may be
# either), never back.
want = "0.174532925" if sign > 0 else "-0.174532925"
assert summary["move_started"] == "1" and summary["move_refused"] == "0" \
    and summary["move_amplitude"] == want, summary
assert abs(float(summary["move_t0"]) - (t_marker + DELAY)) <= 1e-4, (
    summary["move_t0"], t_marker)
ft_m = float(rows[k_marker]["feedback_time"])
after = [float(r["feedback_time"]) - ft_m - DELAY for r in rows]
k_s = next(k for k in range(e, n) if rows[k]["pd_q_ref"] != anchor)
assert after[k_s] > -STAMP_TOL and after[k_s - 1] <= STAMP_TOL, (
    f"the first stepped row is {k_s} (t={rows[k_s]['t']}, "
    f"{after[k_s]:+.6f} s from the step time), the row before "
    f"{after[k_s - 1]:+.6f} s")
assert float(rows[k_s]["t"]) > t_marker + DELAY - 1e-4, rows[k_s]["t"]
target = a + sign * STEP
off = [k for k in range(k_s, n)
       if abs(float(rows[k]["pd_q_ref"]) - target) > Q_TOL]
assert not off, f"the reference not anchor + step at rows {off[:5]}"
# One step line, in the cycle that took the step (its time the first
# stepped row's).
assert len(step_lines) == 1, step_lines
direction = "positive" if sign > 0 else "negative"
m = re.fullmatch(r"elbow reference step at t=([0-9.]+) s: 10 degrees in "
                 rf"the {direction} direction of joint 3, all at once; the "
                 r"forearm swings", step_lines[0])
assert m, step_lines[0]
assert abs(float(m.group(1)) - float(rows[k_s]["t"])) <= 0.005 + 1e-4, (
    m.group(1), rows[k_s]["t"])
# The elbow still at its placed posture on the first stepped row: the cap
# from there while it stays (the error is the full 10 degrees).
pre = ""
if kind == "returned":
    # Off the anchor's count after the engagement by at least 2 counts (out
    # of the 1-count rest band), and back on it on every row from more than
    # 0.5 s before the step time (by the stamps) to the first stepped row.
    COUNT = 2.0 * math.pi / 4096.0
    off = [k for k in range(e, k_s) if rows[k]["q3"] != anchor]
    assert off, "the elbow never left its anchor before the step"
    k_back = off[-1] + 1
    far = max(round(abs(float(rows[k]["q3"]) - a) / COUNT) for k in off)
    assert far >= 2, f"the elbow went only {far} counts off its anchor"
    assert after[k_back] < -0.5 - STAMP_TOL, (
        f"back on the anchor's count only at t={rows[k_back]['t']}, "
        f"{-after[k_back]:.6f} s before the step time")
    pre = (f"; before it the elbow went {far} counts off its anchor from "
           f"t={rows[off[0]]['t']} s and was back on the anchor's count from "
           f"t={rows[k_back]['t']} s, {-after[k_back]:.3f} s before the step "
           "time")
    held = next((k for k in range(k_s, n) if rows[k]["q3"] != anchor), n)
else:
    held = next((k for k in range(n) if rows[k]["q3"] != q_start), n)
assert held > k_s, (
    f"the elbow moved at row {held} (t={rows[held]['t']}), before the "
    f"step's first row {k_s} (t={rows[k_s]['t']})")
cap_text = "1.0000" if sign > 0 else "-1.0000"
uncapped = [k for k in range(k_s, held) if rows[k]["pd_tau"] != cap_text
            or rows[k]["pd_clamped"] != "1"]
assert not uncapped, f"not at {cap_text} while the elbow stayed: {uncapped[:5]}"
head = (f"step {want} rad: set for t={summary['move_t0']} s (marker "
        f"t={rows[k_marker]['t']} s + 8), first stepped row t="
        f"{rows[k_s]['t']} s ({1e3 * after[k_s]:.3f} ms after the step time "
        f"by the stamps; the row before {1e3 * after[k_s - 1]:+.3f} ms), the "
        f"console's line at t={m.group(1)} s; reference {anchor} -> "
        f"{rows[k_s]['pd_q_ref']}") + pre
if kind == "still":
    # Never moved: the cap on every row from the step to the end.
    assert held == n, f"the elbow moved at row {held}"
    assert clamped == n - k_s, (clamped, n - k_s)
    print(f"{head}; the elbow never moved: pd_tau {cap_text} with pd_clamped "
          f"on all {n - k_s} rows from the step to the end "
          f"(t={rows[k_s]['t']}..{rows[-1]['t']} s)")
    raise SystemExit(0)
# swing, returned and stop: carried towards the new reference after the
# step (returned: as swing).
v_max = max(sign * float(r["pd_v"]) for r in rows[held:])
lag = float(rows[held]["t"]) - float(rows[k_s]["t"])
if kind == "stop":
    # The motion stop's row is the last (check_float_log.py recomputes the
    # stop from the rows): the elbow moved after the step, inside the row
    # range.
    assert held < n, "the elbow never moved"
    print(f"{head}; the elbow held {lag:.4f} s at the cap ({held - k_s} rows), "
          f"then moved (pd_v up to {v_max:.3f} rad/s) until the motion stop's "
          f"row t={rows[-1]['t']} s")
    raise SystemExit(0)
# swing: the cap without a break from the step until the law (Kp x error
# less Kd x speed) first comes within it (row k_u), the law on every row
# after (checked above: capped only where it passes the cap, which the
# velocity estimate's encoder-count flicker can do on a few more rows while
# Kd x speed is near the margin), and never the cap once the error is within
# the cap's 0.125 rad (Kp x error <= 1.0 Nm, the elbow moving towards the
# reference); at the end the elbow at rest near the new reference.


def err(k):
    return sign * (target - float(rows[k]["q3"]))


k_u = next(k for k in range(k_s, n) if rows[k]["pd_clamped"] == "0")
assert all(rows[k]["pd_tau"] == cap_text for k in range(k_s, k_u))
assert err(k_u) < STEP - 0.01, err(k_u)
inside = [k for k in range(k_s, n) if err(k) < CAP / KP]
assert inside, "the error never came within the cap's 0.125 rad"
capped_inside = [k for k in inside if rows[k]["pd_clamped"] != "0"]
assert not capped_inside, (
    f"the cap within 0.125 rad of the reference at rows {capped_inside[:5]}")
k_last = max(k for k in range(k_s, n) if rows[k]["pd_clamped"] == "1")
recapped = sum(rows[k]["pd_clamped"] == "1" for k in range(k_u, n))
end_moved = sign * (float(rows[-1]["q3"]) - a)
assert abs(end_moved - 0.17) <= 1e-3, end_moved
rest = [k for k in range(n) if float(rows[k]["t"]) >= float(rows[-1]["t"]) - 1.0]
assert all(rows[k]["q3"] == rows[-1]["q3"] for k in rest), "not at rest"
assert abs(float(rows[-1]["pd_tau"])) < 0.1, rows[-1]["pd_tau"]
print(f"{head}; the elbow held {lag:.4f} s at the cap ({held - k_s} rows), "
      f"then swung (pd_v up to {v_max:.3f} rad/s): {cap_text} with pd_clamped "
      f"on the {k_u - k_s} rows from the step to t={rows[k_u - 1]['t']} s "
      f"(error {err(k_u - 1):.4f} rad), the law from t={rows[k_u]['t']} s "
      f"(error {err(k_u):.4f} rad), at the cap again on {recapped} of the "
      f"next rows by the velocity flicker, the last at t="
      f"{rows[k_last]['t']} s (error {err(k_last):.4f} rad, pd_v "
      f"{rows[k_last]['pd_v']}), never within 0.125 rad (from t="
      f"{rows[inside[0]]['t']} s); at rest {end_moved:+.4f} rad from the "
      f"anchor, pd_tau {rows[-1]['pd_tau']}")
EOF
  }
  # dropped_rows LOG CONSOLE SIGN KIND: the rows of a step run whose step
  # was NOT taken (JointPd's rest check: not at rest on the anchor when its
  # time came) against what the console said and what the emulator did.
  # KIND: still_off (moved 57 counts off its anchor about 2 s after the
  # release and at rest there long before the step's time), moving (on its
  # anchor's count until a slow ramp began less than 0.5 s before the
  # step's time, still moving at it).
  dropped_rows() {
    python3 - "$@" <<'EOF'
import csv
import math
import re
import sys

log, console, sign, kind = sys.argv[1], sys.argv[2], int(sys.argv[3]), \
    sys.argv[4]
lines = open(log).read().splitlines()
rows = list(csv.DictReader(ln for ln in lines if not ln.startswith("#")))
# The PD's summary, the last line but the motion stop's.
summary = dict(tok.split("=") for tok in lines[-2].split(":", 1)[1].split())
said = open(console).read().splitlines()
KP, KD, CAP, RAMP_S = 8.0, 0.25, 1.0, 0.5  # elbow_pd::kCandidateA, its cap
DELAY = 8.0  # kCandidateAStepDelayS
REST_COUNTS, REST_S = 1, 0.5  # kCandidateAStepRestCounts, ...RestS
COUNT = 2.0 * math.pi / 4096.0  # one encoder count [rad]
LAW_TOL = 3e-4  # check_float_log.py's PD_LAW_TOL
STAMP_TOL = 2e-6  # check_float_log.py's: %.6f stamps, one rounding each
n = len(rows)
k_marker = next(k for k, r in enumerate(rows) if r["released"] == "1")
e = k_marker + 1
t_marker = float(rows[k_marker]["t"])
t_e = float(summary["engage_t"])
assert abs(float(rows[e]["t"]) - t_e) <= 1e-4, (rows[e]["t"], t_e)
anchor = rows[e]["q3"]
a = float(anchor)
q_start = rows[0]["q3"]


def counts(k):
    """Row k's elbow reading, in whole counts from the anchor's."""
    return round(abs(float(rows[k]["q3"]) - a) / COUNT)


# No feedback through the engaging row (pd_tau exactly 0), the reference
# speed 0 on every row, and the limiter never on the elbow.
early = [k for k in range(e + 1) if float(rows[k]["pd_tau"]) != 0.0
         or rows[k]["pd_clamped"] != "0"]
assert not early, f"PD feedback through the engaging row: {early[:5]}"
moving = [k for k, r in enumerate(rows) if float(r["pd_dq_ref"]) != 0.0]
assert not moving, f"a reference speed on rows {moving[:5]}"
flagged = [k for k, r in enumerate(rows)
           if r["clamped3"] != "0" or r["gated3"] != "0"]
assert not flagged, f"the limiter flagged the elbow at rows {flagged[:5]}"
# The summary: the step set for the marker + 8 s with its signed step, NOT
# taken (move_started=0) and dropped as not at rest (move_refused=2); the
# cap never acted.
want = "0.174532925" if sign > 0 else "-0.174532925"
assert summary["move_started"] == "0" and summary["move_refused"] == "2" \
    and summary["move_amplitude"] == want \
    and summary["clamped_updates"] == "0" \
    and summary["limiter_clamped_rows"] == "0" \
    and summary["limiter_gated_rows"] == "0", summary
assert abs(float(summary["move_t0"]) - (t_marker + DELAY)) <= 1e-4, (
    summary["move_t0"], t_marker)
# The reference at the anchor on every row from the engaging one to the
# end, and the hold's law on every row after it (ramped over 0.5 s from
# it), below the cap: never clamped.
off_ref = [k for k in range(e, n) if rows[k]["pd_q_ref"] != anchor]
assert not off_ref, f"the reference left the anchor at rows {off_ref[:5]}"
for k in range(e + 1, n):
    r = rows[k]
    ramp = min(1.0, (float(r["t"]) - t_e) / RAMP_S)
    raw = ramp * (KP * (a - float(r["q3"])) + KD * (0.0 - float(r["pd_v"])))
    assert abs(raw) < CAP - LAW_TOL, (r["t"], raw)
    assert abs(float(r["pd_tau"]) - raw) <= LAW_TOL \
        and r["pd_clamped"] == "0", (
        f"t={r['t']}: pd_tau {r['pd_tau']} is not the hold's law {raw:.4f}")
# The deciding row: the first whose run time (by the feedback stamps) is
# after the marker's + 8 s; a row within the stamps' rounding of that time
# may be it, or the next.
ft = [float(r["feedback_time"]) for r in rows]
after = [f - ft[k_marker] - DELAY for f in ft]
k_d = next(k for k in range(e, n) if after[k] > STAMP_TOL)
deciding = [k for k in range(e, k_d + 1) if after[k] > -STAMP_TOL]
# The rest check from the rows: a reading outside the 1-count band in the
# 0.5 s up to and including the deciding row (rows surely inside it).
window = [k for k in range(e + 1, k_d + 1)
          if ft[k_d] - ft[k] < REST_S - STAMP_TOL]
outside = [k for k in window if counts(k) > REST_COUNTS]
assert outside, "every reading of the window within 1 count of the anchor"
# One NOT-taken line, in the deciding row's cycle, with that row's distance
# from the anchor; no step line.
dropped = [ln for ln in said if ln.startswith("elbow reference step NOT")]
assert len(dropped) == 1, dropped
m = re.fullmatch(r"elbow reference step NOT taken at t=([0-9.]+) s: the "
                 r"elbow was not within 1 count of where it was at your "
                 r"first ENTER for the 0.5 s before \(([0-9]+) counts? away "
                 r"at the step's time\); it is held there, with no step",
                 dropped[0])
assert m, dropped[0]
said_t, said_n = float(m.group(1)), int(m.group(2))
assert any(abs(said_t - float(rows[k]["t"])) <= 0.005 + 1e-4
           and said_n == counts(k) for k in deciding), (
    dropped[0], [(rows[k]["t"], counts(k)) for k in deciding])
taken = [ln for ln in said if re.match(r"elbow reference step at", ln)]
assert not taken, taken
# No jump at the deciding row: its feedback is the hold's law on the
# anchor (above), whatever the step would have asked for.
jump = float(rows[k_d]["pd_tau"]) - float(rows[k_d - 1]["pd_tau"])
head = (f"step {want} rad set for t={summary['move_t0']} s (marker t="
        f"{rows[k_marker]['t']} s + 8), NOT taken: the deciding row t="
        f"{rows[k_d]['t']} s ({1e3 * after[k_d]:.3f} ms after the step time "
        f"by the stamps), {len(outside)} of the {len(window)} readings of "
        f"its 0.5 s outside the 1-count band; the console's line at t="
        f"{said_t:.2f} s, {said_n} counts away; reference at the anchor "
        f"{anchor} on all {n - e} rows from the engaging one; pd_tau "
        f"{rows[k_d - 1]['pd_tau']} -> {rows[k_d]['pd_tau']} at the deciding "
        f"row ({jump:+.4f} Nm)")
if kind == "still_off":
    # Moved 57 counts off after the engagement, and at rest there (one
    # reading, the velocity estimate settled to 0) from before the window
    # to the end: the hold's law, 8 x 57 counts = 0.6995 Nm against the
    # displacement, the same on every one of those rows, so no jump.
    first = next(k for k in range(n) if rows[k]["q3"] != q_start)
    assert first > e, f"the elbow moved at row {first}, before the engagement"
    last = rows[-1]["q3"]
    rest = n - 1
    while rest > 0 and rows[rest - 1]["q3"] == last:
        rest -= 1
    settled = next(k for k in range(rest, n) if float(rows[k]["pd_v"]) == 0.0)
    assert after[settled] < -REST_S - 0.1, (
        f"at rest and settled only from t={rows[settled]['t']}, "
        f"{-after[settled]:.3f} s before the step time")
    assert counts(n - 1) == 57, counts(n - 1)
    hold = rows[settled]["pd_tau"]
    assert abs(abs(float(hold)) - KP * 57 * COUNT) <= LAW_TOL, hold
    assert all(rows[k]["pd_tau"] == hold and float(rows[k]["pd_v"]) == 0.0
               for k in range(settled, n)), "the hold's torque changed"
    print(f"{head}; the elbow moved from t={rows[first]['t']} s "
          f"({after[first]:+.3f} s from the step time) and rested 57 counts "
          f"off from t={rows[rest]['t']} s: pd_tau {hold} (8 x 57 counts) "
          f"on every row from t={rows[settled]['t']} s to the end, never "
          "clamped")
    raise SystemExit(0)
assert kind == "moving", kind
# On the anchor's count until the ramp began, within the 0.5 s before the
# step time (by the stamps), out of the band before the step time, and
# still moving at it.
first = next(k for k in range(n) if rows[k]["q3"] != q_start)
assert -REST_S + STAMP_TOL < after[first] < -STAMP_TOL, (
    f"the elbow left its anchor's count at t={rows[first]['t']}, "
    f"{after[first]:+.6f} s from the step time")
out = next(k for k in range(n) if counts(k) > REST_COUNTS)
assert after[out] < -STAMP_TOL, (rows[out]["t"], after[out])
later = next((k for k in range(k_d + 1, n)
              if rows[k]["q3"] != rows[k_d]["q3"]), None)
assert later is not None, "the elbow did not move after the deciding row"
print(f"{head}; the elbow left its anchor's count at t={rows[first]['t']} "
      f"s ({after[first]:+.3f} s from the step time), out of the band from "
      f"t={rows[out]['t']} s ({after[out]:+.3f} s), still moving at the step "
      f"(moved on at t={rows[later]['t']} s), at rest {counts(n - 1)} counts "
      "off at the end")
EOF
  }

  # D1: a step in the positive direction, the forearm swinging after it: a
  # hand carries the elbow +0.17 rad over 0.2 s (0.85 rad/s), starting
  # about 0.1 s after the step. The second ENTER comes 12 s after the
  # first, about 4 s after the swing.
  start_emu "$LINK10" "$OUT/emu10.log" --ramp 5:10.95:0.17:0.2
  grep -q "^ramp on id 5: +0.1700 rad over 0.200 s, 10.950 s after torque-on in current mode" \
    "$OUT/emu10.log"
  place_servo "$LINK10" 5 1024
  set +e
  RUN=$( (sleep 4; echo; sleep 12; echo) | "$PD" --config "$CONFIG" \
    --port "$LINK10" "${LOOP[@]}" --joint elbow --level A --step positive \
    --log "$OUT/elbow_a_step.csv" --evaluation-time 25 35 2>&1)
  RC=$?
  set -e
  echo "$RUN"
  echo "$RUN" >"$OUT/elbow_a_step.txt"
  [ "$RC" -eq 0 ] || { echo "step run failed (exit $RC)"; exit 1; }
  step_said "$RUN" positive
  [ "$(echo "$RUN" | grep -c "^elbow reference step at t=[0-9.]* s: 10 degrees in the positive direction of joint 3, all at once; the forearm swings$")" -eq 1 ] || {
    echo "not one step line (positive)"; exit 1;
  }
  echo "$RUN" | grep -q "^elbow PD candidate A: the 1.00 Nm cap acted in [0-9]* updates; reference step of 10 degrees in the positive direction, in effect from t=[0-9.]* s$" || {
    echo "missing the step run's PD summary"; exit 1;
  }
  echo "$RUN" | grep -q "^  limiter on joint 3 (not the PD cap): command clamped on 0 rows, soft-limit gate on 0 rows$" || {
    echo "step run: the limiter acted on the elbow"; exit 1;
  }
  echo "$RUN" | grep -q "^run ended by the operator at t=.*NOT acceptance evidence" || {
    echo "step run: missing the operator-end message"; exit 1;
  }
  echo "$RUN" | grep -q "^RUN OVER: the verified shutdown completed; torque is off and the arm is limp$" || {
    echo "step run: missing the verified shutdown"; exit 1;
  }
  if echo "$RUN" | grep -q "MOTION STOP\|DEADMAN\|SHUTDOWN FAULT\|INCOMPLETE\|step refused"; then
    echo "the step run did not end cleanly"; exit 1
  fi
  no_let_go "$RUN"
  grep -q '^# run_mode: elbow-pd$' "$OUT/elbow_a_step.csv"
  grep -q "$STEP_HEADER" "$OUT/elbow_a_step.csv"
  grep -q '^# reply_paced: .* operator_end=1 ' "$OUT/elbow_a_step.csv"
  pd_summary_of "$OUT/elbow_a_step.csv" | grep -q "^# pd_summary: clamped_updates=[0-9]* move_started=1 move_t0=[0-9.]* engaged=1 engage_t=[0-9.]* move_amplitude=0.174532925 move_refused=0 limiter_clamped_rows=0 limiter_gated_rows=0$"
  stop_summary_of "$OUT/elbow_a_step.csv" | grep -q "^# motion_stop_summary: $STOP_NONE armed=1 $STOP_MAX"
  step_rows "$OUT/elbow_a_step.csv" "$OUT/elbow_a_step.txt" 1 swing
  python3 "$CHECK" --pd "$OUT/elbow_a_step.csv" >"$OUT/elbow_a_step.check"
  cat "$OUT/elbow_a_step.check"
  grep -q '^elbow-PD log ok: .*, ended by the operator [0-9.]* s later, .*, elbow PD candidate A verified (anchor at release, engaged at t=[0-9.]* s; step of +0.174533 rad at t=[0-9.]* s, in force from the row at t=[0-9.]* s; velocity estimate default; max |pd_tau| 1.0000 Nm, cap 1 Nm acted on [0-9]* rows; limiter on joint 3: 0 clamped rows, 0 gated rows; motion stop armed, not tripped' \
    "$OUT/elbow_a_step.check"
  refused_by_float_modes "$OUT/elbow_a_step.csv" elbow
  echo "candidate A's step: taken on the first row after the marker + 8 s, the cap until the forearm came within it, then the law"

  # D2: a step in the negative direction with the elbow never moved (the
  # emulated servo holds its position in current mode): the cap on every
  # row from the step to the operator's end.
  start_emu "$LINK11" "$OUT/emu11.log"
  place_servo "$LINK11" 5 1024
  set +e
  RUN=$( (sleep 4; echo; sleep 11; echo) | "$PD" --config "$CONFIG" \
    --port "$LINK11" "${LOOP[@]}" --joint elbow --level A --step negative \
    --log "$OUT/elbow_a_step_neg.csv" --evaluation-time 25 35 2>&1)
  RC=$?
  set -e
  echo "$RUN"
  echo "$RUN" >"$OUT/elbow_a_step_neg.txt"
  [ "$RC" -eq 0 ] || { echo "negative step run failed (exit $RC)"; exit 1; }
  step_said "$RUN" negative
  echo "$RUN" | grep -q "^elbow PD candidate A: the 1.00 Nm cap acted in [0-9]* updates; reference step of 10 degrees in the negative direction, in effect from t=[0-9.]* s$" || {
    echo "missing the negative step run's PD summary"; exit 1;
  }
  echo "$RUN" | grep -q "^  limiter on joint 3 (not the PD cap): command clamped on 0 rows, soft-limit gate on 0 rows$" || {
    echo "negative step run: the limiter acted on the elbow"; exit 1;
  }
  echo "$RUN" | grep -q "^RUN OVER: the verified shutdown completed; torque is off and the arm is limp$" || {
    echo "negative step run: missing the verified shutdown"; exit 1;
  }
  if echo "$RUN" | grep -q "MOTION STOP\|DEADMAN\|SHUTDOWN FAULT\|INCOMPLETE\|step refused"; then
    echo "the negative step run did not end cleanly"; exit 1
  fi
  no_let_go "$RUN"
  grep -q "$STEP_HEADER" "$OUT/elbow_a_step_neg.csv"
  grep -q '^# reply_paced: .* operator_end=1 ' "$OUT/elbow_a_step_neg.csv"
  pd_summary_of "$OUT/elbow_a_step_neg.csv" | grep -q "^# pd_summary: clamped_updates=[0-9]* move_started=1 move_t0=[0-9.]* engaged=1 engage_t=[0-9.]* move_amplitude=-0.174532925 move_refused=0 limiter_clamped_rows=0 limiter_gated_rows=0$"
  stop_summary_of "$OUT/elbow_a_step_neg.csv" | grep -q "^# motion_stop_summary: $STOP_NONE armed=1 $STOP_MAX"
  step_rows "$OUT/elbow_a_step_neg.csv" "$OUT/elbow_a_step_neg.txt" -1 still
  python3 "$CHECK" --pd "$OUT/elbow_a_step_neg.csv" >"$OUT/elbow_a_step_neg.check"
  cat "$OUT/elbow_a_step_neg.check"
  grep -q '^elbow-PD log ok: .*, ended by the operator [0-9.]* s later, .*, elbow PD candidate A verified (anchor at release, engaged at t=[0-9.]* s; step of -0.174533 rad at t=[0-9.]* s, in force from the row at t=[0-9.]* s; velocity estimate default; max |pd_tau| 1.0000 Nm, cap 1 Nm acted on [0-9]* rows; limiter on joint 3: 0 clamped rows, 0 gated rows; motion stop armed, not tripped' \
    "$OUT/elbow_a_step_neg.check"
  echo "candidate A's negative step: the elbow held still, the PD at -1.0 Nm from the step to the end"

  # D3: the step refused: the elbow's upper limit at 0 rad (2048 pulses, as
  # on the arm) and the elbow placed at -8 degrees (1957 pulses), within 15
  # degrees of that limit, so a positive step (10 degrees and its 10
  # degrees of clearance) has no room. EEPROM: the fresh emulator's torque
  # is off.
  start_emu "$LINK12" "$OUT/emu12.log"
  "$INSPECT" --port "$LINK12" write 5 max_position_limit 2048 >/dev/null
  place_servo "$LINK12" 5 1957
  set +e
  RUN=$( (sleep 4; echo; sleep 3; echo) | "$PD" --config "$CONFIG" \
    --port "$LINK12" "${LOOP[@]}" --joint elbow --level A --step positive \
    --log "$OUT/elbow_a_step_refused.csv" --evaluation-time 25 35 2>&1)
  RC=$?
  set -e
  echo "$RUN"
  echo "$RUN" >"$OUT/elbow_a_step_refused.txt"
  [ "$RC" -eq 0 ] || { echo "refused-step run failed (exit $RC)"; exit 1; }
  step_said "$RUN" positive
  [ "$(echo "$RUN" | grep -c "^elbow step refused (t=[0-9.]* s): at the release posture joint 3 is at -0.140 rad, with less than the 0.349 rad (20 degrees) the positive step needs to its upper limit (limits \[-3.142, 0.000\]); the elbow is held there, with no step$")" -eq 1 ] || {
    echo "not one step refusal line"; exit 1;
  }
  echo "$RUN" | grep -q "^elbow PD candidate A: the 1.00 Nm cap acted in 0 updates; reference step REFUSED (too little room to the joint's limit on its side, or the joint outside its limits, at the release posture; the elbow was held there)$" || {
    echo "missing the refused step's PD summary"; exit 1;
  }
  echo "$RUN" | grep -q "^RUN OVER: the verified shutdown completed; torque is off and the arm is limp$" || {
    echo "refused-step run: missing the verified shutdown"; exit 1;
  }
  if echo "$RUN" | grep -q "MOTION STOP\|DEADMAN\|SHUTDOWN FAULT\|INCOMPLETE\|reference step at"; then
    echo "the refused-step run did not end cleanly, or stepped"; exit 1
  fi
  no_let_go "$RUN"
  grep -q "$STEP_HEADER" "$OUT/elbow_a_step_refused.csv"
  pd_summary_of "$OUT/elbow_a_step_refused.csv" | grep -q "^# pd_summary: clamped_updates=0 move_started=0 move_t0=-1 engaged=1 engage_t=[0-9.]* move_amplitude=0 move_refused=1 limiter_clamped_rows=0 limiter_gated_rows=0$"
  stop_summary_of "$OUT/elbow_a_step_refused.csv" | grep -q "^# motion_stop_summary: $STOP_NONE armed=1 $STOP_MAX"
  step_rows "$OUT/elbow_a_step_refused.csv" "$OUT/elbow_a_step_refused.txt" 1 refused
  python3 "$CHECK" --pd "$OUT/elbow_a_step_refused.csv" >"$OUT/elbow_a_step_refused.check"
  cat "$OUT/elbow_a_step_refused.check"
  grep -q '^elbow-PD log ok: .*, ended by the operator [0-9.]* s later, .*, elbow PD candidate A verified (anchor at release, engaged at t=[0-9.]* s; step refused; velocity estimate default;' \
    "$OUT/elbow_a_step_refused.check"
  echo "candidate A's step is refused with too little room on its side; the elbow holds"

  # D4: the motion stop after the step: the elbow moved +0.4 rad in 0.1 s
  # (4 rad/s) from about 0.1 s after the step, as in C2: the stop ends the
  # run on speed, after the step's line.
  start_emu "$LINK13" "$OUT/emu13.log" --ramp 5:10.95:0.4:0.1
  grep -q "^ramp on id 5: +0.4000 rad over 0.100 s, 10.950 s after torque-on in current mode" \
    "$OUT/emu13.log"
  place_servo "$LINK13" 5 1024
  stop_run elbow_a_step_stop "$LINK13" --joint elbow --level A --step positive
  echo "$RUN" >"$OUT/elbow_a_step_stop.txt"
  step_said "$RUN" positive
  echo "$RUN" | grep -q "^MOTION STOP (t=[0-9.]* s): joint 3 moved at [0-9.]* rad/s over 50 ms (limit 2.0 rad/s); the run ends and the arm goes limp.$" || {
    echo "missing the elbow's speed stop line after the step"; exit 1;
  }
  echo "$RUN" | grep -q "^elbow PD candidate A: the 1.00 Nm cap acted in [0-9]* updates; reference step of 10 degrees in the positive direction, in effect from t=[0-9.]* s$" || {
    echo "missing the stopped step run's PD summary"; exit 1;
  }
  # The step's line before the stop's.
  echo "$RUN" | grep "^elbow reference step at\|^MOTION STOP (t=" | head -n 1 | grep -q "^elbow reference step at" || {
    echo "the step's line did not come before the motion stop's"; exit 1;
  }
  grep -q "$STEP_HEADER" "$OUT/elbow_a_step_stop.csv"
  grep -q ", elbow PD candidate A verified (anchor at release, engaged at t=[0-9.]* s; step of +0.174533 rad at t=[0-9.]* s, in force from the row at t=[0-9.]* s; " \
    "$OUT/elbow_a_step_stop.check"
  grep -q "; MOTION STOP ended the run (a valid log of an unsuccessful run): joint 3 speed [0-9.]* rad/s over the limit 2 at t=" \
    "$OUT/elbow_a_step_stop.check"
  pd_summary_of "$OUT/elbow_a_step_stop.csv" | grep -q "^# pd_summary: clamped_updates=[0-9]* move_started=1 move_t0=[0-9.]* engaged=1 engage_t=[0-9.]* move_amplitude=0.174532925 move_refused=0 limiter_clamped_rows=0 limiter_gated_rows=0$"
  stop_summary_of "$OUT/elbow_a_step_stop.csv" | grep -q "^# motion_stop_summary: stopped=1 kind=speed joint=3 value=[0-9.]* limit=2.000000 t=[0-9.]* armed=1 $STOP_MAX"
  step_rows "$OUT/elbow_a_step_stop.csv" "$OUT/elbow_a_step_stop.txt" 1 stop
  echo "the motion stop ends a step run by the verified shutdown, exit 1"
  GOOD="$GOOD elbow_a_step elbow_a_step_neg elbow_a_step_refused elbow_a_step_stop"

  # D5 to D7: the step's rest check (JointPd::startStep; reviewer,
  # 2026-12-03): taken only when every reading of the elbow in the 0.5 s up
  # to and including the deciding update lay within 1 count of the anchor's.
  # Each run positive, ended by the operator's second ENTER 12 s after the
  # first (exit 0), on its own emulator. The ramps' emulator times map onto
  # the run's as above (run time about 1.053 x emulator time; the marker
  # about 3.45 s and the step about 11.45 s into the run).
  # dropped_said RUN COUNTS: the console of a run whose step was NOT taken:
  # the step's instructions, one NOT-taken line (COUNTS: the elbow's distance
  # in that cycle, a number or a pattern), no step line, the closing summary
  # in words, the operator's normal end and no fault.
  dropped_said() {
    local run="$1" counts="$2"
    step_said "$run" positive
    [ "$(echo "$run" | grep -c "^elbow reference step NOT taken at t=[0-9.]* s: the elbow was not within 1 count of where it was at your first ENTER for the 0.5 s before ($counts counts away at the step's time); it is held there, with no step$")" -eq 1 ] || {
      echo "not one NOT-taken line ($counts counts)"; exit 1;
    }
    echo "$run" | grep -q "^elbow PD candidate A: the 1.00 Nm cap acted in 0 updates; reference step of 10 degrees in the positive direction NOT taken at t=[0-9.]* s: the elbow was not within 1 count of where it was at the first ENTER for the 0.5 s before ($counts counts away then); it was held there, with no step$" || {
      echo "missing the dropped step's PD summary"; exit 1;
    }
    echo "$run" | grep -q "^  limiter on joint 3 (not the PD cap): command clamped on 0 rows, soft-limit gate on 0 rows$" || {
      echo "dropped step run: the limiter acted on the elbow"; exit 1;
    }
    echo "$run" | grep -q "^run ended by the operator at t=.*NOT acceptance evidence" || {
      echo "dropped step run: missing the operator-end message"; exit 1;
    }
    echo "$run" | grep -q "^RUN OVER: the verified shutdown completed; torque is off and the arm is limp$" || {
      echo "dropped step run: missing the verified shutdown"; exit 1;
    }
    if echo "$run" | grep -q "MOTION STOP\|DEADMAN\|SHUTDOWN FAULT\|INCOMPLETE\|step refused\|reference step at"; then
      echo "the dropped step run did not end cleanly, or stepped"; exit 1
    fi
    no_let_go "$run"
  }
  # dropped_log NAME COUNTS: the log of a run whose step was NOT taken: the
  # header, the summary (set for its time with the signed step, NOT taken:
  # move_started=0 move_refused=2, the cap never acting), the motion stop
  # never tripped, the operator's end, and the checker's verdict.
  dropped_log() {
    local name="$1" counts="$2"
    grep -q "$STEP_HEADER" "$OUT/$name.csv"
    grep -q '^# reply_paced: .* operator_end=1 ' "$OUT/$name.csv"
    pd_summary_of "$OUT/$name.csv" | grep -q "^# pd_summary: clamped_updates=0 move_started=0 move_t0=[0-9.]* engaged=1 engage_t=[0-9.]* move_amplitude=0.174532925 move_refused=2 limiter_clamped_rows=0 limiter_gated_rows=0$"
    stop_summary_of "$OUT/$name.csv" | grep -q "^# motion_stop_summary: $STOP_NONE armed=1 $STOP_MAX"
    python3 "$CHECK" --pd "$OUT/$name.csv" >"$OUT/$name.check"
    cat "$OUT/$name.check"
    grep -q "^elbow-PD log ok: .*, ended by the operator [0-9.]* s later, .*, elbow PD candidate A verified (anchor at release, engaged at t=[0-9.]* s; step not taken (not at rest: $counts counts away), decided at the row t=[0-9.]* s, the step of +0.174533 rad set for t=[0-9.]* s; velocity estimate default; max |pd_tau| [0-9.]* Nm, cap 1 Nm acted on 0 rows; limiter on joint 3: 0 clamped rows, 0 gated rows; motion stop armed, not tripped" \
      "$OUT/$name.check"
  }

  # D5: still but off the anchor: the emulated elbow carried +0.0874 rad
  # (57 counts, 5 degrees) over 0.3 s from 5.2 s of emulator time (about
  # 2 s after the release) and left there, at rest about 5.6 s before the
  # step's time: the step is NOT taken (57 counts away), the reference
  # stays at the anchor, and the feedback is the hold's law (8 x 57 counts
  # = -0.6995 Nm, under the cap) through the step's time with no jump.
  start_emu "$LINK14" "$OUT/emu14.log" --ramp 5:5.2:0.0874:0.3
  grep -q "^ramp on id 5: +0.0874 rad over 0.300 s, 5.200 s after torque-on in current mode" \
    "$OUT/emu14.log"
  place_servo "$LINK14" 5 1024
  set +e
  RUN=$( (sleep 4; echo; sleep 12; echo) | "$PD" --config "$CONFIG" \
    --port "$LINK14" "${LOOP[@]}" --joint elbow --level A --step positive \
    --log "$OUT/elbow_a_step_off.csv" --evaluation-time 25 35 2>&1)
  RC=$?
  set -e
  echo "$RUN"
  echo "$RUN" >"$OUT/elbow_a_step_off.txt"
  [ "$RC" -eq 0 ] || { echo "still-off step run failed (exit $RC)"; exit 1; }
  dropped_said "$RUN" 57
  dropped_log elbow_a_step_off 57
  dropped_rows "$OUT/elbow_a_step_off.csv" "$OUT/elbow_a_step_off.txt" 1 \
    still_off
  refused_by_float_modes "$OUT/elbow_a_step_off.csv" elbow
  echo "candidate A's step is NOT taken with the elbow at rest 57 counts off its anchor; the elbow holds there"

  # D6: moving at the step's time: the emulated elbow on its anchor's count
  # until a slow ramp (+0.03 rad, 20 counts, over 0.8 s: 2.5 counts per
  # 0.1 s) from 10.6 s of emulator time, about 0.3 s before the step's time
  # (inside its 0.5 s window, measured from the stamps by dropped_rows), and
  # still moving at it: the step is NOT taken.
  start_emu "$LINK15" "$OUT/emu15.log" --ramp 5:10.6:0.03:0.8
  grep -q "^ramp on id 5: +0.0300 rad over 0.800 s, 10.600 s after torque-on in current mode" \
    "$OUT/emu15.log"
  place_servo "$LINK15" 5 1024
  set +e
  RUN=$( (sleep 4; echo; sleep 12; echo) | "$PD" --config "$CONFIG" \
    --port "$LINK15" "${LOOP[@]}" --joint elbow --level A --step positive \
    --log "$OUT/elbow_a_step_moving.csv" --evaluation-time 25 35 2>&1)
  RC=$?
  set -e
  echo "$RUN"
  echo "$RUN" >"$OUT/elbow_a_step_moving.txt"
  [ "$RC" -eq 0 ] || { echo "moving step run failed (exit $RC)"; exit 1; }
  dropped_said "$RUN" "[0-9]*"
  dropped_log elbow_a_step_moving "[0-9]*"
  dropped_rows "$OUT/elbow_a_step_moving.csv" "$OUT/elbow_a_step_moving.txt" \
    1 moving
  echo "candidate A's step is NOT taken with the elbow moving at its time; the elbow holds"

  # D7: back in the band in time: the emulated elbow carried +0.0077 rad (5
  # counts) over 0.2 s from 5.2 s of emulator time and back by as much over
  # 0.2 s from 9.3 s (onto the anchor's count about 1.4 s before the step's
  # time), then carried as in D1 after the step: the step IS taken, with
  # D1's console, log and row checks (step_rows' returned: swing after the
  # return).
  start_emu "$LINK16" "$OUT/emu16.log" --ramp 5:5.2:0.0077:0.2 \
    --ramp 5:9.3:-0.0077:0.2 --ramp 5:10.95:0.17:0.2
  grep -q "^ramp on id 5: +0.0077 rad over 0.200 s, 5.200 s after torque-on in current mode" \
    "$OUT/emu16.log"
  grep -q "^ramp on id 5: -0.0077 rad over 0.200 s, 9.300 s after torque-on in current mode" \
    "$OUT/emu16.log"
  grep -q "^ramp on id 5: +0.1700 rad over 0.200 s, 10.950 s after torque-on in current mode" \
    "$OUT/emu16.log"
  place_servo "$LINK16" 5 1024
  set +e
  RUN=$( (sleep 4; echo; sleep 12; echo) | "$PD" --config "$CONFIG" \
    --port "$LINK16" "${LOOP[@]}" --joint elbow --level A --step positive \
    --log "$OUT/elbow_a_step_back.csv" --evaluation-time 25 35 2>&1)
  RC=$?
  set -e
  echo "$RUN"
  echo "$RUN" >"$OUT/elbow_a_step_back.txt"
  [ "$RC" -eq 0 ] || { echo "returned step run failed (exit $RC)"; exit 1; }
  step_said "$RUN" positive
  [ "$(echo "$RUN" | grep -c "^elbow reference step at t=[0-9.]* s: 10 degrees in the positive direction of joint 3, all at once; the forearm swings$")" -eq 1 ] || {
    echo "not one step line (returned)"; exit 1;
  }
  echo "$RUN" | grep -q "^elbow PD candidate A: the 1.00 Nm cap acted in [0-9]* updates; reference step of 10 degrees in the positive direction, in effect from t=[0-9.]* s$" || {
    echo "missing the returned step run's PD summary"; exit 1;
  }
  echo "$RUN" | grep -q "^  limiter on joint 3 (not the PD cap): command clamped on 0 rows, soft-limit gate on 0 rows$" || {
    echo "returned step run: the limiter acted on the elbow"; exit 1;
  }
  echo "$RUN" | grep -q "^run ended by the operator at t=.*NOT acceptance evidence" || {
    echo "returned step run: missing the operator-end message"; exit 1;
  }
  echo "$RUN" | grep -q "^RUN OVER: the verified shutdown completed; torque is off and the arm is limp$" || {
    echo "returned step run: missing the verified shutdown"; exit 1;
  }
  if echo "$RUN" | grep -q "MOTION STOP\|DEADMAN\|SHUTDOWN FAULT\|INCOMPLETE\|step refused\|NOT taken"; then
    echo "the returned step run did not end cleanly, or dropped its step"
    exit 1
  fi
  no_let_go "$RUN"
  grep -q "$STEP_HEADER" "$OUT/elbow_a_step_back.csv"
  grep -q '^# reply_paced: .* operator_end=1 ' "$OUT/elbow_a_step_back.csv"
  pd_summary_of "$OUT/elbow_a_step_back.csv" | grep -q "^# pd_summary: clamped_updates=[0-9]* move_started=1 move_t0=[0-9.]* engaged=1 engage_t=[0-9.]* move_amplitude=0.174532925 move_refused=0 limiter_clamped_rows=0 limiter_gated_rows=0$"
  stop_summary_of "$OUT/elbow_a_step_back.csv" | grep -q "^# motion_stop_summary: $STOP_NONE armed=1 $STOP_MAX"
  step_rows "$OUT/elbow_a_step_back.csv" "$OUT/elbow_a_step_back.txt" 1 \
    returned
  python3 "$CHECK" --pd "$OUT/elbow_a_step_back.csv" >"$OUT/elbow_a_step_back.check"
  cat "$OUT/elbow_a_step_back.check"
  grep -q '^elbow-PD log ok: .*, ended by the operator [0-9.]* s later, .*, elbow PD candidate A verified (anchor at release, engaged at t=[0-9.]* s; step of +0.174533 rad at t=[0-9.]* s, in force from the row at t=[0-9.]* s; velocity estimate default; max |pd_tau| 1.0000 Nm, cap 1 Nm acted on [0-9]* rows; limiter on joint 3: 0 clamped rows, 0 gated rows; motion stop armed, not tripped' \
    "$OUT/elbow_a_step_back.check"
  echo "candidate A's step is taken after the elbow came back onto its anchor's count more than 0.5 s before it"
  GOOD="$GOOD elbow_a_step_off elbow_a_step_moving elbow_a_step_back"

  # Phase T: candidate A following a recorded motion (--level A --track
  # FILE.zvs; elbow_pd::kTrack*): kTrackStartDelayS = 3 s after the marker
  # the home move to the motion's first frame (at most 0.25 rad/s), 1 s at
  # rest there, the motion (3.4 s with its rests), its last posture held.
  # Each run on a fresh emulator, the elbow placed as said; the emulated
  # servos do not move under current, so the elbow stays where it is placed
  # (or carried by a ramp) while the reference moves. The fixtures are
  # written here (track_fixture). The track's logs are read by greps and
  # track_rows, then (after T6a) by check_float_log.py --pd, pd_phases.py
  # and pd_track.py; they stay out of GOOD (their tampered copies are
  # refused here, after them).
  for kind in small far; do
    track_fixture "$OUT/track_$kind.zvs" "$kind"
  done
  TRACK_PD_HEADER='^# pd: joint=3 level=A kp=8 kd=0.25 cap_nm=1 vel_tau_s=0.003 vel_hyst_rad=0 vel_res_tau_s=0 ramp_s=0.5 motion=track amplitude_rad=[0-9.e-]* peak_speed_rad_s=[0-9.e-]* move_delay_s=3 anchor=release$'
  # track_run NAME LINK SECOND FIXTURE WINDOW [x7_pd options]: one track run
  # (an outer deadline of 25 s), the first ENTER 4 s after the launch (the
  # marker about 3.45 s into the run) and the second SECOND s after it (-:
  # none); RUN and RC are its result, its console also in NAME.txt.
  track_run() {
    local name="$1" link="$2" second="$3" fixture="$4" window="$5"
    local feed="sleep 4; echo"
    shift 5
    [ "$second" = - ] || feed="$feed; sleep $second; echo"
    set +e
    RUN=$(bash -c "$feed" | "$PD" --config "$CONFIG" --port "$link" \
      "${LOOP[@]}" --joint elbow --level A --track "$OUT/$fixture.zvs" "$@" \
      --log "$OUT/$name.csv" --evaluation-time "$window" 25 2>&1)
    RC=$?
    set -e
    echo "$RUN"
    echo "$RUN" >"$OUT/$name.txt"
    no_let_go "$RUN"
    grep -q '^# run_mode: elbow-pd$' "$OUT/$name.csv"
    grep -q "$TRACK_PD_HEADER" "$OUT/$name.csv" || {
      echo "$name: missing the track's \"# pd:\" line"; exit 1;
    }
  }
  # track_end NAME: the run ended by the operator's second ENTER and the
  # verified shutdown, exit 0, nothing else ending it.
  track_end() {
    local name="$1"
    [ "$RC" -eq 0 ] || { echo "$name: track run failed (exit $RC)"; exit 1; }
    echo "$RUN" | grep -q "^run ended by the operator at t=.*NOT acceptance evidence" || {
      echo "$name: missing the operator-end message"; exit 1;
    }
    echo "$RUN" | grep -q "^RUN OVER: the verified shutdown completed; torque is off and the arm is limp$" || {
      echo "$name: missing the verified shutdown"; exit 1;
    }
    if echo "$RUN" | grep -q "MOTION STOP\|DEADMAN\|SHUTDOWN FAULT\|INCOMPLETE"; then
      echo "$name: the run did not end cleanly"; exit 1
    fi
    grep -q '^# reply_paced: .* operator_end=1 ' "$OUT/$name.csv"
  }
  # track_said RUN SPEED: the instructions of a track run of the small
  # fixture whose speed stop is SPEED rad/s (as the texts write it): the
  # headline, candidate A's first sentence only, the track's block in
  # order, the step's end of the run with the track's effort limit, and the
  # speed stop alone; never the step's or the hold's own words, nor the
  # 30-degree displacement stop.
  track_said() {
    local run="$1" speed="$2" line
    for line in \
      "^elbow PD DEMONSTRATION on the reply-paced loop, candidate A, following a recorded motion (outer deadline 25 s).$" \
      "^From your first ENTER on, the elbow (joint 3, servo ID 5) is held where it is at that moment by a PD controller (candidate A: Kp 8.00 Nm/rad, Kd 0.25 Nm s/rad, its torque capped at 1.00 Nm); until then, and on every other joint throughout, the arm floats.$" \
      "^Unlike the gain levels, candidate A's feedback can reach 1.00 Nm and returns the forearm quickly once it moves (up to about 2 rad/s in simulation).$" \
      "^3 s after your first ENTER the elbow moves by itself, slowly (at most 0.25 rad/s), from where it is to the first posture of the recorded motion (joint 3 at -90.0 degrees), and rests there for 1 s.$" \
      "^Then it follows the recorded motion for 3.4 s (joint 3 between -90.0 and -82.0 degrees, at up to 0.15 rad/s) and holds the motion's last posture until the run ends.$" \
      "^The other six joints only float.$" \
      "^Keep your hands off the arm from the first ENTER on.$" \
      "^NOT ARRIVED: if in the last 0.5 s of that rest the elbow is more than 5 degrees from the first posture, or moves faster than 0.5 rad/s, the motion does not start; the elbow stays powered and holds where it is.$" \
      "^TRACK LOST: if on the way to the first posture or during the motion the elbow stays more than 20 degrees off its moving reference for 0.5 s, the track ends there; the elbow stays powered and holds where it is.$" \
      "^The motion's feedforward adds up to 1.00 Nm outside the feedback's cap, and the two together are bounded at 1.50 Nm.$" \
      "^With the elbow outside its limits at your first ENTER, or a move to the first posture too long for the window, the track is refused and the elbow just holds.$" \
      "^To end the run, do NOT take hold of the arm first. The elbow may still be pushing with up to 1.50 Nm (towards a posture it could not reach), and a touch can set the forearm moving.$" \
      "^Press ENTER a second time with the arm untouched: this asks the program to end the run and switch the torque off, and the whole arm goes limp when it does, normally within a moment, so stay ready for it. Only RUN OVER confirms that the torque is off: handle the arm freely only after it is printed, and treat the arm as powered if the program reports a shutdown fault instead (an ENTER within 1 s of another is ignored).$" \
      "^Without a second ENTER the run ends [0-9.]* s after the first; without any ENTER it ends 8 s after the start. A timeout also requests shutdown. Treat the arm as powered until RUN OVER confirms torque-off.$" \
      "^The run ends by itself, arm limp, if any arm joint moves faster than $speed rad/s averaged over 50 ms; nothing in this run stops it on how far a joint moves from where it is at your first ENTER.$" \
      "^release marker recorded (t=[0-9.]* s): to end the run press ENTER again WITHOUT touching the arm (it requests shutdown; treat the arm as powered until RUN OVER confirms torque-off); without it a timeout requests shutdown at t=[0-9.]* s$" \
      "^track: 301 frames 0.01 s apart (3.400 s with its rests), the elbow from -90.00 to -82.0[0-9] degrees (first -90.00, last -90.00), peak speed 0.1[0-9]* rad/s, peak acceleration 0.[0-9]* rad/s^2; sha256 [0-9a-f]\{64\}$"; do
      echo "$run" | grep -q -- "$line" || {
        echo "track run: missing the console line $line"; exit 1;
      }
    done
    # the track's block in this order, each line once
    local at=0 now
    for line in "^3 s after your first ENTER" "^Then it follows" \
        "^The other six" "^Keep your hands off" "^NOT ARRIVED: if" \
        "^TRACK LOST: if" "^The motion's feedforward" \
        "^With the elbow outside" "^To end the run, do NOT"; do
      [ "$(echo "$run" | grep -c -- "$line")" -eq 1 ] || {
        echo "track run: not one line $line"; exit 1;
      }
      now=$(echo "$run" | grep -n -- "$line" | cut -d: -f1)
      [ "$now" -gt "$at" ] || {
        echo "track run: the track's block out of order at $line"; exit 1;
      }
      at=$now
    done
    if echo "$run" | grep -q "take hold of the arm again\|hold the arm and press ENTER again\|limp in your hands\|limp at once\|PD level\|, level [0-9]\|(level [0-9]\|hold (no reference motion)\|reference step\|A return that fast\|30 degrees\|$STOP_SENTENCE"; then
      echo "track run: a hold's, a step's or a ladder's words, or the displacement stop"
      exit 1
    fi
  }
  # track_rows LOG CONSOLE FIXTURE KIND [EXTRA]: a track run's log and
  # console against its fixture and what the emulator did. KIND: done (T1;
  # EXTRA a hold's log at the same posture), not_arrived (T2 with T6b),
  # lost_motion (T3), lost_home (T4), refused1 (T5a), refused2 (T5b; EXTRA
  # the run's window), stop (T6a).
  track_rows() {
    python3 - "$@" <<'EOF'
import csv
import hashlib
import math
import os
import re
import sys

log, console, fixture, kind = sys.argv[1:5]
extra = sys.argv[5] if len(sys.argv) > 5 else None
text = open(log).read()
lines = text.splitlines()
rows = list(csv.DictReader(ln for ln in lines if not ln.startswith("#")))
said = open(console).read().splitlines()
n = len(rows)


def kv(line):
    return dict(tok.split("=", 1) for tok in line.split(":", 1)[1].split())


def rle(values):
    out = []
    for v in values:
        if not out or out[-1] != v:
            out.append(v)
    return out


# elbow_pd::kCandidateA's ramp and the kTrack* constants
# (crane_x7_tuning.hpp), JointPd::TrackFeedforward's default blend.
RAMP_S = 0.5
FF_ROTOR, FF_FRICTION, FF_BLEND, FF_LIMIT = 0.02, 0.2, 0.02, 1.0
EFFORT = 1.5
HOME_SPEED, HOME_ACCEL, HOME_REST = 0.25, 1.0, 1.0
LOSS = math.radians(20.0)
DURATION = 3.4  # the fixtures' 3 s with the spline's rests
SUM_TOL = 1e-6  # sums of %.9f columns (the task's figure)
Q_TOL = 2e-6  # two %.6f roundings
T_TOL = 1e-4  # %.4f row times against %.6f summary times
LINE_T_TOL = 0.005 + 1e-4  # a %.2f console time against a %.4f row time
SPEED_STOP = 2.0 if kind == "stop" else 4.0


def home_T(d):
    """JointPd::trackHomeDuration's formula (track_support.hpp)."""
    d = abs(d)
    return max(0.2, 15.0 / 8.0 * d / HOME_SPEED,
               math.sqrt(10.0 / math.sqrt(3.0) * d / HOME_ACCEL))


# The footer: the PD's, the track's and the motion stop's summaries.
assert lines[-3].startswith("# pd_summary: "), lines[-3]
assert lines[-2].startswith("# track_summary: "), lines[-2]
assert lines[-1].startswith("# motion_stop_summary: "), lines[-1]
pd_sum, trk, stop = kv(lines[-3]), kv(lines[-2]), kv(lines[-1])
assert list(trk) == (
    "set refused state t_start home_T motion_t0 arrival_joint "
    "arrival_by_speed arrival_value arrival_t loss_joint loss_error "
    "loss_since loss_t bad_sample ff_clamped_updates "
    "effort_clamped_updates").split(), list(trk)
# The header: "# track:" right after "# pd:", with the file's hash and
# never its name; the motion stop without a displacement limit.
k_pd = next(i for i, ln in enumerate(lines) if ln.startswith("# pd: "))
pd_hdr = kv(lines[k_pd])
assert lines[k_pd + 1].startswith("# track: "), lines[k_pd + 1]
hdr = kv(lines[k_pd + 1])
assert list(hdr) == (
    "file_sha256 frames frame_dt_s duration_s speed smooth_window "
    "smooth_passes rest_frames first_rad last_rad min_rad max_rad "
    "peak_speed_rad_s peak_accel_rad_s2 start_delay_s home_peak_speed_rad_s "
    "home_peak_accel_rad_s2 home_rest_s arrival_tol_rad arrival_dwell_s "
    "arrival_speed_rad_s loss_error_rad loss_time_s ff_model ff_rotor_kgm2 "
    "ff_friction_nm ff_blend_rad_s ff_limit_nm effort_limit_nm "
    "speed_stop_rad_s tail_s ff_load_lift ff_load_lower").split(), list(hdr)
assert hdr["file_sha256"] == hashlib.sha256(open(fixture, "rb").read()) \
    .hexdigest(), hdr["file_sha256"]
name = os.path.basename(fixture)
assert os.path.splitext(name)[0] not in text, f"the log names {name}"
want = {"frames": 301, "frame_dt_s": 0.01, "duration_s": DURATION,
        "speed": 1, "smooth_window": 5, "smooth_passes": 3,
        "rest_frames": 20, "start_delay_s": 3,
        "home_peak_speed_rad_s": HOME_SPEED,
        "home_peak_accel_rad_s2": HOME_ACCEL, "home_rest_s": HOME_REST,
        "arrival_tol_rad": math.radians(5.0), "arrival_dwell_s": 0.5,
        "arrival_speed_rad_s": 0.5, "loss_error_rad": LOSS,
        "loss_time_s": 0.5, "ff_model": 1, "ff_rotor_kgm2": FF_ROTOR,
        "ff_friction_nm": FF_FRICTION, "ff_blend_rad_s": FF_BLEND,
        "ff_limit_nm": FF_LIMIT, "effort_limit_nm": EFFORT,
        "speed_stop_rad_s": SPEED_STOP, "tail_s": 1, "ff_load_lift": 0,
        "ff_load_lower": 0}
for key, value in want.items():
    assert abs(float(hdr[key]) - value) <= 1e-8, (key, hdr[key], value)
first, last = float(hdr["first_rad"]), float(hdr["last_rad"])
lo, hi = float(hdr["min_rad"]), float(hdr["max_rad"])
assert abs(first + math.pi / 2) <= 1e-8, first
assert abs(float(pd_hdr["amplitude_rad"]) - (hi - lo)) <= 1e-8, pd_hdr
assert pd_hdr["peak_speed_rad_s"] == hdr["peak_speed_rad_s"], pd_hdr
ms = next(ln for ln in lines if ln.startswith("# motion_stop: "))
assert ms == ("# motion_stop: displacement_rad=none speed_rad_s=%g "
              "speed_window_s=0.05 joints=0-6 from=release" % SPEED_STOP), ms
said_track = [ln for ln in said if ln.startswith("track: ")]
assert len(said_track) == 1 and said_track[0].endswith(
    "; sha256 " + hdr["file_sha256"]), said_track
# The nine columns right after pd_clamped, the last ones of the row.
cols = list(rows[0])
k_c = cols.index("pd_clamped")
assert cols[k_c + 1:] == [
    "pd_ddq_ref", "pd_ff_model", "pd_ff_rotor", "pd_ff_friction",
    "pd_tau_ff", "pd_ff_clamped", "pd_tau_applied", "pd_effort_clamped",
    "pd_track_state"], cols[k_c:]
k_marker = next(k for k, r in enumerate(rows) if r["released"] == "1")
e = k_marker + 1
t_marker = float(rows[k_marker]["t"])
t_e = float(pd_sum["engage_t"])
assert abs(float(rows[e]["t"]) - t_e) <= T_TOL, (rows[e]["t"], t_e)
anchor = float(rows[e]["q3"])
state = [int(r["pd_track_state"]) for r in rows]
assert all(0 <= s <= 7 for s in state), set(state)
assert not any(state[:e + 1]), "a track state through the engaging row"
# Every row: the torque added to gravity the sum of the feedback and the
# feedforward bounded at the effort limit; the feedforward (after the gain
# ramp) the sum of its three terms bounded at its own limit; the rotor's
# term its inertia times the reference's acceleration; and the flags and
# counts of both bounds.
for r in rows:
    tau, ff = float(r["pd_tau"]), float(r["pd_tau_ff"])
    applied, s = float(r["pd_tau_applied"]), tau + ff
    assert abs(applied - min(EFFORT, max(-EFFORT, s))) <= SUM_TOL, (
        f"t={r['t']}: pd_tau_applied {applied} is not the bounded sum of "
        f"pd_tau {tau} and pd_tau_ff {ff}")
    if abs(abs(s) - EFFORT) > SUM_TOL:
        assert r["pd_effort_clamped"] == ("1" if abs(s) > EFFORT else "0"), (
            r["t"], s, r["pd_effort_clamped"])
    assert abs(float(r["pd_ff_rotor"]) - FF_ROTOR * float(r["pd_ddq_ref"])) \
        <= SUM_TOL, (r["t"], r["pd_ff_rotor"], r["pd_ddq_ref"])
    if float(r["t"]) >= t_e + RAMP_S:
        terms = (float(r["pd_ff_model"]) + float(r["pd_ff_rotor"])
                 + float(r["pd_ff_friction"]))
        assert abs(ff - min(FF_LIMIT, max(-FF_LIMIT, terms))) <= SUM_TOL, (
            f"t={r['t']}: pd_tau_ff {ff} is not the bounded sum {terms} of "
            "its terms")
        if abs(abs(terms) - FF_LIMIT) > SUM_TOL:
            assert r["pd_ff_clamped"] == (
                "1" if abs(terms) > FF_LIMIT else "0"), (r["t"], terms)
effort_rows = sum(r["pd_effort_clamped"] == "1" for r in rows)
ff_rows = sum(r["pd_ff_clamped"] == "1" for r in rows)
assert int(trk["effort_clamped_updates"]) == effort_rows, (trk, effort_rows)
assert int(trk["ff_clamped_updates"]) == ff_rows, (trk, ff_rows)
assert trk["bad_sample"] == "0", trk


def find(pattern):
    hits = [i for i, ln in enumerate(said) if re.fullmatch(pattern, ln)]
    assert len(hits) == 1, (pattern, [said[i] for i in hits])
    return hits[0]


# The starts of the console's track lines (the instructions' "NOT ARRIVED:
# if ..." and "TRACK LOST: if ..." are not among them).
STARTS = {
    "set": r"elbow track set \(", "home": r"elbow home move started at ",
    "wait": r"elbow reference on the motion's first posture at ",
    "go": r"elbow motion started at ",
    "over": r"elbow motion (?:over|ended) at ",
    "not_arrived": r"elbow NOT ARRIVED at ", "lost": r"elbow TRACK LOST at ",
    "refused": r"elbow track (?:refused|NOT set) \(", "stop": r"MOTION STOP",
    "track_line": r"  track: ",
}


def absent(*names):
    for name in names:
        hits = [ln for ln in said if re.match(STARTS[name], ln)]
        assert not hits, (name, hits)


def first_row(s):
    return next(k for k in range(n) if state[k] == s)


def line_at(i, k):
    """The console line i's time is row k's."""
    t = float(re.search(r"t=([0-9.]+) s", said[i]).group(1))  # the first
    assert abs(t - float(rows[k]["t"])) <= LINE_T_TOL, (said[i], rows[k]["t"])


def held_from(k0):
    """From row k0 on the reference is row k0's reading, at rest."""
    off = [k for k in range(k0, n) if rows[k]["pd_q_ref"] != rows[k0]["q3"]
           or float(rows[k]["pd_dq_ref"]) != 0.0
           or float(rows[k]["pd_ddq_ref"]) != 0.0]
    assert not off, f"the reference left the reading at t={rows[off[0]]['t']}"


SET = (r"elbow track set \(t=[0-9.]+ s\): a home move of ([0-9.]+) degrees"
       r"(?: in the (positive|negative) direction of joint 3 \(the elbow "
       r"(?:straightens|bends further)\))? to the motion's first posture, "
       r"over ([0-9.]+) s from t=([0-9.]+) s; the motion would start at "
       r"t=([0-9.]+) s")
HOME = (r"elbow home move started at t=[0-9.]+ s: ([0-9.]+) degrees to the "
        r"motion's first posture over ([0-9.]+) s")
WAIT = (r"elbow reference on the motion's first posture at t=[0-9.]+ s: "
        r"waiting 1 s at rest before the motion")
GO = (r"elbow motion started at t=[0-9.]+ s \(the elbow read ([+-][0-9.]+) "
      r"degrees from its first posture\): it follows the recorded motion "
      r"for 3\.40 s")
OVER = (r"elbow motion over at t=[0-9.]+ s: the elbow holds the motion's "
        r"last posture")
NOT_ARRIVED = (r"elbow NOT ARRIVED at t=[0-9.]+ s: the elbow read "
               r"([+-][0-9.]+) degrees from the motion's first posture at "
               r"t=([0-9.]+) s \(more than the 5 degrees allowed\); there is "
               r"no motion, and the elbow keeps holding where it is, powered")
LOST = (r"elbow TRACK LOST at t=[0-9.]+ s: the elbow was ([0-9.]+) degrees "
        r"off its moving reference, more than 20 degrees since "
        r"t=([0-9.]+) s; the track ends, and the elbow keeps holding where "
        r"it is, powered")
CAP = r"elbow PD candidate A: the 1\.00 Nm cap acted in ([0-9]+) updates; "
TRACK_LINE = (r"  track: home move of ([0-9.]+) s from t=([0-9.]+) s; the "
              r"feedforward's 1\.00 Nm bound acted in ([0-9]+) updates, the "
              r"1\.50 Nm effort limit in ([0-9]+)")


def summary(rest):
    m = re.fullmatch(CAP + rest, said[find(CAP + rest)])
    assert m.group(1) == pd_sum["clamped_updates"], (m.group(1), pd_sum)
    return m


def was_set():
    """The track set at the engaging row: its line, its summary and the
    PD summary's second line agree with the home move from the anchor."""
    assert trk["set"] == "1" and trk["refused"] == "0", trk
    t_start, T = float(trk["t_start"]), float(trk["home_T"])
    assert abs(t_start - (t_marker + 3.0)) <= T_TOL, (t_start, t_marker)
    assert abs(T - home_T(first - anchor)) <= 1e-5, (T, first, anchor)
    i = find(SET)
    m = re.fullmatch(SET, said[i])
    line_at(i, e)
    assert abs(float(m.group(1)) - math.degrees(abs(first - anchor))) \
        <= 0.05 + 1e-6, (said[i], first, anchor)
    if m.group(2):
        assert m.group(2) == ("positive" if first > anchor else "negative")
    assert abs(float(m.group(3)) - T) <= 0.005 + 1e-6, said[i]
    assert abs(float(m.group(4)) - t_start) <= 0.005 + 1e-6, said[i]
    assert abs(float(m.group(5)) - (t_start + T + HOME_REST)) <= 0.005 + 1e-6
    m = re.fullmatch(TRACK_LINE, said[find(TRACK_LINE)])
    assert abs(float(m.group(1)) - T) <= 0.005 + 1e-6
    assert abs(float(m.group(2)) - t_start) <= 0.005 + 1e-6
    assert (m.group(3), m.group(4)) == (trk["ff_clamped_updates"],
                                        trk["effort_clamped_updates"])
    # the home move from the first update after t_start
    k2 = first_row(2)
    assert float(rows[k2]["t"]) > t_start - T_TOL and \
        float(rows[k2 - 1]["t"]) <= t_start + T_TOL, rows[k2]["t"]
    i = find(HOME)
    line_at(i, k2)
    m = re.fullmatch(HOME, said[i])
    assert abs(float(m.group(1)) - math.degrees(abs(first - anchor))) \
        <= 0.05 + 1e-6 and abs(float(m.group(2)) - T) <= 0.005 + 1e-6, said[i]
    return t_start, T, k2


order = []
if kind == "done":
    # T1: on the first frame, followed to the end, the last posture held.
    assert rle(state) == [0, 1, 2, 3, 4, 5], rle(state)
    t_start, T, k2 = was_set()
    k3, k4, k5 = first_row(3), first_row(4), first_row(5)
    order = [find(SET), find(HOME), find(WAIT), find(GO), find(OVER)]
    line_at(order[2], k3)
    line_at(order[3], k4)
    line_at(order[4], k5)
    m = re.fullmatch(GO, said[order[3]])
    assert abs(float(m.group(1))) <= 0.005, said[order[3]]
    absent("not_arrived", "lost", "refused", "stop")
    assert trk["state"] == "5" and trk["arrival_joint"] == "-1" \
        and trk["arrival_by_speed"] == "0" and trk["loss_joint"] == "-1", trk
    assert abs(float(rows[k4]["t"]) - float(trk["motion_t0"])) <= T_TOL
    assert float(rows[k5]["t"]) - float(trk["motion_t0"]) \
        >= DURATION - T_TOL, (rows[k5]["t"], trk["motion_t0"])
    summary(r"recorded motion followed from t=([0-9.]+) s to its end, then "
            r"its last posture held")
    # The elbow on the first frame on every row; the reference within 10
    # degrees of it on every row, the last frame from the end on.
    assert abs(float(rows[0]["q3"]) - first) <= Q_TOL, rows[0]["q3"]
    assert all(r["q3"] == rows[0]["q3"] for r in rows), "the elbow moved"
    far = max(abs(float(r["pd_q_ref"]) - first) for r in rows)
    assert 0.1 < far <= math.radians(10.0), far
    assert all(abs(float(rows[k]["pd_q_ref"]) - last) <= Q_TOL
               and float(rows[k]["pd_dq_ref"]) == 0.0 for k in range(k5, n))
    # Every other joint's request the hold's at the same posture (the
    # model's feedforward is the elbow's alone).
    hold = list(csv.DictReader(
        ln for ln in open(extra).read().splitlines()
        if not ln.startswith("#")))
    Q = [f"q{j}" for j in range(8)]
    others = [j for j in range(8) if j != 3]
    # per posture, the hold's distinct requests of the other joints (each
    # with a row's time, for the message)
    ref = {}
    for h in hold:
        key = tuple(h[c] for c in Q)
        taus = tuple(h[f"tau_request{j}"] for j in others)
        ref.setdefault(key, {}).setdefault(taus, h["t"])
    for r in rows:
        same = ref.get(tuple(r[c] for c in Q))
        assert same, f"t={r['t']}: no hold row at this posture"
        for taus, t_h in same.items():
            for j, h_tau in zip(others, taus):
                c = f"tau_request{j}"
                assert abs(float(r[c]) - float(h_tau)) <= SUM_TOL, (
                    f"t={r['t']}: {c} {r[c]}, the hold's {h_tau} at t={t_h}")
    n_hold = sum(tuple(h[c] for c in Q) == tuple(rows[0][c] for c in Q)
                 for h in hold)
    print(f"T1: {n} rows, the reference up to {math.degrees(far):.2f} "
          f"degrees from the first frame; the other joints' requests equal "
          f"the hold's at the same posture ({n_hold} hold rows); effort "
          f"bound on {effort_rows} rows, the feedforward's on {ff_rows}")
elif kind == "not_arrived":
    # T2: placed 8 degrees off, the elbow never arrives; with T6b.
    assert rle(state) == [0, 1, 2, 3, 6], rle(state)
    t_start, T, k2 = was_set()
    k3, k6 = first_row(3), first_row(6)
    order = [find(SET), find(HOME), find(WAIT), find(NOT_ARRIVED)]
    line_at(order[2], k3)
    line_at(order[3], k6)
    absent("go", "over", "lost", "refused", "stop")
    assert trk["state"] == "6" and trk["arrival_joint"] == "3" \
        and trk["arrival_by_speed"] == "0" and trk["loss_joint"] == "-1" \
        and trk["motion_t0"] == "-1", trk
    off = float(trk["arrival_value"])
    assert abs(off - (anchor - first)) <= Q_TOL and off > math.radians(5.0), (
        off, anchor, first)
    t_arr = float(trk["arrival_t"])
    assert t_start + T + HOME_REST - 0.5 - T_TOL <= t_arr \
        <= float(rows[k6]["t"]) + T_TOL, (t_arr, t_start, T)
    m = re.fullmatch(NOT_ARRIVED, said[order[3]])
    assert abs(float(m.group(1)) - math.degrees(off)) <= 0.005 + 1e-6
    assert abs(float(m.group(2)) - t_arr) <= 0.005 + 1e-6
    summary(r"NOT ARRIVED \(too far from the first posture at t=([0-9.]+) "
            r"s\), no motion; the elbow was held where it was")
    held_from(k6)
    # T6b: joint 4 carried 35 degrees after the release, slowly, with no
    # motion stop (a track run has no displacement limit).
    assert stop["stopped"] == "0" and stop["kind"] == "none", stop
    disp = [float(v) for v in stop["max_displacement_rad"].split(",")]
    moved = float(rows[-1]["q4"]) - float(rows[e]["q4"])
    assert moved > 0.6 and disp[4] >= moved - Q_TOL \
        and disp[4] > math.radians(30.0), (moved, disp)
    print(f"T2: NOT ARRIVED {math.degrees(off):+.2f} degrees off, held on "
          f"the deciding row's reading over {n - k6} rows; joint 4 carried "
          f"{math.degrees(moved):.1f} degrees from the release posture "
          "with no motion stop")
elif kind in ("lost_motion", "lost_home"):
    t_start, T, k2 = was_set()
    k7 = first_row(7)
    if kind == "lost_motion":
        assert rle(state) == [0, 1, 2, 3, 4, 7], rle(state)
        k4 = first_row(4)
        order = [find(SET), find(HOME), find(WAIT), find(GO), find(LOST)]
        line_at(order[3], k4)
        absent("over", "not_arrived", "refused", "stop")
        assert float(trk["motion_t0"]) <= float(trk["loss_since"]), trk
        # the feedback at its cap while the motion pulled away, before
        # the hold, and the feedforward on top of it: the torque applied
        # is above the cap and inside the effort limit. (With the friction
        # level at 0.5 Nm the limit itself was reached here; at 0.2 Nm a
        # motion the app accepts cannot reach it on this joint, and the
        # limit's clamp is JointPd's unit tests' to show.)
        capped = [k for k in range(k4, k7) if rows[k]["pd_clamped"] == "1"]
        assert capped, "the feedback never at its cap before the hold"
        top = max(abs(float(rows[k]["pd_tau_applied"])) for k in capped)
        assert 1.0 < top <= EFFORT + SUM_TOL, top
        assert trk["effort_clamped_updates"] == "0", trk
        reached = (f"; the feedback at its cap on {len(capped)} rows before "
                   f"it, the torque applied up to {top:.4f} Nm")
    else:
        assert rle(state) == [0, 1, 2, 7], rle(state)
        order = [find(SET), find(HOME), find(LOST)]
        absent("wait", "go", "over", "not_arrived", "refused", "stop")
        assert trk["motion_t0"] == "-1", trk
        assert float(trk["loss_since"]) < t_start + T, (trk, t_start, T)
        reached = ""
    line_at(order[-1], k7)
    assert trk["state"] == "7" and trk["loss_joint"] == "3" \
        and trk["arrival_joint"] == "-1", trk
    error, since, t_loss = (float(trk["loss_error"]),
                            float(trk["loss_since"]), float(trk["loss_t"]))
    assert abs(error) > LOSS and t_loss - since >= 0.5 - 1e-6, trk
    assert abs(float(rows[k7]["t"]) - t_loss) <= T_TOL, (rows[k7]["t"], trk)
    m = re.fullmatch(LOST, said[order[-1]])
    assert abs(float(m.group(1)) - math.degrees(abs(error))) <= 0.05 + 1e-6
    assert abs(float(m.group(2)) - since) <= 0.005 + 1e-6
    summary(r"TRACK LOST at t=([0-9.]+) s \(([0-9.]+) degrees off its "
            r"reference since t=([0-9.]+) s\); the elbow was held where it "
            r"was")
    held_from(k7)
    print(f"{kind}: TRACK LOST {math.degrees(abs(error)):.1f} degrees off "
          f"since t={since:.3f} s, held on the deciding row's reading over "
          f"{n - k7} rows{reached}")
elif kind in ("refused1", "refused2"):
    # T5: refused at the marker: no track, the anchor held to the end.
    assert rle(state) == [0], rle(state)
    assert trk["set"] == "0" and trk["refused"] == kind[-1] \
        and trk["state"] == "0" and trk["t_start"] == "-1" \
        and trk["home_T"] == "-1" and trk["motion_t0"] == "-1" \
        and trk["arrival_joint"] == "-1" and trk["loss_joint"] == "-1" \
        and trk["ff_clamped_updates"] == "0" \
        and trk["effort_clamped_updates"] == "0", trk
    absent("set", "home", "wait", "go", "over", "not_arrived", "lost",
           "stop", "track_line")
    held_from(e)
    if kind == "refused1":
        i = find(r"elbow track refused \(t=[0-9.]+ s\): at the release "
                 r"posture joint 3 is at (-?[0-9.]+) rad, outside its limits "
                 r"\[(-?[0-9.]+), (-?[0-9.]+)\]; the elbow is held there, "
                 r"with no motion")
        m = re.search(r"is at (-?[0-9.]+) rad, outside its limits "
                      r"\[(-?[0-9.]+), (-?[0-9.]+)\]", said[i])
        a, lim_lo, lim_hi = (float(g) for g in m.groups())
        assert abs(a - anchor) <= 0.0005 + 1e-6 and anchor > lim_hi + 0.01, (
            said[i], anchor)
        summary(r"track REFUSED \(the elbow outside its limits at the "
                r"release posture; it was held there\)")
        print(f"T5a: refused at the marker, the anchor {anchor:.4f} rad "
              f"outside the upper limit {lim_hi}; held over {n - e} rows")
    else:
        window = float(extra)
        i = find(r"elbow track refused \(t=[0-9.]+ s\): from the release "
                 r"posture the home move \(([0-9.]+) degrees\) takes "
                 r"([0-9.]+) s, and the track would need a window of "
                 r"([0-9.]+) s, more than this run's ([0-9.]+) s; the elbow "
                 r"is held there, with no motion")
        m = re.search(r"move \(([0-9.]+) degrees\) takes ([0-9.]+) s, and "
                      r"the track would need a window of ([0-9.]+) s, more "
                      r"than this run's ([0-9.]+) s", said[i])
        T = home_T(first - anchor)
        need = 3.0 + T + HOME_REST + DURATION + 1.0
        assert abs(float(m.group(1)) - math.degrees(abs(first - anchor))) \
            <= 0.05 + 1e-6, said[i]
        assert abs(float(m.group(2)) - T) <= 0.005 + 1e-6, (said[i], T)
        assert abs(float(m.group(3)) - need) <= 0.005 + 1e-6, (said[i], need)
        # (the window as %g: six significant digits)
        assert abs(float(m.group(4)) - window) <= 1e-5 * window \
            and need > window, said[i]
        summary(r"track REFUSED \(from the release posture the home move "
                r"and the motion did not fit in the window; the elbow was "
                r"held there\)")
        print(f"T5b: refused at the marker, a window of {need:.3f} s needed "
              f"(home move {T:.3f} s), {window} s given; held over "
              f"{n - e} rows")
    line_at(i, e)
elif kind == "stop":
    # T6a: the speed stop at --speed-stop 2 during the rest.
    assert rle(state) == [0, 1, 2, 3], rle(state)
    t_start, T, k2 = was_set()
    order = [find(SET), find(HOME), find(WAIT)]
    absent("go", "not_arrived", "lost", "refused")
    assert trk["state"] == "3" and trk["motion_t0"] == "-1", trk
    assert stop["stopped"] == "1" and stop["kind"] == "speed" \
        and stop["joint"] == "3" and stop["limit"] == "2.000000", stop
    assert abs(float(stop["t"]) - float(rows[-1]["t"])) <= T_TOL, stop
    summary(r"track set for t=([0-9.]+) s; the run ended before the motion")
    print(f"T6a: the speed stop at t={stop['t']} s ({stop['value']} rad/s, "
          "limit 2), during the rest on the first frame")
else:
    raise SystemExit(f"unknown kind {kind}")
assert order == sorted(order), order
EOF
  }

  # T1: the elbow placed on the motion's first frame (-pi/2, 1024 pulses);
  # the small motion (8 degrees, inside the 20-degree loss watch) followed
  # to its end with the elbow where it was placed, then the operator's end
  # (the second ENTER 10 s after the first: the motion over about 7.6 s
  # after the marker). The other joints' requests are compared with C1's
  # hold (elbow_a.csv), whose first rows have the same posture.
  start_emu "$LINK17" "$OUT/emu17.log"
  place_servo "$LINK17" 5 1024
  track_run elbow_track "$LINK17" 10 track_small 12
  track_end elbow_track
  track_said "$RUN" 4.0
  echo "$RUN" | grep -q "^  limiter on joint 3 (not the PD cap): command clamped on 0 rows, soft-limit gate on 0 rows$" || {
    echo "T1: the limiter acted on the elbow"; exit 1;
  }
  track_rows "$OUT/elbow_track.csv" "$OUT/elbow_track.txt" \
    "$OUT/track_small.zvs" done "$OUT/elbow_a.csv"
  echo "candidate A follows a recorded motion to its end and holds its last posture"

  # T2 (and T6b): the elbow placed 8 degrees off the first frame (1115
  # pulses, the straightening side): the home move takes the reference
  # there, the elbow stays: NOT ARRIVED (by position) at the end of the
  # rest, about 5.05 s after the marker. Joint 4 (id 6) carried 35 degrees
  # over 2.5 s from 4.0 s of emulator time (after the release, about 0.24
  # rad/s): past the 30 degrees that stop every other x7_pd run, and no
  # motion stop here.
  start_emu "$LINK18" "$OUT/emu18.log" --ramp 6:4.0:0.6108652382:2.5
  grep -q "^ramp on id 6: +0.6109 rad over 2.500 s, 4.000 s after torque-on in current mode" \
    "$OUT/emu18.log"
  place_servo "$LINK18" 5 1115
  track_run elbow_track_far "$LINK18" 7 track_small 12
  track_end elbow_track_far
  stop_summary_of "$OUT/elbow_track_far.csv" | grep -q "^# motion_stop_summary: $STOP_NONE armed=1 $STOP_MAX"
  track_rows "$OUT/elbow_track_far.csv" "$OUT/elbow_track_far.txt" \
    "$OUT/track_small.zvs" not_arrived
  echo "a track whose first posture is not reached: NOT ARRIVED, the elbow held, powered; a 35-degree carry of another joint does not stop a track run"

  # T3: the far motion (40 degrees away over 1.5 s) with the elbow placed
  # on its first frame: the reference leaves the elbow behind, more than
  # 20 degrees for 0.5 s: TRACK LOST during the motion, about 5.65 s after
  # the marker.
  start_emu "$LINK19" "$OUT/emu19.log"
  place_servo "$LINK19" 5 1024
  track_run elbow_track_lost "$LINK19" 8 track_far 12
  track_end elbow_track_lost
  track_rows "$OUT/elbow_track_lost.csv" "$OUT/elbow_track_lost.txt" \
    "$OUT/track_far.zvs" lost_motion
  echo "a track left behind during the motion: TRACK LOST, the elbow held, powered"

  # T4: the elbow placed 30 degrees off the first frame (1365 pulses): the
  # home move (about 3.92 s; the window 15 s fits it) leaves it behind:
  # TRACK LOST during the home move, about 5.9 s after the marker.
  start_emu "$LINK20" "$OUT/emu20.log"
  place_servo "$LINK20" 5 1365
  track_run elbow_track_home "$LINK20" 8.5 track_small 15
  track_end elbow_track_home
  track_rows "$OUT/elbow_track_home.csv" "$OUT/elbow_track_home.txt" \
    "$OUT/track_small.zvs" lost_home
  echo "a track left behind during the home move: TRACK LOST, the elbow held, powered"

  # T5a: the anchor outside the servo's soft limits. The elbow's upper
  # limit register at 1365 pulses (-60 degrees: the small motion's column,
  # up to -82 degrees, keeps its 10 degrees of clearance), the elbow placed
  # at 1024 (inside) and carried +40 degrees over 1 s from 0.5 s of
  # emulator time, before the marker: at the release it is outside, and the
  # track is refused.
  start_emu "$LINK21" "$OUT/emu21.log" --ramp 5:0.5:0.6981317008:1.0
  grep -q "^ramp on id 5: +0.6981 rad over 1.000 s, 0.500 s after torque-on in current mode" \
    "$OUT/emu21.log"
  place_servo "$LINK21" 5 1024
  "$INSPECT" --port "$LINK21" write 5 max_position_limit 1365 >/dev/null
  track_run elbow_track_outside "$LINK21" 3 track_small 12
  track_end elbow_track_outside
  track_rows "$OUT/elbow_track_outside.csv" "$OUT/elbow_track_outside.txt" \
    "$OUT/track_small.zvs" refused1
  echo "a track whose release posture is outside the soft limits is refused; the elbow holds"

  # T5b: a window too short for the home move from the release posture.
  # The smallest window the CLI accepts for this motion, read from its own
  # refusal (before any bus contact), and the elbow placed 30 degrees off
  # (1365 pulses): the home move of about 3.92 s does not fit.
  set +e
  WHY=$("$PD" --config "$CONFIG" --port /nonexistent-rtctrl-port \
    "${LOOP[@]}" --joint elbow --level A --track "$OUT/track_small.zvs" \
    --log "$OUT/never.csv" --evaluation-time 5 25 2>&1)
  RC=$?
  set -e
  [ "$RC" -ne 0 ] && [ ! -e "$OUT/never.csv" ] || {
    echo "T5b: the short window was not refused before the log"; exit 1;
  }
  MIN_WINDOW=$(echo "$WHY" | sed -n 's/^x7_pd --track: this motion needs an evaluation window of at least \([0-9.]*\) s .*/\1/p')
  [ -n "$MIN_WINDOW" ] || { echo "T5b: no window in: $WHY"; exit 1; }
  start_emu "$LINK22" "$OUT/emu22.log"
  place_servo "$LINK22" 5 1365
  track_run elbow_track_short "$LINK22" 3 track_small "$MIN_WINDOW"
  track_end elbow_track_short
  track_rows "$OUT/elbow_track_short.csv" "$OUT/elbow_track_short.txt" \
    "$OUT/track_small.zvs" refused2 "$MIN_WINDOW"
  echo "a track whose home move does not fit the window ($MIN_WINDOW s, the smallest accepted) is refused; the elbow holds"

  # T6a: --speed-stop 2, the elbow on the first frame and moved 0.4 rad in
  # 0.1 s (4 rad/s) from 6.35 s of emulator time: during the rest on the
  # first frame (from about 3.2 to 4.2 s after the marker), and in its
  # first half second, before the arrival watch's dwell begins. (From
  # 6.6 s the stop fell within some 30 ms of the dwell's first update, on
  # either side of it from run to run, and the checker's text for the log
  # differs by whether the watch recorded a reading first.) The speed stop
  # ends the run (exit 1), with the track's limits in every text.
  start_emu "$LINK23" "$OUT/emu23.log" --ramp 5:6.35:0.4:0.1
  grep -q "^ramp on id 5: +0.4000 rad over 0.100 s, 6.350 s after torque-on in current mode" \
    "$OUT/emu23.log"
  place_servo "$LINK23" 5 1024
  track_run elbow_track_stop "$LINK23" - track_small 12 --speed-stop 2
  [ "$RC" -eq 1 ] || { echo "T6a: expected exit 1 (the motion stop), got $RC"; exit 1; }
  track_said "$RUN" 2.0
  echo "$RUN" | grep -q "^  The PD and the gravity support are off: torque is off on every servo and the arm is limp.$" || {
    echo "T6a: missing the closing block's shutdown line"; exit 1;
  }
  echo "$RUN" | grep -q "^  The log $OUT/elbow_track_stop.csv is kept; its last row is the sample that tripped the stop, and its last line the motion_stop_summary.$" || {
    echo "T6a: missing the closing block's log line"; exit 1;
  }
  echo "$RUN" | grep -q "^An unsuccessful run (NOT a completed demonstration).$" || {
    echo "T6a: missing the closing block's verdict"; exit 1;
  }
  echo "$RUN" | grep -q "^RUN OVER: the verified shutdown completed; torque is off and the arm is limp$" || {
    echo "T6a: missing the verified shutdown"; exit 1;
  }
  if echo "$RUN" | grep -q "window complete\|^run ended by the operator\|INCOMPLETE"; then
    echo "T6a: the run ended otherwise than by the motion stop"; exit 1
  fi
  [ "$(echo "$RUN" | grep -c "^MOTION STOP (t=[0-9.]* s): joint 3 moved at [0-9.]* rad/s over 50 ms (limit 2.0 rad/s); the run ends and the arm goes limp.$")" -eq 1 ] || {
    echo "T6a: not one MOTION STOP line in the tripping cycle"; exit 1;
  }
  [ "$(echo "$RUN" | grep -c "^MOTION STOP ended this run at t=[0-9.]* s, [0-9.]* s after the release marker: joint 3 moved at [0-9.]* rad/s over at least 50 ms (limit 2.0 rad/s).$")" -eq 1 ] || {
    echo "T6a: not one closing MOTION STOP line"; exit 1;
  }
  stop_summary_of "$OUT/elbow_track_stop.csv" | grep -q "^# motion_stop_summary: stopped=1 kind=speed joint=3 value=[0-9.]* limit=2.000000 t=[0-9.]* armed=1 $STOP_MAX"
  track_rows "$OUT/elbow_track_stop.csv" "$OUT/elbow_track_stop.txt" \
    "$OUT/track_small.zvs" stop
  echo "a track run's speed stop (--speed-stop 2) ends the run by the verified shutdown, exit 1"

  # T5c: refused right after the activation, against the servo's own
  # limits. The elbow's upper limit register at 1195 pulses (-74.97
  # degrees): the small motion's column, up to -82.0 degrees, keeps less
  # than the 10 degrees of clearance a track needs from it (the model's
  # limit, 0 degrees, is checked before any bus contact and passes). The
  # elbow on the first frame (1024 pulses) is clear of the limit's margin
  # band, so the clearance is what refuses. x7_pd says "(the servo's)",
  # shuts down and exits 1 before the switch to current mode: no
  # instructions, no switch, no row; afterwards every servo is still in
  # position mode (3) with torque off. (The activation itself torques the
  # servos in position mode, holding the posture, before this check; the
  # emulator does not record that, and this case does not assert it.)
  start_emu "$LINK24" "$OUT/emu24.log"
  place_servo "$LINK24" 5 1024
  "$INSPECT" --port "$LINK24" write 5 max_position_limit 1195 >/dev/null
  set +e
  RUN=$("$PD" --config "$CONFIG" --port "$LINK24" "${LOOP[@]}" \
    --joint elbow --level A --track "$OUT/track_small.zvs" \
    --log "$OUT/elbow_track_servo_limit.csv" --evaluation-time 12 25 \
    </dev/null 2>&1)
  RC=$?
  set -e
  echo "$RUN"
  [ "$RC" -eq 1 ] || { echo "T5c: expected exit 1, got $RC"; exit 1; }
  echo "$RUN" | grep -q "^x7_pd --track refuses this motion: the motion takes the elbow to -82\.0[0-9] degrees (-1\.431[0-9] rad), above -84\.97 degrees (-1\.483[0-9] rad): its upper limit of -74\.97 degrees (the servo's) less the 10 degrees of clearance a track keeps$" || {
    echo "T5c: missing the refusal against the servo's limit"; exit 1;
  }
  if echo "$RUN" | grep -q "switching to current mode\|elbow PD DEMONSTRATION\|release marker\|READY"; then
    echo "T5c: the run went on past the refusal"; exit 1
  fi
  if [ -e "$OUT/elbow_track_servo_limit.csv" ] &&
     grep -q '^[0-9]' "$OUT/elbow_track_servo_limit.csv"; then
    echo "T5c: the refused run logged a row"; exit 1
  fi
  for id in 2 3 4 5 6 7 8 9; do
    MODE_NOW=$("$INSPECT" --port "$LINK24" read "$id" operating_mode)
    TORQUE_NOW=$("$INSPECT" --port "$LINK24" read "$id" torque_enable)
    [ "$MODE_NOW" = 3 ] && [ "$TORQUE_NOW" = 0 ] || {
      echo "T5c: servo id $id in operating mode $MODE_NOW, torque_enable $TORQUE_NOW (expected 3 and 0: never in current mode, released)"
      exit 1;
    }
  done
  # ... and the refusal ends with the verified shutdown's confirmation, as
  # every other end does (review finding: this exit printed none, so an
  # operator told that the arm is powered until RUN OVER had nothing to
  # wait for). Once, after the refusal, and no SHUTDOWN FAULT.
  [ "$(echo "$RUN" | grep -c "^RUN OVER: the verified shutdown completed; torque is off and the arm is limp$")" -eq 1 ] || {
    echo "T5c: the refusal did not end with one RUN OVER line"; exit 1;
  }
  [ "$(echo "$RUN" | tail -n 1)" = "RUN OVER: the verified shutdown completed; torque is off and the arm is limp" ] || {
    echo "T5c: RUN OVER is not the refused run's last line"; exit 1;
  }
  if echo "$RUN" | grep -q "SHUTDOWN FAULT"; then
    echo "T5c: a SHUTDOWN FAULT on a clean refusal"; exit 1
  fi
  echo "a track whose column keeps less than 10 degrees from the servo's limit is refused after the activation, exit 1, never in current mode, RUN OVER printed"

  # T5d: the other refusal between the activation and the switch, on the
  # same emulator: the elbow placed on that limit register's value (1195;
  # the emulator does not place a servo past its limit) and the register
  # then lowered to 1150, so the posture itself is refused (the soft-limit
  # margin band). The same confirmation ends it.
  place_servo "$LINK24" 5 1195
  "$INSPECT" --port "$LINK24" write 5 max_position_limit 1150 >/dev/null
  set +e
  RUN=$("$PD" --config "$CONFIG" --port "$LINK24" "${LOOP[@]}" \
    --joint elbow --level A --track "$OUT/track_small.zvs" \
    --log "$OUT/elbow_track_band.csv" --evaluation-time 12 25 \
    </dev/null 2>&1)
  RC=$?
  set -e
  echo "$RUN"
  [ "$RC" -eq 1 ] || { echo "T5d: expected exit 1, got $RC"; exit 1; }
  echo "$RUN" | grep -q "^joint 3 is at .* rad, within its soft-limit margin band " || {
    echo "T5d: missing the margin-band refusal"; exit 1;
  }
  if echo "$RUN" | grep -q "switching to current mode\|elbow PD DEMONSTRATION\|release marker\|READY\|SHUTDOWN FAULT"; then
    echo "T5d: the run went on past the refusal, or faulted"; exit 1
  fi
  [ "$(echo "$RUN" | tail -n 1)" = "RUN OVER: the verified shutdown completed; torque is off and the arm is limp" ] || {
    echo "T5d: RUN OVER is not the refused run's last line"; exit 1;
  }
  for id in 2 3 4 5 6 7 8 9; do
    MODE_NOW=$("$INSPECT" --port "$LINK24" read "$id" operating_mode)
    TORQUE_NOW=$("$INSPECT" --port "$LINK24" read "$id" torque_enable)
    [ "$MODE_NOW" = 3 ] && [ "$TORQUE_NOW" = 0 ] || {
      echo "T5d: servo id $id in operating mode $MODE_NOW, torque_enable $TORQUE_NOW (expected 3 and 0)"
      exit 1;
    }
  done
  echo "a posture inside the soft-limit margin band is refused after the activation, exit 1, RUN OVER printed"

  # The track logs read by check_float_log.py --pd, each accepted with its
  # outcome in the summary line (every float mode refuses them, as any
  # elbow-PD log), and by pd_phases.py and pd_track.py through uv: exit 0,
  # the phases from pd_track_state, the fitting outcome line.
  refused_by_float_modes "$OUT/elbow_track.csv" elbow
  # track_checked LOG OUTCOME-PATTERN PD_TRACK-OUTCOME PHASE...
  track_checked() {
    local log="$1" said="$2" outcome="$3" tool out phase
    shift 3
    python3 "$CHECK" --pd "$OUT/$log.csv" >"$OUT/check_$log.txt" 2>&1 || {
      cat "$OUT/check_$log.txt"
      echo "check_float_log.py --pd refused $log.csv"; exit 1;
    }
    cat "$OUT/check_$log.txt"
    grep -q "elbow PD candidate A verified (anchor at release, .*$said" \
      "$OUT/check_$log.txt" || {
      echo "check_float_log.py --pd on $log.csv: no \"$said\""; exit 1;
    }
    for tool in pd_phases pd_track; do
      out="$OUT/${tool}_$log.txt"
      uv run --project tools python "tools/$tool.py" "$OUT/$log.csv" \
        >"$out" 2>&1 || {
        cat "$out"; echo "$tool.py refused $log.csv"; exit 1;
      }
    done
    grep -qx "outcome: $outcome" "$OUT/pd_track_$log.txt" || {
      cat "$OUT/pd_track_$log.txt"
      echo "pd_track.py on $log.csv: no line \"outcome: $outcome\""; exit 1;
    }
    for phase in "$@"; do
      grep -q "^  $phase  " "$OUT/pd_phases_$log.txt" || {
        cat "$OUT/pd_phases_$log.txt"
        echo "pd_phases.py on $log.csv: no $phase phase"; exit 1;
      }
    done
  }
  track_checked elbow_track \
    "; motion followed from t=[0-9.]* s to its end, its last posture held;" \
    COMPLETED waiting home rest motion after
  track_checked elbow_track_far \
    "; NOT ARRIVED (position +0\.[0-9]* at t=[0-9.]* s), held at the deciding reading;" \
    "NOT ARRIVED" home rest held
  track_checked elbow_track_lost \
    "; TRACK LOST at t=[0-9.]* s during the motion (" \
    "TRACK LOST" motion held
  track_checked elbow_track_home \
    "; TRACK LOST at t=[0-9.]* s during the home move (" \
    "TRACK LOST" home held
  track_checked elbow_track_outside \
    "; track refused at the engaging row (the anchor outside the soft limits" \
    REFUSED released
  track_checked elbow_track_short \
    "; track refused at the engaging row (from the anchor the track needs " \
    REFUSED released
  track_checked elbow_track_stop \
    "; the run ended before the motion; .*MOTION STOP ended the run" \
    "MOTION STOP" home rest
  if grep -q "^  motion  " "$OUT/pd_phases_elbow_track_far.txt"; then
    echo "pd_phases.py found a motion phase in the NOT ARRIVED log"; exit 1
  fi
  cat "$OUT/pd_track_elbow_track.txt"
  echo "the track logs validate with --pd; pd_phases.py and pd_track.py read them with their outcomes"

  # T7: tampered copies of T1's log, each refused by --pd for its own
  # reason: pd_tau_applied and pd_tau_ff 1e-6 off on one row of the motion,
  # a rest row put back to pending (3 -> 1), the motion stop given a
  # displacement limit, the "# track:" line removed, another effort limit,
  # and the summary's motion_t0 10 ms late.
  # track_tamper SRC DST WHAT: a row or summary edit of SRC as DST.
  track_tamper() {
    python3 - "$@" <<'EOF'
import sys
src, dst, what = sys.argv[1:4]
lines = open(src).read().splitlines()
head = next(i for i, ln in enumerate(lines) if not ln.startswith("#"))
col = {c: i for i, c in enumerate(lines[head].split(","))}
rows = [i for i in range(head + 1, len(lines))
        if not lines[i].startswith("#")]


def middle(state):
    """The middle row in the state."""
    ks = [i for i in rows
          if lines[i].split(",")[col["pd_track_state"]] == state]
    return ks[len(ks) // 2]


def edit(i, name, value):
    cells = lines[i].split(",")
    cells[col[name]] = value(cells[col[name]])
    lines[i] = ",".join(cells)


if what in ("pd_tau_applied", "pd_tau_ff"):
    edit(middle("4"), what, lambda v: f"{float(v) + 1e-6:.9f}")
elif what == "rest_to_pending":
    edit(middle("3"), "pd_track_state", lambda v: "1")
elif what == "motion_t0_late":
    k = next(i for i, ln in enumerate(lines)
             if ln.startswith("# track_summary: "))
    lines[k] = " ".join(
        f"motion_t0={float(t.split('=')[1]) + 0.01:.6f}"
        if t.startswith("motion_t0=") else t for t in lines[k].split(" "))
else:
    raise SystemExit(f"unknown tampering {what}")
open(dst, "w").write("\n".join(lines) + "\n")
EOF
  }
  TRACK_SRC="$OUT/elbow_track.csv"
  track_tamper "$TRACK_SRC" "$OUT/track_bad_applied.csv" pd_tau_applied
  track_tamper "$TRACK_SRC" "$OUT/track_bad_tau_ff.csv" pd_tau_ff
  track_tamper "$TRACK_SRC" "$OUT/track_bad_state.csv" rest_to_pending
  track_tamper "$TRACK_SRC" "$OUT/track_bad_motion_t0.csv" motion_t0_late
  sed 's/^\(# motion_stop: \)displacement_rad=none /\1displacement_rad=1 /' \
    "$TRACK_SRC" >"$OUT/track_bad_displacement.csv"
  sed '/^# track: /d' "$TRACK_SRC" >"$OUT/track_bad_no_track_line.csv"
  sed 's/^\(# track: .*\) effort_limit_nm=1\.5 /\1 effort_limit_nm=2 /' \
    "$TRACK_SRC" >"$OUT/track_bad_effort.csv"
  sed 's/^\(# track: .*\) ff_friction_nm=0\.2 /\1 ff_friction_nm=0.3 /' \
    "$TRACK_SRC" >"$OUT/track_bad_friction.csv"
  sed 's/^\(# track: .*\) ff_friction_nm=0\.2 /\1 ff_friction_nm=0.5 /' \
    "$TRACK_SRC" >"$OUT/track_bad_friction_rows.csv"
  # track_refused NAME REASON: the copy differs and --pd refuses it with
  # REASON (a fixed string) in its message.
  track_refused() {
    local name="$1" reason="$2" why
    if cmp -s "$TRACK_SRC" "$OUT/$name.csv"; then
      echo "$name.csv: the tampering changed nothing"; exit 1
    fi
    if why=$(python3 "$CHECK" --pd "$OUT/$name.csv" 2>&1); then
      echo "$name.csv validated with --pd"; exit 1
    fi
    echo "$name.csv refused: $(echo "$why" | tail -n 1)"
    echo "$why" | grep -qF -- "$reason" || {
      echo "$name.csv refused for another reason than: $reason"; exit 1;
    }
  }
  track_refused track_bad_applied "is not pd_tau + pd_tau_ff = "
  track_refused track_bad_tau_ff "is not the terms' sum "
  track_refused track_bad_state \
    "pd_track_state 3 -> 1 (rest on the first frame -> pending), not a change JointPd makes"
  track_refused track_bad_displacement \
    "--pd: motion stop displacement_rad=1 in a track log (a track has no displacement limit: none)"
  track_refused track_bad_no_track_line \
    "--pd: one '# track:' line expected (motion=track)"
  track_refused track_bad_effort \
    "--pd: track effort_limit_nm=2, the setting is 1.5"
  track_refused track_bad_friction \
    "--pd: track ff_friction_nm=0.3, the setting is 0.2 (earlier 0.5)"
  track_refused track_bad_friction_rows " is not 0.5 x tanh(pd_dq_ref "
  track_refused track_bad_motion_t0 \
    ", the motion's first row's run time is "
  echo "tampered track logs correctly refused"
fi

# Phase 4: tampered copies, each refused by --pd. Rows are edited in place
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
# The PD's summary line (the last but the motion stop's, when there is one).
k_summary = next(k for k, ln in enumerate(footer)
                 if ln.startswith("# pd_summary:"))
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
    t0 = float(next(t.split("=")[1] for t in footer[k_summary].split()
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
    keys = footer[k_summary].split()
    footer[k_summary] = " ".join(
        f"engage_t={float(t.split('=')[1]) + 0.01:.6f}"
        if t.startswith("engage_t=") else t for t in keys)
elif what == "q4_jump":
    # A floating joint 0.6 rad (34 degrees) from the release posture from
    # the middle on, in one step (the displacement is checked first), while
    # the run went on and its summary says stopped=0.
    for r in rows[middle:]:
        r[col["q4"]] = f"{float(r[col['q4']]) + 0.6:.6f}"
elif what == "q2_step":
    # A floating joint 0.2 rad (inside 30 degrees) in one step from the
    # middle on: over the 50 ms window, 4 rad/s and more.
    for r in rows[middle:]:
        r[col["q2"]] = f"{float(r[col['q2']]) + 0.2:.6f}"
elif what == "drop_last_row":
    # The stop's row removed: the summary's stop is no longer the last row.
    rows = rows[:-1]
elif what.startswith("step_"):
    # x7_pd --step's reference (candidate A's step log): the anchor (the
    # engaging row's reference) through the step time, the stepped value
    # from the first row after it (ks) on. A row within the stamps'
    # rounding of the step time may be either, so a shift that would land
    # on such a row moves one row further.
    anchor = rows[marker + 1][col["pd_q_ref"]]
    ks = next(k for k in range(marker + 1, len(rows))
              if rows[k][col["pd_q_ref"]] != anchor)
    stepped = rows[ks][col["pd_q_ref"]]
    ft_m = float(rows[marker][col["feedback_time"]])

    def after(k):
        return float(rows[k][col["feedback_time"]]) - ft_m - 8.0

    if what == "step_early":
        # The stepped rows begin one row earlier.
        rows[ks - 1][col["pd_q_ref"]] = stepped
        if after(ks - 1) > -2e-6:
            rows[ks - 2][col["pd_q_ref"]] = stepped
    elif what == "step_late":
        # ... one row later.
        rows[ks][col["pd_q_ref"]] = anchor
        if after(ks) <= 2e-6:
            rows[ks + 1][col["pd_q_ref"]] = anchor
    elif what == "step_back":
        # One row after the step back at the anchor.
        rows[(ks + len(rows)) // 2][col["pd_q_ref"]] = anchor
    elif what == "step_drift":
        # The stepped reference drifting 1 mrad from the middle on.
        for r in rows[(ks + len(rows)) // 2:]:
            r[col["pd_q_ref"]] = f"{float(r[col['pd_q_ref']]) + 1e-3:.6f}"
    elif what == "step_rest_out":
        # A taken step that should not have been: one reading of the elbow
        # 2 counts off its anchor (outside the 1-count rest band) about
        # 0.25 s before the first stepped row, inside the 0.5 s the rest
        # check watches.
        ft_s = float(rows[ks][col["feedback_time"]])
        k = max(j for j in range(marker + 2, ks)
                if float(rows[j][col["feedback_time"]]) <= ft_s - 0.25)
        count = 2.0 * math.pi / 4096.0
        rows[k][col["q3"]] = f"{float(rows[k][col['q3']]) + 2 * count:.6f}"
    else:
        raise SystemExit(f"unknown tampering {what}")
elif what == "rest_all_on_anchor":
    # A dropped step that should have been taken: every reading of the
    # elbow after the engaging row put on the anchor (the engaging row's).
    for r in rows[marker + 2:]:
        r[col["q3"]] = rows[marker + 1][col["q3"]]
elif what == "refused_stepped":
    # A refused step's log whose reference steps anyway (+10 degrees from
    # the middle row on).
    for r in rows[middle:]:
        r[col["pd_q_ref"]] = f"{float(r[col['pd_q_ref']]) + 0.174533:.6f}"
else:
    raise SystemExit(f"unknown tampering {what}")
out = lines[:head + 1] + [",".join(r) for r in rows] + footer
open(dst, "w").write("\n".join(out) + "\n")
EOF
}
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
# x7_pd --gains: gains=own on a ladder level's log (the option is candidate
# A's only)
bad_sed bad_gains_ladder pd_hold 's/^\(# pd: .*\)$/\1 gains=own/'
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
# the motion stop (the newest generation): its two lines, its limits, its
# summary's own consistency, and its account of the rows (recomputed)
bad_sed bad_no_stop_summary pd_hold '/^# motion_stop_summary: /d'
bad_sed bad_no_stop_header pd_hold '/^# motion_stop: /d'
bad_sed bad_stop_displacement_limit pd_hold \
  's/^# motion_stop: displacement_rad=0.523599 /# motion_stop: displacement_rad=0.600000 /'
bad_sed bad_stop_speed_limit pd_hold \
  's/^\(# motion_stop: .*\) speed_rad_s=2 /\1 speed_rad_s=3 /'
bad_sed bad_stop_window pd_hold \
  's/^\(# motion_stop: .*\) speed_window_s=0.05 /\1 speed_window_s=0.1 /'
bad_sed bad_stop_set pd_hold \
  's/^# motion_stop_summary: stopped=0 /# motion_stop_summary: stopped=1 /'
bad_sed bad_armed_cleared pd_hold \
  's/^\(# motion_stop_summary: .*\) armed=1 /\1 armed=0 /'
bad_sed bad_armed_set pd_timeout \
  's/^\(# motion_stop_summary: .*\) armed=0 /\1 armed=1 /'
bad_sed bad_stop_max pd_hold \
  's/^\(# motion_stop_summary: .*\) max_displacement_rad=[0-9.]*,/\1 max_displacement_rad=0.100000,/'
# rows that trip while the summary says stopped=0: a floating joint 34
# degrees out, or stepped 0.2 rad (too fast), on the clean hold's rows
bad bad_q4_jump pd_hold q4_jump
bad bad_q2_step pd_hold q2_step
# stopped=0 on the displacement stop's log, whose last row trips
bad_sed bad_stop_cleared pd_stop_disp \
  's/^# motion_stop_summary: stopped=1 kind=displacement joint=4 value=[0-9.]* limit=[0-9.]* t=[0-9.]* /# motion_stop_summary: stopped=0 kind=none joint=-1 value=0.000000 limit=0.000000 t=-1 /'
# the wrong joint, kind or value, and the stop's row missing
bad_sed bad_stop_joint pd_stop_disp \
  's/^\(# motion_stop_summary: .*\) joint=4 /\1 joint=5 /'
bad_sed bad_stop_speed_joint pd_stop_speed \
  's/^\(# motion_stop_summary: .*\) joint=2 /\1 joint=1 /'
bad_sed bad_stop_kind pd_stop_speed \
  's/^\(# motion_stop_summary: .*\) kind=speed joint=2 value=\([0-9.]*\) limit=2.000000 /\1 kind=displacement joint=2 value=\2 limit=0.523599 /'
bad_sed bad_stop_value pd_stop_disp \
  's/^\(# motion_stop_summary: .*\) value=0\.5\([0-9]*\) /\1 value=0.6\2 /'
bad bad_stop_row_dropped pd_stop_disp drop_last_row
# the joint's table: a wrist log on joint 3
bad_sed bad_wrist_joint3 pd_hold 's/^# pd: joint=6 /# pd: joint=3 /'
if [ "$MODE" = reply ]; then
  # the elbow's: on joint 6, read as the wrist, with the wrist's gains,
  # amplitude, peak speed or hysteresis, or without the motion stop's
  # lines (elbow logs exist only in the newest generation)
  bad_sed bad_elbow_joint6 elbow_hold 's/^# pd: joint=3 /# pd: joint=6 /'
  bad_sed bad_elbow_as_wrist elbow_hold \
    's/^# run_mode: elbow-pd$/# run_mode: wrist-pd/'
  bad_sed bad_elbow_wrist_gains elbow_hold \
    's/^\(# pd: .*\) kp=0.6 kd=0.15 /\1 kp=1.2 kd=0.1 /'
  bad_sed bad_elbow_amplitude elbow_move \
    's/^\(# pd: .*\) amplitude_rad=0.2 /\1 amplitude_rad=0.3 /'
  bad_sed bad_elbow_peak_speed elbow_move \
    's/^\(# pd: .*\) peak_speed_rad_s=0.3 /\1 peak_speed_rad_s=0.5 /'
  bad_sed bad_elbow_hyst elbow_hold \
    's/^\(# pd: .*\) vel_hyst_rad=0 vel_res_tau_s=0 /\1 vel_hyst_rad=0.00154932064 vel_res_tau_s=0.03 /'
  bad_sed bad_elbow_old_generation elbow_hold \
    -e '/^# motion_stop: /d' -e '/^# motion_stop_summary: /d'
  # the elbow's candidate A header (level=A: kp=8 kd=0.25 cap_nm=1 and a
  # hold): the ladder's cap, the ladder's top kp, joint 6 (in the elbow's
  # log), the elbow's log read as the wrist's (run_mode wrist-pd, joint 6:
  # the wrist's candidate A with the elbow's gains and cap; until x7_pd
  # offered candidate A on every joint this copy was refused for level=A
  # on the wrist, now for the gains), a move, a level of no ladder, and the
  # ladder's elbow hold relabelled level=A. Each is refused for its own
  # reason (expected_reason, below).
  bad_sed bad_a_cap elbow_a 's/^\(# pd: .*\) cap_nm=1 /\1 cap_nm=0.5 /'
  bad_sed bad_a_kp elbow_a 's/^\(# pd: .*\) kp=8 /\1 kp=1.5 /'
  bad_sed bad_a_joint6 elbow_a 's/^# pd: joint=3 level=A /# pd: joint=6 level=A /'
  bad_sed bad_a_wrist elbow_a -e 's/^# run_mode: elbow-pd$/# run_mode: wrist-pd/' \
    -e 's/^# pd: joint=3 level=A /# pd: joint=6 level=A /'
  bad_sed bad_a_move elbow_a \
    's/^\(# pd: .*\) motion=hold amplitude_rad=0 /\1 motion=move amplitude_rad=0.2 /'
  bad_sed bad_a_level4 elbow_a 's/^# pd: joint=3 level=A /# pd: joint=3 level=4 /'
  bad_sed bad_ladder_as_a elbow_hold 's/^# pd: joint=3 level=1 /# pd: joint=3 level=A /'
  # candidate A's velocity estimate: an unknown hysteresis, half of the
  # pair either way, and the hysteresis relabelled as the ladder's level 3
  # (on the elbow the ladder has none)
  bad_sed bad_a_hyst_unknown elbow_a \
    's/^\(# pd: .*\) vel_hyst_rad=0 /\1 vel_hyst_rad=0.002 /'
  bad_sed bad_a_res_only elbow_a \
    's/^\(# pd: .*\) vel_res_tau_s=0 /\1 vel_res_tau_s=0.03 /'
  bad_sed bad_a_hyst_only elbow_a_hyst \
    's/^\(# pd: .*\) vel_res_tau_s=0.03 /\1 vel_res_tau_s=0 /'
  bad_sed bad_a_hyst_as_level3 elbow_a_hyst \
    's/^# pd: joint=3 level=A kp=8 kd=0.25 cap_nm=1 /# pd: joint=3 level=3 kp=1.5 kd=0.25 cap_nm=0.5 /'
  # references at rest on the encoder grid: another grid, the key taken
  # off a step that was on the grid, and the key put on a step that was
  # not
  bad_sed bad_grid_value elbow_a_grid \
    's/^\(# pd: .*\) ref_grid_rad=0.00153398079$/\1 ref_grid_rad=0.002/'
  bad_sed bad_grid_removed elbow_a_grid \
    's/^\(# pd: .*\) ref_grid_rad=0.00153398079$/\1/'
  bad_sed bad_grid_added elbow_a_step \
    's/^\(# pd: .* anchor=release\)$/\1 ref_grid_rad=0.00153398079/'
  # candidate A's step (motion=step: level=A on the elbow only, 10 degrees
  # unsigned, 8 s after the marker): relabelled with level 3's values, or as
  # the wrist's level 1, another amplitude or delay, the stepped rows one
  # row early or late, a step back, a drift, the summary's sign flipped, a
  # hold's motion, and a refused step whose reference steps anyway.
  bad_sed bad_step_level3 elbow_a_step \
    's/^# pd: joint=3 level=A kp=8 kd=0.25 cap_nm=1 /# pd: joint=3 level=3 kp=1.5 kd=0.25 cap_nm=0.5 /'
  bad_sed bad_step_wrist elbow_a_step \
    -e 's/^# run_mode: elbow-pd$/# run_mode: wrist-pd/' \
    -e 's/^# pd: joint=3 level=A kp=8 kd=0.25 cap_nm=1 /# pd: joint=6 level=1 kp=1.2 kd=0.1 cap_nm=0.5 /'
  bad_sed bad_step_amplitude elbow_a_step \
    's/^\(# pd: .*\) amplitude_rad=0.174532925 /\1 amplitude_rad=0.2 /'
  bad_sed bad_step_delay elbow_a_step \
    's/^\(# pd: .*\) move_delay_s=8 /\1 move_delay_s=2 /'
  bad bad_step_early elbow_a_step step_early
  bad bad_step_late elbow_a_step step_late
  bad bad_step_back elbow_a_step step_back
  bad bad_step_drift elbow_a_step step_drift
  bad_sed bad_step_sign elbow_a_step \
    's/^\(# pd_summary: .*\) move_amplitude=0.174532925 /\1 move_amplitude=-0.174532925 /'
  bad_sed bad_step_as_hold elbow_a_step \
    's/^\(# pd: .*\) motion=step /\1 motion=hold /'
  bad bad_step_refused_stepped elbow_a_step_refused refused_stepped
  # the step's rest check (D5 to D7): a taken step with a reading 2 counts
  # off within the 0.5 s before it, a dropped step whose every reading is on
  # the anchor, the dropped step relabelled as refused at the engagement,
  # the taken step relabelled as dropped, and a hold relabelled as dropped.
  bad bad_step_rest_out elbow_a_step step_rest_out
  bad bad_step_rest_all_on elbow_a_step_off rest_all_on_anchor
  bad_sed bad_step_dropped_refused1 elbow_a_step_off \
    's/^\(# pd_summary: .*\) move_refused=2 /\1 move_refused=1 /'
  bad_sed bad_step_taken_dropped elbow_a_step \
    's/^\(# pd_summary: .*\) move_refused=0 /\1 move_refused=2 /'
  bad_sed bad_step_dropped_on_hold elbow_a \
    's/^\(# pd_summary: .*\) move_refused=0 /\1 move_refused=2 /'
fi
# The reason each candidate A copy must be refused for (empty: any).
expected_reason() {
  case "$1" in
    bad_a_cap) echo "--pd: candidate A declares cap_nm=0.5, the tuning table says 1" ;;
    bad_a_kp) echo "--pd: candidate A declares kp=1.5, the tuning table says 8" ;;
    bad_a_hyst_unknown) echo "--pd: velocity estimate vel_hyst_rad=0.002 vel_res_tau_s=0: neither the default (both" ;;
    bad_a_res_only) echo "--pd: velocity estimate vel_hyst_rad=0 vel_res_tau_s=0.03: neither the default (both" ;;
    bad_a_hyst_only) echo "vel_res_tau_s=0: neither the default (both" ;;
    bad_a_hyst_as_level3) echo "at level 3 on the elbow, which has the velocity hysteresis with candidate A only (both must be 0)" ;;
    bad_grid_value) echo "--pd: ref_grid_rad=0.002 is not the tuning table's grid (0.00153398079 rad, one encoder count; without the option the key is absent)" ;;
    bad_grid_removed) echo "is not the anchor + the summary's step +0.174532925 = " ;;
    bad_grid_added) echo "is not the anchor + the summary's step +0.174532925 on the encoder grid = " ;;
    bad_a_joint6) echo "--pd: the PD is on joint 6, not the elbow joint 3" ;;
    bad_a_wrist) echo "--pd: candidate A declares kp=8, the tuning table says 5" ;;
    bad_a_move) echo "--pd: a candidate-A log with motion=move (candidate A runs as a hold, or a hold with its reference step: never a move)" ;;
    bad_a_level4) echo "--pd: unknown gain level 4" ;;
    bad_ladder_as_a) echo "--pd: candidate A declares kp=0.6, the tuning table says 8" ;;
    bad_step_level3) echo "--pd: motion=step at level 3 on the elbow joint 3: the reference step is candidate A's only (level=A, on the elbow)" ;;
    bad_step_wrist) echo "--pd: motion=step at level 1 on the wrist rotation joint 6: the reference step is candidate A's only (level=A, on the elbow)" ;;
    bad_step_amplitude) echo "--pd: a step of amplitude_rad=0.2, candidate A's step is 0.174532925 rad (10 degrees, unsigned)" ;;
    bad_step_delay) echo "--pd: candidate A declares move_delay_s=2, the tuning table says 8" ;;
    bad_step_early) echo "before the step time (marker at" ;;
    bad_step_late) echo "the reference did not step on the first row after the step time" ;;
    bad_step_back) echo "the reference stepped back to the anchor" ;;
    bad_step_drift) echo "is not the anchor + the summary's step +0.174532925 = " ;;
    bad_step_sign) echo "is not the anchor + the summary's step -0.174532925 = " ;;
    bad_step_as_hold) echo "--pd: candidate A declares move_delay_s=8, the tuning table says 2" ;;
    bad_step_refused_stepped) echo "(the step was refused)" ;;
    bad_step_rest_out) echo "the step was taken (move_started=1) with a reading outside the rest band in the 0.5 s before it: row " ;;
    bad_step_rest_all_on) echo "the step was not taken (move_refused=2) although every reading of q3 in the 0.5 s before the step time lay within 1 count of the anchor's " ;;
    bad_step_dropped_refused1) echo "pd_summary: the step was refused at the engagement (move_refused=1), but move_t0=" ;;
    bad_step_taken_dropped) echo "--pd: pd_summary move_refused=2 (the step dropped as not at rest) together with move_started=1 (the step taken)" ;;
    bad_step_dropped_on_hold) echo "--pd: pd_summary move_refused=2 (a step dropped as not at rest) in a motion=hold log: only a step log (motion=step) drops its step" ;;
    bad_gains_ladder) echo "--pd: gains=own at level 1 on the wrist rotation joint 6: --gains sets candidate A's figures for one run (level=A only)" ;;
    *) echo "" ;;
  esac
}

# The three earlier header generations, made from the hold log: without the
# motion stop's two lines (the third: anchor=release), and further without
# the anchor key and the summary's later keys (the first two, anchor at
# start: the wrist sittings of 2026-11-30, the first without the estimator
# keys, the second with them). On the emulator the wrist never moves, so
# the hold's rows satisfy the anchor-at-start rules too (no feedback
# anywhere).
NO_STOP=(-e '/^# motion_stop: /d' -e '/^# motion_stop_summary: /d')
sed "${NO_STOP[@]}" "$OUT/pd_hold.csv" >"$OUT/legacy3_hold.csv"
LEGACY2=("${NO_STOP[@]}"
         -e 's/^\(# pd: .*\) anchor=release$/\1/'
         -e 's/^\(# pd_summary: .* move_t0=-1\) engaged=.*$/\1/')
sed "${LEGACY2[@]}" "$OUT/pd_hold.csv" >"$OUT/legacy2_hold.csv"
sed "${LEGACY2[@]}" -e 's/^\(# pd: .*\) vel_hyst_rad=0 vel_res_tau_s=0 /\1 /' \
  "$OUT/pd_hold.csv" >"$OUT/legacy_hold.csv"
for legacy in legacy_hold legacy2_hold legacy3_hold; do
  if cmp -s "$OUT/pd_hold.csv" "$OUT/$legacy.csv"; then
    echo "the legacy header was not produced ($legacy)"; exit 1
  fi
  if grep -q '^# motion_stop' "$OUT/$legacy.csv"; then
    echo "the legacy copy $legacy kept a motion stop line"; exit 1
  fi
  python3 "$CHECK" --pd "$OUT/$legacy.csv" >"$OUT/$legacy.check"
  cat "$OUT/$legacy.check"
  if grep -q 'motion stop' "$OUT/$legacy.check"; then
    echo "the checker reported a motion stop on $legacy"; exit 1
  fi
done
for legacy in legacy_hold legacy2_hold; do
  grep -q '(anchor at start; hold; velocity estimate default;' \
    "$OUT/$legacy.check"
done
grep -q '(anchor at release, engaged at t=[0-9.]* s; hold; velocity estimate default;' \
  "$OUT/legacy3_hold.check"
grep -q '^# pd: joint=6 level=1 kp=1.2 kd=0.1 cap_nm=0.5 vel_tau_s=0.003 ramp_s=0.5 motion=hold amplitude_rad=0 peak_speed_rad_s=0.5 move_delay_s=2$' \
  "$OUT/legacy_hold.csv"
tail -n 1 "$OUT/legacy_hold.csv" | grep -q '^# pd_summary: clamped_updates=[0-9]* move_started=0 move_t0=-1$'
tail -n 1 "$OUT/legacy3_hold.csv" | grep -q "^# pd_summary: clamped_updates=[0-9]* move_started=0 move_t0=-1 engaged=1 engage_t=[0-9.]* move_amplitude=0 move_refused=0 $SUMMARY_TAIL"
echo "wrist-PD logs of the three earlier header generations validate (anchor at start, anchor at release without the motion stop)"
# ... and the anchor-at-start rules still refuse what they refused.
bad bad_legacy_first_tau legacy_hold first_tau
bad bad_legacy_q_ref_drift legacy2_hold q_ref_drift
bad_sed bad_legacy_new_summary legacy_hold \
  's/^\(# pd_summary: .*\)$/\1 engaged=1/'

for b in $BAD; do
  for good in $GOOD legacy_hold legacy2_hold legacy3_hold; do
    if cmp -s "$OUT/$good.csv" "$OUT/$b.csv"; then
      echo "$b.csv: the tampering changed nothing"; exit 1
    fi
  done
  if WHY=$(python3 "$CHECK" --pd "$OUT/$b.csv" 2>&1); then
    echo "$b.csv validated with --pd"; exit 1
  fi
  echo "$b.csv refused: $(echo "$WHY" | tail -n 1)"
  REASON=$(expected_reason "$b")
  if [ -n "$REASON" ] && ! echo "$WHY" | grep -qF -- "$REASON"; then
    echo "$b.csv refused for another reason than: $REASON"; exit 1
  fi
done
echo "tampered PD logs correctly refused"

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
  # --joint: one of the seven arm joints' names, once; the elbow on the
  # reply loop only, without
  # the hysteresis, against its own ladder (the loop named reply, so that
  # each is refused for its own reason).
  refuse "--joint must be pan, tilt, twist, elbow, forearm, flex or wrist, not shoulder" "$PD" \
    --joint shoulder --loop reply --level 1
  refuse "--joint given more than once" "$PD" --joint wrist --joint elbow \
    --loop reply --level 1
  refuse "--joint requires a value (pan, tilt, twist, elbow, forearm, flex or wrist)" "$PD" --joint \
    --loop reply --level 1
  refuse "x7_pd --joint elbow requires --loop reply" "$PD" --joint elbow \
    --loop grid --level 1
  refuse "x7_pd --joint elbow requires --loop reply" "$PD" --joint elbow \
    --level 1
  refuse "x7_pd --joint elbow refuses --velocity-hysteresis at a ladder level: on the elbow the hysteresis is offered with --level A only" "$PD" \
    --joint elbow --loop reply --level 1 --velocity-hysteresis
  # With --level A the hysteresis is offered on every joint: on the elbow
  # and the wrist (the other joints run it, joints mode, J1b) the command
  # passes every check before the bus and fails only at the port.
  reaches_port() {
    local log="$OUT/reaches.csv" why
    rm -f "$log"
    if why=$("$@" --config "$CONFIG" --port /nonexistent-rtctrl-port \
        --log "$log" 2>&1); then
      echo "ran without a port: $*"; exit 1
    fi
    echo "$why" | grep -q "cannot open /nonexistent-rtctrl-port" || {
      echo "refused before the port: $*"; echo "$why"; exit 1;
    }
  }
  reaches_port "$PD" --joint elbow --loop reply --level A \
    --velocity-hysteresis
  reaches_port "$PD" --joint elbow --loop reply --level A --step positive \
    --velocity-hysteresis
  reaches_port "$PD" --joint wrist --loop reply --level A \
    --velocity-hysteresis
  # --rest-on-grid: candidate A's, in a hold or with --step
  refuse "x7_pd --rest-on-grid requires --level A: references at rest on the encoder grid are offered with candidate A only" \
    "$PD" --loop reply --level 1 --rest-on-grid
  refuse "x7_pd --rest-on-grid requires --level A: references at rest on the encoder grid are offered with candidate A only" \
    "$PD" --joint elbow --loop reply --level 2 --rest-on-grid
  refuse "x7_pd --rest-on-grid requires --level A" \
    "$PD" --loop grid --level 1 --rest-on-grid
  refuse "x7_pd --track refuses --rest-on-grid: the option is offered in a hold and with --step only" \
    "$PD" --joint elbow --loop reply --level A --track /nonexistent-motion.zvs \
    --speed-stop 2 --rest-on-grid
  refuse "x7_pd --breakaway refuses --rest-on-grid: the breakaway probe has no reference" \
    "$PD" --joint elbow --loop reply --breakaway positive --rest-on-grid
  reaches_port "$PD" --joint pan --loop reply --level A --rest-on-grid
  reaches_port "$PD" --joint pan --loop reply --level A \
    --velocity-hysteresis --rest-on-grid --step negative
  refuse "--level must be one of the elbow PD's gain levels 1..3, not 4" \
    "$PD" --joint elbow --loop reply --level 4
  refuse "x7_pd requires --level N, one of the elbow PD's gain levels" \
    "$PD" --joint elbow --loop reply
  refuse "x7_pd has no feel-check mode (--feel is x7_float's): an elbow PD run is a demonstration" \
    "$PD" --joint elbow --loop reply --level 1 --feel
  # --level A (candidate A): the capital letter only, as a hold, never with
  # --breakaway, on the reply-paced loop only; on the wrist (named or by
  # default) never with --move, nor on the grid loop (with
  # --velocity-hysteresis it runs: the joints' J1b holds).
  refuse "x7_pd --level A refuses --move: candidate A's first trial is a hold, with no reference motion" \
    "$PD" --loop reply --level A --move
  refuse "x7_pd --level A requires --loop reply: candidate A runs on the reply-paced loop only" \
    "$PD" --loop grid --level A
  refuse "--level must be one of the elbow PD's gain levels 1..3, not a (candidate A is --level A, the capital letter only)" \
    "$PD" --joint elbow --loop reply --level a
  refuse "--level must be one of the elbow PD's gain levels 1..3, not AA (candidate A is --level A, the capital letter only)" \
    "$PD" --joint elbow --loop reply --level AA
  refuse "x7_pd --level A refuses --move: candidate A's first trial is a hold, with no reference motion" \
    "$PD" --joint elbow --loop reply --level A --move
  refuse "x7_pd --breakaway refuses --level: the breakaway probe has no gain level" \
    "$PD" --joint elbow --loop reply --level A --breakaway positive
  refuse "x7_pd --joint elbow requires --loop reply" "$PD" --joint elbow \
    --loop grid --level A
  refuse "x7_pd requires --level N, one of the elbow PD's gain levels 1..3 (softest first), or --level A (candidate A)" \
    "$PD" --joint elbow --loop reply --move
  # --step (candidate A's reference step): with --level A only (on the
  # wrist too, on the reply loop), never with --move or --breakaway,
  # positive or negative, once.
  for level in 1 2 3; do
    refuse "x7_pd --step requires --level A: the reference step is candidate A's trial, not a gain level's (given: --level $level)" \
      "$PD" --joint elbow --loop reply --level "$level" --step positive
  done
  refuse "x7_pd --step requires --level A: the reference step is candidate A's trial, not a gain level's" \
    "$PD" --joint elbow --loop reply --step negative
  refuse "x7_pd --level A requires --loop reply: candidate A runs on the reply-paced loop only" \
    "$PD" --loop grid --level A --step positive
  refuse "x7_pd --step requires --level A: the reference step is candidate A's trial, not a gain level's (given: --level 1)" \
    "$PD" --joint wrist --loop reply --level 1 --step negative
  refuse "x7_pd --step refuses --move: one reference change per run, the step or the motion" \
    "$PD" --joint elbow --loop reply --level A --step positive --move
  refuse "x7_pd --step refuses --breakaway: the breakaway probe has no feedback and no reference to step" \
    "$PD" --joint elbow --loop reply --level A --step positive \
    --breakaway positive
  refuse "--step must be positive or negative, not up" \
    "$PD" --joint elbow --loop reply --level A --step up
  refuse "--step given more than once" \
    "$PD" --joint elbow --loop reply --level A --step positive --step negative
  refuse "--step requires a value (positive or negative)" \
    "$PD" --joint elbow --loop reply --level A --step
  # --track (candidate A following a recorded motion): with --level A on
  # the reply loop only (on the wrist too), never with --step, --move or
  # --breakaway, once, with a value; the motion loaded and checked before
  # the log: a missing file, frames not evenly spaced, the elbow's column
  # within 10 degrees of a limit (the model's: the servo's are read only at
  # the activation), a reference faster than half the speed stop, a window
  # too short for the wait, the shortest home move, the rest, the motion
  # and the tail. --speed-stop: with --track only, a number in [0.5, 4].
  for kind in small far fast uneven near; do
    track_fixture "$OUT/track_$kind.zvs" "$kind"
  done
  TRACK="$OUT/track_small.zvs"
  refuse "x7_pd --track refuses --step: one reference change per run, the recorded motion or the step" \
    "$PD" --joint elbow --loop reply --level A --track "$TRACK" --step positive
  refuse "x7_pd --track refuses --move: one reference change per run, the recorded motion or the move" \
    "$PD" --joint elbow --loop reply --level A --track "$TRACK" --move
  refuse "x7_pd --track refuses --breakaway: the breakaway probe has no feedback and no reference to follow" \
    "$PD" --joint elbow --loop reply --track "$TRACK" --breakaway positive
  refuse "x7_pd --track refuses --breakaway: the breakaway probe has no feedback and no reference to follow" \
    "$PD" --joint elbow --loop reply --level A --track "$TRACK" \
    --breakaway negative
  for level in 1 2 3; do
    refuse "x7_pd --track requires --level A: the recorded motion is candidate A's trial, not a gain level's (given: --level $level)" \
      "$PD" --joint elbow --loop reply --level "$level" --track "$TRACK"
  done
  refuse "x7_pd --track requires --level A: the recorded motion is candidate A's trial, not a gain level's" \
    "$PD" --joint elbow --loop reply --track "$TRACK"
  refuse "x7_pd --track requires --loop reply: the recorded motion is followed on the reply-paced loop only" \
    "$PD" --loop grid --level A --track "$TRACK"
  refuse "x7_pd --track requires --level A: the recorded motion is candidate A's trial, not a gain level's (given: --level 1)" \
    "$PD" --joint wrist --loop reply --level 1 --track "$TRACK"
  refuse "x7_pd --track requires --loop reply: the recorded motion is followed on the reply-paced loop only" \
    "$PD" --joint elbow --loop grid --level A --track "$TRACK"
  refuse "--track requires a value (the recorded motion, a .zvs file)" \
    "$PD" --joint elbow --loop reply --level A --track
  refuse "--track given more than once" \
    "$PD" --joint elbow --loop reply --level A --track "$TRACK" \
    --track "$TRACK"
  refuse "x7_pd --track cannot use the recorded motion: ZVS reference: cannot read '$OUT/track_missing.zvs'" \
    "$PD" --joint elbow --loop reply --level A \
    --track "$OUT/track_missing.zvs"
  refuse "x7_pd --track cannot use the recorded motion: SplineTrajectory: the frames are not evenly spaced" \
    "$PD" --joint elbow --loop reply --level A --track "$OUT/track_uneven.zvs"
  refuse "x7_pd --track refuses this motion: the motion takes the elbow to -5.00 degrees (-0.0873 rad), above -10.00 degrees (-0.1745 rad): its upper limit of 0.00 degrees (the model's) less the 10 degrees of clearance a track keeps" \
    "$PD" --joint elbow --loop reply --level A --track "$OUT/track_near.zvs"
  refuse "x7_pd --track refuses this motion: the motion's peak elbow speed is [0-9.]* rad/s, above 2.0000 rad/s: half the speed stop of 4 rad/s" \
    "$PD" --joint elbow --loop reply --level A --track "$OUT/track_fast.zvs"
  refuse "x7_pd --track refuses this motion: the motion's peak elbow speed is 0.87[0-9]* rad/s, above 0.7500 rad/s: half the speed stop of 1.5 rad/s" \
    "$PD" --joint elbow --loop reply --level A --track "$OUT/track_far.zvs" \
    --speed-stop 1.5
  refuse "x7_pd --track: this motion needs an evaluation window of at least 8.6 s (the 3 s wait after the first ENTER, a home move of at least 0.2 s, the 1 s rest, the motion's 3.4 s and 1 s after it), more than the 8.5 s given" \
    "$PD" --joint elbow --loop reply --level A --track "$TRACK" \
    --evaluation-time 8.5 30
  refuse "x7_pd --speed-stop applies to --track only (the speed limit of a track run's motion stop)" \
    "$PD" --joint elbow --loop reply --level A --speed-stop 2
  for x in 4.5 0.4 -1; do
    refuse "--speed-stop must be within \[0.5, 4\] rad/s, not $x" \
      "$PD" --joint elbow --loop reply --level A --track "$TRACK" \
      --speed-stop "$x"
  done
  for x in fast nan inf 2x; do
    refuse "--speed-stop: not a number: $x" \
      "$PD" --joint elbow --loop reply --level A --track "$TRACK" \
      --speed-stop "$x"
  done
  refuse "--speed-stop requires a value (the track's speed stop in rad/s)" \
    "$PD" --joint elbow --loop reply --level A --track "$TRACK" --speed-stop
  refuse "--speed-stop given more than once" \
    "$PD" --joint elbow --loop reply --level A --track "$TRACK" \
    --speed-stop 2 --speed-stop 3
  refuse "unknown argument: --level" "$FLOAT" --level 1
  refuse "unknown argument: --move" "$FLOAT" --move
  refuse "unknown argument: --velocity-hysteresis" "$FLOAT" \
    --velocity-hysteresis
  refuse "unknown argument: --joint" "$FLOAT" --joint elbow
  refuse "unknown argument: --step" "$FLOAT" --step positive
  refuse "unknown argument: --track" "$FLOAT" --track "$TRACK"
  refuse "unknown argument: --speed-stop" "$FLOAT" --speed-stop 2
  # --gains: candidate A's figures set for one run, with --level A only (a
  # hold, a step or a track), each refusal with its own message before any
  # bus contact (the loop named reply, the joint named, so that each is
  # refused for its own reason); the list's own refusals are
  # gravity/pd_gains_option.hpp's (unit tested there too).
  refuse "--gains given more than once" \
    "$PD" --joint pan --loop reply --level A --gains kp=12 --gains kd=0.3
  refuse "--gains requires a value (KEY=VALUE\[,KEY=VALUE...\]; the keys are kp, kd, cap, ff_friction, effort, ff_lift and ff_lower)" \
    "$PD" --joint pan --loop reply --level A --gains
  refuse "--gains requires a value (KEY=VALUE" \
    "$PD" --joint pan --loop reply --level A --gains --velocity-hysteresis
  refuse "x7_pd --gains: the list is empty (give KEY=VALUE\[,KEY=VALUE...\]; the keys are kp, kd, cap, ff_friction, effort, ff_lift and ff_lower)" \
    "$PD" --joint pan --loop reply --level A --gains ""
  refuse "x7_pd --gains: the item \"kd0.3\" is not KEY=VALUE (no '=')" \
    "$PD" --joint pan --loop reply --level A --gains kp=12,kd0.3
  refuse "x7_pd --gains: the item \"\" is not KEY=VALUE (no '=')" \
    "$PD" --joint pan --loop reply --level A --gains kp=12,
  refuse "x7_pd --gains: unknown key \"ki\" (the keys are kp, kd, cap, ff_friction, effort, ff_lift and ff_lower)" \
    "$PD" --joint pan --loop reply --level A --gains ki=1
  refuse "x7_pd --gains: the key kd is given more than once" \
    "$PD" --joint pan --loop reply --level A --gains kd=0.3,kd=0.2
  refuse "x7_pd --gains: kp=twelve is not a finite number" \
    "$PD" --joint pan --loop reply --level A --gains kp=twelve
  refuse "x7_pd --gains: kd=nan is not a finite number" \
    "$PD" --joint pan --loop reply --level A --gains kd=nan
  refuse "x7_pd --gains: kp=40.5 is outside the pan's allowed range, 1 to 40 Nm/rad" \
    "$PD" --joint pan --loop reply --level A --gains kp=40.5
  refuse "x7_pd --gains: kd=0.04 is outside the elbow's allowed range, 0.05 to 1 Nm s/rad" \
    "$PD" --joint elbow --loop reply --level A --step positive --gains kd=0.04
  refuse "x7_pd --gains: cap=1.5 is outside the wrist's allowed range, 0.1 to 1 Nm" \
    "$PD" --joint wrist --loop reply --level A --gains cap=1.5
  refuse "x7_pd --gains: ff_friction=0.3 is outside the wrist's allowed range, 0 to 0.2 Nm" \
    "$PD" --joint wrist --loop reply --level A --track "$TRACK" \
    --gains ff_friction=0.3
  refuse "x7_pd --gains: effort=4.5 is outside the pan's allowed range, at most 4 Nm (and at least the cap)" \
    "$PD" --joint pan --loop reply --level A --track "$TRACK" \
    --gains effort=4.5
  refuse "x7_pd --gains requires --level A: the option sets candidate A's figures for one run, not a gain level's (given: --level 2)" \
    "$PD" --joint elbow --loop reply --level 2 --gains kp=12
  refuse "x7_pd --gains requires --level A: the option sets candidate A's figures for one run, not a gain level's (given: --level 1)" \
    "$PD" --loop grid --level 1 --gains kp=2
  refuse "x7_pd --breakaway refuses --gains: the breakaway probe has no feedback gains" \
    "$PD" --joint elbow --loop reply --breakaway positive --gains kp=12
  refuse "x7_pd --gains: ff_friction applies to --track only (the track feedforward's friction level)" \
    "$PD" --joint pan --loop reply --level A --gains ff_friction=0.4
  refuse "x7_pd --gains: effort applies to --track only (the track's bound on feedback and feedforward together)" \
    "$PD" --joint pan --loop reply --level A --step positive \
    --gains kp=12,effort=3
  refuse "x7_pd --gains: ff_lift applies to --track only (the track feedforward friction level's share of the gravity term while the reference lifts)" \
    "$PD" --joint tilt --loop reply --level A --gains ff_lift=0.4
  refuse "x7_pd --gains: ff_lower applies to --track only (the track feedforward friction level's share of the gravity term while the reference lowers)" \
    "$PD" --joint tilt --loop reply --level A --step positive \
    --gains kp=12,ff_lower=0.27
  refuse "x7_pd --gains: ff_lift is not offered on the wrist (the friction level's share of the gravity term is offered on the shoulder pan, the shoulder tilt, the upper-arm twist and the elbow only)" \
    "$PD" --joint wrist --loop reply --level A --track "$TRACK" \
    --gains ff_lift=0.1
  refuse "x7_pd --gains: ff_lift=0.61 is outside the tilt's allowed range, 0 to 0.6" \
    "$PD" --joint tilt --loop reply --level A --track "$TRACK" \
    --gains ff_lift=0.61
  refuse "x7_pd --gains: the track's effort limit 1.5 Nm (candidate A's) is below the cap 2 Nm (given); give effort too, at least the cap and at most 4 Nm" \
    "$PD" --joint pan --loop reply --level A --track "$TRACK" --gains cap=2
  refuse "x7_pd --gains: the track's effort limit 1.8 Nm (given) is below the cap 2 Nm (given); give an effort, at least the cap and at most 4 Nm" \
    "$PD" --joint pan --loop reply --level A --track "$TRACK" \
    --gains cap=2,effort=1.8
  refuse "x7_pd --gains: every value given is candidate A's on the pan (kp=8, kd=0.25): the option must change something" \
    "$PD" --joint pan --loop reply --level A --gains kp=8,kd=0.25
  refuse "unknown argument: --gains" "$FLOAT" --gains kp=12
  # ... while a valid list passes every check before the bus, in a hold
  # and in a step on the grid with both other options
  reaches_port "$PD" --joint pan --loop reply --level A --gains kd=0.125 \
    --velocity-hysteresis
  reaches_port "$PD" --joint elbow --loop reply --level A \
    --gains kp=12,kd=0.3,cap=1.5 --velocity-hysteresis --rest-on-grid \
    --step positive
  # --lift-only (reviewer, 2026-12-08): the tilt's step only, each other
  # use refused with its own message before any bus contact: without
  # --step (a hold, a move, a gain level), on another joint, with --track,
  # with --breakaway, given twice; with a gain level the step's own
  # refusal comes first; x7_float has no such option.
  refuse "x7_pd --lift-only applies to --step only (the step is taken only when it lifts the arm against gravity)" \
    "$PD" --joint tilt --loop reply --level A --lift-only
  refuse "x7_pd --lift-only applies to --step only (the step is taken only when it lifts the arm against gravity)" \
    "$PD" --joint tilt --loop reply --level A --move --lift-only
  refuse "x7_pd --lift-only applies to --step only (the step is taken only when it lifts the arm against gravity)" \
    "$PD" --joint elbow --loop reply --level 2 --lift-only
  refuse "x7_pd --lift-only is offered on the tilt only (--joint tilt), not on the elbow" \
    "$PD" --joint elbow --loop reply --level A --step positive --lift-only
  refuse "x7_pd --lift-only is offered on the tilt only (--joint tilt), not on the pan" \
    "$PD" --joint pan --loop reply --level A --step negative --lift-only
  refuse "x7_pd --track refuses --lift-only: the option is offered with --step only" \
    "$PD" --joint tilt --loop reply --level A --track /nonexistent-motion.zvs \
    --lift-only
  refuse "x7_pd --breakaway refuses --lift-only: the breakaway probe has no reference step" \
    "$PD" --joint elbow --loop reply --breakaway positive --lift-only
  refuse "x7_pd --step requires --level A: the reference step is candidate A's trial, not a gain level's (given: --level 1)" \
    "$PD" --joint tilt --loop reply --level 1 --step positive --lift-only
  refuse "--lift-only given more than once" \
    "$PD" --joint tilt --loop reply --level A --step positive --lift-only \
    --lift-only
  refuse "unknown argument: --lift-only" "$FLOAT" --lift-only
  # ... while the tilt's step passes every check before the bus, either
  # way, with the other options too
  reaches_port "$PD" --joint tilt --loop reply --level A --step positive \
    --lift-only
  reaches_port "$PD" --joint tilt --loop reply --level A --step negative \
    --lift-only --velocity-hysteresis --rest-on-grid --gains kd=0.3
  echo "x7_pd and x7_float option refusals before any bus contact OK"
else
  # Phase 6: rate_limits.py reads the reply-paced PD logs (five more
  # columns, the summary lines after the footer), the elbow's and candidate
  # A's too (neither tool reads the "# pd:" line's level).
  for log in pd_hold pd_move pd_refused pd_carried elbow_hold elbow_move \
      elbow_a elbow_a_neg; do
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
  # pd_phases.py on candidate A's two logs: the elbow's phases, and the
  # motion stop's line on the stopped run.
  for log in elbow_a elbow_a_stop; do
    uv run --project tools python tools/pd_phases.py "$OUT/$log.csv" \
      >"$OUT/phases_$log.txt" 2>&1 || {
      cat "$OUT/phases_$log.txt"; echo "pd_phases.py refused $log.csv"
      exit 1;
    }
    grep -q "PD on joint 3" "$OUT/phases_$log.txt"
    grep -q "^  released " "$OUT/phases_$log.txt"
  done
  cat "$OUT/phases_elbow_a.txt"
  grep -q "^  MOTION STOP ended the run at t=[0-9.]* s: joint 3 moved at [0-9.]* rad/s" \
    "$OUT/phases_elbow_a_stop.txt"
  if grep -q "MOTION STOP" "$OUT/phases_elbow_a.txt"; then
    echo "pd_phases.py reported a motion stop on candidate A's hold"; exit 1
  fi
  # The tools on candidate A's step logs (phase D). pd_phases.py: a step
  # phase on the runs that stepped, a hold's phases on the refused one.
  # pd_hold.py: the hold before the step is scored (the emulated elbow
  # rests there: PASS on the runs that lasted through its window), under
  # its default rule (2026-12-04: H1 and H2 decide, H3 is recorded). The
  # emulated elbow's PASSes also meet H3's figure, as they did when H3
  # decided (the 2026-12-03 rule): the H3 line says it "would be met".
  # No log here misses H3 alone, so none has a different verdict under
  # the two rules (test_pd_hold.py compares the rules).
  # pd_step.py: the stand-in swing passes, the elbow that stays is not
  # scored as a return (that run ends before the 4 s the score needs, or
  # misses "started"), the refused step earns nothing, and the motion stop
  # is a miss on the speed criterion. A tool's own rules are in its
  # regressions (tools/test_pd_*.py); this is the app's output through
  # them, each run by tool_status (with the helpers at the top: phase J
  # uses it too).
  HOLD_RULE="^  rule 2026-12-04: H1 and H2 decide; H3 is recorded, with no figure$"
  H3_WOULD_MEET="^  H3 ripple:  .* (recorded, no figure; the 2026-12-03 rule's figure, last at most 1.5 x first = .*, would be met)$"
  for log in elbow_a_step elbow_a_step_neg elbow_a_step_stop; do
    tool_status pd_phases "$log" 0 "^  step  "
    tool_status pd_hold "$log" 0 "^verdict: PASS$" \
      "the window lies before the step" "$HOLD_RULE" "$H3_WOULD_MEET"
  done
  tool_status pd_phases elbow_a_step_refused 0
  if grep -q "^  step  " "$OUT/pd_phases_elbow_a_step_refused.txt"; then
    echo "pd_phases.py found a step phase in the refused step's log"; exit 1
  fi
  tool_status pd_step elbow_a_step 0 "^verdict: PASS$" "step +10.0000 deg"
  cat "$OUT/pd_step_elbow_a_step.txt"
  TOOL_STRICT=1 tool_status pd_step elbow_a_step_stop 1 \
    "^verdict: MISS (C3 speed: .*the motion stop fired" \
    "^  C3 speed: .*: NOT MET$"
  tool_status pd_step elbow_a_step_refused 2 "the step was refused"
  # The steps of the rest check (D5 to D7). A dropped step earns nothing
  # from pd_step.py, which prints how far off the anchor the elbow was;
  # pd_phases.py finds no step phase; pd_hold.py scores the run as a hold
  # and says the step was not taken: a miss where the emulated elbow was
  # moved off inside the hold's window (D5), a pass where it moved after
  # it (D6). The step taken after the elbow came back (D7) passes
  # pd_step.py while the excursion inside the hold's window misses
  # pd_hold.py: the two verdicts are separate.
  NOT_TAKEN="step run: the step was not taken (move_refused=2: not at rest when its time came); scored as a hold"
  for log in elbow_a_step_off elbow_a_step_moving; do
    tool_status pd_step "$log" 2 \
      "why: the step was not taken: the elbow was not at rest on its anchor when its time came (move_refused=2)" \
      "^  step due at t=[0-9.]* s (the summary's move_t0), not taken; .*the largest |reading - anchor's count| is [0-9]* counts"
    tool_status pd_phases "$log" 0
    if grep -q "^  step  " "$OUT/pd_phases_$log.txt"; then
      echo "pd_phases.py found a step phase in the dropped step's log $log"
      exit 1
    fi
  done
  grep -q "the largest |reading - anchor's count| is 57 counts: +57 counts" \
    "$OUT/pd_step_elbow_a_step_off.txt"
  cat "$OUT/pd_step_elbow_a_step_off.txt"
  tool_status pd_hold elbow_a_step_off 1 "^verdict: MISS (H1 encoder 57 counts" \
    "$NOT_TAKEN" "$HOLD_RULE"
  tool_status pd_hold elbow_a_step_moving 0 "^verdict: PASS$" "$NOT_TAKEN" \
    "$HOLD_RULE" "$H3_WOULD_MEET"
  tool_status pd_step elbow_a_step_back 0 "^verdict: PASS$" \
    "on the step row 0 counts (the starting condition: at most 1 count)"
  tool_status pd_phases elbow_a_step_back 0 "^  step  "
  tool_status pd_hold elbow_a_step_back 1 "^verdict: MISS (H1 encoder 5 counts" \
    "$HOLD_RULE"
  # The elbow that stays: a miss on "started" when the run lasted 4 s after
  # the step, otherwise not scored: the run too short, or (this host) rows
  # more than 2 ms apart.
  got=0
  uv run --project tools python tools/pd_step.py "$OUT/elbow_a_step_neg.csv" \
    >"$OUT/pd_step_elbow_a_step_neg.txt" 2>&1 || got=$?
  case "$got" in
    1) grep -q "did not start" "$OUT/pd_step_elbow_a_step_neg.txt" ;;
    2) grep -q "the window is not fully inside the run\|rows missing around the step" \
         "$OUT/pd_step_elbow_a_step_neg.txt" ;;
    *) cat "$OUT/pd_step_elbow_a_step_neg.txt"
       echo "pd_step.py on the elbow that stays: exit status $got"; exit 1 ;;
  esac
  grep -q "step -10.0000 deg" "$OUT/pd_step_elbow_a_step_neg.txt"
fi
echo "pd smoke OK ($MODE)"
