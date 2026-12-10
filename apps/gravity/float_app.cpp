// M7 hardware phase: gravity compensation on the real arm. The arm
// floats — held against gravity, freely back-drivable by hand — while
// the console compares measured torque (current × torque constant)
// against the rkChainID_G prediction each second.
//
// ONE implementation, TWO binaries (gravity/float_app.hpp): x7_float
// (FloatApp::kFloat, everything below) and x7_pd (FloatApp::kWristPd, see
// "x7_pd" at the end of this comment). floatAppMain is the program; each
// binary's main only names which one it is.
//
// SAFETY: current mode. Keep the power cutoff in reach. Verified in
// sim first (gravity_sim_test): drift < 0.05 rad over 10 s.
//
// UN-PARKED (2026-07-31, owner decision recorded in
// docs/records/history.md (gravity calibration); parked 2026-07-29 after gravity
// over-compensation drove the untouched arm upright at ~2.37 rad/s):
// the M-GC3 objective acceptance PASSED on the vendor-scale
// configuration; the subjective back-drive criterion remains FAILED
// and is WAIVED as an explicit risk/quality acceptance of two
// characterized behaviors — the j1 notch (energized actuator-side
// behavior, strongly associated with crossing the low-current
// transition region q1 ~ +0.27..+0.53 rad; mechanism not isolated)
// and the small j4 positive bias (model-amplitude mismatch, command
// <= 0.055 Nm). Default-scale adoption was DECLINED — the repo
// default config keeps the known-failed all-1.0 scales — so EVERY
// x7_float session refuses to touch the bus without the APPROVED
// vendor calibration (config/crane_x7_vendor_scale.toml) and a
// REQUIRED --log file, created exclusively (an existing file is
// never overwritten). x7_track remains parked (separate
// disposition).
//
// Startup (M-GC1, the pose-first placement pattern): the arm activates
// in POSITION mode — servo-held, no free-fall instant — the held
// posture is read, a start inside the soft-limit margin band is
// refused, and the scale-calibrated gravity currents are staged
// through the in-place switch to current mode
// (CraneX7::switchToCurrentModeWithPreload), so support flows from
// the first torque-on instant. The per-joint command_torque_scale is
// printed and recorded in the log header.
//
// Release protocol (both loops; owner decision 2026-11-29, replacing the
// M-GC3 "release on the cue" wording): NOTHING this program prints ever
// tells the operator to let go, and both transitions happen at the
// operator's command. The instructions are printed before the switch to
// current mode. Keys typed before the run was live never count: from the
// first cycle on, standard input is read and discarded (a bounded number
// of reads per cycle) until a read finds it EMPTY; only then is READY
// printed ("the float has started. KEEP SUPPORTING THE ARM") and a key
// accepted (review finding: a drain limited to the first cycle left the
// seventeenth of 17 stale lines to become the marker, and the operator's
// release press then ended the run; and on a terminal a zero-byte read, a
// typed Ctrl-D, is not "empty": only "nothing waiting" is). Input that
// never goes quiet means no
// READY, and the run ends at the marker deadline with the arm supported.
// ENTER is a newline: other bytes are never a press. The first ENTER
// after READY is the operator's own RELEASE MARKER, pressed as they release
// the arm: the CSV records the `released` column transition and one
// "release marker recorded" line acknowledges it. Outside feel-check, a
// SECOND ENTER ENDS THE RUN: the operator takes hold of the arm again and
// then presses, so the arm goes limp in their hands (an ENTER within 1 s
// of the marker or of another ENTER is ignored, so neither a double press
// nor a key held into autorepeat can end the run at the
// moment of release). The timers are backstops: without a second ENTER
// the run ends after the selected evaluation window (10 s by default),
// and without a marker within 8 s of the switch the run aborts (the
// commanded duration is only the outer deadline). A run the operator ended
// before its evaluation window completed is never acceptance evidence.
// Why no cue: the OS reports a line as accepted, not as seen; on a
// pseudo-terminal whose reader had stopped, a "release the arm NOW" cue
// was displayed after the run had ended and torque was gone (review
// finding), so queued output must never authorize a physical release.
//
// Usage: x7_float [--config path] [--port dev] [--log out.csv]
//                 [--evaluation-time seconds] [--feel]
//                 [--loop grid|reply [--rt-priority N --rt-cpu C]]
//                 [seconds]
//        x7_pd    [--config path] [--port dev] [--log out.csv]
//                 [--joint pan|tilt|twist|elbow|forearm|flex|wrist]
//                 --level N|A [--move] [--step positive|negative]
//                 [--lift-only] [--velocity-hysteresis] [--rest-on-grid]
//                 [--gains KEY=VALUE[,KEY=VALUE...]]
//                 [--evaluation-time seconds]
//                 --loop grid|reply [--rt-priority N --rt-cpu C]
//                 [seconds]
//        x7_pd    [--config path] [--port dev] [--log out.csv]
//                 [--joint NAME] --level A --track motion.zvs
//                 [--speed-stop rad/s] [--gains KEY=VALUE[,KEY=VALUE...]]
//                 [--evaluation-time seconds]
//                 --loop reply [--rt-priority N --rt-cpu C] [seconds]
//        x7_pd    [--config path] [--port dev] [--log out.csv]
//                 --joint elbow --breakaway positive|negative|
//                                           positive-negative|
//                                           negative-positive
//                 [--breakaway-ceiling Nm] [--evaluation-time seconds]
//                 --loop reply [--rt-priority N --rt-cpu C] [seconds]
//   --config MUST carry the approved vendor scales in every mode
//   (config/crane_x7_vendor_scale.toml) — refused before bus contact
//   otherwise; the repo default config is deliberately NOT accepted.
//   --evaluation-time sets the normal-mode, marker-anchored evaluation
//   window (default 10 s, range 5..50 s): how long after the release
//   marker the run ends when no second ENTER ends it first. The outer
//   duration must cover
//   the 8 s marker deadline, the selected window, and a 2 s margin.
//   A non-default window is demonstration-only: its log self-labels
//   "demonstration" and is never acceptance evidence.
//   It is rejected with --feel, whose duration already controls the
//   complete post-marker demonstration session.
//   --feel: feel-check mode for the M-GC3 back-drive confirmation.
//   The marker contract is UNCHANGED (ENTER as you release within 8 s
//   or the run aborts), but the session then runs to the
//   commanded outer deadline instead of ending after the evaluation
//   window or at a second ENTER — room to back-drive each joint
//   carefully. TORQUE REMAINS
//   ENABLED until that deadline (the console says so at the marker).
//   Duration is
//   bounded to 60 s in EVERY mode (normal runs self-terminate at the
//   selected marker-anchored window), and EVERY mode requires the
//   APPROVED vendor calibration vector (±1e-6) BEFORE bus contact — the
//   known-failed all-1.0 default, near-1 lookalikes, and
//   under-supporting low scales are all refused (feel-only
//   originally; mode-independent since the 2026-07-31 un-parking).
//   The log self-marks "# run_mode: feel-check" and is NEVER
//   acceptance evidence; the acceptance protocol (no --feel) is
//   unchanged.
//   --log is REQUIRED (un-parking condition): the file is created
//   EXCLUSIVELY — an existing file is refused, never overwritten —
//   enforcing the unique-filename-per-attempt rule before bus
//   contact. It writes one row per cycle through the CycleObserver — AFTER
//   writeCommand, so each row pairs three distinct events explicitly:
//   the FEEDBACK snapshot the cycle started from (q, dqservo — the
//   servo's lagged estimate — and current-derived tau_meas), THIS
//   CYCLE'S REQUEST (tau_request, the g(q) command, with its receipt:
//   submitted_seq / submission_time / accepted — it is applied LATER),
//   and the LATEST APPLIED command in the COHERENT SNAPSHOT
//   (tau_applied with the hardware clamp/gate flags). The applied
//   record may POSTDATE this row's feedback — the producer reads
//   before it writes — so tau_meas vs tau_applied in one row is not a
//   causal pair either: use the SIGNED feedback_minus_latest_apply
//   column to order the events before comparing torques. With a
//   command scale s < 1 the agreement print and tau_applied read
//   ~s × tau_request BY DESIGN — the scale is finally visible.
//   Reviewer-directed instrumentation (back-drive exceptions): in
//   feel-check mode, every ENTER press after the release marker is an
//   OPERATOR EVENT MARK — operator_event=1 on that row, its t the event
//   timestamp — so a felt notch can be correlated with current
//   behavior (outside feel-check the one such press is the operator's
//   end of the run, on the last row); goal_cnt/present_cnt carry the RAW
//   servo current counts
//   (goal from the latest applied record, present from feedback),
//   reconstructed exactly through the wire's own dxl conversion (a
//   deliberate raw-unit exception confined to this log). Raw
//   hardware CSVs land at the repo root gitignored and belong in the
//   private archive (docs/records/data-archive.md); use a unique filename per
//   attempt.
//   --loop chooses what paces the control loop. grid (the default) is the
//   session accepted on the arm at 100 Hz: arm::RealArm, whose background
//   thread reads, limits and writes on a host-timer grid and retransmits
//   the latest command. reply is the near-1 kHz loop
//   (docs/hardware/near-1khz.md), EXPERIMENTAL until its first supervised
//   hardware sitting: arm::ReplyPacedArm, whose bus IO runs on this thread
//   with no host timer (the feedback reply, delivered on the USB adapter's
//   1 ms tick, paces the loop), over the bounded Fast Sync Read of the
//   motion-only feedback window, with the runner's 1 kHz sample policy
//   (arm::replyPaced1kHzPolicy). replyLoop() below holds every number.
//   Every gate above is unchanged. What differs, in reply mode only:
//    * --rt-priority N --rt-cpu C run this thread under SCHED_FIFO N on
//      CPU C with 1 ns timer slack (util::RealtimePolicy; --rt-cpu alone
//      pins without a priority). The policy is applied before any bus
//      contact and after the log's writer thread exists, so that thread
//      keeps normal scheduling: a thread created afterwards would inherit
//      the policy and starve behind the busy-polling control thread.
//      Without a priority a warning says the timing is not representative.
//    * no background thread retransmits anything, and the servos' 100 ms
//      Bus Watchdog stops them when the bus falls silent: the arm,
//      controller and observer are built and the operator instructions
//      printed BEFORE the switch to current mode, and the first cycle
//      follows the switch with no output, file I/O or setup in between.
//    * no once-per-second measured-vs-predicted print (it computed a
//      second gravity vector and wrote to the terminal inside the cycle).
//      The few lines written during the run go through the non-blocking
//      console (common/operator_console.hpp), so this thread never waits
//      for the terminal: standard output is opened again with its own
//      non-blocking file description before any bus contact (a terminal,
//      pipe, socket or /dev/null; a regular file, whose write can wait on
//      its storage, anything else, or a failure refuses the run), and
//      everything stdio holds is flushed before the switch, so a direct
//      write never overtakes buffered text. Each line is written once; a
//      line the console refuses is dropped and counted (footer
//      console_lines_dropped), never retried, and never ends or alters the
//      run (the operator may already have let go).
//    * the release protocol is the one above; its lines (READY, the
//      marker's acknowledgement, an ignored press, EVENT MARKs) go through
//      the non-blocking console. Each of them, read late (after the run),
//      still tells nobody to let go. Nothing else is printed during the
//      run.
//    * the log keeps every column, and its applied record is the PREVIOUS
//      cycle's write (applied_seq = the previous row's submitted_seq). The
//      header adds "# loop: reply" and a "# reply_loop:" parameter line;
//      "# reply_paced: key=value ..." footer lines record the loop's
//      counters, why the arm stopped, how the run ended (operator_end=1:
//      the second ENTER), how many presses were ignored and how many
//      console lines were dropped. check_float_log.py --reply validates
//      such a log, and every other mode refuses it: the M-GC3 acceptance
//      was defined at 100 Hz. tools/rate_limits.py reads it.
//    * the end of the run prints a loop summary (rate, intervals,
//      failures, reply-to-write times, why the arm stopped).
//
// x7_pd (FloatApp::kWristPd): one arm joint runs arm::JointPd at one of the
// settings of its tuning, every other joint floats exactly as in
// x7_float (JointPd emits the same g(q) there). --joint picks the joint
// (PdJointSpec below), one of the seven arm joints (canonical 0..6; the
// gripper is not offered) by name: pan (0, servo ID 2), tilt (1, ID 3),
// twist (2, ID 4), elbow (3, ID 5), forearm (4, ID 6), flex (5, ID 7) and
// wrist (6, ID 8, the default). The wrist (the wrist rotation joint,
// rtctrl::arm::tuning::wrist_pd) has a gain ladder and runs on either
// loop; the elbow (rtctrl::arm::tuning::elbow_pd) has a gain ladder and
// runs on the reply-paced loop only; every other joint has no ladder
// (candidate A only) and runs on the reply-paced loop only. Every joint's
// candidate A and track figures are its row of
// rtctrl::arm::tuning::arm_pd::kJoints; the step's and the track's other
// settings are shared (elbow_pd). Below, "the joint" is the selected one
// and its constants are its table's.
// Everything above holds unchanged (the activation, the position-mode
// start, the soft-limit start check, the preloaded switch, the release
// protocol, the backstops, the verified shutdown and the log), except:
//    * --level N (required, 1..kLevelCount of the joint's ladder; the wrist
//      and the elbow only) picks the gains; --move asks for one reference
//      motion (with a ladder level only); --feel is refused; --joint takes
//      one of the seven names, once. Each is refused before any bus
//      contact when invalid. On a joint without a ladder --level must be A.
//    * --level A (the capital letter only) selects the joint's candidate A
//      (arm_pd::kJoints[joint].candidate_a: one stiffer setting OUTSIDE any
//      ladder, with its own cap, candidate_a_cap_nm; PdJointSpec::figures)
//      instead of a ladder level. Refused before the log is created and
//      before any bus contact: with --move (the reference motion is not
//      part of A's first trial), on --loop grid (the wrist's grid loop
//      runs its level 1 only), and, as every level, with
//      --breakaway; any other token (a lower-case a too) is refused as an
//      unknown level. --gains sets A's figures for one run (below).
//      Everything below holds for A unchanged, with the
//      run's cap (PdRun::capNm) where the ladder's stands: configurePd, the
//      "# pd:" line (level=A, A's kp, kd and cap_nm), the instructions and
//      the closing summary ("candidate A" where a ladder run says
//      "level N"). The instructions add two sentences for A: its feedback
//      can reach the larger cap and returns the joint's moving part (the
//      forearm on the elbow; PdJointSpec::moving_part) quickly once it
//      moves (the elbow's speed seen in simulation; on another joint, that
//      it is not yet known), and such a return can trip the motion stop.
//      The motion stop, the release protocol, the backstops and the
//      shutdown are the ladder's.
//    * --step positive|negative (with --level A only, hence --loop reply;
//      the words and the sign convention of --breakaway on the elbow, on
//      the joint's own sign) adds candidate A's reference step to the hold:
//      the trial of its return without a hand (owner's choice 2026-12-03;
//      the joint's own size, arm_pd::kJoints' step_rad: 10 degrees on the
//      shoulder tilt and the elbow, 5 on the other five joints;
//      elbow_pd::kCandidateAStepDelayS and
//      kCandidateAStepClearanceRad, shared by every joint;
//      PdJointSpec::candidate_a_step_*).
//      Refused before the log is created and before any bus contact,
//      each with its own message: with --breakaway, without
//      --level A (a ladder level, or no level), with --move, with another
//      word or without one, and given twice. The observer of the engaging
//      sample decides it as it decides a move: when the anchor just taken
//      has room for the step and its clearance on the step's side within
//      the joint's soft limits (gravity/wrist_pd_support.hpp: stepHasRoom),
//      JointPd::startStep sets the step for kCandidateAStepDelayS after
//      the marker (marker_->t_released + delay, the move's time base);
//      otherwise the step is REFUSED, the joint holds for the whole run,
//      and one console line says why (no room on that side, or the anchor
//      outside the limits), as for a refused move. The step is taken only
//      from rest on the anchor (reviewer, 2026-12-03: the tested starting
//      condition): the first update after the step's time decides, and
//      only when every reading of the joint in the
//      kCandidateAStepRestS (0.5 s) up to and including that update lay
//      within kCandidateAStepRestCounts (1) encoder count of the anchor's
//      (a band of 1.5 counts in rad, PdJointSpec::candidate_a_step_rest_*)
//      is the reference the anchor plus the signed step from that update
//      on, all at once, and stays there (its rate stays 0). Otherwise the
//      step is dropped for good and the run goes on as a hold at the
//      anchor (JointPd's kNotAtRest). The cycle whose update decided
//      writes one line through the non-blocking console (droppable; none
//      when the motion stop tripped on that sample): the step taken, or
//      NOT taken with the reading's distance from the anchor in counts in
//      that cycle. The log records a step as a move is recorded: the
//      "# pd:" line says motion=step with the UNSIGNED step in
//      amplitude_rad and the step's delay in move_delay_s (the same keys,
//      in the same order; peak_speed_rad_s as for a hold), the
//      "# pd_summary:" line move_t0 (the step's time) and the signed step
//      in move_amplitude once the step is set, move_started=1 only once it
//      was TAKEN, and move_refused=1 for the refusal at the engagement
//      (move_t0=-1, move_amplitude=0) or move_refused=2 for a step dropped
//      when its time came (not at rest), or with --lift-only
//      move_refused=3 for one dropped then as not a lift (below). A step
//      set but not yet decided
//      when the run ended has move_started=0 and move_refused=0 with its
//      move_t0 and move_amplitude. The instructions add what the step
//      does, how the joint's moving part (the forearm on the elbow) may
//      answer, that hands stay off until the run
//      is over, and that the step is taken only from rest. A step run is
//      ENDED WITH THE ARM UNTOUCHED (reviewer, 2026-12-03; catching the
//      arm is the owner's own procedure): at its end the joint may still be
//      pushed by the PD, with up to the cap after a step it could not
//      follow, or with the hold's answer after a step not taken with the
//      joint off its anchor, and a hand on the arm can break it loose. The
//      instructions and the marker's line say so in place of the hold's
//      "take hold of the arm, then ENTER"; the program's behaviour at the
//      second ENTER is the same. The
//      motion stop (its posture stays the release posture: the step is
//      inside its 30 degrees), the cap, the gain ramp, the backstops, the
//      second ENTER and the shutdown are unchanged. --level A without
//      --step is the hold above, unchanged.
//    * --track FILE.zvs (with --level A --loop reply only): candidate A
//      follows the joint's column of a recorded motion (JointPd::startTrack;
//      the shared elbow_pd::kTrack* and the joint's arm_pd feedforward and
//      effort limit).
//      Refused before the log is created and before any bus contact, each
//      with its own message: with --step, --move or --breakaway, without
//      --level A, on --loop grid, without a value or given
//      twice; --speed-stop X (the track's motion stop, kTrackSpeedStopRadS
//      by default, X within [kTrackSpeedStopMinRadS,
//      kTrackSpeedStopMaxRadS])
//      without --track, out of that range, not a number, without a value or
//      given twice. The file is loaded then (model::ZvsTrajectory, then
//      model::SplineTrajectory::fromZvs with its default options: any
//      exception is a refusal that prints its text) and checked on a 1 ms
//      grid (gravity/track_support.hpp): the joint's column within the
//      model's joint limits less kTrackClearanceRad at either end, its peak
//      reference speed at most half the speed stop, and the evaluation
//      window at least the start delay, the shortest home move, the rest,
//      the motion and kTrackTailS. The same clearance is checked again
//      against the servo's own soft limits right after the activation
//      (before the switch to current mode). The file's SHA-256 is taken
//      then too; the log never names the file. The observer of the engaging
//      sample decides the track as it decides a step: with the anchor
//      outside the soft limits (refused 1), or a home move from it so long
//      that the track no longer fits in the window (refused 2), the track is
//      REFUSED, the joint holds for the whole run and one console line says
//      why; otherwise JointPd::startTrack starts the home move
//      kTrackStartDelayS after the marker, and one line says how far, how
//      long and when the motion would start. Each change of the track's
//      state writes one line through the non-blocking console (the home
//      move, the rest on the first frame, the motion with the reading's
//      distance from its first frame, NOT ARRIVED, TRACK LOST, the motion
//      over, or ended on a value that is not a number); none of them ends
//      the run, which ends as a step run does (ENDED WITH THE ARM
//      UNTOUCHED). A track run's motion stop is on speed alone (the speed
//      stop over kStopSpeedWindowS on joints 0-6, no displacement limit:
//      the owner's decision of 2026-12-04); every other run keeps 30
//      degrees and 2 rad/s. The log's "# pd:" line says motion=track (the
//      column's range in amplitude_rad, its peak reference speed in
//      peak_speed_rad_s, kTrackStartDelayS in move_delay_s), a "# track:"
//      line follows it (the file's SHA-256, its frames and spacing, the
//      spline's options, the column, every kTrack* in force, the speed stop
//      and, as its last keys, the friction level's load shares
//      ff_load_lift and ff_load_lower: 0 unless --gains sets them),
//      "# motion_stop:" says displacement_rad=none, each row appends
//      nine columns after pd_clamped (pd_tau then has nine decimals), and a
//      "# track_summary:" line comes before "# motion_stop_summary:".
//    * --joint all (with --level A --loop reply only; PdRun::all) puts every
//      arm joint (canonical 0..6) under candidate A at once; the gripper is
//      never enabled (its gravity term only). A hold (no motion option) or
//      --track FILE.zvs, whose one motion every joint follows together
//      (JointPd::startTrack: one home move for all, as long as the farthest
//      joint needs, one arrival watch and one loss watch over every joint).
//      Refused before the log is created and before any bus contact, each
//      with its own line naming the option: --breakaway,
//      --breakaway-ceiling, --step, --lift-only, --move, --rest-on-grid,
//      --feel, a level other than A (or none), a loop other than reply (or
//      none). --gains may then be given once per joint, each value
//      NAME:KEY=VALUE[,KEY=VALUE...] (gravity/pd_gains_option.hpp:
//      parsePdGainsAll, which also refuses ff_lift and ff_lower); a joint no
//      value names keeps its row of arm_pd::kJoints. Without "--joint all"
//      on the command line a second --gains is refused where it stands, as
//      before. The velocity filter, the hysteresis (one width for all), the
//      residual filter and the ramp are shared by the seven joints'
//      PdJointSpecs (pdJointSpecsShareSettings, checked at compile time).
//      configurePdAll sets each joint as configurePd sets one (with a track:
//      its feedforward with load shares 0 and its effort limit). With
//      --track every joint's column is checked before any bus contact as
//      one joint's is (the model's limits less kTrackClearanceRad, half the
//      speed stop, each refusal naming the joint; the window with the
//      shortest home move), again against each servo's own soft limits
//      right after the activation, and at the release marker
//      decideCommonTrackStart decides over the seven anchors: a joint
//      outside its limits (refused 1) or a common home move too long for
//      the window (refused 2) leaves the run a hold; otherwise
//      JointPd::startTrack, and the texts give its trackHomeDuration() and
//      the joint that sets it. Every console line names the joint it
//      concerns and says that every joint holds where a single joint's
//      says that joint holds; the run ends as a step run does (ENDED WITH
//      THE ARM UNTOUCHED), the hold too. The motion stop is the track's
//      (speed alone) or the hold's (30 degrees, 2 rad/s). The log: run_mode
//      arm-pd; "# pd: joints=0-6 ..." (the shared settings, motion=hold or
//      track, gains=own when any joint set its own figures), one
//      "# pd_joint:" line per joint (its figures in force and, with a
//      track, its column and feedforward), with a track the "# track:"
//      line's shared keys only; per joint J the columns pd_q_refJ,
//      pd_dq_refJ, pd_vJ, pd_tauJ (with a track pd_ddq_refJ, pd_ff_modelJ,
//      pd_tau_ffJ, pd_tau_appliedJ), pd_flagsJ (bit 0 the cap, 1 the
//      feedforward's bound, 2 the effort limit), and with a track one
//      pd_track_state last; after the footer "# pd_summary:" (engaged,
//      engage_t), one "# pd_joint_summary:" line per joint, with a track
//      "# track_summary:" (without the per-joint counts), then
//      "# motion_stop_summary:". check_float_log.py --pd reads such a log
//      (a track's against its recorded motion, --track-motion FILE.zvs).
//    * --loop grid|reply is REQUIRED (x7_float keeps its default), and
//      --loop grid runs the wrist at --level 1 only, without
//      --velocity-hysteresis: levels 2 and 3 and the hysteresis are
//      qualified in simulation on the reply-paced loop only (at 100 Hz,
//      level 3 oscillates against the cap in simulation). Every other joint
//      requires --loop reply and refuses --velocity-hysteresis at a ladder
//      level (there it is the wrist's only), and candidate A requires
//      --loop reply on the wrist too. Each refusal comes before the log is
//      created and before any bus contact.
//    * PD runs are demonstrations, never acceptance evidence: the default
//      evaluation window is 30 s (default duration 45 s), the window keeps
//      the reviewed 5..50 s range and the duration rules, and the 10 s
//      acceptance window is refused.
//    * the PD engages at the operator's release marker (JointPd's deferred
//      engagement; reviewer blocker, gate 2: a reference captured at the
//      first cycle pulled a joint the operator had moved while supporting
//      the arm back toward a stale posture at release). Until then the
//      joint floats like every other joint (gravity alone). The marker
//      cycle's observer asks for the engagement, so the NEXT cycle's sample
//      (the engaging sample) anchors the reference where the joint is at
//      that moment and starts the gain ramp; its own feedback is zero. The
//      feedback torque is capped at kTorqueCapNm (candidate A: at the
//      joint's candidate_a_cap_nm, or with --gains the run's own cap);
//      nothing stops or trips
//      the run on tracking error or on the PD's saturation (a nudge by hand
//      saturates it by design).
//    * the motion stop (gravity/motion_envelope.hpp; gate-2 review, owner
//      decision 2026-11-30: a wide automatic stop after the release only):
//      the engaging sample is also the release posture of all seven arm
//      joints (0..6), held or floating. From the next sample on, the first
//      one on which any of them is more than kStopDisplacementRad (30
//      degrees) from it, or moved faster than kStopSpeedRadS (2 rad/s) on
//      average over at least kStopSpeedWindowS (50 ms), ends the run:
//      that sample's row logged as the last one, then the same verified
//      shutdown as the operator's second ENTER (the arm goes limp), then a
//      closing "MOTION STOP ended this run" block. The reply loop also
//      writes one "MOTION STOP" line in the tripping cycle, through the
//      non-blocking console (droppable). The grid loop writes nothing to
//      the console in that cycle: a stdio write there can wait on a
//      console nobody reads and would hold back the stop (gate-2 review).
//      Its other lines are still stdio; one of them blocking leaves the
//      end of the run to the host deadman (250 ms) and the servos' bus
//      watchdog, not to the verified shutdown. A run the motion stop ended
//      is unsuccessful (exit status 1, as every other unsuccessful end).
//      The instructions before the switch say so.
//    * --velocity-hysteresis (at a ladder level on the wrist only; with
//      --level A on every joint, with a hold, --step or --track) switches
//      the PD's velocity estimate to the hysteresis variant
//      (wrist_pd::kVelocityHysteresis and kVelocityResidualTau, which
//      arm_pd names for candidate A; JointPd explains it). The default is
//      the estimate that ran on the arm on 2026-11-30.
//    * --rest-on-grid (with --level A on every joint, in a hold or with
//      --step; refused with --track, with --breakaway and at a ladder
//      level) moves a reference at rest to the nearest encoder reading
//      (JointPd::setReferenceGrid with arm_pd::kReferenceGrid): a step's
//      new reference is then a whole number of counts from the release
//      reading. The "# pd:" line carries ref_grid_rad only with it.
//    * --gains KEY=VALUE[,KEY=VALUE...] (with --level A on every joint, in a
//      hold, with --step and with --track; refused with --breakaway and at
//      a ladder level) sets candidate A's figures for one run: kp, kd, cap
//      (the feedback's cap) and, with --track only, ff_friction (the track
//      feedforward's friction level), effort (the track's effort limit) and
//      ff_lift and ff_lower (the friction level's share of the joint's
//      gravity term while the reference lifts and while it lowers,
//      JointPd::TrackFeedforward's load_lift and load_lower; on the four
//      large joints only); a key not given keeps the joint's row of
//      arm_pd::kJoints, which has no load share (0). The
//      parsing, the option's bounds (arm_pd::kGainLimits: a safety gate,
//      not recommendations) and the refusals of the list are
//      gravity/pd_gains_option.hpp's; each refusal comes before the log is
//      created and before any bus contact. The values in force feed
//      everything candidate A's figures feed (configurePd, PdRun::capNm,
//      the track's feedforward and effort limit), the console says that the
//      joint runs with its own gains and names candidate A's figures they
//      replace, and the "# pd:" line (level=A, kp, kd and cap_nm in force)
//      ends with gains=own; the "# track:" line carries the friction level,
//      the effort limit and the two load shares in force. Without the
//      option every text and every log line is as before, but for the
//      "# track:" line's two load shares, which every track log declares
//      (0 without the keys) since 2026-12-09.
//    * --lift-only (with --joint tilt --step only; reviewer, 2026-12-08:
//      a positive step from a release leaning back went with gravity and
//      the arm dropped 13.8 degrees) takes the step only when it lifts the
//      arm against gravity. In the engaging cycle, after the room check
//      (whose refusal and line keep their precedence), the anchor's reading
//      of the tilt and the tilt's gravity term of that same update
//      (JointPd's telemetry tau_g: the engaging sample's g(q), the row's
//      tau_request1 less its pd_tau, which is 0 there) must pass
//      gravity/wrist_pd_support.hpp's stepIsLift: the reading on the side
//      of zero the step moves toward upright from (a positive step needs a
//      negative reading, a forward lean) and the gravity term of the step's
//      sign, both strictly. Otherwise the step is REFUSED as for too
//      little room (move_refused=1, no step, the tilt holds for the whole
//      run) and one console line gives both measured values and the
//      reason; the closing summary says it was the lift, not the room.
//      That early check is the operator's feedback only (reviewer,
//      2026-12-08: eight seconds too early, as the floating joints can
//      change the gravity term in between and the reading can move by one
//      count within the rest band): a step set is taken only when it lifts
//      in the update that would take it too (JointPd::startStep's
//      lift_only: after the rest check, on that update's reading and
//      gravity term). Otherwise it is dropped there (JointPd's kNotALift:
//      move_refused=3, no step, the tilt keeps holding at the anchor), and
//      that cycle writes one "<name> reference step NOT taken" line with
//      both values, as a step not at rest does; the closing summary says
//      so. Refused before the log is created and before any bus contact: on
//      another joint, without --step, with --track or --breakaway, and
//      given twice (a ladder level is the step's own refusal). The
//      instructions add two sentences, the "# pd:" line carries
//      lift_only=1 (after ref_grid_rad, before gains=own), and a
//      "# pd_lift:" line follows the "# pd_summary:" line (appendPdLift):
//      each decision's values at full precision, so that its result can be
//      recomputed exactly from the log. Without the option every text and
//      every log line is as before.
//    * --move: the observer of the engaging sample chooses the direction
//      from the ANCHOR and the joint's soft limits
//      (gravity/wrist_pd_support.hpp), so the whole planned excursion is
//      checked from the posture the reference uses, and starts the motion
//      (a minimum-jerk kMoveAmplitude out and back at kMovePeakSpeed)
//      kMoveDelayS after the marker, once, saying when and which way on the
//      console. With no room either way, or with the anchor itself
//      outside the soft limits (the joint carried there before the marker;
//      the motion's return leg would end outside them), the motion is
//      REFUSED: the run continues as a hold, and one console line says so.
//    * the log header says "# run_mode: <name>-pd" (wrist-pd, elbow-pd,
//      pan-pd, ...: --joint's value) and adds
//      a "# pd:" line (joint, level, gains, cap, filter, ramp, motion and
//      its unsigned amplitude, anchor=release) and a "# motion_stop:" line
//      (the stop's limits, joints 0-6, from the release); each row appends
//      pd_q_ref, pd_dq_ref, pd_v, pd_tau, pd_clamped (JointPd's telemetry
//      for the joint from this cycle's update), and after the reply loop's
//      footer a "# pd_summary:" line (the cap's count, the motion: started,
//      its start and signed amplitude, or refused, and --step's step taken,
//      refused, or dropped as not at rest; the engagement: engaged,
//      the engaging sample's time; and the rows on which the limiter
//      clamped or gated the joint's command, its clampedN/gatedN columns,
//      separate from the PD cap) and a "# motion_stop_summary:" line (did
//      the stop end the run, why, and the largest displacement and speed of
//      each arm joint inside the limits) end the log. check_float_log.py
//      --pd validates it and every other mode refuses it.
//    * --breakaway positive|negative (the elbow on the reply-paced loop only;
//      PdJointSpec::breakaway_offered) MEASURES the joint's breakaway torque
//      instead of running a PD: gravity/breakaway_probe.hpp holds the rules
//      (BreakawayProbe), this file only wires them in. The run's ceiling is
//      --breakaway-ceiling Nm (a whole number of kProbeStepNm steps, at
//      least one: probeCeilingWellFormed; kProbeCeilingNm without the
//      option; owner's decisions 2026-12-01). A request above
//      kProbeMaxCeilingNm is CAPPED at it (probeCeilingCapped), never
//      refused, and the operator is told three times: a WARNING on stderr
//      at once (before any bus contact), a NOTE line in the instructions
//      before the switch, and a sentence in the closing block. The joint
//      runs JointPd with
//      zero gains (no feedback at all) and a bias limit of the run's
//      ceiling (the probe's bias never exceeds it: BreakawayProbe::bias()
//      caps the top step at the ceiling), engaged at the release marker as
//      above, so it floats
//      like every other joint. The engaging cycle's observer starts the
//      probe with that sample; every later cycle whose sample the motion
//      stop let through ends the probe when the limiter clamped or gated the
//      joint's applied command (the bias was not delivered), updates it, and
//      hands its bias to JointPd (setBias: applied from the NEXT cycle's
//      command; a refused bias ends the probe, bias 0). Once the whole arm
//      has been still for kProbeStillWindowS the bias climbs by
//      kProbeStepNm every kProbeStepS in the chosen direction, up to the
//      run's ceiling, and is removed when a sustained displacement of the
//      joint is detected (or at another end the probe names). In the
//      review's words (gate-2 follow-up, finding 1), the result is the first
//      COMMANDED bias at which a sustained displacement was DETECTED and the
//      levels with none detected, at this dwell and this threshold: no
//      bracket of the friction; "ceiling" is none detected through it, no
//      lower bound; "inconclusive" is a staircase that ended with a
//      displacement pending (finding 2), neither a detection nor a ceiling.
//      The motion stop's displacement limit on the joint is
//      kProbeExcursionRad (5 degrees) instead of 30; a trip removes the bias
//      and ends the probe before the run ends, and the ended probe still
//      records the tripping sample in its travel after the end (finding 3).
//      One console line per probe transition (statements only).
//      Refused before any bus contact: on any joint but the elbow, on
//      --loop grid (or without --loop), with --level (the probe has no gain
//      level), --move,
//      --velocity-hysteresis or --feel, given twice, without a value or with
//      another; --breakaway-ceiling without --breakaway, given twice,
//      without a value, not a number, or not well formed. Defaults follow
//      the ceiling (probeDefaultWindowS): the window is long enough for the
//      settling deadline, the whole staircase and a margin, at least 40 s,
//      and the outer duration is the window plus 10 s; an explicit
//      --evaluation-time shorter than the settling deadline plus the
//      staircase is kept, with a WARNING on stderr before any bus contact.
//      Every text names the run's ceiling, and the "# probe:" line records
//      it (ceiling_nm) and the request (ceiling_requested_nm). The log says
//      "# run_mode: elbow-breakaway", its "# pd:" line level=0 kp=0 kd=0
//      motion=hold, its "# motion_stop:" line ends with the joint's own limit
//      (probe_joint, probe_displacement_rad), a "# probe:" line (the probe's
//      constants) follows it, each row appends probe_gravity (JointPd's
//      gravity term for the joint), probe_bias (the bias in this row's
//      command), probe_level and probe_state (the probe's after this row),
//      and a "# probe_summary:" line (the probe's result, with the release
//      posture q_release) comes between the "# pd_summary:" and
//      "# motion_stop_summary:" lines. The exit status
//      follows the rules above, whatever the probe's outcome.
//      tools/breakaway.py reads such logs.
//    * --breakaway positive-negative or negative-positive runs the probe in
//      BOTH directions within one launch, the first word's first
//      (gravity/breakaway_sequence.hpp: BreakawaySequence, 2 legs; plain
//      positive or negative is that sequence with 1 leg, exactly the probe
//      above). The arm keeps floating between the two staircases. When the
//      first leg ends with a completed observation (onset or ceiling), the
//      second starts in the same sample in the other direction, with a still
//      window of its own (its deadline counted from the first leg's end),
//      and only at the first leg's still posture and gravity term
//      (BreakawayProbe::Gate, kProbeMatchPostureRad on joints
//      kProbeMatchJointFirst to kProbeMatchJointLast, kProbeMatchGravityNm):
//      otherwise it ends as posture_changed, with no bias. Every other end of
//      the first leg ends the probe. --breakaway-ceiling applies to each leg,
//      and every refusal above applies unchanged. The default window is long
//      enough for both legs (two settling deadlines, two staircases and the
//      margin, at least 40 s; refused when that is above the reviewed
//      maximum), the outer duration the window plus 10 s; an explicit
//      shorter --evaluation-time is kept with a WARNING, as above. The
//      cycle's order is the probe's: on a motion-stop trip the bias goes, the
//      running leg ends, and the sequence takes the tripping sample; the
//      limiter's and a refused bias's ends act on the running leg. The
//      console lines carry the leg ("breakaway probe 1/2", "2/2"), the
//      instructions describe both staircases, and the closing block has one
//      part per leg and a line on the second leg's start (the excursion).
//      The log: the "# probe:" line adds legs=2 and the posture tolerances
//      (match_posture_rad, match_gravity_nm, match_joints; a one-direction
//      log says legs=1; every probe log's line then ends with
//      compare=counts: the probe compares positions in whole encoder
//      half-counts, breakaway_probe.hpp, and a log without the key is from
//      before that), the rows add probe_leg after probe_state (0 before
//      the probe starts, then the leg the probe columns report: 2 from the
//      sample after the one that ended the first leg), state 10 is
//      posture_changed, and a "# probe_summary2:" line (the second leg's
//      result with the excursion and the gate's finding; state=idle when it
//      never started) follows the "# probe_summary:" line, which stays the
//      first leg's.
//    * the upper-arm twist's own limit (breakaway_probe.hpp: kProbeTwistJoint
//      may be kProbeTwistCounts from its still position when that is within
//      kProbeTwistRangeRad of zero, kProbeOtherCounts otherwise; each leg
//      decides from its own still position). The "# probe:" line ends
//      "compare=counts twist_joint=2 twist_counts=12 twist_range_rad=0.174533"
//      (a log without the twist keys is from before that, its limit
//      other_counts for every joint); each summary line ends with the leg's
//      twist_limit_counts (0 when its still window never completed),
//      old_limit_t and old_limit_level (the first sample at which the twist
//      was beyond kProbeOtherCounts while the wider limit applied, where the
//      earlier rule would have ended the staircase, and the level then; -1
//      and 0 when none); and the closing block says, per leg whose
//      staircase began, which limit the twist had and when it passed the
//      earlier one. After the summary lines, before the motion stop's, a
//      "# servo_temperature_c: start=... end=..." line records the eight
//      servos' temperatures (whole degrees C, canonical order; the reviewer
//      asked that the available temperature be recorded): start from the
//      last feedback before the run's first cycle, end from the last
//      feedback the run read, both taken on the main thread outside the
//      run (nothing is taken in a cycle). The full feedback window, with
//      the temperatures, is read at activation and every 100 ms of the run.

#include <fcntl.h>
#include <unistd.h>

#include <algorithm>
#include <array>
#include <cerrno>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <limits>
#include <memory>
#include <optional>
#include <string>
#include <vector>

#include "rtctrl/arm/crane_x7_tuning.hpp"
#include "rtctrl/arm/gravity_comp.hpp"
#include "rtctrl/arm/joint_pd.hpp"
#include "rtctrl/arm/real_arm.hpp"
#include "rtctrl/arm/reply_paced_arm.hpp"
#include "rtctrl/arm/runner.hpp"
#include "rtctrl/dxl/conversions.hpp"
#include "rtctrl/dxl/sync_group.hpp"
#include "rtctrl/hw/command_current.hpp"
#include "rtctrl/model/chain_model.hpp"
#include "rtctrl/model/joint_map.hpp"
#include "rtctrl/model/spline_trajectory.hpp"
#include "rtctrl/model/zvector.hpp"
#include "rtctrl/model/zvs_trajectory.hpp"
#include "rtctrl/util/async_writer.hpp"
#include "rtctrl/util/realtime.hpp"
#include "common/operator_console.hpp"
#include "common/timing_log.hpp"
#include "common/x7_common.hpp"
#include "gravity/breakaway_probe.hpp"
#include "gravity/breakaway_sequence.hpp"
#include "gravity/float_app.hpp"
#include "gravity/gravity_support.hpp"
#include "gravity/motion_envelope.hpp"
#include "gravity/pd_gains_option.hpp"
#include "gravity/track_support.hpp"
#include "gravity/wrist_pd_support.hpp"

namespace arm = rtctrl::arm;
namespace hw = rtctrl::hw;
namespace model = rtctrl::model;
namespace wrist_pd = rtctrl::arm::tuning::wrist_pd;
namespace elbow_pd = rtctrl::arm::tuning::elbow_pd;
using x7::gravity::BreakawayProbe;
using x7::gravity::BreakawaySequence;
using x7::gravity::MotionEnvelope;

namespace {

// The grid loop's controller with the once-per-second measured vs
// predicted print (stdio: the grid loop's bus IO is on another thread).
// The float's is Reporting<arm::GravityComp>; x7_pd's grid loop runs
// Reporting<arm::JointPd>.
template <class Base>
struct Reporting : Base {
  Reporting(model::ChainModel& chain, const model::JointMap& map)
      : Base(chain, map), chain_(chain), map_(map) {}

  void update(const arm::JointState& state, arm::JointCommand& cmd,
              double t) override {
    Base::update(state, cmd, t);
    if (t - last_report_ >= 1.0) {
      last_report_ = t;
      chain_.gravityTorque(map_, state.q.get(), predicted_.get());
      std::printf("t=%4.0fs  measured vs predicted tau [Nm]:\n", t);
      for (int i = 0; i < model::kCanonicalDof; ++i) {
        std::printf("  j%d %+6.2f / %+6.2f", i,
                    zVecElemNC(state.tau.get(), i), predicted_[i]);
      }
      std::printf("\n");
    }
  }

  model::ChainModel& chain_;
  const model::JointMap& map_;
  model::ZVector predicted_{model::kCanonicalDof};
  double last_report_ = -1.0;
};
using ReportingGravityComp = Reporting<arm::GravityComp>;

// x7_pd: the reference motion starts this long after the release marker
// [s].
constexpr double kMoveDelayS = 2.0;

// x7_pd --level A on the elbow: the forearm's return speed seen in
// simulation, for the instructions [rad/s] (crane_x7_tuning.hpp,
// elbow_pd::kCandidateA: up to 1.6 rad/s on the dry-friction screen's
// assumptions, about 2 rad/s with easier sliding). No other joint has one
// (PdJointSpec::candidate_a_return_sim_rad_s).
constexpr double kCandidateAReturnSpeedSimRadS = 2.0;

// x7_pd's joint (--joint): its tuning (crane_x7_tuning.hpp, one source for
// the app, the sim acceptance and the tests: the wrist's and the elbow's
// ladders in wrist_pd and elbow_pd, candidate A and the track's per-joint
// figures in arm_pd::kJoints, the step's and the track's shared settings in
// elbow_pd) and how the console names it. Every use of the joint's constants
// goes through one of these.
struct PdJointSpec {
  const char* name;  // --joint's value; the log's run_mode is "<name>-pd"
  const char* article;  // "a" or "an", before the name in the texts
  int joint;            // canonical joint
  // The console's name for it: "the <part> (joint <joint>)", and with
  // name_servo ", servo ID <dxl_id>" before the parenthesis closes (the
  // wrist's texts never named its servo, and keep their words).
  const char* part;
  int dxl_id;
  bool name_servo;
  // What the operator sees move: the instructions' wording and the motion
  // line's ("the hand rotates" before the run, "the hand turns" at it).
  const char* motion_intro;
  const char* motion_start;
  // What candidate A returns or a step moves, and how, in the instructions:
  // "returns the <moving_part> quickly", "The <moving_part> then
  // <moving_verb> about 10 degrees", "may <moving_verb_base> when it is
  // touched" ("forearm", "swings", "swing" on the elbow).
  const char* moving_part;
  const char* moving_verb;
  const char* moving_verb_base;
  // --loop grid (the 100 Hz loop) is offered: the wrist (at level 1 only),
  // no other joint.
  bool grid_loop_offered;
  // The gain ladder, softest first, and its cap: the wrist's and the
  // elbow's; every other joint has none (null, 0 and 0: --level A only).
  const arm::tuning::PdLevel* levels;
  int level_count;
  double torque_cap_nm;
  double velocity_filter_tau;  // [s]
  // --velocity-hysteresis: offered at the joint's ladder levels or not
  // (with --level A it is offered on every joint), and its two values.
  bool velocity_hysteresis_offered;
  double velocity_hysteresis_rad;
  double velocity_residual_tau;  // [s]
  double ramp_s;
  // --move's reference motion: the wrist's and the elbow's (with a ladder
  // level); 0 on every other joint, where it is not offered.
  double move_amplitude;   // [rad], unsigned
  double move_peak_speed;  // [rad/s]
  // --breakaway (the breakaway probe, gravity/breakaway_probe.hpp) is
  // offered: the elbow only.
  bool breakaway_offered;
  // --level A (candidate A: one setting outside any ladder, with its own
  // bound on the feedback torque) and --track's feedforward and effort
  // limit: the joint's row of arm_pd::kJoints (every arm joint has one).
  const arm::tuning::arm_pd::Joint* figures;
  // candidate A's return speed seen in simulation, for the instructions
  // [rad/s]: the elbow's (kCandidateAReturnSpeedSimRadS); 0 on every other
  // joint, where it is not yet known (the texts say so).
  double candidate_a_return_sim_rad_s;
  // --step (candidate A's reference step): its size [rad], unsigned, its
  // time after the release marker [s] and the room it needs beyond its size
  // on its side [rad] (elbow_pd::kCandidateAStep*, shared by every joint).
  double candidate_a_step_rad;
  double candidate_a_step_delay_s;
  double candidate_a_step_clearance_rad;
  // The step's rest check (JointPd::startStep): every reading of the
  // joint in the last candidate_a_step_rest_s [s] before the step within
  // candidate_a_step_rest_counts encoder counts of the anchor's
  // (elbow_pd::kCandidateAStepRest*, shared by every joint).
  int candidate_a_step_rest_counts;
  double candidate_a_step_rest_s;
  // What the operator sees the joint do on a positive and on a negative
  // step (and a home move that way), whatever the posture (the elbow's
  // angle is 0 with the arm straight and negative when bent, limits -161 to
  // 0 degrees).
  const char* step_positive_does;
  const char* step_negative_does;
};

namespace arm_pd = rtctrl::arm::tuning::arm_pd;

// A joint with no gain ladder (every arm joint but the wrist and the
// elbow): candidate A only, on the reply-paced loop, as a hold, with --step
// or with --track; the step's and the track's shared settings from
// elbow_pd.
constexpr PdJointSpec candidateAOnlySpec(
    const char* name, int joint, const char* part, int dxl_id,
    const char* moves, const char* moving_part, const char* moving_verb,
    const char* moving_verb_base, const char* step_positive_does,
    const char* step_negative_does) {
  return PdJointSpec{
      name,                                   // name
      "a",                                    // article
      joint,                                  // joint
      part,                                   // part
      dxl_id,                                 // dxl_id
      true,                                   // name_servo
      moves,                                  // motion_intro
      moves,                                  // motion_start
      moving_part,                            // moving_part
      moving_verb,                            // moving_verb
      moving_verb_base,                       // moving_verb_base
      false,                                  // grid_loop_offered
      nullptr,                                // levels
      0,                                      // level_count
      0.0,                                    // torque_cap_nm
      elbow_pd::kVelocityFilterTau,           // velocity_filter_tau
      false,                                  // velocity_hysteresis_offered
      arm_pd::kVelocityHysteresis,            // velocity_hysteresis_rad
      arm_pd::kVelocityResidualTau,           // velocity_residual_tau
      elbow_pd::kRampS,                       // ramp_s
      0.0,                                    // move_amplitude
      0.0,                                    // move_peak_speed
      false,                                  // breakaway_offered
      &arm_pd::kJoints[joint],                // figures
      0.0,                                    // candidate_a_return_sim_rad_s
      arm_pd::kJoints[joint].step_rad,        // candidate_a_step_rad
      elbow_pd::kCandidateAStepDelayS,        // candidate_a_step_delay_s
      elbow_pd::kCandidateAStepClearanceRad,  // candidate_a_step_clearance_rad
      elbow_pd::kCandidateAStepRestCounts,    // candidate_a_step_rest_counts
      elbow_pd::kCandidateAStepRestS,         // candidate_a_step_rest_s
      step_positive_does,                     // step_positive_does
      step_negative_does,                     // step_negative_does
  };
}

constexpr PdJointSpec kPanPdSpec = candidateAOnlySpec(
    "pan", 0, "shoulder pan joint", 2, "the whole arm swings about the base",
    "whole arm", "swings", "swing",
    "the whole arm swings counterclockwise seen from above",
    "the whole arm swings clockwise seen from above");

constexpr PdJointSpec kTiltPdSpec = candidateAOnlySpec(
    "tilt", 1, "shoulder tilt joint", 3,
    "the upper arm tilts and the whole arm with it", "upper arm", "tilts",
    "tilt", "the upper arm tilts in the joint's positive direction",
    "the upper arm tilts in the joint's negative direction");

constexpr PdJointSpec kTwistPdSpec = candidateAOnlySpec(
    "twist", 2, "upper-arm twist joint", 4,
    "the forearm swings about the upper arm", "forearm", "swings", "swing",
    "the forearm swings about the upper arm in the joint's positive "
    "direction",
    "the forearm swings about the upper arm in the joint's negative "
    "direction");

constexpr PdJointSpec kForearmPdSpec = candidateAOnlySpec(
    "forearm", 4, "forearm twist joint", 6, "the hand rolls about the forearm",
    "hand", "rolls", "roll",
    "the hand rolls about the forearm in the joint's positive direction",
    "the hand rolls about the forearm in the joint's negative direction");

constexpr PdJointSpec kFlexPdSpec = candidateAOnlySpec(
    "flex", 5, "wrist flex joint", 7, "the hand bends at the wrist", "hand",
    "bends", "bend",
    "the hand bends at the wrist in the joint's positive direction",
    "the hand bends at the wrist in the joint's negative direction");

constexpr PdJointSpec kWristPdSpec{
    "wrist",                         // name
    "a",                             // article
    wrist_pd::kJoint,                // joint
    "wrist rotation joint",          // part
    8,                               // dxl_id
    false,                           // name_servo
    "the hand rotates",              // motion_intro
    "the hand turns",                // motion_start
    "hand",                          // moving_part
    "rotates",                       // moving_verb
    "rotate",                        // moving_verb_base
    true,                            // grid_loop_offered
    wrist_pd::kLevels,               // levels
    wrist_pd::kLevelCount,           // level_count
    wrist_pd::kTorqueCapNm,          // torque_cap_nm
    wrist_pd::kVelocityFilterTau,    // velocity_filter_tau
    true,                            // velocity_hysteresis_offered
    wrist_pd::kVelocityHysteresis,   // velocity_hysteresis_rad
    wrist_pd::kVelocityResidualTau,  // velocity_residual_tau
    wrist_pd::kRampS,                // ramp_s
    wrist_pd::kMoveAmplitude,        // move_amplitude
    wrist_pd::kMovePeakSpeed,        // move_peak_speed
    false,                           // breakaway_offered
    &arm_pd::kJoints[wrist_pd::kJoint],  // figures
    0.0,                             // candidate_a_return_sim_rad_s
    arm_pd::kJoints[wrist_pd::kJoint].step_rad,  // candidate_a_step_rad
    elbow_pd::kCandidateAStepDelayS,  // candidate_a_step_delay_s
    elbow_pd::kCandidateAStepClearanceRad,  // candidate_a_step_clearance_rad
    elbow_pd::kCandidateAStepRestCounts,    // candidate_a_step_rest_counts
    elbow_pd::kCandidateAStepRestS,         // candidate_a_step_rest_s
    "the hand rotates in the joint's positive direction",  // step_positive_does
    "the hand rotates in the joint's negative direction",  // step_negative_does
};

constexpr PdJointSpec kElbowPdSpec{
    "elbow",                       // name
    "an",                          // article
    elbow_pd::kJoint,              // joint
    "elbow",                       // part
    5,                             // dxl_id
    true,                          // name_servo
    "the forearm swings",          // motion_intro
    "the forearm swings",          // motion_start
    "forearm",                     // moving_part
    "swings",                      // moving_verb
    "swing",                       // moving_verb_base
    false,                         // grid_loop_offered
    elbow_pd::kLevels,             // levels
    elbow_pd::kLevelCount,         // level_count
    elbow_pd::kTorqueCapNm,        // torque_cap_nm
    elbow_pd::kVelocityFilterTau,  // velocity_filter_tau
    false,                         // velocity_hysteresis_offered
    arm_pd::kVelocityHysteresis,   // velocity_hysteresis_rad
    arm_pd::kVelocityResidualTau,  // velocity_residual_tau
    elbow_pd::kRampS,              // ramp_s
    elbow_pd::kMoveAmplitude,      // move_amplitude
    elbow_pd::kMovePeakSpeed,      // move_peak_speed
    true,                          // breakaway_offered
    &arm_pd::kJoints[elbow_pd::kJoint],     // figures
    kCandidateAReturnSpeedSimRadS,          // candidate_a_return_sim_rad_s
    arm_pd::kJoints[elbow_pd::kJoint].step_rad,  // candidate_a_step_rad
    elbow_pd::kCandidateAStepDelayS,        // candidate_a_step_delay_s
    elbow_pd::kCandidateAStepClearanceRad,  // candidate_a_step_clearance_rad
    elbow_pd::kCandidateAStepRestCounts,    // candidate_a_step_rest_counts
    elbow_pd::kCandidateAStepRestS,         // candidate_a_step_rest_s
    "the elbow straightens",       // step_positive_does
    "the elbow bends further",     // step_negative_does
};

// --joint's values, in canonical order (canonical arm joints 0..6; the
// gripper, 7, is not offered).
constexpr const PdJointSpec* kPdJointSpecs[] = {
    &kPanPdSpec,     &kTiltPdSpec, &kTwistPdSpec, &kElbowPdSpec,
    &kForearmPdSpec, &kFlexPdSpec, &kWristPdSpec};
constexpr int kPdJointSpecCount =
    static_cast<int>(sizeof kPdJointSpecs / sizeof kPdJointSpecs[0]);
static_assert(kPdJointSpecCount == arm_pd::kJointCount,
              "one --joint per arm joint");
constexpr bool pdJointSpecsInOrder() {
  for (int j = 0; j < kPdJointSpecCount; ++j) {
    if (kPdJointSpecs[j]->joint != j) return false;
    if (kPdJointSpecs[j]->figures->joint != j) return false;
  }
  return true;
}
static_assert(pdJointSpecsInOrder(),
              "each --joint names its own canonical joint and its own row of "
              "arm_pd::kJoints");
// x7_pd --joint all: JointPd has one velocity filter, one hysteresis (and
// its residual filter) and one ramp for every joint, so the seven joints'
// settings must be one: configurePdAll and the "# pd:" line take them from
// the first spec.
constexpr bool pdJointSpecsShareSettings() {
  const PdJointSpec& first = *kPdJointSpecs[0];
  for (int j = 1; j < kPdJointSpecCount; ++j) {
    const PdJointSpec& s = *kPdJointSpecs[j];
    if (s.velocity_filter_tau != first.velocity_filter_tau) return false;
    if (s.velocity_hysteresis_rad != first.velocity_hysteresis_rad) {
      return false;
    }
    if (s.velocity_residual_tau != first.velocity_residual_tau) return false;
    if (s.ramp_s != first.ramp_s) return false;
  }
  return true;
}
static_assert(pdJointSpecsShareSettings(),
              "--joint all needs one velocity filter, hysteresis, residual "
              "filter and ramp for every arm joint");

// "pan, tilt, twist, elbow, forearm, flex or wrist": --joint's values, for
// the messages.
std::string pdJointNames() {
  std::string out;
  for (int j = 0; j < kPdJointSpecCount; ++j) {
    if (j > 0) out += j == kPdJointSpecCount - 1 ? " or " : ", ";
    out += kPdJointSpecs[j]->name;
  }
  return out;
}

// The instructions' account of candidate A's return speed: the one seen in
// simulation (the elbow's), or that none is known yet on this joint.
std::string candidateASpeedNote(const PdJointSpec& spec) {
  char buf[96];
  if (spec.candidate_a_return_sim_rad_s > 0.0) {
    std::snprintf(buf, sizeof buf, "up to about %g rad/s in simulation",
                  spec.candidate_a_return_sim_rad_s);
  } else {
    std::snprintf(buf, sizeof buf,
                  "how fast is not yet known on this joint");
  }
  return buf;
}

// "the wrist rotation joint (joint 6)", "the elbow (joint 3, servo ID 5)".
std::string pdJointTitle(const PdJointSpec& spec) {
  char buf[96];
  if (spec.name_servo) {
    std::snprintf(buf, sizeof buf, "the %s (joint %d, servo ID %d)",
                  spec.part, spec.joint, spec.dxl_id);
  } else {
    std::snprintf(buf, sizeof buf, "the %s (joint %d)", spec.part,
                  spec.joint);
  }
  return buf;
}

// x7_pd --joint all: every joint named with its servo, the wrist too (its
// own runs' texts keep their words): "the wrist rotation joint (joint 6,
// servo ID 8)". The control thread's lines print the same words with
// "the %s (joint %d, servo ID %d)" (no allocation there).
std::string pdAllJointTitle(const PdJointSpec& spec) {
  char buf[96];
  std::snprintf(buf, sizeof buf, "the %s (joint %d, servo ID %d)", spec.part,
                spec.joint, spec.dxl_id);
  return buf;
}

// x7_pd --track: the recorded motion, loaded and checked before any bus
// contact (the spline itself is owned by floatAppMain and outlives the
// run), and what the log and the texts say of it. The file's path or name
// is never kept here: the log must not carry it.
struct PdTrack {
  const model::SplineTrajectory* motion = nullptr;
  std::string sha256;           // of the file's bytes, hex
  std::size_t file_frames = 0;  // the file's frames (no rests)
  double frame_dt_s = 0.0;      // their common spacing
  model::SplineTrajectory::Options options;  // the spline's (its defaults)
  int rest_frames = 0;                       // the spline's, at each end
  x7::gravity::TrackColumn column;  // the joint's, on the 1 ms grid
  // --joint all: every arm joint's column instead (column stays unused);
  // each has the motion's duration
  x7::gravity::TrackColumn columns[arm_pd::kJointCount];
  // --speed-stop: the motion stop's speed limit of the track run [rad/s]
  double speed_stop_rad_s = elbow_pd::kTrackSpeedStopRadS;
};

// x7_pd's run: the joint, the gain level and whether there is a reference
// motion, fixed before the switch to current mode. The motion's direction
// is not: it is chosen from the anchor, at the release marker.
struct PdRun {
  const PdJointSpec* spec = &kWristPdSpec;  // --joint (wrist by default)
  int level = 0;  // 1..spec->level_count; 0 with candidate A
  // --level A: candidate A (spec->figures->candidate_a), outside any ladder.
  bool candidate_a = false;
  double kp = 0.0;
  double kd = 0.0;
  // --gains (with candidate A only): the joint runs with its own gains,
  // `gains` (the values in force: the given ones, candidate A's for the
  // keys not given; gravity/pd_gains_option.hpp), and kp and kd above are
  // gains' too. Without the option own_gains is false and gains unused.
  bool own_gains = false;
  x7::gravity::PdGains gains;
  // The bound on the PD's feedback torque in this run [Nm]: candidate A's
  // own (the run's own with --gains), or the joint's ladder cap (a
  // breakaway probe run keeps the ladder's, as before).
  double capNm() const {
    if (own_gains) return gains.capNm();
    return candidate_a ? spec->figures->candidate_a_cap_nm
                       : spec->torque_cap_nm;
  }
  // --track: the feedforward's friction level and the bound on feedback and
  // feedforward together [Nm], the joint's row of arm_pd::kJoints or, with
  // --gains, the run's own.
  double trackFfFrictionNm() const {
    return own_gains ? gains.ffFrictionNm()
                     : spec->figures->track_ff_friction_nm;
  }
  double trackEffortLimitNm() const {
    return own_gains ? gains.effortNm() : spec->figures->track_effort_limit_nm;
  }
  // --track: the friction level's shares of the gravity term while the
  // reference lifts and while it lowers [-] (JointPd::TrackFeedforward's
  // load_lift and load_lower): 0, as arm_pd::kJoints has none, or with
  // --gains the run's own (ff_lift, ff_lower; the four large joints only).
  double trackFfLoadLift() const {
    return own_gains ? gains.ffLoadLift() : 0.0;
  }
  double trackFfLoadLower() const {
    return own_gains ? gains.ffLoadLower() : 0.0;
  }
  bool move = false;
  // --step: candidate A's reference step, its direction on the joint, +1 or
  // -1 (the operator's choice, never swapped); 0 without it.
  int step_sign = 0;
  bool step() const { return step_sign != 0; }
  // --lift-only (with --step on the tilt only): the step is taken only when
  // it lifts the arm against gravity (gravity/wrist_pd_support.hpp:
  // stepIsLift), decided at the engagement and again in the update that
  // would take it (JointPd::startStep's lift_only).
  bool lift_only = false;
  // --track: candidate A follows a recorded motion on the joint, and the
  // motion once loaded (track_info.motion: null until then).
  bool track = false;
  PdTrack track_info;
  bool velocity_hysteresis = false;  // --velocity-hysteresis
  bool rest_on_grid = false;         // --rest-on-grid (candidate A only)
  // --breakaway: the bias direction on the joint, +1 or -1 (the first
  // leg's, with two legs); 0 for a PD run. A probe run has no level and zero
  // gains (level, kp and kd stay 0).
  int breakaway_sign = 0;
  bool breakaway() const { return breakaway_sign != 0; }
  // --breakaway positive-negative|negative-positive: 2 (both directions in
  // one launch, BreakawaySequence); 1 for positive or negative.
  int breakaway_legs = 1;
  // --breakaway-ceiling: the largest bias of the staircase [Nm] as asked
  // for (probeCeilingWellFormed), and as the run uses it (the request, or
  // kProbeMaxCeilingNm when the request is above it: capped);
  // kProbeCeilingNm both without the option.
  double breakaway_ceiling_requested_nm = x7::gravity::kProbeCeilingNm;
  double breakaway_ceiling_nm = x7::gravity::kProbeCeilingNm;
  bool breakaway_ceiling_capped = false;
  // --joint all: every arm joint under candidate A, each with its figures in
  // force in gains_all (its own where a --gains value named it, else its
  // row of arm_pd::kJoints; parsePdGainsAll). spec, kp, kd, own_gains and
  // gains are then not any joint's and are not used for the joints.
  bool all = false;
  x7::gravity::PdGainsAll gains_all;
  // --joint all: some joint runs with its own figures (gains=own)
  bool anyOwnGains() const {
    for (int j = 0; j < arm_pd::kJointCount; ++j) {
      if (gains_all.own[j]) return true;
    }
    return false;
  }
};

// The console's name of a PD run's gains: "level 2", "candidate A", or
// "with its own gains" (--gains).
std::string pdSettingName(const PdRun& run) {
  if (run.own_gains) return "with its own gains";
  if (run.candidate_a) return "candidate A";
  return "level " + std::to_string(run.level);
}

// x7_pd --gains: what the run's own gains replace, in words: "Kd 0.125 Nm
// s/rad in place of candidate A's Kd 0.25 Nm s/rad" (the keys given, as
// gravity/pd_gains_option.hpp's pdGainsText lists them).
std::string pdOwnGainsWords(const PdRun& run) {
  return x7::gravity::pdGainsText(run.gains, run.gains) +
         " in place of candidate A's " +
         x7::gravity::pdGainsText(
             run.gains, x7::gravity::pdTableGains(run.spec->joint));
}

// How fast the PD returns the joint's moving part, for the instructions:
// candidate A's (candidateASpeedNote), or not known with --gains.
std::string pdSpeedNote(const PdRun& run) {
  if (run.own_gains) return "how fast is not known with these gains";
  return candidateASpeedNote(*run.spec);
}

// The "# pd:" line's level value: the ladder's index, or A.
std::string pdLevelToken(const PdRun& run) {
  return run.candidate_a ? std::string("A") : std::to_string(run.level);
}

// "positive" or "negative": the console's and the instructions' name of a
// direction on a joint.
const char* directionName(int sign) {
  return sign > 0 ? "positive" : "negative";
}

// The feedback engages at the release marker (FloatLogObserver), never at
// the first cycle: the operator may move the joint while supporting the
// arm. The feedback is capped at the run's cap (candidate A's own, or the
// ladder's). A breakaway probe run (zero gains: no feedback at all) also
// accepts a bias up to the run's ceiling on the joint.
void configurePd(arm::JointPd& pd, const PdRun& run) {
  const PdJointSpec& spec = *run.spec;
  pd.setDeferredEngage(true);
  pd.setJoint(spec.joint, run.kp, run.kd, run.capNm());
  pd.setVelocityFilterTau(spec.velocity_filter_tau);
  if (run.velocity_hysteresis) {
    pd.setVelocityHysteresis(spec.velocity_hysteresis_rad);
    pd.setVelocityResidualTau(spec.velocity_residual_tau);
  }
  if (run.rest_on_grid) pd.setReferenceGrid(arm_pd::kReferenceGrid);
  pd.setRampTime(spec.ramp_s);
  if (run.breakaway()) {
    pd.setBiasLimit(spec.joint, run.breakaway_ceiling_nm);
  }
  if (run.track) {
    // x7_pd --track (candidate A only): the track's feedforward with the
    // chain model's term, and the bound on the whole added torque, from the
    // joint's row of arm_pd::kJoints, as tests/integration/
    // elbow_track_sim_test.cpp (the elbow) and joint_track_sim_test.cpp (any
    // arm joint) set them.
    // The friction level, its load shares and the effort limit are the
    // run's own with --gains (PdRun::trackFfFrictionNm, trackFfLoadLift,
    // trackFfLoadLower, trackEffortLimitNm); without it the shares are 0.
    const arm::tuning::arm_pd::Joint& f = *spec.figures;
    arm::JointPd::TrackFeedforward ff;
    ff.rotor = f.track_ff_rotor;
    ff.friction = run.trackFfFrictionNm();
    ff.limit = f.track_ff_limit_nm;
    ff.load_lift = run.trackFfLoadLift();
    ff.load_lower = run.trackFfLoadLower();
    pd.setTrackFeedforward(spec.joint, ff);
    pd.setTrackModelFeedforward(true);
    pd.setTrackEffortLimit(spec.joint, run.trackEffortLimitNm());
  }
}

// x7_pd --joint all: configurePd's per-joint part for every arm joint, with
// each joint's figures in force (PdRun::gains_all) and, with --track, its
// feedforward (the rotor and the bound from its row of arm_pd::kJoints, the
// friction level in force, load shares 0) and its effort limit; the shared
// part as configurePd sets it, from the first spec (the seven are one:
// pdJointSpecsShareSettings). The gripper is not enabled: its gravity term
// only. No reference grid and no bias limit: --rest-on-grid and --breakaway
// are refused with --joint all.
void configurePdAll(arm::JointPd& pd, const PdRun& run) {
  const PdJointSpec& shared = *kPdJointSpecs[0];
  pd.setDeferredEngage(true);
  for (int j = 0; j < kPdJointSpecCount; ++j) {
    const x7::gravity::PdGains& g = run.gains_all.gains[j];
    pd.setJoint(j, g.kp(), g.kd(), g.capNm());
  }
  pd.setVelocityFilterTau(shared.velocity_filter_tau);
  if (run.velocity_hysteresis) {
    pd.setVelocityHysteresis(shared.velocity_hysteresis_rad);
    pd.setVelocityResidualTau(shared.velocity_residual_tau);
  }
  pd.setRampTime(shared.ramp_s);
  if (run.track) {
    for (int j = 0; j < kPdJointSpecCount; ++j) {
      const arm::tuning::arm_pd::Joint& f = *kPdJointSpecs[j]->figures;
      const x7::gravity::PdGains& g = run.gains_all.gains[j];
      arm::JointPd::TrackFeedforward ff;
      ff.rotor = f.track_ff_rotor;
      ff.friction = g.ffFrictionNm();
      ff.limit = f.track_ff_limit_nm;
      ff.load_lift = 0.0;
      ff.load_lower = 0.0;
      pd.setTrackFeedforward(j, ff);
      pd.setTrackEffortLimit(j, g.effortNm());
    }
    pd.setTrackModelFeedforward(true);
  }
}

// x7_pd --track: the options JointPd::startTrack gets, every one from
// elbow_pd::kTrack* (the track's procedure, shared by every joint).
arm::JointPd::TrackOptions trackOptions() {
  arm::JointPd::TrackOptions o;
  o.home_peak_speed = elbow_pd::kTrackHomePeakSpeed;
  o.home_peak_accel = elbow_pd::kTrackHomePeakAccel;
  o.home_rest_s = elbow_pd::kTrackHomeRestS;
  o.arrival_tol = elbow_pd::kTrackArrivalTolRad;
  o.arrival_dwell_s = elbow_pd::kTrackArrivalDwellS;
  o.arrival_speed = elbow_pd::kTrackArrivalSpeed;
  o.loss_error = elbow_pd::kTrackLossErrorRad;
  o.loss_time_s = elbow_pd::kTrackLossTimeS;
  return o;
}

// x7_pd --joint all --track: the same, with the stall watch (a joint that
// pushes at its cap without moving the way it is pushed ends the track in
// the hold a loss ends it in; elbow_pd::kTrackStall*). One joint's track
// has none.
arm::JointPd::TrackOptions trackOptionsAll() {
  arm::JointPd::TrackOptions o = trackOptions();
  o.stall_time_s = elbow_pd::kTrackStallTimeS;
  o.stall_progress = elbow_pd::kTrackStallProgressRad;
  return o;
}

// Standard input made non-blocking for the release key, once.
void configureReleaseKey() {
  static bool configured = false;
  if (!configured) {
    const int flags = fcntl(STDIN_FILENO, F_GETFL, 0);
    if (flags >= 0) fcntl(STDIN_FILENO, F_SETFL, flags | O_NONBLOCK);
    configured = true;
  }
}

// One non-blocking read of standard input.
enum class KeyRead {
  kEmpty,  // nothing waiting
  kEnter,  // bytes that include a newline: an ENTER press
  kOther,  // anything else: no press, and not an empty input either
};

// On a TERMINAL only "nothing waiting" (EAGAIN) is empty: a zero-byte read
// there is a typed Ctrl-D, and a line typed after it can still be queued
// behind it (review finding: with Ctrl-D and ENTER typed before the
// launch, taking the zero-byte read for "empty" issued READY one read too
// early, the queued ENTER became the release marker, and the operator's
// release press ended the run). Any other input (a pipe, /dev/null) keeps
// its end-of-input and error behavior: nothing more can arrive from it.
KeyRead readKeys() {
  configureReleaseKey();
  static const bool terminal = isatty(STDIN_FILENO) == 1;
  char buf[256];
  const ssize_t n = read(STDIN_FILENO, buf, sizeof buf);
  if (n > 0) {
    return std::memchr(buf, '\n', static_cast<std::size_t>(n)) != nullptr
               ? KeyRead::kEnter
               : KeyRead::kOther;
  }
  if (n < 0 && (errno == EAGAIN || errno == EWOULDBLOCK)) {
    return KeyRead::kEmpty;
  }
  if (terminal || (n < 0 && errno == EINTR)) return KeyRead::kOther;
  return KeyRead::kEmpty;
}

// Nonblocking check for the release key: ENTER is a newline. Bytes
// without one are discarded and never count (review finding), and EOF on
// a piped stdin must never read as a keypress. Presses that arrive in one
// read are one press.
bool pollReleaseKey() { return readKeys() == KeyRead::kEnter; }

// Whatever is waiting on standard input before the run is live was typed
// before it, and is discarded. At most this many non-blocking reads per
// cycle (a terminal returns one line per read), so a cycle stays short.
constexpr int kStaleKeyReads = 16;

// One cycle's share of the startup drain. True once a read has found
// standard input EMPTY: only then may READY be issued and a key accepted.
// False when the reads were used up with input still arriving: the caller
// continues on the next cycle (review finding: stopping after one cycle's
// reads let the next stale line become the release marker).
bool drainStaleKeys() {
  for (int i = 0; i < kStaleKeyReads; ++i) {
    if (readKeys() == KeyRead::kEmpty) return true;
  }
  return false;
}

// Marker state shared between the observer (which detects and
// terminates) and main (which interprets the run's end).
struct ReleaseMarker {
  // Standard input was observed empty and READY issued: keys count.
  bool ready = false;
  bool released = false;
  double t_released = 0.0;
  bool window_complete = false;  // selected window ended after marker
  bool marker_timeout = false;   // no marker within 8 s of the switch
  bool operator_end = false;     // the second ENTER ended the run
  double t_end = 0.0;            // its time, when operator_end
  // ENTER presses sooner than kEndGuardS after the previous ENTER (the
  // marker or another ignored press): ignored.
  std::uint64_t ignored_presses = 0;
  // x7_pd: the motion stop ended the run (kind kNone otherwise): which
  // joint, the value against its limit, and the sample's time. With the
  // operator's end press in the same cycle both are recorded, and the run
  // is a motion stop.
  MotionEnvelope::Stop motion_stop;
  bool motionStopped() const {
    return motion_stop.kind != MotionEnvelope::Kind::kNone;
  }
};

// The feel-check EVENT MARK acknowledgement.
std::size_t formatEventMark(char* buf, std::size_t size, double t) {
  const int n = std::snprintf(buf, size, "EVENT MARK recorded (t=%.2f s)\n", t);
  return n < 0 ? 0 : std::min(static_cast<std::size_t>(n), size - 1);
}

// The first cycle's line. It says the float has started (true whenever it
// is read, even after the run) and asks for support; read late, it tells
// nobody to let go.
std::size_t formatReady(char* buf, std::size_t size, double t) {
  const int n = std::snprintf(
      buf, size,
      "READY (t=%.2f s): the float has started. KEEP SUPPORTING THE ARM; "
      "ENTER marks your own release\n",
      t);
  return n < 0 ? 0 : std::min(static_cast<std::size_t>(n), size - 1);
}

// The acknowledgement of the operator's own release marker, saying how the
// run ends (feel-check: that torque stays enabled). Never an instruction
// to let go: the operator has already decided that. `untouched`: x7_pd
// --step, whose run is ended with the arm untouched (the joint may still
// be pushed by the PD at its end; see the instructions before the switch).
// The press only requests shutdown, as the timeout does: the line does not
// say when the arm is limp or the torque off, which RUN OVER alone
// confirms (reviewer, 2026-12-04, twice: the physical event is not its
// confirmation).
std::size_t formatMarker(char* buf, std::size_t size, bool feel, double t,
                         double outer_deadline_s, double evaluation_window_s,
                         bool untouched) {
  if (untouched) {
    const int n = std::snprintf(
        buf, size,
        "release marker recorded (t=%.2f s): to end the run press ENTER "
        "again WITHOUT touching the arm (it requests shutdown; treat the "
        "arm as powered until RUN OVER confirms torque-off); without it a "
        "timeout requests shutdown at t=%.2f s\n",
        t, t + evaluation_window_s);
    return n < 0 ? 0 : std::min(static_cast<std::size_t>(n), size - 1);
  }
  const int n =
      feel ? std::snprintf(buf, size,
                           "release marker recorded (t=%.2f s): FEEL-CHECK "
                           "continues, TORQUE REMAINS ENABLED until the "
                           "outer deadline (%.0f s); ENTER at each notch "
                           "logs an EVENT MARK\n",
                           t, outer_deadline_s)
           : std::snprintf(buf, size,
                           "release marker recorded (t=%.2f s): to end the "
                           "run, hold the arm and press ENTER again; "
                           "without it the run ends at t=%.2f s and the "
                           "arm goes limp\n",
                           t, t + evaluation_window_s);
  return n < 0 ? 0 : std::min(static_cast<std::size_t>(n), size - 1);
}

// An ENTER too soon after the release marker to end the run (a double
// press at the moment of release must not make the arm go limp).
std::size_t formatIgnored(char* buf, std::size_t size, double t,
                          double guard_s) {
  const int n = std::snprintf(
      buf, size,
      "ENTER ignored (t=%.2f s): within %.0f s of the previous ENTER; to "
      "end the run, hold the arm and press ENTER once, after a pause\n",
      t, guard_s);
  return n < 0 ? 0 : std::min(static_cast<std::size_t>(n), size - 1);
}

// x7_pd --move: when and which way the joint's reference motion starts,
// written once, in the cycle after the release marker (the engaging
// sample's). Read late, it still tells nobody to let go.
std::size_t formatPdMotion(char* buf, std::size_t size,
                           const PdJointSpec& spec, double t_start,
                           int sign) {
  const int n = std::snprintf(
      buf, size,
      "%s motion starts at t=%.2f s: %s about %.0f degrees in the %s "
      "direction of joint %d and back, slowly, once\n",
      spec.name, t_start, spec.motion_start,
      spec.move_amplitude * 180.0 / M_PI, sign > 0 ? "positive" : "negative",
      spec.joint);
  return n < 0 ? 0 : std::min(static_cast<std::size_t>(n), size - 1);
}

// x7_pd --move with too little room either way at the anchor, or with the
// anchor itself outside the joint's soft limits (carried there before the
// release marker): the motion is refused and the joint holds. A statement
// only: it asks the operator to do nothing.
std::size_t formatPdMotionRefused(char* buf, std::size_t size,
                                  const PdJointSpec& spec, double t,
                                  double anchor, double lo, double hi) {
  const int n =
      x7::gravity::anchorOutsideLimits(anchor, lo, hi)
          ? std::snprintf(
                buf, size,
                "%s motion refused (t=%.2f s): at the release posture joint "
                "%d is at %.3f rad, outside its limits [%.3f, %.3f]; the %s "
                "is held there, with no motion\n",
                spec.name, t, spec.joint, anchor, lo, hi, spec.name)
          : std::snprintf(
                buf, size,
                "%s motion refused (t=%.2f s): at the release posture joint "
                "%d is at %.3f rad, with less than the %.1f rad the motion "
                "needs to its limits [%.3f, %.3f] either way; the %s is held "
                "there, with no motion\n",
                spec.name, t, spec.joint, anchor,
                spec.move_amplitude + x7::gravity::kMoveClearanceRad, lo, hi,
                spec.name);
  return n < 0 ? 0 : std::min(static_cast<std::size_t>(n), size - 1);
}

// x7_pd --step: the line of the cycle whose update took candidate A's
// reference step (its sample's time t), through the non-blocking console.
// A statement only: read late, it asks the operator to do nothing.
std::size_t formatPdStep(char* buf, std::size_t size, const PdJointSpec& spec,
                         double t, int sign) {
  const int n = std::snprintf(
      buf, size,
      "%s reference step at t=%.2f s: %.0f degrees in the %s direction of "
      "joint %d, all at once; %s\n",
      spec.name, t, spec.candidate_a_step_rad * 180.0 / M_PI,
      directionName(sign), spec.joint, spec.motion_start);
  return n < 0 ? 0 : std::min(static_cast<std::size_t>(n), size - 1);
}

// x7_pd --step: the rest check's band about the anchor [rad] (JointPd::
// startStep's rest_band): the spec's counts plus half a count, since
// readings differ from the anchor by whole encoder counts.
double stepRestBandRad(const PdJointSpec& spec) {
  return (spec.candidate_a_step_rest_counts + 0.5) *
         x7::gravity::kEncoderCountRad;
}

// x7_pd --step: the line of the cycle whose update DROPPED candidate A's
// step (JointPd's kNotAtRest: the joint not at rest on its anchor for the
// rest time before it), through the non-blocking console; `counts` is the
// joint's distance from the anchor in that cycle's reading, in whole
// encoder counts. A statement only: the run goes on as a hold. (No "now"
// in it: the console's let-go guard in pd_smoke.sh reads any NOW as one.)
std::size_t formatPdStepNotTaken(char* buf, std::size_t size,
                                 const PdJointSpec& spec, double t,
                                 long counts) {
  const int rest_counts = spec.candidate_a_step_rest_counts;
  const int n = std::snprintf(
      buf, size,
      "%s reference step NOT taken at t=%.2f s: the %s was not within %d "
      "count%s of where it was at your first ENTER for the %g s before (%ld "
      "count%s away at the step's time); it is held there, with no step\n",
      spec.name, t, spec.name, rest_counts, rest_counts == 1 ? "" : "s",
      spec.candidate_a_step_rest_s, counts, counts == 1 ? "" : "s");
  return n < 0 ? 0 : std::min(static_cast<std::size_t>(n), size - 1);
}

// x7_pd --step without the room it needs on its side at the anchor (its
// size and clearance to the joint's soft limit), or with the anchor itself
// outside the limits: refused, and the joint holds for the whole run, as
// for a refused move. A statement only.
std::size_t formatPdStepRefused(char* buf, std::size_t size,
                                const PdJointSpec& spec, double t, int sign,
                                double anchor, double lo, double hi) {
  const double needed =
      spec.candidate_a_step_rad + spec.candidate_a_step_clearance_rad;
  const int n =
      x7::gravity::anchorOutsideLimits(anchor, lo, hi)
          ? std::snprintf(
                buf, size,
                "%s step refused (t=%.2f s): at the release posture joint %d "
                "is at %.3f rad, outside its limits [%.3f, %.3f]; the %s is "
                "held there, with no step\n",
                spec.name, t, spec.joint, anchor, lo, hi, spec.name)
          : std::snprintf(
                buf, size,
                "%s step refused (t=%.2f s): at the release posture joint %d "
                "is at %.3f rad, with less than the %.3f rad (%.0f degrees) "
                "the %s step needs to its %s limit (limits [%.3f, %.3f]); "
                "the %s is held there, with no step\n",
                spec.name, t, spec.joint, anchor, needed,
                needed * 180.0 / M_PI, directionName(sign),
                sign > 0 ? "upper" : "lower", lo, hi, spec.name);
  return n < 0 ? 0 : std::min(static_cast<std::size_t>(n), size - 1);
}

// x7_pd --step --lift-only with room for the step, but a step that would not
// lift the arm against gravity (stepIsLift false): refused as for too little
// room. Both measured values are given, whichever condition failed: the
// anchor's reading [rad, printed in degrees] and the joint's gravity term
// of the same update [Nm]. A statement only (no "now" in it: the console's
// let-go guard in pd_smoke.sh reads any NOW as one).
std::size_t formatPdStepNotLift(char* buf, std::size_t size,
                                const PdJointSpec& spec, double t, int sign,
                                double anchor, double tau_g) {
  const int n = std::snprintf(
      buf, size,
      "%s step refused (t=%.2f s): with --lift-only the step must lift the "
      "arm against gravity, and at the release posture joint %d reads %+.1f "
      "degrees (a %s step lifts only from a %s reading) with a gravity term "
      "of %+.2f Nm (it must be %s); the %s is held there, with no step\n",
      spec.name, t, spec.joint, anchor * 180.0 / M_PI, directionName(sign),
      directionName(-sign), tau_g, directionName(sign), spec.name);
  return n < 0 ? 0 : std::min(static_cast<std::size_t>(n), size - 1);
}

// x7_pd --step --lift-only: the line of the cycle whose update DROPPED the
// step as not a lift (JointPd's kNotALift: at rest on the anchor when its
// time came, but the step would not have lifted the arm against gravity),
// through the non-blocking console; q and tau_g are the joint's reading
// [rad, printed in degrees] and gravity term [Nm] of that update, which the
// controller decided on. It begins as the not-at-rest line does ("<name>
// reference step NOT taken"). A statement only: the run goes on as a hold
// (no "now" in it: the console's let-go guard in pd_smoke.sh reads any NOW
// as one).
std::size_t formatPdStepNotLiftAtStep(char* buf, std::size_t size,
                                      const PdJointSpec& spec, double t,
                                      int sign, double q, double tau_g) {
  const int n = std::snprintf(
      buf, size,
      "%s reference step NOT taken (t=%.2f s): with --lift-only the step "
      "must lift the arm against gravity, and at the step's time joint %d "
      "reads %+.1f degrees (a %s step lifts only from a %s reading) with a "
      "gravity term of %+.2f Nm (it must be %s); the %s stays held where it "
      "was at your first ENTER\n",
      spec.name, t, spec.joint, q * 180.0 / M_PI, directionName(sign),
      directionName(-sign), tau_g, directionName(sign), spec.name);
  return n < 0 ? 0 : std::min(static_cast<std::size_t>(n), size - 1);
}

// x7_pd --track: the console's lines of the track, each written once
// through the non-blocking console (reply only) in the cycle it reports.
// Statements only: read late, none asks the operator to do anything, and
// none says "now" (the console's let-go guard in pd_smoke.sh reads any NOW
// as one).
//
// The engaging cycle, the track set: how far the home move goes and which
// way (none for a distance that reads 0.0 degrees), how long it takes from
// when, and when the motion would start (if the joint arrives).
std::size_t formatTrackSet(char* buf, std::size_t size,
                           const PdJointSpec& spec, double t, double distance,
                           double home_s, double t_start) {
  const double degrees = std::fabs(distance) * 180.0 / M_PI;
  char way[128] = "";
  if (degrees >= 0.05) {
    std::snprintf(way, sizeof way, " in the %s direction of joint %d (%s)",
                  directionName(distance > 0.0 ? 1 : -1), spec.joint,
                  distance > 0.0 ? spec.step_positive_does
                                 : spec.step_negative_does);
  }
  const int n = std::snprintf(
      buf, size,
      "%s track set (t=%.2f s): a home move of %.1f degrees%s to the "
      "motion's first posture, over %.2f s from t=%.2f s; the motion would "
      "start at t=%.2f s\n",
      spec.name, t, degrees, way, home_s, t_start,
      t_start + home_s + elbow_pd::kTrackHomeRestS);
  return n < 0 ? 0 : std::min(static_cast<std::size_t>(n), size - 1);
}

// The engaging cycle, the track refused: the anchor outside the soft
// limits (refused 1), or a home move from it so long that the track does
// not fit in the window (refused 2). The joint holds for the whole run.
std::size_t formatTrackRefused(char* buf, std::size_t size,
                               const PdJointSpec& spec, double t,
                               const x7::gravity::TrackStartDecision& d,
                               double anchor, double lo, double hi,
                               double window_s) {
  const int n =
      d.refused == 1
          ? std::snprintf(
                buf, size,
                "%s track refused (t=%.2f s): at the release posture joint %d "
                "is at %.3f rad, outside its limits [%.3f, %.3f]; the %s is "
                "held there, with no motion\n",
                spec.name, t, spec.joint, anchor, lo, hi, spec.name)
          : std::snprintf(
                buf, size,
                "%s track refused (t=%.2f s): from the release posture the "
                "home move (%.1f degrees) takes %.2f s, and the track would "
                "need a window of %.2f s, more than this run's %g s; the %s "
                "is held there, with no motion\n",
                spec.name, t, std::fabs(d.distance) * 180.0 / M_PI, d.home_s,
                d.needed_s, window_s, spec.name);
  return n < 0 ? 0 : std::min(static_cast<std::size_t>(n), size - 1);
}

// A change of the track's state, in the cycle whose update made it (its
// sample's time t, its reading q of the joint). distance and home_s are the
// home move's (formatTrackSet's), first the motion's first frame and
// duration_s its duration. 0 for a state that has no line (kNone,
// kPending).
std::size_t formatTrackState(char* buf, std::size_t size,
                             const PdJointSpec& spec,
                             arm::JointPd::TrackState state, double t,
                             double q, double distance, double home_s,
                             double first, double duration_s,
                             const arm::JointPd& pd) {
  using TrackState = arm::JointPd::TrackState;
  int n = 0;
  switch (state) {
    case TrackState::kNone:
    case TrackState::kPending:
      return 0;
    case TrackState::kHome:
      n = std::snprintf(buf, size,
                        "%s home move started at t=%.2f s: %.1f degrees to "
                        "the motion's first posture over %.2f s\n",
                        spec.name, t, std::fabs(distance) * 180.0 / M_PI,
                        home_s);
      break;
    case TrackState::kHomeRest:
      n = std::snprintf(buf, size,
                        "%s reference on the motion's first posture at "
                        "t=%.2f s: waiting %g s at rest before the motion\n",
                        spec.name, t, elbow_pd::kTrackHomeRestS);
      break;
    case TrackState::kTracking:
      n = std::snprintf(buf, size,
                        "%s motion started at t=%.2f s (the %s read %+.2f "
                        "degrees from its first posture): it follows the "
                        "recorded motion for %.2f s\n",
                        spec.name, t, spec.name,
                        (q - first) * 180.0 / M_PI, duration_s);
      break;
    case TrackState::kNotArrived: {
      const arm::JointPd::TrackArrival a = pd.trackArrival();
      n = a.by_speed
              ? std::snprintf(
                    buf, size,
                    "%s NOT ARRIVED at t=%.2f s: the %s moved at %+.2f rad/s "
                    "at t=%.2f s (faster than the %g rad/s allowed); there "
                    "is no motion, and the %s keeps holding where it is, "
                    "powered\n",
                    spec.name, t, spec.name, a.value, a.t,
                    elbow_pd::kTrackArrivalSpeed, spec.name)
              : std::snprintf(
                    buf, size,
                    "%s NOT ARRIVED at t=%.2f s: the %s read %+.2f degrees "
                    "from the motion's first posture at t=%.2f s (more than "
                    "the %.0f degrees allowed); there is no motion, and the "
                    "%s keeps holding where it is, powered\n",
                    spec.name, t, spec.name, a.value * 180.0 / M_PI, a.t,
                    elbow_pd::kTrackArrivalTolRad * 180.0 / M_PI, spec.name);
      break;
    }
    case TrackState::kHeld: {
      const arm::JointPd::TrackLoss l = pd.trackLoss();
      n = std::snprintf(buf, size,
                        "%s TRACK LOST at t=%.2f s: the %s was %.1f degrees "
                        "off its moving reference, more than %.0f degrees "
                        "since t=%.2f s; the track ends, and the %s keeps "
                        "holding where it is, powered\n",
                        spec.name, t, spec.name,
                        std::fabs(l.error) * 180.0 / M_PI,
                        elbow_pd::kTrackLossErrorRad * 180.0 / M_PI, l.since,
                        spec.name);
      break;
    }
    case TrackState::kDone:
      n = pd.trackBadSample()
              ? std::snprintf(buf, size,
                              "%s motion ended at t=%.2f s: the motion gave "
                              "a value that is not a number; the %s holds "
                              "its last reference, powered\n",
                              spec.name, t, spec.name)
              : std::snprintf(buf, size,
                              "%s motion over at t=%.2f s: the %s holds the "
                              "motion's last posture\n",
                              spec.name, t, spec.name);
      break;
  }
  return n < 0 ? 0 : std::min(static_cast<std::size_t>(n), size - 1);
}

// x7_pd --joint all: the track's lines, siblings of the three above, each
// starting "arm" where one joint's start with its name, naming the joint a
// line is about as "the <part> (joint <J>, servo ID <id>)" and saying what
// every arm joint does. Statements only, no "now" (as above).
//
// The engaging cycle, the track set: the common home move's duration
// (JointPd's trackHomeDuration(), home_s) and the joint that sets it (the
// decision's home_joint, the first of the farthest, with its distance),
// from when, and when the motion would start. At the floor every joint is
// so close that the shortest move decides.
std::size_t formatTrackSetAll(char* buf, std::size_t size, double t,
                              const x7::gravity::TrackStartDecision& d,
                              double home_s, double t_start) {
  const PdJointSpec& s = *kPdJointSpecs[d.home_joint];
  const double degrees = std::fabs(d.distance) * 180.0 / M_PI;
  const double t_motion = t_start + home_s + elbow_pd::kTrackHomeRestS;
  const int n =
      d.home_s <= x7::gravity::kTrackHomeMinS
          ? std::snprintf(
                buf, size,
                "arm track set (t=%.2f s): one home move of all seven arm "
                "joints to the motion's first posture, over %.2f s from "
                "t=%.2f s, the shortest move (the farthest joint, the %s "
                "(joint %d, servo ID %d), is %.1f degrees from its first "
                "posture); the motion would start at t=%.2f s\n",
                t, home_s, t_start, s.part, s.joint, s.dxl_id, degrees,
                t_motion)
          : std::snprintf(
                buf, size,
                "arm track set (t=%.2f s): one home move of all seven arm "
                "joints to the motion's first posture, over %.2f s from "
                "t=%.2f s, as long as the %s (joint %d, servo ID %d) needs "
                "for its %.1f degrees; the motion would start at t=%.2f s\n",
                t, home_s, t_start, s.part, s.joint, s.dxl_id, degrees,
                t_motion);
  return n < 0 ? 0 : std::min(static_cast<std::size_t>(n), size - 1);
}

// The engaging cycle, the track refused (decideCommonTrackStart): the
// joint whose anchor is outside its soft limits (refused 1), or a common
// home move from the anchors so long that the track does not fit in the
// window (refused 2, with the joint that sets that move). Every arm joint
// holds for the whole run.
std::size_t formatTrackRefusedAll(char* buf, std::size_t size, double t,
                                  const x7::gravity::TrackStartDecision& d,
                                  const x7::gravity::TrackJointStart* joints,
                                  double window_s) {
  int n = 0;
  if (d.refused == 1) {
    const PdJointSpec& s = *kPdJointSpecs[d.joint];
    const x7::gravity::TrackJointStart& j = joints[d.joint];
    n = std::snprintf(
        buf, size,
        "arm track refused (t=%.2f s): at the release posture the %s (joint "
        "%d, servo ID %d) is at %.3f rad, outside its limits [%.3f, %.3f]; "
        "every arm joint is held there, with no motion\n",
        t, s.part, s.joint, s.dxl_id, j.anchor, j.lo, j.hi);
  } else {
    const PdJointSpec& s = *kPdJointSpecs[d.home_joint];
    n = std::snprintf(
        buf, size,
        "arm track refused (t=%.2f s): from the release posture the common "
        "home move takes %.2f s (the %s (joint %d, servo ID %d) is %.1f "
        "degrees from its first posture), and the track would need a window "
        "of %.2f s, more than this run's %g s; every arm joint is held "
        "there, with no motion\n",
        t, d.home_s, s.part, s.joint, s.dxl_id,
        std::fabs(d.distance) * 180.0 / M_PI, d.needed_s, window_s);
  }
  return n < 0 ? 0 : std::min(static_cast<std::size_t>(n), size - 1);
}

// A change of the track's state, as formatTrackState, for every arm joint:
// q is the cycle's sample, first[j] each joint's first frame, home_joint
// and distance the home move's farthest joint and its signed distance,
// home_s the common home move's duration, duration_s the motion's. The
// motion's start gives the joint farthest from its first posture in that
// sample, the largest arrival offset. 0 for a state that has no line.
std::size_t formatTrackStateAll(char* buf, std::size_t size,
                                arm::JointPd::TrackState state, double t,
                                const double* q, const double* first,
                                int home_joint, double distance,
                                double home_s, double duration_s,
                                const arm::JointPd& pd) {
  using TrackState = arm::JointPd::TrackState;
  int n = 0;
  switch (state) {
    case TrackState::kNone:
    case TrackState::kPending:
      return 0;
    case TrackState::kHome: {
      const PdJointSpec& s = *kPdJointSpecs[home_joint];
      n = std::snprintf(buf, size,
                        "arm home move started at t=%.2f s: all seven arm "
                        "joints to the motion's first posture over %.2f s "
                        "(the farthest, the %s (joint %d, servo ID %d), %.1f "
                        "degrees)\n",
                        t, home_s, s.part, s.joint, s.dxl_id,
                        std::fabs(distance) * 180.0 / M_PI);
      break;
    }
    case TrackState::kHomeRest:
      n = std::snprintf(buf, size,
                        "arm references on the motion's first posture at "
                        "t=%.2f s: all seven arm joints wait %g s at rest "
                        "before the motion\n",
                        t, elbow_pd::kTrackHomeRestS);
      break;
    case TrackState::kTracking: {
      int farthest = 0;
      double off = 0.0;
      for (int j = 0; j < kPdJointSpecCount; ++j) {
        const double o = q[j] - first[j];
        if (std::fabs(o) > std::fabs(off)) {
          off = o;
          farthest = j;
        }
      }
      const PdJointSpec& s = *kPdJointSpecs[farthest];
      n = std::snprintf(buf, size,
                        "arm motion started at t=%.2f s (the farthest from "
                        "its first posture, the %s (joint %d, servo ID %d), "
                        "read %+.2f degrees from it): all seven arm joints "
                        "follow the recorded motion for %.2f s\n",
                        t, s.part, s.joint, s.dxl_id, off * 180.0 / M_PI,
                        duration_s);
      break;
    }
    case TrackState::kNotArrived: {
      const arm::JointPd::TrackArrival a = pd.trackArrival();
      const PdJointSpec& s = *kPdJointSpecs[a.joint >= 0 ? a.joint : 0];
      n = a.by_speed
              ? std::snprintf(
                    buf, size,
                    "arm NOT ARRIVED at t=%.2f s: the %s (joint %d, servo ID "
                    "%d) moved at %+.2f rad/s at t=%.2f s (faster than the "
                    "%g rad/s allowed); there is no motion, and every arm "
                    "joint keeps holding where it is, powered\n",
                    t, s.part, s.joint, s.dxl_id, a.value, a.t,
                    elbow_pd::kTrackArrivalSpeed)
              : std::snprintf(
                    buf, size,
                    "arm NOT ARRIVED at t=%.2f s: the %s (joint %d, servo ID "
                    "%d) read %+.2f degrees from the motion's first posture "
                    "at t=%.2f s (more than the %.0f degrees allowed); there "
                    "is no motion, and every arm joint keeps holding where "
                    "it is, powered\n",
                    t, s.part, s.joint, s.dxl_id, a.value * 180.0 / M_PI,
                    a.t, elbow_pd::kTrackArrivalTolRad * 180.0 / M_PI);
      break;
    }
    case TrackState::kHeld: {
      const arm::JointPd::TrackStall st = pd.trackStall();
      if (st.joint >= 0) {
        // the stall watch ended it (the loss watch is decided first, so
        // there is no loss then)
        const PdJointSpec& s = *kPdJointSpecs[st.joint];
        n = std::snprintf(buf, size,
                          "arm TRACK STALLED at t=%.2f s: the %s (joint %d, "
                          "servo ID %d) pushed at its feedback cap since "
                          "t=%.2f s without moving %.1f degrees the way "
                          "it was pushed (%.1f degrees off its reference); "
                          "the track ends, and every arm joint keeps "
                          "holding where it is, powered\n",
                          t, s.part, s.joint, s.dxl_id, st.since,
                          elbow_pd::kTrackStallProgressRad * 180.0 / M_PI,
                          std::fabs(st.error) * 180.0 / M_PI);
        break;
      }
      const arm::JointPd::TrackLoss l = pd.trackLoss();
      const PdJointSpec& s = *kPdJointSpecs[l.joint >= 0 ? l.joint : 0];
      n = std::snprintf(buf, size,
                        "arm TRACK LOST at t=%.2f s: the %s (joint %d, servo "
                        "ID %d) was %.1f degrees off its moving reference, "
                        "more than %.0f degrees since t=%.2f s; the track "
                        "ends, and every arm joint keeps holding where it "
                        "is, powered\n",
                        t, s.part, s.joint, s.dxl_id,
                        std::fabs(l.error) * 180.0 / M_PI,
                        elbow_pd::kTrackLossErrorRad * 180.0 / M_PI, l.since);
      break;
    }
    case TrackState::kDone:
      n = pd.trackBadSample()
              ? std::snprintf(buf, size,
                              "arm motion ended at t=%.2f s: the motion gave "
                              "a value that is not a number; every arm joint "
                              "holds its last reference, powered\n",
                              t)
              : std::snprintf(buf, size,
                              "arm motion over at t=%.2f s: all seven arm "
                              "joints hold the motion's last posture\n",
                              t);
      break;
  }
  return n < 0 ? 0 : std::min(static_cast<std::size_t>(n), size - 1);
}

// x7_pd: the motion stop's line on the reply loop, written once, in the
// cycle whose sample tripped it (that sample's row is the log's last),
// through the non-blocking console. It states what happened and what the
// program does; it asks the operator to do nothing. The grid loop writes
// nothing in that cycle (see the observer): its account is the closing
// block after the verified shutdown.
// The motion stop's speed limit [rad/s] as the texts state it: with one
// decimal where that is the number itself (2.0, as every run's text said
// before the track's), otherwise as %g (a track's --speed-stop 0.75).
// Into a caller's buffer: it runs on the control thread (no allocation).
void formatStopSpeed(char* buf, std::size_t size, double limit) {
  std::snprintf(buf, size, "%.1f", limit);
  if (std::strtod(buf, nullptr) != limit) {
    std::snprintf(buf, size, "%g", limit);
  }
}

std::size_t formatMotionStop(char* buf, std::size_t size,
                             const MotionEnvelope::Stop& stop,
                             const MotionEnvelope::Limits& limits) {
  char speed[32];
  formatStopSpeed(speed, sizeof speed, stop.limit);
  const int n =
      stop.kind == MotionEnvelope::Kind::kSpeed
          ? std::snprintf(buf, size,
                          "MOTION STOP (t=%.2f s): joint %d moved at %.2f "
                          "rad/s over %.0f ms (limit %s rad/s); the run "
                          "ends and the arm goes limp.\n",
                          stop.t, stop.joint, std::fabs(stop.value),
                          1e3 * limits.speed_window_s, speed)
      // x7_pd --track: no displacement limit; only a reading that is not
      // a number trips the stop as a displacement there
      : !std::isfinite(stop.limit)
          ? std::snprintf(buf, size,
                          "MOTION STOP (t=%.2f s): joint %d read a position "
                          "that is not a number (this run has no "
                          "displacement limit); the run ends and the arm "
                          "goes limp.\n",
                          stop.t, stop.joint)
          : std::snprintf(buf, size,
                          "MOTION STOP (t=%.2f s): joint %d moved %.1f "
                          "degrees from where it was at the release marker "
                          "(limit %.0f); the run ends and the arm goes "
                          "limp.\n",
                          stop.t, stop.joint,
                          std::fabs(stop.value) * 180.0 / M_PI,
                          stop.limit * 180.0 / M_PI);
  return n < 0 ? 0 : std::min(static_cast<std::size_t>(n), size - 1);
}

// The console's name of arm joint j (canonical order), for the posture
// gate's account and the instructions of a two-direction probe.
const char* armJointName(int j) {
  static const char* const kNames[] = {
      "base", "shoulder tilt", "upper-arm twist", "elbow",
      "forearm twist", "wrist bend", "wrist rotation"};
  return j >= 0 && j < x7::gravity::kProbeJoints ? kNames[j] : "joint";
}

// x7_pd --breakaway two-direction runs: what the posture gate found
// (BreakawayProbe::Result::gate_joint, gate_diff), "forearm twist by 4.02
// degrees" or "the elbow's gravity term by 0.060 Nm", then the tolerances
// from their constants.
std::size_t formatGateFinding(char* buf, std::size_t size,
                              const PdJointSpec& spec,
                              const BreakawayProbe::Result& result) {
  const int n =
      result.gate_joint >= 0
          ? std::snprintf(buf, size, "%s by %.2f degrees",
                          armJointName(result.gate_joint),
                          std::fabs(result.gate_diff) * 180.0 / M_PI)
          : std::snprintf(buf, size, "the %s's gravity term by %.3f Nm",
                          spec.name, std::fabs(result.gate_diff));
  if (n < 0) return 0;
  std::size_t used = std::min(static_cast<std::size_t>(n), size - 1);
  const int m = std::snprintf(
      buf + used, size - used, "; tolerance %.0f degrees, %g Nm",
      x7::gravity::kProbeMatchPostureRad * 180.0 / M_PI,
      x7::gravity::kProbeMatchGravityNm);
  if (m > 0) used = std::min(used + static_cast<std::size_t>(m), size - 1);
  return used;
}

// x7_pd --breakaway: one line per probe transition, written in the cycle
// that made it, through the non-blocking console (droppable). `state` is
// the probe's state after that cycle, `t` its time, `bias_nm` the
// magnitude of the bias in force in that cycle's command (the level before
// the transition), `ceiling_nm` the run's ceiling, `sign` the direction of
// the probe that made the transition. `leg` is 0 on a one-direction run
// (the texts as they were) and 1 or 2 on a two-direction run, whose lines
// start "breakaway probe 1/2" or "2/2"; there the first leg's end says
// whether the second follows (second_follows: it was started in this
// sample) or is not run, and the second's settling deadline counts from
// the first's end. Statements only: read late, none of them asks the
// operator to do anything. The motion stop's own end of the probe has no
// line (the MOTION STOP line says it); nor has a state with no transition.
std::size_t formatProbeTransition(char* buf, std::size_t size,
                                  const PdJointSpec& spec, int sign,
                                  double ceiling_nm,
                                  BreakawayProbe::State state,
                                  const BreakawayProbe::Result& result,
                                  double t, double bias_nm, int leg = 0,
                                  bool second_follows = false) {
  using State = BreakawayProbe::State;
  char who[32];
  if (leg == 0) {
    std::snprintf(who, sizeof who, "breakaway probe");
  } else {
    std::snprintf(who, sizeof who, "breakaway probe %d/2", leg);
  }
  int n = 0;
  switch (state) {
    case State::kRamping:
      n = std::snprintf(
          buf, size,
          "%s (t=%.2f s): the arm has been still for %.0f s; a "
          "bias on the %s starts in the %s direction of joint %d, %.3f Nm "
          "every %.1f s, up to %.3f Nm",
          who, t, x7::gravity::kProbeStillWindowS, spec.name,
          directionName(sign), spec.joint, x7::gravity::kProbeStepNm,
          x7::gravity::kProbeStepS, ceiling_nm);
      break;
    case State::kOnset:
      n = std::snprintf(
          buf, size,
          "%s (t=%.2f s): a sustained displacement of the %s "
          "was detected at %.3f Nm of bias (none detected through %.3f Nm); "
          "the bias is removed and the %s floats",
          who, t, spec.name, result.detected_nm, result.undetected_nm,
          spec.name);
      break;
    case State::kCeiling:
      n = std::snprintf(
          buf, size,
          "%s (t=%.2f s): no sustained displacement detected "
          "through %.3f Nm of bias, the ceiling; the bias is removed and the "
          "%s floats",
          who, t, result.undetected_nm, spec.name);
      break;
    case State::kInconclusive:
      n = std::snprintf(
          buf, size,
          "%s (t=%.2f s): the staircase ended at its ceiling, "
          "%.3f Nm, with a displacement of the %s not yet confirmed; the "
          "bias is removed; inconclusive (not a \"none detected\" result)",
          who, t, ceiling_nm, spec.name);
      break;
    case State::kNotStill:
      n = std::snprintf(
          buf, size,
          "%s not started (t=%.2f s): the arm was not still for "
          "%.0f s within %.0f s of %s; no bias was applied",
          who, t, x7::gravity::kProbeStillWindowS,
          x7::gravity::kProbeStillDeadlineS,
          leg == 2 ? "the end of the first direction" : "the release marker");
      break;
    case State::kReverse:
      n = std::snprintf(
          buf, size,
          "%s ended (t=%.2f s): the %s moved against the bias at "
          "%.3f Nm; the bias is removed; no result",
          who, t, spec.name, bias_nm);
      break;
    case State::kOtherMoved:
      n = std::snprintf(
          buf, size,
          "%s ended (t=%.2f s): joint %d moved at %.3f Nm of "
          "bias; the bias is removed; no result",
          who, t, result.other_joint, bias_nm);
      break;
    case State::kAborted:
      n = std::snprintf(
          buf, size,
          "%s ended (t=%.2f s): the bias could not be applied "
          "(limiter or refused) at %.3f Nm; the bias is removed; no "
          "result",
          who, t, bias_nm);
      break;
    case State::kPostureChanged: {
      char finding[160];
      (void)formatGateFinding(finding, sizeof finding, spec, result);
      n = std::snprintf(
          buf, size,
          "%s not started (t=%.2f s): the posture changed between the two "
          "directions (%s); no bias was applied",
          who, t, finding);
      break;
    }
    case State::kIdle:
    case State::kSettling:
      return 0;
  }
  if (n < 0) return 0;
  std::size_t used = std::min(static_cast<std::size_t>(n), size - 1);
  // The first leg's end: what comes next.
  const char* next = "";
  char follows[128];
  if (leg == 1 && state != State::kRamping) {
    if (second_follows) {
      std::snprintf(follows, sizeof follows,
                    "; the second direction follows once the arm has been "
                    "still for %.0f s again",
                    x7::gravity::kProbeStillWindowS);
      next = follows;
    } else {
      next = "; the second direction is not run";
    }
  }
  const int m = std::snprintf(buf + used, size - used, "%s\n", next);
  if (m > 0) used = std::min(used + static_cast<std::size_t>(m), size - 1);
  return used;
}

constexpr double kDefaultEvaluationWindowS = 10.0;  // after the marker
// x7_pd: PD runs are demonstrations, never acceptance evidence, so the
// 10 s acceptance window is refused and the defaults are these.
constexpr double kPdDefaultEvaluationWindowS = 30.0;
constexpr double kPdDefaultDurationS = 45.0;
// x7_pd --breakaway: the probe needs up to the 8 s still deadline plus the
// whole staircase (ceiling / step levels of kProbeStepS) after the marker.
// The default window is that plus a 2 s margin, and never below 40 s (room
// to watch the joint after a short staircase); the default outer duration
// is the window plus 10 s, which covers the marker deadline, the window and
// the margin (8 + window + 2 s). At the default ceiling (0.6 Nm, a 12 s
// staircase) that is 40 s and 50 s; at the maximum (2.0 Nm, 40 s) 50 s and
// 60 s, exactly the reviewed bounds (kMaxEvaluationWindowS,
// kMaxDurationS). Both directions in one launch need the settling deadline
// and the staircase twice: 40 s and 50 s up to 0.55 Nm, 42 s and 52 s at
// 0.6 Nm, 50 s and 60 s at 0.8 Nm, and above that more than the reviewed
// bounds (refused).
constexpr double kProbeMinDefaultEvaluationWindowS = 40.0;
constexpr double kProbeWindowMarginS = 2.0;
constexpr double kProbeDurationOverWindowS = 10.0;
// The staircase of a ceiling, from its first step to the ceiling [s].
double probeStaircaseS(double ceiling_nm) {
  return std::floor(ceiling_nm / x7::gravity::kProbeStepNm + 1e-9) *
         x7::gravity::kProbeStepS;
}
// How long after the marker a run may need to reach its ceiling: the still
// deadline, then the whole staircase [s]; with two legs (both directions in
// one launch) that twice, the second leg's deadline counting from the
// first's end.
double probeNeededWindowS(double ceiling_nm, int legs = 1) {
  return (legs == 2 ? 2.0 : 1.0) *
         (x7::gravity::kProbeStillDeadlineS + probeStaircaseS(ceiling_nm));
}
double probeDefaultWindowS(double ceiling_nm, int legs = 1) {
  return std::max(kProbeMinDefaultEvaluationWindowS,
                  probeNeededWindowS(ceiling_nm, legs) + kProbeWindowMarginS);
}
constexpr double kMarkerDeadlineS = 8.0;             // after the mode switch
// Outside feel-check an ENTER after the marker ends the run, but only
// when no ENTER came in this long before it: a double press, or a key held
// into autorepeat, at the moment of release would otherwise make the arm
// go limp just as the operator lets go. The time counts from the previous
// ENTER (the marker or an ignored press), not from the marker alone: a key
// held for longer than this would otherwise end the run by its repeats.
constexpr double kEndGuardS = 1.0;
constexpr double kDurationMarginS = 2.0;
constexpr double kMinEvaluationWindowS = 5.0;
constexpr double kMaxEvaluationWindowS = 50.0;
constexpr double kMinFeelDurationS = 15.0;
// GLOBAL upper bound (reviewed): one feel joint per run needs no
// more, normal runs self-terminate at the selected window anyway, an
// unbounded torqued session with a healthy command stream never trips
// any watchdog, and a huge duration reaches the runner's
// floating-to-long cycle conversion (review findings).
constexpr double kMaxDurationS = 60.0;
// The APPROVED M-GC3 calibration vector (mirrors
// config/crane_x7_vendor_scale.toml and the log checker): feel mode
// requires exactly this — near-1 values are effectively the failed
// calibration, very low values under-support the arm.
// Per-cycle telemetry via the CycleObserver — invoked AFTER
// writeCommand, so the row carries this cycle's receipt (was the
// request accepted?) and the pre-write snapshot's latest-applied
// record, keeping the three events distinguishable (review finding:
// logging inside update() recorded a request before knowing whether
// it was ever accepted or applied). Also owns the release protocol (see
// the top of this file): the marker, the operator's end of the run and the
// timer backstops. With a console (--loop reply) every line goes through
// the non-blocking console, droppable; without one (the grid loop, whose
// bus IO is on another thread) the lines are printed with stdio.
struct FloatLogObserver : arm::CycleObserver {
  FloatLogObserver(rtctrl::util::AsyncWriter* log, ReleaseMarker* marker,
                   const hw::Config* config, bool feel,
                   double outer_deadline_s, double evaluation_window_s,
                   x7::OperatorConsole* console = nullptr)
      : log_(log), marker_(marker), config_(config), feel_(feel),
        outer_deadline_s_(outer_deadline_s),
        evaluation_window_s_(evaluation_window_s), console_(console) {}

  bool observe(double t, const arm::JointState& state,
               const arm::CommandSnapshot& cmds,
               const arm::JointCommand& cmd,
               const arm::CommandReceipt& receipt) override {
    bool event_mark = false;
    bool end_press = false;
    // x7_pd --track: the track's state as this cycle's update left it (the
    // row's pd_track_state), before this cycle's observer may set it.
    const arm::JointPd::TrackState track_state =
        pd_track_ != nullptr ? pd_->trackState()
                             : arm::JointPd::TrackState::kNone;
    if (!marker_->ready) {
      // Keys typed before the run was live never count: no key is accepted
      // until standard input has been observed empty, normally in the
      // first cycle. READY then says the float is active (and never when
      // to let go). While input keeps arriving there is no READY and no
      // marker, and the marker deadline ends the attempt with the arm
      // still supported.
      if (drainStaleKeys()) {
        marker_->ready = true;
        char line[128];
        say(line, formatReady(line, sizeof line, t));
      }
    } else if (pollReleaseKey()) {
      if (!marker_->released) {
        // The operator's own release marker, in THIS cycle; the line only
        // acknowledges it.
        marker_->released = true;
        marker_->t_released = t;
        t_last_enter_ = t;
        char line[320];
        // (--joint all ends untouched, its hold too: every joint is held)
        say(line, formatMarker(line, sizeof line, feel_, t,
                               outer_deadline_s_, evaluation_window_s_,
                               pd_step_sign_ != 0 || pd_track_ != nullptr ||
                                   pd_all_));
        // x7_pd: the feedback engages now. The controller ran before this
        // observer, on this thread, so the NEXT cycle's sample anchors the
        // reference and starts the gain ramp (see the motion below).
        if (pd_ != nullptr) (void)pd_->engage();
      } else if (feel_) {
        // Feel-check: a post-release ENTER is an operator event mark
        // (reviewer-directed instrumentation, back-drive exceptions):
        // the row's t timestamps the sensation so a felt notch can be
        // correlated offline with count-level current behavior.
        // Presses landing within one cycle merge into one mark.
        event_mark = true;
        char line[64];
        say(line, formatEventMark(line, sizeof line, t));
      } else if (t < t_last_enter_ + kEndGuardS) {
        // Too soon after the previous ENTER to be the operator's end of
        // the run; the guard restarts here.
        ++marker_->ignored_presses;
        t_last_enter_ = t;
        char line[160];
        say(line, formatIgnored(line, sizeof line, t, kEndGuardS));
      } else {
        // The operator's end of the run: this row, the last one, carries
        // the press as its operator_event.
        event_mark = true;
        end_press = true;
      }
    }
    // x7_pd: the first cycle whose update engaged the feedback (the one
    // after the marker). Its sample is the release posture the motion stop
    // measures from. With --move the direction comes from the anchor just
    // taken, the posture the reference uses, so the whole excursion is
    // checked against the joint's soft limits from there; the motion starts
    // kMoveDelayS after the marker, once, or is refused (no room either
    // way: the joint holds at the anchor). Every later cycle checks the
    // motion stop; the first sample outside it ends the run after its row.
    bool motion_stop = false;
    if (pd_ != nullptr && (pd_engage_seen_ || pd_->engaged())) {
      double q[model::kCanonicalDof];
      for (int i = 0; i < model::kCanonicalDof; ++i) {
        q[i] = zVecElemNC(state.q.get(), i);
      }
      if (pd_engage_seen_) {
        const bool tripped = envelope_.update(t, q);
        if (tripped && !marker_->motionStopped()) {
          marker_->motion_stop = envelope_.stop();
          motion_stop = true;
          // The line in this cycle only where writing it cannot wait: the
          // reply loop's non-blocking console. The grid loop's stdio write
          // could wait on a console nobody reads (a full pipe) and hold
          // back the veto below and with it the verified shutdown (gate-2
          // review). There the stop is recorded here and reported after
          // the shutdown (printMotionStopEnd).
          if (console_ != nullptr) {
            char line[256];
            say(line, formatMotionStop(line, sizeof line, envelope_.stop(),
                                       envelope_.limits()));
          }
        }
        // x7_pd --breakaway, after the motion stop's check: a trip removes
        // the bias and ends the running leg of the probe (no result) before
        // the veto below ends the run, and the ended probe still takes the
        // tripping sample into its record of the travel after the end
        // (peak_after_rad; review finding 3: that sample is the largest
        // displacement of all, and without it the record stopped short of
        // the stop); otherwise the probe takes this sample.
        // x7_pd --step: the cycle whose update decided the step (JointPd
        // compares the same t with the same start time: the first update
        // after it), once: taken, or dropped as not at rest on the anchor
        // (its rest check). Its line unless the motion stop tripped on this
        // sample (its line says what happens now).
        if (pd_step_pending_ && t > pd_move_t0) {
          decidePdStep(t, q, motion_stop);
        }
        // x7_pd --track: a change of the track's state in this cycle's
        // update, once: its line, unless the motion stop tripped on this
        // sample (its line says what happens now).
        if (pd_track_set && track_state != pd_track_seen_) {
          pd_track_seen_ = track_state;
          if (!motion_stop && pd_all_) {
            // --joint all: the line names the joint it is about
            char line[512];
            const std::size_t n = formatTrackStateAll(
                line, sizeof line, track_state, t, q, pd_track_first_all_,
                pd_track_home_joint, pd_track_distance_,
                pd_->trackHomeDuration(), pd_track_duration_, *pd_);
            if (n > 0) say(line, n);
          } else if (!motion_stop) {
            char line[384];
            const std::size_t n = formatTrackState(
                line, sizeof line, *pd_spec_, track_state, t,
                q[pd_spec_->joint], pd_track_distance_,
                pd_->trackHomeDuration(), pd_track_first_,
                pd_track_duration_, *pd_);
            if (n > 0) say(line, n);
          }
        }
        if (probe_attached_) {
          if (tripped) {
            if (seq_.running()) {
              const int leg = seq_.secondStarted() ? 1 : 0;
              probe_ended_by_stop_[leg] = true;
              probe_end_bias_nm_[leg] =
                  probeLeg(leg).level() * x7::gravity::kProbeStepNm;
            }
            (void)pd_->setBias(probe_joint_, 0.0);
            seq_.abort(t);
            // ended: records the sample, bias 0
            (void)seq_.update(t, q, pd_->telemetry(probe_joint_).tau_g);
          } else {
            stepProbe(t, q, cmds);
          }
        }
      } else {
        pd_engage_seen_ = true;
        envelope_.arm(t, q);
        if (pd_move_) startPdMotion(t);
        if (pd_step_sign_ != 0) startPdStep(t);
        if (pd_track_ != nullptr && pd_all_) {
          startPdTrackAll(t);
        } else if (pd_track_ != nullptr) {
          startPdTrack(t);
        }
        // x7_pd --breakaway: the probe starts with the release posture.
        if (probe_attached_) seq_.start(t, probe_joint_, probe_sign_, q);
      }
    }
    if (log_ != nullptr) {
      const auto& applied = cmds.applied;
      // Timing fields as in x7_track's log: the latest apply may
      // POSTDATE this row's feedback (the producer reads before it
      // writes), so the offset is signed; both are meaningful only
      // when applied_valid = 1.
      log_->appendf("%.4f,%.6f,%llu,%llu,%.6f,%d,%d,%llu,%.6f,%.6f,%d,%d", t,
                    state.t, static_cast<unsigned long long>(state.seq),
                    static_cast<unsigned long long>(receipt.submitted_seq),
                    receipt.submission_time, receipt.accepted ? 1 : 0,
                    applied.valid ? 1 : 0,
                    static_cast<unsigned long long>(applied.target_seq),
                    applied.valid ? applied.latest_time : 0.0,
                    applied.valid ? state.t - applied.latest_time : 0.0,
                    marker_->released ? 1 : 0, event_mark ? 1 : 0);
      for (int i = 0; i < model::kCanonicalDof; ++i) {
        // RAW goal/present current counts (reviewer-directed
        // instrumentation — a deliberate raw-unit exception in this
        // log only): the wire path converts SI amps with
        // dxl::ampsToCurrent (lround at the 2.69 mA LSB) and feedback
        // amps are count × LSB exactly, so reconverting the SI
        // telemetry through the SAME function reproduces the wire's
        // int16 (a 1-ulp round-trip on the applied record; an exact
        // half-count boundary is the only — measure-zero — exception).
        const double kt = rtctrl::dxl::torqueConstant(
            config_->joints[i].model_number);
        const int goal_cnt =
            applied.valid
                ? rtctrl::dxl::ampsToCurrent(applied.applied[i] / kt)
                : 0;
        const int present_cnt = rtctrl::dxl::ampsToCurrent(
            zVecElemNC(state.tau.get(), i) / kt);
        log_->appendf(
            ",%.6f,%.6f,%.4f,%.4f,%.4f,%d,%d,%d,%d",
            zVecElemNC(state.q.get(), i), zVecElemNC(state.dq.get(), i),
            zVecElemNC(state.tau.get(), i), zVecElemNC(cmd.tau.get(), i),
            applied.valid ? applied.applied[i] : 0.0,
            (applied.flags[i] & arm::kCmdClamped) ? 1 : 0,
            (applied.flags[i] & arm::kCmdGated) ? 1 : 0, goal_cnt, present_cnt);
      }
      if (pd_ != nullptr && pd_all_) {
        // x7_pd --joint all: every arm joint's PD telemetry from this
        // cycle's update, one formatting call per joint (the single joint's
        // formats; with a track pd_tau with nine decimals, and the rotor's
        // and the friction's terms not logged), then the track's state.
        for (int j = 0; j < kPdJointSpecCount; ++j) {
          const auto& pd = pd_->telemetry(j);
          const int flags = (pd.clamped ? 1 : 0) | (pd.ff_clamped ? 2 : 0) |
                            (pd.effort_clamped ? 4 : 0);
          if (pd_track_ != nullptr) {
            log_->appendf(",%.6f,%.6f,%.6f,%.9f,%.9f,%.9f,%.9f,%.9f,%d",
                          pd.q_ref, pd.dq_ref, pd.v, pd.tau_pd, pd.ddq_ref,
                          pd.ff_model, pd.tau_ff, pd.tau_applied, flags);
          } else {
            log_->appendf(",%.6f,%.6f,%.6f,%.4f,%d", pd.q_ref, pd.dq_ref,
                          pd.v, pd.tau_pd, flags);
          }
        }
        if (pd_track_ != nullptr) {
          log_->appendf(",%d", static_cast<int>(track_state));
        }
      } else if (pd_ != nullptr) {
        // x7_pd: the joint PD's telemetry from this cycle's update.
        const auto& pd = pd_->telemetry(pd_spec_->joint);
        if (pd_track_ != nullptr) {
          // x7_pd --track: pd_tau with nine decimals (the rows' sums of
          // feedback and feedforward are checked to 1e-6), then the track's
          // nine columns from the same update.
          log_->appendf(",%.6f,%.6f,%.6f,%.9f,%d", pd.q_ref, pd.dq_ref, pd.v,
                        pd.tau_pd, pd.clamped ? 1 : 0);
          log_->appendf(",%.9f,%.9f,%.9f,%.9f,%.9f,%d,%.9f,%d,%d",
                        pd.ddq_ref, pd.ff_model, pd.ff_rotor, pd.ff_friction,
                        pd.tau_ff, pd.ff_clamped ? 1 : 0, pd.tau_applied,
                        pd.effort_clamped ? 1 : 0,
                        static_cast<int>(track_state));
        } else {
          log_->appendf(",%.6f,%.6f,%.6f,%.4f,%d", pd.q_ref, pd.dq_ref, pd.v,
                        pd.tau_pd, pd.clamped ? 1 : 0);
        }
        if (probe_attached_) {
          // x7_pd --breakaway: the gravity term and the bias in this
          // cycle's command, and the probe after this cycle's sample (the
          // level and state of the leg it reports, and that leg: 0 before
          // the probe starts).
          log_->appendf(",%.6f,%.6f,%d,%d,%d", pd.tau_g, pd.tau_bias,
                        seq_.level(), static_cast<int>(seq_.state()),
                        seq_.leg());
        }
      }
      log_->appendf("\n");
      // A dropped row or failed write latches in the writer and voids the
      // attempt after the run (main checks close()); the run itself goes
      // on, since aborting here would de-torque a released arm.
      if (log_->commitRow()) {
        ++rows_logged;
        if (pd_ != nullptr && pd_all_) {
          // x7_pd --joint all: the limiter on every arm joint
          for (int j = 0; j < kPdJointSpecCount; ++j) {
            const auto flags = applied.flags[j];
            if (flags & arm::kCmdClamped) ++pd_limiter_clamped_rows_all[j];
            if (flags & arm::kCmdGated) ++pd_limiter_gated_rows_all[j];
          }
        } else if (pd_ != nullptr) {
          // x7_pd: the limiter on the PD joint, as this row's clamped/gated
          // columns record it (separate from the PD's own cap).
          const auto flags = applied.flags[pd_spec_->joint];
          if (flags & arm::kCmdClamped) ++pd_limiter_clamped_rows;
          if (flags & arm::kCmdGated) ++pd_limiter_gated_rows;
        }
      }
    }
    // The operator's second ENTER ends the run in this cycle (the
    // verified shutdown follows; the operator is holding the arm). So does
    // the motion stop, after this cycle's row (the stop's sample is the
    // log's last row). Both in one cycle: both are recorded, and the run
    // counts as a motion stop.
    if (end_press) {
      marker_->operator_end = true;
      marker_->t_end = t;
    }
    if (end_press || motion_stop) return false;
    // Marker-anchored termination (docs/records/history.md gravity calibration M-GC1),
    // the backstop when no second ENTER came: the full evaluation window
    // is logged; a run past the marker deadline without a marker is an
    // aborted test. (The enforced minimum duration guarantees these
    // branches are always reachable before the outer deadline.)
    // Feel-check mode keeps the marker deadline but runs to the OUTER
    // deadline after the marker.
    if (!feel_ && marker_->released &&
        t >= marker_->t_released + evaluation_window_s_) {
      marker_->window_complete = true;
      return false;
    }
    if (!marker_->released && t > kMarkerDeadlineS) {
      marker_->marker_timeout = true;
      return false;
    }
    return true;
  }

  // x7_pd: the joint PD (deferred engagement) on spec's joint, whose
  // telemetry each row appends and which the marker engages; with move,
  // that joint's soft limits [lo, hi] the motion's direction is chosen
  // against. Attaching it also arms the motion stop at the engagement. The
  // controller and this observer run on the same thread in both loops (the
  // runner calls the controller, then the observer). Before the run only.
  void attachPd(arm::JointPd* pd, const PdJointSpec* spec, bool move,
                double lo, double hi) {
    pd_ = pd;
    pd_spec_ = spec;
    pd_move_ = move;
    pd_lo_ = lo;
    pd_hi_ = hi;
  }

  // x7_pd --step: candidate A's reference step on the PD's joint (attachPd
  // first, without a move), in the direction sign (+1 or -1), decided in
  // the engaging cycle against the soft limits given to attachPd and, with
  // lift_only (--lift-only), against gravity (stepIsLift), which JointPd
  // decides again when the step's time comes. Before the run only.
  void attachStep(int sign, bool lift_only = false) {
    pd_step_sign_ = sign;
    pd_step_lift_only_ = lift_only;
  }

  // x7_pd --track: candidate A follows `motion` (kept alive by the caller)
  // on the PD's joint (attachPd first, without a move or a step; the
  // controller configured with the track's feedforward and effort limit),
  // decided in the engaging cycle against the soft limits given to attachPd
  // and the evaluation window. first is the joint's first frame
  // (motion.sample(0), as JointPd takes it), duration_s the motion's. The
  // motion stop becomes the track run's: no displacement limit, the speed
  // limit speed_stop_rad_s over the common window. Before the run only.
  void attachTrack(const model::Trajectory* motion, double first,
                   double duration_s, double speed_stop_rad_s) {
    pd_track_ = motion;
    pd_track_first_ = first;
    pd_track_duration_ = duration_s;
    MotionEnvelope::Limits limits;
    limits.displacement_rad = std::numeric_limits<double>::infinity();
    limits.speed_rad_s = speed_stop_rad_s;
    limits.speed_window_s = x7::gravity::kStopSpeedWindowS;
    envelope_ = MotionEnvelope(limits);
  }

  // x7_pd --joint all: the joint PD on every arm joint (configurePdAll),
  // whose telemetry each row appends for all seven and which the marker
  // engages, with each joint's soft limits lo[j], hi[j] (the track's
  // decision at the engagement). No move, step or probe. Attaching it also
  // arms the motion stop at the engagement (the hold's limits, unless
  // attachTrackAll follows). Before the run only.
  void attachPdAll(arm::JointPd* pd, const double* lo, const double* hi) {
    pd_ = pd;
    pd_spec_ = nullptr;  // no single joint: every use is pd_all_'s branch
    pd_all_ = true;
    pd_move_ = false;
    for (int j = 0; j < kPdJointSpecCount; ++j) {
      pd_lo_all_[j] = lo[j];
      pd_hi_all_[j] = hi[j];
    }
  }

  // x7_pd --joint all --track: as attachTrack (the motion, its duration and
  // the track run's motion stop), with every arm joint's first frame
  // first[j] (motion.sample(0), as JointPd takes it). attachPdAll first.
  // Before the run only.
  void attachTrackAll(const model::Trajectory* motion, const double* first,
                      double duration_s, double speed_stop_rad_s) {
    attachTrack(motion, first[0], duration_s, speed_stop_rad_s);
    for (int j = 0; j < kPdJointSpecCount; ++j) {
      pd_track_first_all_[j] = first[j];
    }
  }

  // x7_pd --breakaway: the breakaway probe on the PD's joint (attachPd
  // first; its controller runs with zero gains and a bias limit), in the
  // direction sign (+1 or -1; the first leg's), up to the run's ceiling, in
  // one direction (legs 1) or both (legs 2: BreakawaySequence). The motion
  // stop's displacement limit on that joint becomes the probe's own
  // (kProbeExcursionRad). The probe starts in the engaging cycle; each later
  // cycle's row appends its columns. Before the run only.
  void attachProbe(int sign, double ceiling_nm, int legs) {
    probe_attached_ = true;
    probe_joint_ = pd_spec_->joint;
    probe_sign_ = sign;
    BreakawayProbe::Params params;
    params.ceiling_nm = ceiling_nm;  // validated before the run
    seq_ = BreakawaySequence(params, legs);
    (void)envelope_.setJointDisplacementLimit(
        probe_joint_, x7::gravity::kProbeExcursionRad);
  }

  // x7_pd: the motion stop's state after the run (never armed without an
  // engagement on a logged cycle).
  const MotionEnvelope& motionEnvelope() const { return envelope_; }

  // x7_pd --breakaway: the probe after the run, and per leg (0: the first,
  // 1: the second) the gravity term of the joint in the cycle whose sample
  // began its staircase (0 when it never began), the bias in force when it
  // ended, and whether the motion stop ended it.
  const BreakawaySequence& probe() const { return seq_; }
  double probeGravityAtRamp(int leg) const {
    return probe_gravity_at_ramp_[leg];
  }
  double probeEndBiasNm(int leg) const { return probe_end_bias_nm_[leg]; }
  bool probeEndedByMotionStop(int leg) const {
    return probe_ended_by_stop_[leg];
  }

  rtctrl::util::AsyncWriter* log_;  // rows are queued, never written here
  ReleaseMarker* marker_;
  const hw::Config* config_;  // per-joint model numbers for the counts
  bool feel_;
  double outer_deadline_s_;
  double evaluation_window_s_;
  x7::OperatorConsole* console_;  // reply only: the non-blocking console
  std::uint64_t rows_logged = 0;  // rows the writer accepted
  // Reply only: lines the console refused (READY, the marker
  // acknowledgement, the PD motion's start or refusal, the PD step's
  // refusal or its taking effect, the motion stop, an ignored press, EVENT
  // MARKs); the run and the rows are unchanged.
  std::uint64_t console_lines_dropped = 0;
  // x7_pd --move: the reference motion was started after the marker, its
  // start time [s] (-1 until then) and signed amplitude [rad] (0 until
  // then); or it was refused (1: no room either way at the anchor). x7_pd
  // --step records its step in the same fields: its time and the signed
  // step once it is set (pd_step_set), started only once it was TAKEN, and
  // refused 1 (no room on its side, or the anchor outside the limits, or
  // with --lift-only not a lift, at the engagement), 2 (dropped when its
  // time came: not at rest on the anchor, JointPd's kNotAtRest) or 3 (with
  // --lift-only, dropped when its time came: at rest, but not a lift then,
  // JointPd's kNotALift).
  bool pd_move_started = false;
  double pd_move_t0 = -1.0;
  double pd_move_amplitude = 0.0;
  int pd_move_refused = 0;
  // x7_pd --step: set (startStep accepted it at the engagement); the time
  // of the cycle whose update decided it [s], -1 until then (and when the
  // run ended before it); and for a dropped step, the joint's distance
  // from the anchor in that cycle's reading [whole encoder counts].
  bool pd_step_set = false;
  double pd_step_decided_t = -1.0;
  long pd_step_dropped_counts = 0;
  // x7_pd --step --lift-only: the lift's two decisions, each with the
  // joint's reading [rad] and gravity term [Nm] it was made on and its
  // result. At the engagement (startPdStep: after the room check, so not
  // evaluated when the room refused first): the anchor's reading and the
  // engaging update's gravity term; false is the refusal (move_refused 1).
  // At the step's time (decidePdStep, as JointPd recorded it in the update
  // that decided: only once the rest check passed): that update's reading
  // and gravity term; false is the drop (move_refused 3). Not evaluated:
  // checked false, both values 0 and the result false.
  bool pd_lift_engage_checked = false;
  double pd_lift_engage_q = 0.0;
  double pd_lift_engage_tau_g = 0.0;
  bool pd_lift_engage_lift = false;
  bool pd_lift_step_checked = false;
  double pd_lift_step_q = 0.0;
  double pd_lift_step_tau_g = 0.0;
  bool pd_lift_step_lift = false;
  // x7_pd --track: set (startTrack accepted it at the engagement) with its
  // t_start [s] (-1 when not set), or refused at the engagement (1: the
  // anchor outside the soft limits; 2: the track does not fit in the
  // window from the anchor).
  bool pd_track_set = false;
  double pd_track_t_start = -1.0;
  int pd_track_refused = 0;
  // x7_pd: logged rows on which the limiter clamped (clampedN) or gated
  // (gatedN) the PD joint's command.
  std::uint64_t pd_limiter_clamped_rows = 0;
  std::uint64_t pd_limiter_gated_rows = 0;
  // x7_pd --joint all: the same per arm joint; and of the track's decision
  // at the engagement (decideCommonTrackStart): the joint a refusal 1
  // names (-1 otherwise), the joint whose home move sets the common one
  // with its signed distance [rad] (once the anchors were inside their
  // limits; -1 and 0 before), the decision's home move [s] (-1 before),
  // and whether JointPd's trackHomeDuration() was not that number once the
  // track was set (never expected: the same formula over the same
  // distances; the summary says so if it ever happens).
  std::uint64_t pd_limiter_clamped_rows_all[arm_pd::kJointCount] = {};
  std::uint64_t pd_limiter_gated_rows_all[arm_pd::kJointCount] = {};
  int pd_track_refused_joint = -1;
  int pd_track_home_joint = -1;
  double pd_track_home_distance = 0.0;
  double pd_track_decided_home_s = -1.0;
  bool pd_track_home_mismatch = false;

 private:
  // x7_pd --move, in the engaging cycle: the direction from the anchor
  // just taken and the joint's soft limits; the motion starts kMoveDelayS
  // after the marker, or is refused (the joint holds at the anchor).
  void startPdMotion(double t) {
    const PdJointSpec& spec = *pd_spec_;
    const double anchor = pd_->anchor(spec.joint);
    const int sign = x7::gravity::moveDirection(anchor, pd_lo_, pd_hi_,
                                                spec.move_amplitude);
    char line[256];
    if (sign == 0) {
      pd_move_refused = 1;
      say(line, formatPdMotionRefused(line, sizeof line, spec, t, anchor,
                                      pd_lo_, pd_hi_));
      return;
    }
    const double t_start = marker_->t_released + kMoveDelayS;
    const double amplitude = sign * spec.move_amplitude;
    // Engaged, enabled, finite, none pending: startMove accepts it.
    if (pd_->startMove(spec.joint, t_start, amplitude,
                       spec.move_peak_speed)) {
      pd_move_started = true;
      pd_move_t0 = t_start;
      pd_move_amplitude = amplitude;
      say(line, formatPdMotion(line, sizeof line, spec, t_start, sign));
    }
  }

  // x7_pd --step, in the engaging cycle: candidate A's step in the chosen
  // direction, kept only with room for it and its clearance on its side
  // from the anchor just taken (and the anchor inside the soft limits) and,
  // with --lift-only, only when it lifts the arm against gravity. It
  // is decided at the first update after kCandidateAStepDelayS past the
  // marker, by JointPd's rest check and, with --lift-only, its lift again
  // in that update (no line now: the instructions said when; the line
  // comes in that cycle), or is refused now (the joint holds at the anchor;
  // one line says why).
  void startPdStep(double t) {
    const PdJointSpec& spec = *pd_spec_;
    const double anchor = pd_->anchor(spec.joint);
    const double amplitude = pd_step_sign_ * spec.candidate_a_step_rad;
    if (!x7::gravity::stepHasRoom(anchor, pd_lo_, pd_hi_, amplitude,
                                  spec.candidate_a_step_clearance_rad)) {
      pd_move_refused = 1;
      char line[320];
      say(line, formatPdStepRefused(line, sizeof line, spec, t, pd_step_sign_,
                                    anchor, pd_lo_, pd_hi_));
      return;
    }
    // --lift-only, after the room (whose refusal keeps its precedence): the
    // anchor's reading and the joint's gravity term of this same update.
    // The controller ran before this observer, on this thread, and this
    // cycle's update was the engaging one: its telemetry holds that update's
    // gravity term (JointPd::update: g(q) of this sample, the command before
    // the feedback is added), the row's tau_request less its pd_tau (0
    // here: the engaging update has no feedback). Both values and the
    // result are kept for the "# pd_lift:" line.
    if (pd_step_lift_only_) {
      const double tau_g = pd_->telemetry(spec.joint).tau_g;
      pd_lift_engage_checked = true;
      pd_lift_engage_q = anchor;
      pd_lift_engage_tau_g = tau_g;
      pd_lift_engage_lift =
          x7::gravity::stepIsLift(anchor, tau_g, pd_step_sign_);
      if (!pd_lift_engage_lift) {
        pd_move_refused = 1;
        char line[384];
        say(line, formatPdStepNotLift(line, sizeof line, spec, t,
                                      pd_step_sign_, anchor, tau_g));
        return;
      }
    }
    const double t_start =
        marker_->t_released + spec.candidate_a_step_delay_s;
    // Engaged, enabled, finite, nonzero, valid band and rest time, none
    // set: startStep accepts it. With --lift-only JointPd decides the lift
    // again in the update that would take the step.
    if (pd_->startStep(spec.joint, t_start, amplitude, stepRestBandRad(spec),
                       spec.candidate_a_step_rest_s, pd_step_lift_only_)) {
      pd_step_set = true;
      pd_move_t0 = t_start;
      pd_move_amplitude = amplitude;
      pd_step_pending_ = true;
    }
  }

  // x7_pd --step, in the cycle whose update decided the step (the first
  // after its time; q is this cycle's sample): JointPd took it (the step's
  // line), dropped it as not at rest on the anchor (the NOT-taken line
  // with the joint's distance from the anchor now, in counts; the run goes
  // on as a hold) or, with --lift-only, dropped it as not a lift (the
  // NOT-taken line with the reading and the gravity term JointPd decided
  // on; a hold too). The lift's values JointPd recorded are kept here, in
  // the cycle the summary's outcome comes from. No line when the motion
  // stop tripped on this sample. Still pending (not expected: the
  // controller decides with the same t) waits for the next cycle.
  void decidePdStep(double t, const double* q, bool motion_stop) {
    const PdJointSpec& spec = *pd_spec_;
    const arm::JointPd::StepState state = pd_->stepState(spec.joint);
    if (state == arm::JointPd::StepState::kPending) return;
    pd_step_pending_ = false;
    pd_step_decided_t = t;
    if (pd_->stepLiftChecked(spec.joint)) {
      pd_lift_step_checked = true;
      pd_lift_step_q = pd_->stepLiftQ(spec.joint);
      pd_lift_step_tau_g = pd_->stepLiftTauG(spec.joint);
      pd_lift_step_lift = state == arm::JointPd::StepState::kTaken;
    }
    char line[384];
    if (state == arm::JointPd::StepState::kTaken) {
      pd_move_started = true;
      if (!motion_stop) {
        say(line, formatPdStep(line, sizeof line, spec, t, pd_step_sign_));
      }
      return;
    }
    if (state == arm::JointPd::StepState::kNotALift) {
      pd_move_refused = 3;
      if (!motion_stop) {
        say(line, formatPdStepNotLiftAtStep(line, sizeof line, spec, t,
                                            pd_step_sign_, pd_lift_step_q,
                                            pd_lift_step_tau_g));
      }
      return;
    }
    // kNotAtRest (kNone cannot follow a step that was set)
    pd_move_refused = 2;
    pd_step_dropped_counts =
        std::lround(std::fabs(q[spec.joint] - pd_->anchor(spec.joint)) /
                    x7::gravity::kEncoderCountRad);
    if (!motion_stop) {
      say(line, formatPdStepNotTaken(line, sizeof line, spec, t,
                                     pd_step_dropped_counts));
    }
  }

  // x7_pd --track, in the engaging cycle: the decision from the anchor just
  // taken, the joint's soft limits and the window
  // (gravity/track_support.hpp: decideTrackStart): refused (the joint holds
  // at the anchor for the whole run; one line says why), or JointPd::
  // startTrack starts the home move kTrackStartDelayS after the marker (the
  // move's time base; one line says how far, how long and when the motion
  // would start). A refusal by startTrack itself is not expected (engaged,
  // enabled, no step or move, a time ahead, a finite first frame): it is
  // said, and the run stays a hold.
  void startPdTrack(double t) {
    const PdJointSpec& spec = *pd_spec_;
    const double anchor = pd_->anchor(spec.joint);
    const x7::gravity::TrackStartDecision d = x7::gravity::decideTrackStart(
        anchor, pd_lo_, pd_hi_, pd_track_first_, pd_track_duration_,
        evaluation_window_s_);
    char line[384];
    if (d.refused != 0) {
      pd_track_refused = d.refused;
      say(line, formatTrackRefused(line, sizeof line, spec, t, d, anchor,
                                   pd_lo_, pd_hi_, evaluation_window_s_));
      return;
    }
    const double t_start = marker_->t_released + elbow_pd::kTrackStartDelayS;
    if (!pd_->startTrack(*pd_track_, t_start, trackOptions())) {
      const int n = std::snprintf(
          line, sizeof line,
          "%s track NOT set (t=%.2f s): the controller refused it; the %s is "
          "held there, with no motion\n",
          spec.name, t, spec.name);
      if (n > 0) {
        say(line, std::min(static_cast<std::size_t>(n), sizeof line - 1));
      }
      return;
    }
    pd_track_set = true;
    pd_track_t_start = t_start;
    pd_track_distance_ = d.distance;
    pd_track_seen_ = pd_->trackState();  // kPending
    say(line, formatTrackSet(line, sizeof line, spec, t, d.distance,
                             pd_->trackHomeDuration(), t_start));
  }

  // x7_pd --joint all --track, in the engaging cycle: startPdTrack over
  // every arm joint. decideCommonTrackStart decides from the seven anchors
  // just taken, their soft limits and the window: refused (every joint
  // holds at its anchor for the whole run; one line names the joint outside
  // its limits, or the common home move that does not fit), or JointPd::
  // startTrack starts the one home move kTrackStartDelayS after the marker,
  // and one line gives its duration (JointPd's trackHomeDuration()) and the
  // joint that sets it. The decision's home_s is the same number (the same
  // formula over the same distances, track_support.hpp); that is checked
  // here on every run and recorded for the summary.
  void startPdTrackAll(double t) {
    x7::gravity::TrackJointStart joints[arm_pd::kJointCount];
    for (int j = 0; j < kPdJointSpecCount; ++j) {
      joints[j].anchor = pd_->anchor(j);
      joints[j].lo = pd_lo_all_[j];
      joints[j].hi = pd_hi_all_[j];
      joints[j].first = pd_track_first_all_[j];
    }
    const x7::gravity::TrackStartDecision d =
        x7::gravity::decideCommonTrackStart(joints, kPdJointSpecCount,
                                            pd_track_duration_,
                                            evaluation_window_s_);
    char line[512];
    if (d.refused != 0) {
      pd_track_refused = d.refused;
      if (d.refused == 1) {
        pd_track_refused_joint = d.joint;
      } else {
        pd_track_home_joint = d.home_joint;
        pd_track_home_distance = d.distance;
        pd_track_decided_home_s = d.home_s;
      }
      say(line, formatTrackRefusedAll(line, sizeof line, t, d, joints,
                                      evaluation_window_s_));
      return;
    }
    pd_track_home_joint = d.home_joint;
    pd_track_home_distance = d.distance;
    pd_track_decided_home_s = d.home_s;
    const double t_start = marker_->t_released + elbow_pd::kTrackStartDelayS;
    if (!pd_->startTrack(*pd_track_, t_start, trackOptionsAll())) {
      const int n = std::snprintf(
          line, sizeof line,
          "arm track NOT set (t=%.2f s): the controller refused it; every "
          "arm joint is held there, with no motion\n",
          t);
      if (n > 0) {
        say(line, std::min(static_cast<std::size_t>(n), sizeof line - 1));
      }
      return;
    }
    pd_track_set = true;
    pd_track_t_start = t_start;
    pd_track_distance_ = d.distance;
    pd_track_seen_ = pd_->trackState();  // kPending
    pd_track_home_mismatch = pd_->trackHomeDuration() != d.home_s;
    say(line, formatTrackSetAll(line, sizeof line, t, d,
                                pd_->trackHomeDuration(), t_start));
  }

  // The probe of leg 0 (the first) or 1 (the second; idle until started).
  const BreakawayProbe& probeLeg(int leg) const {
    return leg == 0 ? seq_.first() : seq_.second();
  }

  // x7_pd --breakaway, in a cycle after the engaging one whose sample the
  // motion stop let through: (a) a limiter that clamped or gated the joint's
  // applied command (the latest applied record) means the bias was not
  // delivered, and ends the running leg of the probe; (b) the probe takes
  // the sample with the joint's gravity term of this cycle (JointPd's
  // telemetry: a second leg's posture gate compares it); (c) its bias goes
  // to JointPd, which applies it from the NEXT cycle's command on (this
  // observer runs after the controller); a refused bias ends the running leg
  // and leaves the bias at 0. A transition of either leg writes its line.
  void stepProbe(double t, const double* q, const arm::CommandSnapshot& cmds) {
    const int j = probe_joint_;
    const BreakawayProbe::State before[2] = {seq_.first().state(),
                                             seq_.second().state()};
    const int level_before[2] = {seq_.first().level(),
                                 seq_.second().level()};
    if (seq_.running() && cmds.applied.valid &&
        (cmds.applied.flags[j] & (arm::kCmdClamped | arm::kCmdGated)) != 0) {
      seq_.abort(t);
    }
    const double bias = seq_.update(t, q, pd_->telemetry(j).tau_g);
    if (!pd_->setBias(j, bias)) {
      seq_.abort(t);
      (void)pd_->setBias(j, 0.0);  // refused: already 0; said once more
    }
    const bool two = seq_.legs() == 2;
    for (int leg = 0; leg < 2; ++leg) {
      const BreakawayProbe& p = probeLeg(leg);
      if (!probe_ramp_seen_[leg] && p.result().t_ramp >= 0.0) {
        // the sample that began the staircase: its gravity term, for the
        // summary
        probe_ramp_seen_[leg] = true;
        probe_gravity_at_ramp_[leg] = pd_->telemetry(j).tau_g;
      }
      const BreakawayProbe::State after = p.state();
      if (after == before[leg]) continue;
      const double bias_nm = level_before[leg] * x7::gravity::kProbeStepNm;
      if (p.finished()) probe_end_bias_nm_[leg] = bias_nm;
      char line[384];
      const std::size_t n = formatProbeTransition(
          line, sizeof line, *pd_spec_, leg == 0 ? probe_sign_ : -probe_sign_,
          p.params().ceiling_nm, after, p.result(), t, bias_nm,
          two ? leg + 1 : 0, seq_.secondStarted());
      if (n > 0) say(line, n);
    }
  }

  // One protocol line. Reply: one non-blocking write; a refused line is
  // dropped and counted, never retried, and never ends or alters the run.
  // Grid: stdio, flushed so that a piped console shows it at once (this
  // thread does no bus IO there).
  void say(const char* line, std::size_t n) {
    if (console_ != nullptr) {
      if (!console_->writeLine(line, n)) ++console_lines_dropped;
    } else {
      std::fputs(line, stdout);
      std::fflush(stdout);
    }
  }

  double t_last_enter_ = 0.0;  // the marker or the latest ignored press
  arm::JointPd* pd_ = nullptr;  // x7_pd only
  const PdJointSpec* pd_spec_ = nullptr;  // x7_pd only: the PD's joint
  bool pd_move_ = false;
  int pd_step_sign_ = 0;           // x7_pd --step: its direction, 0 without
  bool pd_step_lift_only_ = false;  // ... --lift-only: a lift, or refused
  bool pd_step_pending_ = false;   // ... set, and not yet taken
  // x7_pd --track (attachTrack): the motion (null without), the joint's
  // first frame and the motion's duration, the home move's signed distance
  // once set, and the track's state last reported on the console.
  const model::Trajectory* pd_track_ = nullptr;
  double pd_track_first_ = 0.0;
  double pd_track_duration_ = 0.0;
  double pd_track_distance_ = 0.0;
  arm::JointPd::TrackState pd_track_seen_ = arm::JointPd::TrackState::kNone;
  double pd_lo_ = 0.0;  // the PD joint's soft limits [rad]
  double pd_hi_ = 0.0;
  // x7_pd --joint all (attachPdAll, attachTrackAll): every arm joint under
  // the PD, their soft limits [rad] and their first frames [rad].
  bool pd_all_ = false;
  double pd_lo_all_[arm_pd::kJointCount] = {};
  double pd_hi_all_[arm_pd::kJointCount] = {};
  double pd_track_first_all_[arm_pd::kJointCount] = {};
  bool pd_engage_seen_ = false;  // the engaging cycle has been observed
  // x7_pd: the motion stop, armed in the engaging cycle (unused by
  // x7_float).
  MotionEnvelope envelope_;
  // x7_pd --breakaway only (attachProbe). Per leg (0: the first, 1: the
  // second) where two.
  bool probe_attached_ = false;
  int probe_joint_ = -1;
  int probe_sign_ = 0;  // the first leg's
  BreakawaySequence seq_;
  bool probe_ramp_seen_[2] = {false, false};
  double probe_gravity_at_ramp_[2] = {0.0, 0.0};
  double probe_end_bias_nm_[2] = {0.0, 0.0};  // the bias in force when it
                                              // ended
  bool probe_ended_by_stop_[2] = {false, false};  // the motion stop ended it
};

// x7_pd: what the joint PD did over the run.
struct PdOutcome {
  std::uint64_t clamped_updates = 0;  // updates in which the cap acted
  bool move_started = false;
  double move_t0 = -1.0;  // [s] the motion's start, -1 when none
  double move_amplitude = 0.0;  // [rad] signed, as started; 0 when none
  // 0, or 1: no room either way at the anchor (--step: on its side, or the
  // anchor outside the limits, or with --lift-only not a lift), or 2
  // (--step only): the step dropped when its time came, the joint not at
  // rest on its anchor, or 3 (--step --lift-only): dropped when its time
  // came, at rest but not a lift then
  int move_refused = 0;
  // x7_pd --step (recorded in the move's fields above: move_t0 and
  // move_amplitude once set, move_started once taken): set; the time of the
  // cycle that decided it [s], -1 when the run ended before it or none; a
  // dropped step's distance from the anchor then [counts]
  bool step_set = false;
  double step_decided_t = -1.0;
  long step_dropped_counts = 0;
  // x7_pd --step --lift-only: the lift's two decisions (the observer's
  // pd_lift_* fields: at the engagement and at the step's time, each with
  // the reading [rad] and the gravity term [Nm] it was made on)
  bool lift_engage_checked = false;
  double lift_engage_q = 0.0;
  double lift_engage_tau_g = 0.0;
  bool lift_engage_lift = false;
  bool lift_step_checked = false;
  double lift_step_q = 0.0;
  double lift_step_tau_g = 0.0;
  bool lift_step_lift = false;
  bool engaged = false;         // the feedback engaged (after the marker)
  double engage_t = -1.0;       // [s] the engaging sample's, -1 when none
  // Logged rows on which the limiter clamped or gated the joint's command.
  std::uint64_t limiter_clamped_rows = 0;
  std::uint64_t limiter_gated_rows = 0;
  // x7_pd --track: the observer's decision at the engagement (set with its
  // t_start [s], -1 when not set; refused 0, 1 or 2) and JointPd's account
  // of the track after the run (its state, the home move's duration, the
  // motion's start, the arrival watch's and the loss watch's findings, a
  // sample that was not a number, and the updates in which the
  // feedforward's bound and the effort limit acted).
  bool track = false;
  bool track_set = false;
  int track_refused = 0;
  double track_t_start = -1.0;
  arm::JointPd::TrackState track_state = arm::JointPd::TrackState::kNone;
  double track_home_T = -1.0;
  double track_motion_t0 = -1.0;
  arm::JointPd::TrackArrival track_arrival;
  arm::JointPd::TrackLoss track_loss;
  // x7_pd --joint all only (the stall watch; one joint's track has none)
  arm::JointPd::TrackStall track_stall;
  bool track_bad_sample = false;
  std::uint64_t track_ff_clamped_updates = 0;
  std::uint64_t track_effort_clamped_updates = 0;
  // x7_pd --joint all (pdOutcomeAll; the single joint's counts above stay
  // 0): per arm joint, the updates in which its cap, its feedforward's bound
  // and its effort limit acted, and the logged rows on which the limiter
  // clamped or gated its command; of the track, the observer's account of
  // the decision at the engagement (FloatLogObserver::pd_track_*: the joint
  // a refusal 1 names, the joint that sets the common home move and its
  // signed distance, the decision's home move, and whether JointPd's
  // differed from it).
  bool all = false;
  std::uint64_t joint_clamped_updates[arm_pd::kJointCount] = {};
  std::uint64_t joint_ff_clamped_updates[arm_pd::kJointCount] = {};
  std::uint64_t joint_effort_clamped_updates[arm_pd::kJointCount] = {};
  std::uint64_t joint_limiter_clamped_rows[arm_pd::kJointCount] = {};
  std::uint64_t joint_limiter_gated_rows[arm_pd::kJointCount] = {};
  int track_refused_joint = -1;
  int track_home_joint = -1;
  double track_home_distance = 0.0;
  double track_decided_home_s = -1.0;
  bool track_home_mismatch = false;
};

PdOutcome pdOutcome(const arm::JointPd& pd, const PdRun& run,
                    const FloatLogObserver& observer) {
  PdOutcome out;
  out.clamped_updates = pd.clampedUpdates(run.spec->joint);
  out.move_started = observer.pd_move_started;
  out.move_t0 = observer.pd_move_t0;
  out.move_amplitude = observer.pd_move_amplitude;
  out.move_refused = observer.pd_move_refused;
  out.step_set = observer.pd_step_set;
  out.step_decided_t = observer.pd_step_decided_t;
  out.step_dropped_counts = observer.pd_step_dropped_counts;
  out.lift_engage_checked = observer.pd_lift_engage_checked;
  out.lift_engage_q = observer.pd_lift_engage_q;
  out.lift_engage_tau_g = observer.pd_lift_engage_tau_g;
  out.lift_engage_lift = observer.pd_lift_engage_lift;
  out.lift_step_checked = observer.pd_lift_step_checked;
  out.lift_step_q = observer.pd_lift_step_q;
  out.lift_step_tau_g = observer.pd_lift_step_tau_g;
  out.lift_step_lift = observer.pd_lift_step_lift;
  out.engaged = pd.engaged();
  out.engage_t = pd.engaged() ? pd.engageTime() : -1.0;
  out.limiter_clamped_rows = observer.pd_limiter_clamped_rows;
  out.limiter_gated_rows = observer.pd_limiter_gated_rows;
  if (run.track) {
    const int j = run.spec->joint;
    out.track = true;
    out.track_set = observer.pd_track_set;
    out.track_refused = observer.pd_track_refused;
    out.track_t_start = observer.pd_track_t_start;
    out.track_state = pd.trackState();
    out.track_home_T = pd.trackHomeDuration();
    out.track_motion_t0 = pd.trackMotionStart();
    out.track_arrival = pd.trackArrival();
    out.track_loss = pd.trackLoss();
    out.track_bad_sample = pd.trackBadSample();
    out.track_ff_clamped_updates = pd.ffClampedUpdates(j);
    out.track_effort_clamped_updates = pd.effortClampedUpdates(j);
  }
  return out;
}

// x7_pd --joint all: what the PD did on every arm joint over the run (no
// move, step or probe: their fields keep their no-motion values).
PdOutcome pdOutcomeAll(const arm::JointPd& pd, const PdRun& run,
                       const FloatLogObserver& observer) {
  PdOutcome out;
  out.all = true;
  out.engaged = pd.engaged();
  out.engage_t = pd.engaged() ? pd.engageTime() : -1.0;
  for (int j = 0; j < kPdJointSpecCount; ++j) {
    out.joint_clamped_updates[j] = pd.clampedUpdates(j);
    out.joint_ff_clamped_updates[j] = pd.ffClampedUpdates(j);
    out.joint_effort_clamped_updates[j] = pd.effortClampedUpdates(j);
    out.joint_limiter_clamped_rows[j] = observer.pd_limiter_clamped_rows_all[j];
    out.joint_limiter_gated_rows[j] = observer.pd_limiter_gated_rows_all[j];
  }
  if (run.track) {
    out.track = true;
    out.track_set = observer.pd_track_set;
    out.track_refused = observer.pd_track_refused;
    out.track_t_start = observer.pd_track_t_start;
    out.track_state = pd.trackState();
    out.track_home_T = pd.trackHomeDuration();
    out.track_motion_t0 = pd.trackMotionStart();
    out.track_arrival = pd.trackArrival();
    out.track_loss = pd.trackLoss();
    out.track_stall = pd.trackStall();
    out.track_bad_sample = pd.trackBadSample();
    out.track_refused_joint = observer.pd_track_refused_joint;
    out.track_home_joint = observer.pd_track_home_joint;
    out.track_home_distance = observer.pd_track_home_distance;
    out.track_decided_home_s = observer.pd_track_decided_home_s;
    out.track_home_mismatch = observer.pd_track_home_mismatch;
  }
  return out;
}

// x7_pd: the summary line, after the run (and after the reply loop's
// footer; the motion stop's summary follows it). The keys after move_t0
// came with the engagement at the release marker (the header's
// anchor=release). A --step's time and signed step are recorded once it is
// set (move_t0, move_amplitude), also when it was dropped as not at rest
// (move_refused=2) or, with --lift-only, as not a lift (move_refused=3), or
// never decided (the run ended before it); a motion's once started.
bool appendPdSummary(rtctrl::util::AsyncWriter& log, const PdOutcome& pd) {
  const auto u = [](std::uint64_t v) {
    return static_cast<unsigned long long>(v);
  };
  const bool timed = pd.move_started || pd.step_set;
  log.appendf("# pd_summary: clamped_updates=%llu move_started=%d ",
              u(pd.clamped_updates), pd.move_started ? 1 : 0);
  if (timed) {
    log.appendf("move_t0=%.6f", pd.move_t0);
  } else {
    log.appendf("move_t0=-1");
  }
  log.appendf(" engaged=%d ", pd.engaged ? 1 : 0);
  if (pd.engaged) {
    log.appendf("engage_t=%.6f", pd.engage_t);
  } else {
    log.appendf("engage_t=-1");
  }
  log.appendf(
      " move_amplitude=%.9g move_refused=%d limiter_clamped_rows=%llu "
      "limiter_gated_rows=%llu\n",
      timed ? pd.move_amplitude : 0.0, pd.move_refused,
      u(pd.limiter_clamped_rows), u(pd.limiter_gated_rows));
  return log.commitRow();
}

// x7_pd --step --lift-only: the lift's line, directly after the
// "# pd_summary:" line and only with the option (written after the run,
// with it, never on the control thread). Each decision with the reading
// [rad] and the gravity term [Nm] it was made on at full precision (%.17g
// gives back the same double), so that stepIsLift can be evaluated again
// on the logged values and give the logged result (reviewer, 2026-12-08):
// at the engagement (engage_*: the anchor and the engaging update's
// gravity term; checked=0 when the PD never engaged or the room refused
// first) and at the step's time (step_*: the deciding update's, JointPd's
// record; checked=0 when the step was refused at the engagement, dropped
// as not at rest, or never decided). An unevaluated decision has its
// values 0 and its result 0. sign is the step's direction (+1 or -1), the
// operator's choice, which no other line of a step refused at the
// engagement carries (its move_amplitude is 0).
bool appendPdLift(rtctrl::util::AsyncWriter& log, const PdOutcome& pd,
                  int sign) {
  log.appendf(
      "# pd_lift: engage_checked=%d engage_q_rad=%.17g "
      "engage_tau_g_nm=%.17g engage_lift=%d step_checked=%d "
      "step_q_rad=%.17g step_tau_g_nm=%.17g step_lift=%d sign=%+d\n",
      pd.lift_engage_checked ? 1 : 0,
      pd.lift_engage_checked ? pd.lift_engage_q : 0.0,
      pd.lift_engage_checked ? pd.lift_engage_tau_g : 0.0,
      pd.lift_engage_checked && pd.lift_engage_lift ? 1 : 0,
      pd.lift_step_checked ? 1 : 0,
      pd.lift_step_checked ? pd.lift_step_q : 0.0,
      pd.lift_step_checked ? pd.lift_step_tau_g : 0.0,
      pd.lift_step_checked && pd.lift_step_lift ? 1 : 0, sign);
  return log.commitRow();
}

// x7_pd --track: the track's summary line, between the "# pd_summary:" line
// (whose move keys stay at their no-motion values in a track run) and the
// motion stop's. set and refused are the engaging cycle's decision; state
// is JointPd::TrackState in enum order (0 none, 1 pending, 2 home, 3
// home_rest, 4 tracking, 5 done, 6 not_arrived, 7 held); times are run
// times [s], -1 for none; arrival_value is the reading's distance from the
// first frame [rad] or, with arrival_by_speed=1, its velocity estimate
// [rad/s]; loss_error the reading less the reference [rad].
bool appendTrackSummary(rtctrl::util::AsyncWriter& log, const PdOutcome& pd) {
  const auto time = [&log](const char* key, double v, bool known) {
    if (known) {
      log.appendf(" %s=%.6f", key, v);
    } else {
      log.appendf(" %s=-1", key);
    }
  };
  log.appendf("# track_summary: set=%d refused=%d state=%d",
              pd.track_set ? 1 : 0, pd.track_refused,
              static_cast<int>(pd.track_state));
  time("t_start", pd.track_t_start, pd.track_set);
  time("home_T", pd.track_home_T, pd.track_home_T >= 0.0);
  time("motion_t0", pd.track_motion_t0, pd.track_motion_t0 >= 0.0);
  const arm::JointPd::TrackArrival& a = pd.track_arrival;
  const bool arrival = a.joint >= 0;
  log.appendf(" arrival_joint=%d arrival_by_speed=%d arrival_value=%.6f",
              a.joint, arrival && a.by_speed ? 1 : 0,
              arrival ? a.value : 0.0);
  time("arrival_t", a.t, arrival);
  const arm::JointPd::TrackLoss& l = pd.track_loss;
  const bool loss = l.joint >= 0;
  log.appendf(" loss_joint=%d loss_error=%.6f", l.joint,
              loss ? l.error : 0.0);
  time("loss_since", l.since, loss);
  time("loss_t", l.t, loss);
  log.appendf(" bad_sample=%d ff_clamped_updates=%llu "
              "effort_clamped_updates=%llu\n",
              pd.track_bad_sample ? 1 : 0,
              static_cast<unsigned long long>(pd.track_ff_clamped_updates),
              static_cast<unsigned long long>(
                  pd.track_effort_clamped_updates));
  return log.commitRow();
}

// x7_pd --joint all: the PD's summary lines, in place of appendPdSummary's
// (there is no move or step): "# pd_summary:" with the engagement only
// (engaged, engage_t as appendPdSummary writes them), then one
// "# pd_joint_summary:" line per arm joint: the updates in which its cap,
// its feedforward's bound and its effort limit acted (0 in a hold), and
// the logged rows on which the limiter clamped or gated its command.
bool appendPdSummaryAll(rtctrl::util::AsyncWriter& log, const PdOutcome& pd) {
  const auto u = [](std::uint64_t v) {
    return static_cast<unsigned long long>(v);
  };
  log.appendf("# pd_summary: engaged=%d ", pd.engaged ? 1 : 0);
  if (pd.engaged) {
    log.appendf("engage_t=%.6f\n", pd.engage_t);
  } else {
    log.appendf("engage_t=-1\n");
  }
  bool ok = log.commitRow();
  for (int j = 0; j < kPdJointSpecCount; ++j) {
    log.appendf(
        "# pd_joint_summary: joint=%d clamped_updates=%llu "
        "ff_clamped_updates=%llu effort_clamped_updates=%llu "
        "limiter_clamped_rows=%llu limiter_gated_rows=%llu\n",
        j, u(pd.joint_clamped_updates[j]), u(pd.joint_ff_clamped_updates[j]),
        u(pd.joint_effort_clamped_updates[j]),
        u(pd.joint_limiter_clamped_rows[j]),
        u(pd.joint_limiter_gated_rows[j]));
    ok = log.commitRow() && ok;
  }
  return ok;
}

// x7_pd --joint all --track: appendTrackSummary's line without the
// per-joint counts (they are on the "# pd_joint_summary:" lines); the
// arrival's and the loss's joint is the first that broke its watch.
bool appendTrackSummaryAll(rtctrl::util::AsyncWriter& log,
                           const PdOutcome& pd) {
  const auto time = [&log](const char* key, double v, bool known) {
    if (known) {
      log.appendf(" %s=%.6f", key, v);
    } else {
      log.appendf(" %s=-1", key);
    }
  };
  log.appendf("# track_summary: set=%d refused=%d state=%d",
              pd.track_set ? 1 : 0, pd.track_refused,
              static_cast<int>(pd.track_state));
  time("t_start", pd.track_t_start, pd.track_set);
  time("home_T", pd.track_home_T, pd.track_home_T >= 0.0);
  time("motion_t0", pd.track_motion_t0, pd.track_motion_t0 >= 0.0);
  const arm::JointPd::TrackArrival& a = pd.track_arrival;
  const bool arrival = a.joint >= 0;
  log.appendf(" arrival_joint=%d arrival_by_speed=%d arrival_value=%.6f",
              a.joint, arrival && a.by_speed ? 1 : 0,
              arrival ? a.value : 0.0);
  time("arrival_t", a.t, arrival);
  const arm::JointPd::TrackLoss& l = pd.track_loss;
  const bool loss = l.joint >= 0;
  log.appendf(" loss_joint=%d loss_error=%.6f", l.joint,
              loss ? l.error : 0.0);
  time("loss_since", l.since, loss);
  time("loss_t", l.t, loss);
  // the stall watch's (the all-joint track's alone): the joint that pushed
  // at its cap, how much closer it came [rad], reading less reference [rad]
  const arm::JointPd::TrackStall& st = pd.track_stall;
  const bool stall = st.joint >= 0;
  log.appendf(" stall_joint=%d stall_progress=%.6f stall_error=%.6f",
              st.joint, stall ? st.progress + 0.0 : 0.0,
              stall ? st.error : 0.0);
  time("stall_since", st.since, stall);
  time("stall_t", st.t, stall);
  log.appendf(" bad_sample=%d\n", pd.track_bad_sample ? 1 : 0);
  return log.commitRow();
}

// x7_pd: the motion stop's account, the log's last line (after the
// "# pd_summary:" line): whether it ended the run, why (the joint, the
// value against its limit, the sample's run time), whether it was ever
// armed (the PD engaged on a logged cycle), and each arm joint's largest
// displacement and speed inside the limits (zeros when never armed).
bool appendMotionStopSummary(rtctrl::util::AsyncWriter& log,
                             const MotionEnvelope& envelope) {
  const bool stopped = envelope.stopped();
  const MotionEnvelope::Stop& stop = envelope.stop();
  log.appendf(
      "# motion_stop_summary: stopped=%d kind=%s joint=%d value=%.6f "
      "limit=%.6f ",
      stopped ? 1 : 0, x7::gravity::motionStopKindName(stop.kind),
      stopped ? stop.joint : -1, stopped ? stop.value : 0.0,
      stopped ? stop.limit : 0.0);
  if (stopped) {
    log.appendf("t=%.4f", stop.t);
  } else {
    log.appendf("t=-1");
  }
  log.appendf(" armed=%d max_displacement_rad=", envelope.armed() ? 1 : 0);
  for (int j = 0; j < x7::gravity::kStopJoints; ++j) {
    log.appendf("%s%.6f", j > 0 ? "," : "", envelope.maxDisplacement(j));
  }
  log.appendf(" max_speed_rad_s=");
  for (int j = 0; j < x7::gravity::kStopJoints; ++j) {
    log.appendf("%s%.4f", j > 0 ? "," : "", envelope.maxSpeed(j));
  }
  log.appendf("\n");
  return log.commitRow();
}

// x7_pd --rest-on-grid: the "# pd:" line's key, with its leading space.
std::string pdGridKey() {
  char buf[64];
  std::snprintf(buf, sizeof buf, " ref_grid_rad=%.9g", arm_pd::kReferenceGrid);
  return buf;
}

// x7_pd: the options in force, in words: "" with none, else the list
// ("velocity hysteresis on", "references at rest on the encoder grid").
std::string pdOptionWords(const PdRun& run) {
  std::string words;
  if (run.velocity_hysteresis) words = "velocity hysteresis on";
  if (run.rest_on_grid) {
    if (!words.empty()) words += ", ";
    words += "references at rest on the encoder grid";
  }
  return words;
}

// x7_pd: the console's account of the PD after the run (the run's setting
// and cap: a ladder level's, or candidate A's). The limiter's counts are the
// joint's clamped/gated columns, not the PD's cap.
void printPdSummary(const PdOutcome& pd, const PdRun& run) {
  const PdJointSpec& spec = *run.spec;
  const std::string options = pdOptionWords(run);
  if (run.own_gains) {
    // x7_pd --gains: the run's own figures and candidate A's they replace.
    std::printf("%s PD %s (%s%s): the %.2f Nm cap acted in %llu updates",
                spec.name, pdSettingName(run).c_str(),
                pdOwnGainsWords(run).c_str(),
                options.empty() ? "" : ("; " + options).c_str(), run.capNm(),
                static_cast<unsigned long long>(pd.clamped_updates));
  } else {
    std::printf("%s PD %s%s: the %.2f Nm cap acted in %llu updates",
                spec.name, pdSettingName(run).c_str(),
                options.empty() ? "" : (" (" + options + ")").c_str(),
                run.capNm(),
                static_cast<unsigned long long>(pd.clamped_updates));
  }
  if (run.track) {
    // x7_pd --track: how the track ended, and (once set) its home move and
    // the feedforward's and the effort limit's counts.
    using TrackState = arm::JointPd::TrackState;
    if (pd.track_refused == 1) {
      std::printf("; track REFUSED (the %s outside its limits at the release "
                  "posture; it was held there)\n",
                  spec.name);
    } else if (pd.track_refused == 2) {
      std::printf("; track REFUSED (from the release posture the home move "
                  "and the motion did not fit in the window; the %s was held "
                  "there)\n",
                  spec.name);
    } else if (!pd.track_set && pd.engaged) {
      std::printf("; track NOT set (the controller refused it; the %s was "
                  "held there)\n",
                  spec.name);
    } else if (!pd.track_set) {
      std::printf("; track never set (no release marker)\n");
    } else {
      switch (pd.track_state) {
        case TrackState::kNone:
        case TrackState::kPending:
          std::printf("; track set for t=%.2f s; the run ended before its "
                      "home move\n",
                      pd.track_t_start);
          break;
        case TrackState::kHome:
        case TrackState::kHomeRest:
          std::printf("; track set for t=%.2f s; the run ended before the "
                      "motion\n",
                      pd.track_t_start);
          break;
        case TrackState::kTracking:
          std::printf("; recorded motion started at t=%.2f s; the run ended "
                      "during it\n",
                      pd.track_motion_t0);
          break;
        case TrackState::kDone:
          if (pd.track_bad_sample) {
            std::printf("; recorded motion started at t=%.2f s and ended on "
                        "a value that is not a number; the %s held its last "
                        "reference\n",
                        pd.track_motion_t0, spec.name);
          } else {
            std::printf("; recorded motion followed from t=%.2f s to its "
                        "end, then its last posture held\n",
                        pd.track_motion_t0);
          }
          break;
        case TrackState::kNotArrived:
          // (the time of the first reading that broke the arrival watch)
          std::printf("; NOT ARRIVED (%s at t=%.2f s), no motion; the %s was "
                      "held where it was\n",
                      pd.track_arrival.by_speed
                          ? "moving too fast"
                          : "too far from the first posture",
                      pd.track_arrival.t, spec.name);
          break;
        case TrackState::kHeld:
          std::printf("; TRACK LOST at t=%.2f s (%.1f degrees off its "
                      "reference since t=%.2f s); the %s was held where it "
                      "was\n",
                      pd.track_loss.t,
                      std::fabs(pd.track_loss.error) * 180.0 / M_PI,
                      pd.track_loss.since, spec.name);
          break;
      }
      std::printf("  track: home move of %.2f s from t=%.2f s; the "
                  "feedforward's %.2f Nm bound acted in %llu updates, the "
                  "%.2f Nm effort limit in %llu\n",
                  pd.track_home_T, pd.track_t_start,
                  spec.figures->track_ff_limit_nm,
                  static_cast<unsigned long long>(pd.track_ff_clamped_updates),
                  run.trackEffortLimitNm(),
                  static_cast<unsigned long long>(
                      pd.track_effort_clamped_updates));
    }
  } else if (run.step()) {
    // x7_pd --step (candidate A's reference step).
    const double degrees = spec.candidate_a_step_rad * 180.0 / M_PI;
    const int rest_counts = spec.candidate_a_step_rest_counts;
    if (pd.move_started) {
      std::printf("; reference step of %.0f degrees in the %s direction, "
                  "in effect from t=%.2f s\n",
                  degrees, directionName(run.step_sign), pd.step_decided_t);
    } else if (pd.move_refused == 2) {
      std::printf("; reference step of %.0f degrees in the %s direction NOT "
                  "taken at t=%.2f s: the %s was not within %d count%s of "
                  "where it was at the first ENTER for the %g s before (%ld "
                  "count%s away then); it was held there, with no step\n",
                  degrees, directionName(run.step_sign), pd.step_decided_t,
                  spec.name, rest_counts, rest_counts == 1 ? "" : "s",
                  spec.candidate_a_step_rest_s, pd.step_dropped_counts,
                  pd.step_dropped_counts == 1 ? "" : "s");
    } else if (pd.move_refused == 3) {
      // x7_pd --lift-only: at rest when its time came, but not a lift then
      std::printf("; reference step of %.0f degrees in the %s direction NOT "
                  "taken at t=%.2f s: with --lift-only it must lift the arm "
                  "against gravity, and at the step's time joint %d read "
                  "%+.1f degrees with a gravity term of %+.2f Nm, so the %s "
                  "step would not have lifted it; the %s was held where it "
                  "was at the first ENTER, with no step\n",
                  degrees, directionName(run.step_sign), pd.step_decided_t,
                  spec.joint, pd.lift_step_q * 180.0 / M_PI,
                  pd.lift_step_tau_g, directionName(run.step_sign),
                  spec.name);
    } else if (pd.step_set) {
      std::printf("; reference step of %.0f degrees in the %s direction set "
                  "for t=%.2f s; the run ended before it\n",
                  degrees, directionName(run.step_sign), pd.move_t0);
    } else if (pd.move_refused == 1 && pd.lift_engage_checked &&
               !pd.lift_engage_lift) {
      // x7_pd --lift-only: refused for the lift, with the room to spare
      std::printf("; reference step REFUSED (with --lift-only: at the "
                  "release posture joint %d read %+.1f degrees with a "
                  "gravity term of %+.2f Nm, so the %s step would not have "
                  "lifted the arm against gravity; the %s was held there)\n",
                  spec.joint, pd.lift_engage_q * 180.0 / M_PI,
                  pd.lift_engage_tau_g, directionName(run.step_sign),
                  spec.name);
    } else if (pd.move_refused) {
      std::printf("; reference step REFUSED (too little room to the joint's "
                  "limit on its side, or the joint outside its limits, at "
                  "the release posture; the %s was held there)\n",
                  spec.name);
    } else {
      std::printf("; reference step never set (no release marker)\n");
    }
  } else if (!run.move) {
    std::printf("; hold (no reference motion)\n");
  } else if (pd.move_started) {
    std::printf("; reference motion started at t=%.2f s, in the %s "
                "direction\n",
                pd.move_t0, pd.move_amplitude > 0.0 ? "positive" : "negative");
  } else if (pd.move_refused) {
    std::printf("; reference motion REFUSED (less than the needed room to "
                "the joint's limits at the release posture; the %s was "
                "held there)\n",
                spec.name);
  } else {
    std::printf("; reference motion never started (no release marker)\n");
  }
  if (pd.engaged) {
    std::printf("  PD engaged at t=%.4f s (the sample after the release "
                "marker)\n",
                pd.engage_t);
  } else {
    std::printf("  PD never engaged (no release marker): the %s floated "
                "throughout\n",
                spec.name);
  }
  std::printf("  limiter on joint %d (not the PD cap): command clamped on "
              "%llu rows, soft-limit gate on %llu rows\n",
              spec.joint,
              static_cast<unsigned long long>(pd.limiter_clamped_rows),
              static_cast<unsigned long long>(pd.limiter_gated_rows));
}

// x7_pd --joint all: the console's account of the PD after the run, in
// place of printPdSummary's: how the hold or the track ended (naming the
// joint a refusal, NOT ARRIVED or TRACK LOST was about), the common home
// move and the joint that set it, then per arm joint the updates at its
// cap, at its feedforward's bound and at its effort limit (a track run)
// and the limiter's rows, and the engagement.
void printPdSummaryAll(const PdOutcome& pd, const PdRun& run) {
  const auto u = [](std::uint64_t v) {
    return static_cast<unsigned long long>(v);
  };
  const auto title = [](int j) {
    return pdAllJointTitle(*kPdJointSpecs[j >= 0 ? j : 0]);
  };
  const std::string options = pdOptionWords(run);
  std::printf("all-joint PD, candidate A on all seven arm joints%s%s: ",
              run.anyOwnGains() ? ", some with their own gains" : "",
              options.empty() ? "" : (" (" + options + ")").c_str());
  if (!run.track) {
    std::printf("hold (no reference motion)\n");
  } else if (pd.track_refused == 1) {
    std::printf("track REFUSED (%s outside its limits at the release "
                "posture; every arm joint was held there)\n",
                title(pd.track_refused_joint).c_str());
  } else if (pd.track_refused == 2) {
    std::printf("track REFUSED (from the release posture the common home "
                "move, %.2f s for %s, and the motion did not fit in the "
                "window; every arm joint was held there)\n",
                pd.track_decided_home_s, title(pd.track_home_joint).c_str());
  } else if (!pd.track_set && pd.engaged) {
    std::printf("track NOT set (the controller refused it; every arm joint "
                "was held there)\n");
  } else if (!pd.track_set) {
    std::printf("track never set (no release marker)\n");
  } else {
    using TrackState = arm::JointPd::TrackState;
    switch (pd.track_state) {
      case TrackState::kNone:
      case TrackState::kPending:
        std::printf("track set for t=%.2f s; the run ended before its home "
                    "move\n",
                    pd.track_t_start);
        break;
      case TrackState::kHome:
      case TrackState::kHomeRest:
        std::printf("track set for t=%.2f s; the run ended before the "
                    "motion\n",
                    pd.track_t_start);
        break;
      case TrackState::kTracking:
        std::printf("recorded motion started at t=%.2f s; the run ended "
                    "during it\n",
                    pd.track_motion_t0);
        break;
      case TrackState::kDone:
        if (pd.track_bad_sample) {
          std::printf("recorded motion started at t=%.2f s and ended on a "
                      "value that is not a number; every arm joint held its "
                      "last reference\n",
                      pd.track_motion_t0);
        } else {
          std::printf("recorded motion followed from t=%.2f s to its end, "
                      "then its last posture held\n",
                      pd.track_motion_t0);
        }
        break;
      case TrackState::kNotArrived:
        // (the time of the first reading that broke the arrival watch)
        std::printf("NOT ARRIVED (%s, %s at t=%.2f s), no motion; every arm "
                    "joint was held where it was\n",
                    title(pd.track_arrival.joint).c_str(),
                    pd.track_arrival.by_speed
                        ? "moving too fast"
                        : "too far from its first posture",
                    pd.track_arrival.t);
        break;
      case TrackState::kHeld:
        if (pd.track_stall.joint >= 0) {
          std::printf("TRACK STALLED at t=%.2f s (%s, at its feedback cap "
                      "since t=%.2f s without moving the way it was "
                      "pushed, %.1f degrees off its reference); every arm "
                      "joint was held where it was\n",
                      pd.track_stall.t, title(pd.track_stall.joint).c_str(),
                      pd.track_stall.since,
                      std::fabs(pd.track_stall.error) * 180.0 / M_PI);
          break;
        }
        std::printf("TRACK LOST at t=%.2f s (%s, %.1f degrees off its "
                    "reference since t=%.2f s); every arm joint was held "
                    "where it was\n",
                    pd.track_loss.t, title(pd.track_loss.joint).c_str(),
                    std::fabs(pd.track_loss.error) * 180.0 / M_PI,
                    pd.track_loss.since);
        break;
    }
    if (pd.track_home_T <= x7::gravity::kTrackHomeMinS) {
      std::printf("  track: one home move of %.2f s from t=%.2f s for all "
                  "seven arm joints, the shortest move (the farthest, %s, "
                  "%.1f degrees from its first posture)\n",
                  pd.track_home_T, pd.track_t_start,
                  title(pd.track_home_joint).c_str(),
                  std::fabs(pd.track_home_distance) * 180.0 / M_PI);
    } else {
      std::printf("  track: one home move of %.2f s from t=%.2f s for all "
                  "seven arm joints, as long as %s needed for its %.1f "
                  "degrees\n",
                  pd.track_home_T, pd.track_t_start,
                  title(pd.track_home_joint).c_str(),
                  std::fabs(pd.track_home_distance) * 180.0 / M_PI);
    }
    if (pd.track_home_mismatch) {
      std::printf("  NOTE: the controller's home move (%.9g s) is not the "
                  "one decided at the release marker (%.9g s); the texts "
                  "give the controller's\n",
                  pd.track_home_T, pd.track_decided_home_s);
    }
  }
  for (int j = 0; j < kPdJointSpecCount; ++j) {
    const x7::gravity::PdGains& g = run.gains_all.gains[j];
    std::printf("  %s%s: the %.2f Nm cap acted in %llu updates",
                title(j).c_str(), run.gains_all.own[j] ? ", own gains" : "",
                g.capNm(), u(pd.joint_clamped_updates[j]));
    if (run.track) {
      std::printf(", the feedforward's %.2f Nm bound in %llu, the %.2f Nm "
                  "effort limit in %llu",
                  kPdJointSpecs[j]->figures->track_ff_limit_nm,
                  u(pd.joint_ff_clamped_updates[j]), g.effortNm(),
                  u(pd.joint_effort_clamped_updates[j]));
    }
    std::printf("; limiter (not the PD cap): command clamped on %llu rows, "
                "soft-limit gate on %llu rows\n",
                u(pd.joint_limiter_clamped_rows[j]),
                u(pd.joint_limiter_gated_rows[j]));
  }
  if (pd.engaged) {
    std::printf("  PD engaged at t=%.4f s (the sample after the release "
                "marker)\n",
                pd.engage_t);
  } else {
    std::printf("  PD never engaged (no release marker): the arm floated "
                "throughout\n");
  }
}

// x7_pd --breakaway: how one leg of the probe ended (the only one of a
// one-direction run), for the summaries after the run.
struct ProbeLegOutcome {
  BreakawayProbe::Result result;  // the probe's (gravity/breakaway_probe.hpp)
  BreakawayProbe::State state = BreakawayProbe::State::kIdle;
  int sign = 0;   // the leg's direction, +1 or -1 (also when never started)
  int level = 0;  // the staircase's level when the run ended (0: none)
  double gravity_at_ramp_nm = 0.0;  // the joint's gravity term then
  double end_bias_nm = 0.0;  // the bias in force when the probe ended
  bool ended_by_motion_stop = false;  // the motion stop ended it
};

// x7_pd --breakaway: how the probe ended, for the summaries after the run.
struct ProbeOutcome {
  int legs = 1;  // 1 or 2 (--breakaway positive-negative|negative-positive)
  ProbeLegOutcome leg[2];  // the first leg (the run's direction), the second
  bool second_started = false;
  // The second leg's still position of the joint less the first's [rad];
  // NaN before the second took one (BreakawaySequence::excursion).
  double excursion_rad = std::numeric_limits<double>::quiet_NaN();
  // The release posture of the arm joints (the motion stop's anchor, the
  // engaging sample's positions); zeros when it was never armed.
  std::array<double, x7::gravity::kProbeJoints> q_release{};
  // The servos' temperatures [deg C, canonical order]: at the start, the
  // last feedback before the run's first cycle, and at the end, the last
  // feedback the run read (servoTemperatures, both on the main thread);
  // whether each was taken.
  bool temp_start_taken = false;
  std::array<double, model::kCanonicalDof> temp_start{};
  bool temp_end_taken = false;
  std::array<double, model::kCanonicalDof> temp_end{};
};

ProbeOutcome probeOutcome(const FloatLogObserver& observer,
                          const PdRun& run) {
  ProbeOutcome out;
  const BreakawaySequence& seq = observer.probe();
  out.legs = seq.legs();
  out.second_started = seq.secondStarted();
  out.excursion_rad = seq.excursion();
  for (int leg = 0; leg < 2; ++leg) {
    const BreakawayProbe& probe = leg == 0 ? seq.first() : seq.second();
    ProbeLegOutcome& o = out.leg[leg];
    o.result = probe.result();
    o.state = probe.state();
    o.sign = leg == 0 ? run.breakaway_sign : -run.breakaway_sign;
    o.level = probe.level();
    o.gravity_at_ramp_nm = observer.probeGravityAtRamp(leg);
    o.end_bias_nm = observer.probeEndBiasNm(leg);
    o.ended_by_motion_stop = observer.probeEndedByMotionStop(leg);
  }
  const MotionEnvelope& envelope = observer.motionEnvelope();
  if (envelope.armed()) {
    for (int j = 0; j < x7::gravity::kProbeJoints; ++j) {
      out.q_release[j] = envelope.anchor(j);
    }
  }
  return out;
}

// x7_pd --breakaway: the servos' temperatures in CraneX7's cached feedback
// (the full feedback window, with the temperatures, is read at activation
// and every 100 ms of the run; the motion-only reads in between keep its
// values). Called on the MAIN thread only, never in a cycle: before the
// run's first cycle (the start of the "# servo_temperature_c:" line) and
// after the loop has returned and the verified shutdown is done (the end:
// the last feedback the run read; the shutdown only writes). The control
// thread takes nothing for this line: no copy, no allocation and no lock
// in a cycle. False when there is no feedback of every joint.
bool servoTemperatures(const hw::CraneX7& hw,
                       std::array<double, model::kCanonicalDof>* out) {
  const std::vector<rtctrl::dxl::Feedback> fb = hw.lastFeedback();
  if (static_cast<int>(fb.size()) != model::kCanonicalDof) return false;
  for (int i = 0; i < model::kCanonicalDof; ++i) {
    (*out)[i] = fb[i].temperature;
  }
  return true;
}

// A time of the probe's for the summary line: -1 when not reached.
void appendProbeTime(rtctrl::util::AsyncWriter& log, const char* key,
                     double t) {
  if (t >= 0.0) {
    log.appendf(" %s=%.6f", key, t);
  } else {
    log.appendf(" %s=-1", key);
  }
}

// x7_pd --breakaway: the probe's summary line, after the "# pd_summary:"
// line and before the motion stop's (the log's last). Every value is the
// probe's result (BreakawayProbe::Result), but gravity_at_ramp_nm (the
// probe_gravity column of the row that began the staircase, 0 when it never
// began), sign (the run's, also when the probe never started) and
// q_release (the motion stop's release posture, zeros when never armed).
// undetected_nm and detected_nm are the levels with none and with a
// sustained displacement detected (review finding 1: no bracket of the
// friction); pending and t_pending are an inconclusive end's.
// A two-direction run (legs=2 on its "# probe:" line) writes this line for
// its first leg and a "# probe_summary2:" line right after it for its
// second, with the same keys (sign the second's, q_release zeros while it
// never started) and three more: excursion_rad (the second's still position
// of the joint less the first's, nan when it took none), gate_joint and
// gate_diff (the posture gate's finding: BreakawayProbe::Result; -1 and 0
// unless posture_changed). A second leg that never started writes
// state=idle with every other key at its default.
// Since the upper-arm twist's own limit (breakaway_probe.hpp; the "# probe:"
// line's twist keys) each line ends with three more keys, the leg's own
// (appendProbeTwistSummary): twist_limit_counts (the limit that applied to
// the upper-arm twist, kProbeTwistCounts or kProbeOtherCounts; 0 when the
// still window never completed), old_limit_t and old_limit_level (the first
// sample at which the twist was beyond the earlier limit, kProbeOtherCounts,
// while the wider one applied, and the level then; -1 and 0 when none).
void appendProbeLegSummary(rtctrl::util::AsyncWriter& log, const char* tag,
                           const ProbeLegOutcome& probe,
                           const std::array<double, x7::gravity::kProbeJoints>&
                               q_release) {
  const BreakawayProbe::Result& r = probe.result;
  log.appendf("# %s: state=%s sign=%+d", tag,
              x7::gravity::probeStateName(probe.state), probe.sign);
  appendProbeTime(log, "t_start", r.t_start);
  appendProbeTime(log, "t_ramp", r.t_ramp);
  appendProbeTime(log, "t_end", r.t_end);
  log.appendf(" steps_held=%d undetected_nm=%.6f detected_nm=%.6f",
              r.steps_held, r.undetected_nm, r.detected_nm);
  appendProbeTime(log, "t_onset", r.t_onset);
  log.appendf(" pending=%d", r.pending);
  appendProbeTime(log, "t_pending", r.t_pending);
  log.appendf(" other_joint=%d peak_after_rad=%.6f gravity_at_ramp_nm=%.6f "
              "q_still=",
              r.other_joint, r.peak_after_rad, probe.gravity_at_ramp_nm);
  for (int j = 0; j < x7::gravity::kProbeJoints; ++j) {
    log.appendf("%s%.6f", j > 0 ? "," : "", r.q_still[j]);
  }
  log.appendf(" q_release=");
  for (int j = 0; j < x7::gravity::kProbeJoints; ++j) {
    log.appendf("%s%.6f", j > 0 ? "," : "", q_release[j]);
  }
}

// A value of the "# probe_summary2:" line that may be undefined: nan.
void appendProbeValue(rtctrl::util::AsyncWriter& log, const char* key,
                      double value) {
  if (std::isfinite(value)) {
    log.appendf(" %s=%.6f", key, value);
  } else {
    log.appendf(" %s=nan", key);
  }
}

// The upper-arm twist's limit in one leg, the last keys of its summary line
// (see appendProbeLegSummary).
void appendProbeTwistSummary(rtctrl::util::AsyncWriter& log,
                             const BreakawayProbe::Result& r) {
  log.appendf(" twist_limit_counts=%d", r.twist_limit_counts);
  appendProbeTime(log, "old_limit_t", r.t_old_limit);
  log.appendf(" old_limit_level=%d", r.old_limit_level);
}

bool appendProbeSummary(rtctrl::util::AsyncWriter& log,
                        const ProbeOutcome& probe) {
  appendProbeLegSummary(log, "probe_summary", probe.leg[0], probe.q_release);
  appendProbeTwistSummary(log, probe.leg[0].result);
  log.appendf("\n");
  if (probe.legs == 2) {
    // The second leg's release posture is the run's once it started;
    // defaults (zeros) otherwise, as every other key of a leg never started.
    const std::array<double, x7::gravity::kProbeJoints> none{};
    const ProbeLegOutcome& second = probe.leg[1];
    appendProbeLegSummary(log, "probe_summary2", second,
                          probe.second_started ? probe.q_release : none);
    appendProbeValue(log, "excursion_rad", probe.excursion_rad);
    log.appendf(" gate_joint=%d", second.result.gate_joint);
    appendProbeValue(log, "gate_diff", second.result.gate_diff);
    appendProbeTwistSummary(log, second.result);
    log.appendf("\n");
  }
  return log.commitRow();
}

// x7_pd --breakaway: the servos' temperatures (the external reviewer asked
// that the available servo temperature be recorded), one line right after
// the probe's summary lines and before the motion stop's (the log's last):
// "# servo_temperature_c: start=... end=...", the eight joints in canonical
// order, whole degrees C (the register's unit), start the last feedback
// before the run's first cycle (some seconds before the release marker),
// end the last feedback the run read (servoTemperatures). A value that was
// not taken is written as
// nan (no feedback of every joint: it does not happen after an activation).
// Logs from before the upper-arm twist's own limit carry no such line.
bool appendServoTemperature(rtctrl::util::AsyncWriter& log,
                            const ProbeOutcome& probe) {
  const auto values = [&log](const char* key, bool taken,
                             const std::array<double, model::kCanonicalDof>&
                                 temp) {
    log.appendf(" %s=", key);
    for (int i = 0; i < model::kCanonicalDof; ++i) {
      if (taken && std::isfinite(temp[i])) {
        log.appendf("%s%.0f", i > 0 ? "," : "", temp[i]);
      } else {
        log.appendf("%snan", i > 0 ? "," : "");
      }
    }
  };
  log.appendf("# servo_temperature_c:");
  values("start", probe.temp_start_taken, probe.temp_start);
  values("end", probe.temp_end_taken, probe.temp_end);
  log.appendf("\n");
  return log.commitRow();
}

// x7_pd --breakaway: the console's account of one leg of the probe after
// the run (the only one of a one-direction run, whose texts these are;
// `leg` 0 there, 1 or 2 on a two-direction run: "breakaway probe 1/2").
// Statements only.
void printProbeLeg(const ProbeLegOutcome& probe, int leg, const PdRun& run,
                   const std::array<double, x7::gravity::kProbeJoints>&
                       q_release) {
  using State = BreakawayProbe::State;
  const PdJointSpec& spec = *run.spec;
  const BreakawayProbe::Result& r = probe.result;
  if (leg == 0) {
    std::printf("%s breakaway probe, %s direction: ", spec.name,
                directionName(probe.sign));
  } else {
    std::printf("%s breakaway probe %d/2, %s direction: ", spec.name, leg,
                directionName(probe.sign));
  }
  const double peak_deg = std::fabs(r.peak_after_rad) * 180.0 / M_PI;
  const char* peak_way = r.peak_after_rad < 0.0 ? "against" : "along";
  // The words of the review (finding 1): the first COMMANDED bias at which
  // a sustained displacement was DETECTED, and the levels with none
  // detected, at this dwell and this threshold; never a bracket of the
  // friction, and a ceiling is no lower bound on it.
  const double dwell_s = x7::gravity::kProbeStepS;
  const int counts = x7::gravity::kProbeOnsetCounts;
  const double sustain_ms = 1e3 * x7::gravity::kProbeOnsetSustainS;
  switch (probe.state) {
    case State::kOnset:
      std::printf("sustained displacement first detected at %.3f Nm of "
                  "commanded bias; none detected through %.3f Nm (each level "
                  "held %.1f s; detection: %d counts from the still position "
                  "for %.0f ms)\n",
                  r.detected_nm, r.undetected_nm, dwell_s, counts,
                  sustain_ms);
      std::printf("  this is the first bias at which motion was DETECTED, "
                  "not the breakaway torque: a joint sliding slowly can go "
                  "undetected for a level or more\n");
      break;
    case State::kCeiling:
      std::printf("no sustained displacement detected through %.3f Nm, the "
                  "ceiling (each level held %.1f s; detection: %d counts for "
                  "%.0f ms): not a lower bound on the friction\n",
                  r.undetected_nm, dwell_s, counts, sustain_ms);
      break;
    case State::kInconclusive:
      std::printf("INCONCLUSIVE: the staircase ended at %.3f Nm with a "
                  "displacement of the %s not yet confirmed (%s the bias, "
                  "first seen at t=%.2f s); not a \"none detected\" result: "
                  "do not choose a higher ceiling from this run\n",
                  run.breakaway_ceiling_nm, spec.name,
                  r.pending > 0 ? "along" : "against", r.t_pending);
      break;
    case State::kNotStill:
      std::printf("not started: the arm was not still for %.0f s within "
                  "%.0f s of %s; no bias was applied (no "
                  "result)\n",
                  x7::gravity::kProbeStillWindowS,
                  x7::gravity::kProbeStillDeadlineS,
                  leg == 2 ? "the end of the first direction"
                           : "the release marker");
      break;
    case State::kPostureChanged: {
      char finding[160];
      (void)formatGateFinding(finding, sizeof finding, spec, r);
      std::printf("not started: the posture changed between the two "
                  "directions (%s); no bias was applied (no result)\n",
                  finding);
      break;
    }
    case State::kReverse:
      std::printf("ended at t=%.2f s: the %s moved against the bias at %.3f "
                  "Nm (no result)\n",
                  r.t_end, spec.name, probe.end_bias_nm);
      break;
    case State::kOtherMoved:
      std::printf("ended at t=%.2f s: joint %d moved at %.3f Nm of bias (no "
                  "result)\n",
                  r.t_end, r.other_joint, probe.end_bias_nm);
      break;
    case State::kAborted:
      if (probe.ended_by_motion_stop) {
        std::printf("ended at t=%.2f s by the motion stop, at %.3f Nm of "
                    "bias (no result)\n",
                    r.t_end, probe.end_bias_nm);
      } else {
        std::printf("ended at t=%.2f s: the bias could not be applied "
                    "(limiter or refused) at %.3f Nm (no result)\n",
                    r.t_end, probe.end_bias_nm);
      }
      break;
    case State::kSettling:
      std::printf("the probe was still running when the run ended (the arm "
                  "not yet still for %.0f s; no bias applied) (no result)\n",
                  x7::gravity::kProbeStillWindowS);
      break;
    case State::kRamping:
      std::printf("the probe was still running when the run ended (the "
                  "staircase at %.3f Nm since t=%.2f s): the bias was "
                  "removed by the shutdown (no result)\n",
                  probe.level * x7::gravity::kProbeStepNm, r.t_ramp);
      break;
    case State::kIdle:
      std::printf("never started (no release marker): no bias was "
                  "applied\n");
      break;
  }
  // Every staircase that began: the gravity term then, the travel after
  // the end (an ended probe's), how far the joint had settled from its
  // release posture before the staircase began, and the upper-arm twist's
  // limit in it.
  if (r.t_ramp >= 0.0) {
    std::printf("  gravity term %.3f Nm when the staircase began at t=%.2f "
                "s",
                probe.gravity_at_ramp_nm, r.t_ramp);
    if (probe.state != State::kRamping) {
      std::printf("; the %s then moved at most %.2f degrees %s the bias",
                  spec.name, peak_deg, peak_way);
    }
    std::printf("\n");
    std::printf("  the %s settled %.2f degrees from its release posture "
                "before the staircase\n",
                spec.name,
                (r.q_still[spec.joint] - q_release[spec.joint]) * 180.0 /
                    M_PI);
    // The limit the upper-arm twist had in this staircase
    // (breakaway_probe.hpp: the wider one only from a still position near
    // zero), and where the earlier limit would have ended the staircase.
    const int twist = x7::gravity::kProbeTwistJoint;
    const double range_deg = x7::gravity::kProbeTwistRangeRad * 180.0 / M_PI;
    std::printf("  %s (joint %d): limit %d counts in this staircase (its "
                "still position is %s %.0f degrees of zero)\n",
                armJointName(twist), twist, r.twist_limit_counts,
                r.twist_limit_counts > x7::gravity::kProbeOtherCounts
                    ? "within"
                    : "outside",
                range_deg);
    if (r.t_old_limit >= 0.0) {
      // The sample that passed the earlier limit can be the one that ended
      // the staircase: by the twist itself (a jump beyond both limits at
      // once), or for another reason (another joint, the elbow).
      const bool same_sample = r.t_end == r.t_old_limit;
      const bool by_twist =
          same_sample &&
          r.state == x7::gravity::BreakawayProbe::State::kOtherMoved &&
          r.other_joint == twist;
      std::printf("  the %s passed the earlier limit of %d counts at t=%.2f "
                  "s (level %d, %.3f Nm of bias); ",
                  armJointName(twist), x7::gravity::kProbeOtherCounts,
                  r.t_old_limit, r.old_limit_level,
                  std::min(r.old_limit_level * x7::gravity::kProbeStepNm,
                           run.breakaway_ceiling_nm));
      if (by_twist) {
        std::printf("the same sample was beyond the limit of %d and ended "
                    "the staircase\n",
                    r.twist_limit_counts);
      } else if (same_sample) {
        std::printf("the staircase ended on the same sample for the reason "
                    "above\n");
      } else {
        std::printf("the staircase went on under the limit of %d\n",
                    r.twist_limit_counts);
      }
    }
  }
}

// x7_pd --breakaway: the console's account of the probe after the run (in
// place of the PD's, which would name a level): one part per leg (a
// one-direction run's as ever), and on a two-direction run one line on the
// second leg's start. Statements only.
void printProbeSummary(const ProbeOutcome& probe, const PdOutcome& pd,
                       const PdRun& run) {
  using State = BreakawayProbe::State;
  const PdJointSpec& spec = *run.spec;
  if (probe.legs != 2) {
    printProbeLeg(probe.leg[0], 0, run, probe.q_release);
  } else {
    printProbeLeg(probe.leg[0], 1, run, probe.q_release);
    if (probe.second_started) {
      printProbeLeg(probe.leg[1], 2, run, probe.q_release);
      const ProbeLegOutcome& second = probe.leg[1];
      std::printf("  second direction started at t=%.2f s (the first "
                  "direction's end); ",
                  second.result.t_start);
      if (std::isfinite(probe.excursion_rad)) {
        std::printf("its still position of the %s %+.2f degrees from the "
                    "first direction's\n",
                    spec.name, probe.excursion_rad * 180.0 / M_PI);
      } else {
        std::printf("it took no still position (no excursion)\n");
      }
    } else if (probe.leg[0].state == State::kIdle) {
      std::printf("  second direction not run: the first never started\n");
    } else if (probe.leg[0].state == State::kSettling ||
               probe.leg[0].state == State::kRamping) {
      std::printf("  second direction not run: the first was still running "
                  "when the run ended\n");
    } else {
      std::printf("  second direction not run: the first ended without a "
                  "completed observation\n");
    }
  }
  // A capped ceiling, said once more after the run.
  if (run.breakaway_ceiling_capped) {
    std::printf("  the ceiling you asked for (%.3f Nm) was capped at the "
                "maximum: this run's ceiling was %.3f Nm\n",
                run.breakaway_ceiling_requested_nm, run.breakaway_ceiling_nm);
  }
  if (pd.engaged) {
    std::printf("  probe started at t=%.4f s (the sample after the release "
                "marker)\n",
                pd.engage_t);
  } else {
    std::printf("  probe never started (no release marker): the %s floated "
                "throughout\n",
                spec.name);
  }
  std::printf("  limiter on joint %d: command clamped on %llu rows, "
              "soft-limit gate on %llu rows\n",
              spec.joint,
              static_cast<unsigned long long>(pd.limiter_clamped_rows),
              static_cast<unsigned long long>(pd.limiter_gated_rows));
}

// x7_pd: the closing block of a run the motion stop ended, after the
// verified shutdown has confirmed the arm limp (a shutdown fault is
// reported before this and ends the program there). An unsuccessful run.
void printMotionStopEnd(const ReleaseMarker& marker,
                        const std::string& log_path, bool log_ok,
                        bool probe = false) {
  const MotionEnvelope::Limits limits;  // the observer's envelope's
  const MotionEnvelope::Stop& stop = marker.motion_stop;
  std::printf("MOTION STOP ended this run at t=%.2f s, %.2f s after the "
              "release marker: ",
              stop.t, stop.t - marker.t_released);
  if (stop.kind == MotionEnvelope::Kind::kSpeed) {
    // the limit as the stop's own line states it (x7_pd --track: the run's
    // speed stop)
    char speed[32];
    formatStopSpeed(speed, sizeof speed, stop.limit);
    std::printf("joint %d moved at %.2f rad/s over at least %.0f ms (limit "
                "%s rad/s).\n",
                stop.joint, std::fabs(stop.value),
                1e3 * limits.speed_window_s, speed);
  } else if (!std::isfinite(stop.limit)) {
    // x7_pd --track: no displacement limit; a reading that is not a number
    std::printf("joint %d read a position that is not a number (this run "
                "has no displacement limit).\n",
                stop.joint);
  } else {
    std::printf("joint %d moved %.1f degrees from where it was at the "
                "release posture (limit %.0f degrees).\n",
                stop.joint, std::fabs(stop.value) * 180.0 / M_PI,
                stop.limit * 180.0 / M_PI);
  }
  if (marker.operator_end) {
    std::printf("  Your second ENTER came in the same cycle; the motion stop "
                "is recorded as the run's end.\n");
  }
  // x7_pd --breakaway runs no PD: its bias is what went off.
  std::printf("  The %s and the gravity support are off: torque is off on "
              "every servo and the arm is limp.\n",
              probe ? "bias" : "PD");
  // A failed log write is reported after this block (LOG INCOMPLETE).
  if (log_ok) {
    std::printf("  The log %s is kept; its last row is the sample that "
                "tripped the stop, and its last line the "
                "motion_stop_summary.\n",
                log_path.c_str());
  }
  std::printf("An unsuccessful run (NOT a completed demonstration).\n");
}

// --loop reply (docs/hardware/near-1khz.md): every number of the
// reply-paced loop, in one place.
struct ReplyLoop {
  hw::CraneX7::Options session;     // the CraneX7's read path
  arm::ReplyPacedArm::Options arm;  // its stop rules and floor
  arm::SamplePolicy policy;         // the runner's limits
  // The log writer's queue (util::AsyncWriter::Options::capacity_bytes).
  std::size_t log_capacity_bytes = 0;
};

ReplyLoop replyLoop() {
  ReplyLoop loop;
  hw::CraneX7::Options& s = loop.session;
  // The adapter's 1 ms receive tick paces the loop; the full-feedback
  // schedule counts this cycle.
  s.control_cycle_s = 0.001;
  // Current, velocity and position by one Fast Sync Read every cycle; the
  // full window (adding voltage and temperature) every 100 ms.
  s.feedback_read.motion_only = true;
  s.feedback_read.aux_interval_s = 0.1;
  s.feedback_read.instruction = rtctrl::dxl::GroupedRead::kFastSync;
  // The bounded read. A reply normally arrives within 1 ms of its request
  // and within 2 ms after a missed adapter tick; one later than 3 ms
  // counts as a failed read. After a failure the bus stays quiet for the
  // 2 ms guard: one adapter tick plus a full reply at 4 Mbps. A lost or
  // corrupted reply is therefore retried 5 ms after its request and
  // answered about 6 ms after the last good feedback, which leaves 4 ms
  // to the 10 ms stop; a second failure in a row passes it. With 5 ms for
  // host scheduling and 2 ms for the transport, the longest silence on
  // the bus (12 ms) stays below the 100 ms Bus Watchdog less one 20 ms
  // unit, which activation verifies. The bus profile is the default one
  // (Return Delay Time 0, replies on, adapter latency timer 1 ms where
  // exposed).
  s.bounded_read.enabled = true;
  s.bounded_read.budget = std::chrono::milliseconds(3);
  s.bounded_read.guard = std::chrono::milliseconds(2);
  s.bounded_read.scheduling_allowance = std::chrono::milliseconds(5);
  s.bounded_read.transport_allowance = std::chrono::milliseconds(2);
  // The owner-approved limits of the 1 kHz regime, as the library defines
  // them: three failed reads in a row or 10 ms without fresh feedback stop
  // the arm (and a command from feedback that old is refused); an interval
  // above 10 ms stops the run; one above 5 ms is counted.
  loop.arm = arm::ReplyPacedArm::Options{};
  loop.policy = arm::replyPaced1kHzPolicy();
  // The log queue. A row is about 0.5 kB (0.47 kB measured on the
  // emulator; about 0.6 kB with every field at its widest), so the default
  // 4 MiB queue would absorb only about 8 s of a stalled writer at
  // 1000 rows/s, where the 100 Hz log has about 30 s. A dropped row voids
  // the attempt, so the queue holds the whole longest session instead:
  // 48 MiB is 60 s at 1000 rows/s of rows up to 0.8 kB. The writer
  // reserves it twice (queue and batch); pages are touched only as far as
  // the queue ever fills (a few kB per 20 ms flush while the writer keeps
  // up).
  loop.log_capacity_bytes = std::size_t{48} << 20;
  return loop;
}

// The run's end as one word, for the log footer.
const char* runEndToken(arm::RunEnd end) {
  switch (end) {
    case arm::RunEnd::kCompleted: return "completed";
    case arm::RunEnd::kInvalidDuration: return "invalid_duration";
    case arm::RunEnd::kReadFailed: return "read_failed";
    case arm::RunEnd::kBackwardClock: return "backward_clock";
    case arm::RunEnd::kSequenceGap: return "sequence_gap";
    case arm::RunEnd::kSampleInterval: return "sample_interval";
    case arm::RunEnd::kCommandRejected: return "command_rejected";
    case arm::RunEnd::kObserverVeto: return "observer_veto";
    case arm::RunEnd::kStepFailed: return "step_failed";
    case arm::RunEnd::kCycleCap: return "cycle_cap";
  }
  return "unknown";
}

// Why the reply-paced arm stopped as one word, for the log footer
// (arm::describe for the console).
const char* stopToken(arm::ReplyPacedArm::Stop stop) {
  using Stop = arm::ReplyPacedArm::Stop;
  switch (stop) {
    case Stop::kNone: return "none";
    case Stop::kNotActive: return "not_active";
    case Stop::kQuiesced: return "quiesced";
    case Stop::kEscalated: return "escalated";
    case Stop::kDeadman: return "deadman";
    case Stop::kReadFailures: return "consecutive_read_failures";
    case Stop::kFeedbackGap: return "feedback_gap";
    case Stop::kLateFeedback: return "late_feedback";
    case Stop::kNoFeedback: return "no_feedback";
    case Stop::kNotCurrentMode: return "not_current_mode";
    case Stop::kStaleCommand: return "stale_command";
    case Stop::kWriteFailed: return "write_failed";
  }
  return "unknown";
}

// The header's reply-mode lines: the marker the checker keys on, then the
// loop's parameters as key=value (rt_* "none" when not given).
void appendReplyLoopHeader(rtctrl::util::AsyncWriter& log,
                           const ReplyLoop& loop,
                           const rtctrl::util::RealtimePolicy& realtime,
                           int baudrate) {
  const auto& s = loop.session;
  const auto seconds = [](std::chrono::nanoseconds d) {
    return std::chrono::duration<double>(d).count();
  };
  log.appendf("# loop: reply\n");
  log.appendf(
      "# reply_loop: nominal_period_s=%.9g min_period_s=%.9g "
      "max_read_failures=%d max_feedback_gap_s=%.9g max_seq_gap=%llu "
      "max_sample_interval_s=%.9g long_sample_interval_s=%.9g "
      "control_cycle_s=%.9g feedback=%s aux_interval_s=%.9g "
      "read_instruction=%s read_budget_s=%.9g read_guard_s=%.9g "
      "scheduling_allowance_s=%.9g transport_allowance_s=%.9g "
      "baudrate=%d log_capacity_bytes=%zu",
      loop.arm.nominal_period_s, loop.arm.min_period_s,
      loop.arm.max_read_failures, loop.arm.max_feedback_gap_s,
      static_cast<unsigned long long>(loop.policy.max_seq_gap),
      loop.policy.max_sample_interval, loop.policy.long_sample_interval,
      s.control_cycle_s, s.feedback_read.motion_only ? "motion" : "full",
      s.feedback_read.aux_interval_s,
      s.feedback_read.instruction == rtctrl::dxl::GroupedRead::kFastSync
          ? "fast_sync"
          : "sync",
      seconds(s.bounded_read.budget), seconds(s.bounded_read.guard),
      seconds(s.bounded_read.scheduling_allowance),
      seconds(s.bounded_read.transport_allowance), baudrate,
      loop.log_capacity_bytes);
  if (realtime.priority > 0) {
    log.appendf(" rt_priority=%d", realtime.priority);
  } else {
    log.appendf(" rt_priority=none");
  }
  if (realtime.cpu >= 0) {
    log.appendf(" rt_cpu=%d\n", realtime.cpu);
  } else {
    log.appendf(" rt_cpu=none\n");
  }
}

// The footer of a reply-paced log, appended after the shutdown: the loop's
// counters (ReplyPacedArm::Stats) and why the arm stopped, then how the
// run ended and how many console lines were dropped. Plain
// "# reply_paced: key=value ..." lines; every key appears once.
bool appendReplyFooter(rtctrl::util::AsyncWriter& log,
                       const arm::ReplyPacedArm::Stats& s,
                       arm::ReplyPacedArm::Stop stop,
                       const arm::RunReport& report,
                       const ReleaseMarker& marker,
                       const FloatLogObserver& observer) {
  const auto u = [](std::uint64_t v) {
    return static_cast<unsigned long long>(v);
  };
  log.appendf(
      "# reply_paced: cycles=%llu full_reads=%llu read_failures=%llu "
      "max_consecutive_read_failures=%llu write_failures=%llu "
      "stale_feedback_refusals=%llu floor_waits=%llu "
      "first_feedback_time_s=%.6f last_feedback_time_s=%.6f "
      "max_feedback_interval_s=%.9f intervals_over_1_5_periods=%llu "
      "intervals_over_5_periods=%llu reply_to_write_count=%llu "
      "mean_reply_to_write_s=%.9f max_reply_to_write_s=%.9f "
      "max_write_to_read_s=%.9f stop=%s late_feedback_refusals=%llu "
      "first_feedback_delay_s=%.9f\n",
      u(s.cycles), u(s.full_reads), u(s.read_failures),
      u(s.max_consecutive_read_failures), u(s.write_failures),
      u(s.stale_feedback_refusals), u(s.floor_waits),
      s.first_feedback_time_s, s.last_feedback_time_s,
      s.max_feedback_interval_s, u(s.intervals_over_1_5_periods),
      u(s.intervals_over_5_periods), u(s.reply_to_write_count),
      s.meanReplyToWriteS(), s.max_reply_to_write_s, s.max_write_to_read_s,
      stopToken(stop), u(s.late_feedback_refusals),
      s.first_feedback_delay_s);
  log.appendf(
      "# reply_paced: end=%s end_cycle=%ld long_intervals=%llu "
      "max_interval_s=%.9f duplicates=%llu rows=%llu released=%d "
      "window_complete=%d marker_timeout=%d operator_end=%d "
      "ignored_presses=%llu console_lines_dropped=%llu\n",
      runEndToken(report.end), report.cycle, u(report.long_intervals),
      report.max_interval, u(report.duplicates), u(observer.rows_logged),
      marker.released ? 1 : 0, marker.window_complete ? 1 : 0,
      marker.marker_timeout ? 1 : 0, marker.operator_end ? 1 : 0,
      u(marker.ignored_presses), u(observer.console_lines_dropped));
  return log.commitRow();
}

// The parser's reason for the last malformed reply, for the console.
const char* readFaultToken(rtctrl::dxl::StatusReplyParser::Fault f) {
  using Fault = rtctrl::dxl::StatusReplyParser::Fault;
  switch (f) {
    case Fault::kNone: return "none";
    case Fault::kHeader: return "header";
    case Fault::kReserved: return "reserved byte";
    case Fault::kId: return "id";
    case Fault::kLength: return "length";
    case Fault::kInstruction: return "instruction";
    case Fault::kStuffing: return "stuffing";
    case Fault::kParamCount: return "parameter count";
    case Fault::kCrc: return "crc";
    case Fault::kExtraBytes: return "extra bytes";
  }
  return "unknown";
}

// The end-of-run loop summary on the console (reply mode). `bounded`: the
// port's own counters of the bounded read (null without a port), which
// say what kind a failed read was: no complete reply within the budget, a
// reply that could not be valid, or a servo's error byte. Console only;
// the log's footer is unchanged.
void printReplySummary(const arm::ReplyPacedArm::Stats& s,
                       arm::ReplyPacedArm::Stop stop,
                       const arm::RunReport& report,
                       const arm::SamplePolicy& policy,
                       const rtctrl::dxl::BoundedReadStats* bounded) {
  const auto u = [](std::uint64_t v) {
    return static_cast<unsigned long long>(v);
  };
  const double span = s.last_feedback_time_s - s.first_feedback_time_s;
  const double rate =
      s.cycles > 1 && span > 0.0 ? static_cast<double>(s.cycles - 1) / span
                                 : 0.0;
  std::printf("reply-paced loop: %llu cycles, mean %.2f Hz over %.3f s of "
              "feedback stamps\n",
              u(s.cycles), rate, span);
  std::printf("  feedback intervals: %llu over 1.5 ms, %llu over 5 ms, "
              "largest %.3f ms; runner: %llu over %.0f ms, largest "
              "accepted %.3f ms\n",
              u(s.intervals_over_1_5_periods), u(s.intervals_over_5_periods),
              1e3 * s.max_feedback_interval_s, u(report.long_intervals),
              1e3 * policy.long_sample_interval, 1e3 * report.max_interval);
  std::printf("  read failures %llu (longest run %llu), write failures "
              "%llu, stale-feedback refusals %llu, floor waits %llu\n",
              u(s.read_failures), u(s.max_consecutive_read_failures),
              u(s.write_failures), u(s.stale_feedback_refusals),
              u(s.floor_waits));
  if (bounded != nullptr) {
    std::printf("  bounded read: %llu reads, %llu timeouts, %llu malformed "
                "(last fault: %s), %llu servo errors, %llu recoveries, "
                "%llu guard waits\n",
                u(bounded->reads), u(bounded->timeouts),
                u(bounded->malformed), readFaultToken(bounded->last_fault),
                u(bounded->servo_errors), u(bounded->recoveries),
                u(bounded->guard_waits));
  }
  std::printf("  reply to write: mean %.3f ms, max %.3f ms; write to next "
              "read: max %.3f ms\n",
              1e3 * s.meanReplyToWriteS(), 1e3 * s.max_reply_to_write_s,
              1e3 * s.max_write_to_read_s);
  if (stop != arm::ReplyPacedArm::Stop::kNone) {
    std::printf("  the arm stopped the loop: %s\n", arm::describe(stop));
  }
}

// The operator's instructions, printed before the switch to current mode
// (both loops). The release is the operator's own decision, and so is the
// end of a normal run; nothing printed tells them to let go (see the top
// of this file).
// pd (x7_pd only) adds what the joint PD does and the motion stop; null
// prints the float's instructions exactly.
void printInstructions(bool reply, bool feel, bool demonstration,
                       double duration_s, double evaluation_window_s,
                       const PdRun* pd = nullptr) {
  const char* loop = reply ? " on the reply-paced loop" : "";
  if (pd != nullptr && pd->breakaway() && pd->breakaway_legs == 2) {
    std::printf("%s BREAKAWAY PROBE%s, %s then %s direction (outer deadline "
                "%.0f s).\n",
                pd->spec->name, loop, directionName(pd->breakaway_sign),
                directionName(-pd->breakaway_sign), duration_s);
  } else if (pd != nullptr && pd->breakaway()) {
    std::printf("%s BREAKAWAY PROBE%s, %s direction (outer deadline %.0f "
                "s).\n",
                pd->spec->name, loop, directionName(pd->breakaway_sign),
                duration_s);
  } else if (pd != nullptr && pd->track) {
    std::printf("%s PD DEMONSTRATION%s, %s, following a recorded motion "
                "(outer deadline %.0f s).\n",
                pd->spec->name, loop, pdSettingName(*pd).c_str(), duration_s);
  } else if (pd != nullptr) {
    std::printf("%s PD DEMONSTRATION%s, %s (outer deadline %.0f s).\n",
                pd->spec->name, loop, pdSettingName(*pd).c_str(), duration_s);
  } else if (feel) {
    std::printf("FEEL-CHECK session%s (outer deadline %.0f s).\n", loop,
                duration_s);
  } else {
    std::printf("floating%s%s (outer deadline %.0f s).\n",
                demonstration ? " DEMONSTRATION" : "", loop, duration_s);
  }
  std::printf("KEEP SUPPORTING THE ARM. This program never tells you when "
              "to let go.\n"
              "After READY appears the float is active. When the arm is "
              "steady, press ENTER as you release it yourself: ENTER only "
              "marks the time, and it is accepted only while the run is "
              "live (keys pressed before READY are discarded).\n");
  if (pd != nullptr && pd->breakaway()) {
    // The breakaway probe (gravity/breakaway_probe.hpp), from its
    // constants, and the motion stop with the joint's own, tighter limit.
    const PdJointSpec& spec = *pd->spec;
    std::printf("From your first ENTER on, %s keeps floating like every "
                "other joint; once the whole arm has been still for %.0f s, "
                "a bias torque is added to the %s in the %s direction of "
                "joint %d, in steps of %.3f Nm every %.1f s up to %.3f Nm, "
                "and removed when a sustained displacement of the %s is "
                "detected (%d encoder counts for %.0f ms).\n",
                pdJointTitle(spec).c_str(), x7::gravity::kProbeStillWindowS,
                spec.name, directionName(pd->breakaway_sign), spec.joint,
                x7::gravity::kProbeStepNm, x7::gravity::kProbeStepS,
                pd->breakaway_ceiling_nm, spec.name,
                x7::gravity::kProbeOnsetCounts,
                1e3 * x7::gravity::kProbeOnsetSustainS);
    if (pd->breakaway_legs == 2) {
      // The second staircase (gravity/breakaway_sequence.hpp) and its
      // posture gate, from their constants.
      std::string joints;
      for (int j = x7::gravity::kProbeMatchJointFirst;
           j <= x7::gravity::kProbeMatchJointLast; ++j) {
        if (j > x7::gravity::kProbeMatchJointFirst) {
          joints += j == x7::gravity::kProbeMatchJointLast ? " and " : ", ";
        }
        joints += armJointName(j);
      }
      std::printf("Then, once the whole arm has been still for %.0f s again "
                  "and its posture is unchanged (%s within %.0f degrees, the "
                  "%s's gravity term within %g Nm), the same staircase in "
                  "the %s direction.\n",
                  x7::gravity::kProbeStillWindowS, joints.c_str(),
                  x7::gravity::kProbeMatchPostureRad * 180.0 / M_PI,
                  spec.name, x7::gravity::kProbeMatchGravityNm,
                  directionName(-pd->breakaway_sign));
    }
    if (pd->breakaway_ceiling_capped) {
      std::printf("NOTE: the ceiling you asked for (%.3f Nm) was capped at "
                  "the maximum, %.3f Nm.\n",
                  pd->breakaway_ceiling_requested_nm,
                  pd->breakaway_ceiling_nm);
    }
    std::printf("The run ends by itself, arm limp, if the %s moves more "
                "than %.0f degrees or any other arm joint more than %.0f "
                "degrees from where it is at your first ENTER, or any arm "
                "joint faster than %g rad/s.\n",
                spec.name, x7::gravity::kProbeExcursionRad * 180.0 / M_PI,
                x7::gravity::kStopDisplacementRad * 180.0 / M_PI,
                x7::gravity::kStopSpeedRadS);
  } else if (pd != nullptr) {
    const PdJointSpec& spec = *pd->spec;
    const std::string options = pdOptionWords(*pd);
    if (pd->own_gains) {
      // x7_pd --gains: the run's own figures, printed as given (%g), and
      // candidate A's they replace.
      std::printf("From your first ENTER on, %s is held where it is at that "
                  "moment by a PD controller with its OWN gains, not "
                  "candidate A's (Kp %g Nm/rad, Kd %g Nm s/rad, its torque "
                  "capped at %g Nm%s); until then, and on every other joint "
                  "throughout, the arm floats.\n"
                  "These gains were set for this run with --gains: %s.\n",
                  pdJointTitle(spec).c_str(), pd->kp, pd->kd, pd->capNm(),
                  options.empty() ? "" : (", " + options).c_str(),
                  pdOwnGainsWords(*pd).c_str());
    } else {
      std::printf("From your first ENTER on, %s is held where it is at that "
                  "moment by a PD controller (%s: Kp %.2f Nm/rad, Kd %.2f Nm "
                  "s/rad, its torque capped at %.2f Nm%s); until then, and on "
                  "every other joint throughout, the arm floats.\n",
                  pdJointTitle(spec).c_str(), pdSettingName(*pd).c_str(),
                  pd->kp, pd->kd, pd->capNm(),
                  options.empty() ? "" : (", " + options).c_str());
    }
    // Candidate A against the ladder where its cap is larger than the
    // ladder's (the elbow: "Unlike the gain levels, candidate A's"), or
    // alone ("Candidate A's": a joint with no ladder, or the wrist, whose
    // candidate A has its ladder's cap); with --gains, the run's own.
    const char* a_feedback =
        pd->own_gains ? "With these gains the"
        : spec.level_count > 0 &&
                spec.figures->candidate_a_cap_nm > spec.torque_cap_nm
            ? "Unlike the gain levels, candidate A's"
            : "Candidate A's";
    if (pd->own_gains && pd->track) {
      // x7_pd --gains --track: as candidate A's below, with nothing claimed
      // about the return's speed.
      std::printf("%s feedback can reach %.2f Nm and may return the %s "
                  "quickly once it moves (%s).\n",
                  a_feedback, pd->capNm(), spec.moving_part,
                  pdSpeedNote(*pd).c_str());
    } else if (pd->own_gains) {
      std::printf("%s feedback can reach %.2f Nm and may return the %s "
                  "quickly once it moves (%s).\n"
                  "A fast return can trip the motion stop (%g rad/s "
                  "averaged over %.0f ms, %.0f degrees), which ends the run "
                  "with the whole arm limp.\n",
                  a_feedback, pd->capNm(), spec.moving_part,
                  pdSpeedNote(*pd).c_str(), x7::gravity::kStopSpeedRadS,
                  1e3 * x7::gravity::kStopSpeedWindowS,
                  x7::gravity::kStopDisplacementRad * 180.0 / M_PI);
    } else if (pd->candidate_a && pd->track) {
      // x7_pd --track: the larger cap and the fast return, as below; the
      // track's motion stop (speed alone, the run's own limit) is stated
      // with the track's block, so nothing here promises what that stop
      // does not do.
      std::printf("%s feedback can reach %.2f Nm and returns the %s quickly "
                  "once it moves (%s).\n",
                  a_feedback, pd->capNm(), spec.moving_part,
                  candidateASpeedNote(spec).c_str());
    } else if (pd->candidate_a) {
      // What differs from the ladder (crane_x7_tuning.hpp, arm_pd): the
      // larger cap, the fast return seen in simulation, and the motion stop
      // (gravity/motion_envelope.hpp) that such a return can reach.
      std::printf("%s feedback can reach %.2f Nm and returns the %s quickly "
                  "once it moves (%s).\n"
                  "A return that fast can trip the motion stop (%g rad/s "
                  "averaged over %.0f ms, %.0f degrees), which ends the run "
                  "with the whole arm limp.\n",
                  a_feedback, pd->capNm(), spec.moving_part,
                  candidateASpeedNote(spec).c_str(),
                  x7::gravity::kStopSpeedRadS,
                  1e3 * x7::gravity::kStopSpeedWindowS,
                  x7::gravity::kStopDisplacementRad * 180.0 / M_PI);
    }
    if (pd->track) {
      // x7_pd --track, in place of the step's block, from the motion's
      // column (track_support.hpp), the track's shared elbow_pd::kTrack* and
      // the joint's arm_pd figures: the wait, the home
      // move and its rest, the motion and the last posture held; what the
      // other joints do, hands off, the two ends that keep the arm powered,
      // the feedforward's bounds and the refusals at the first ENTER.
      const x7::gravity::TrackColumn& c = pd->track_info.column;
      const auto deg = [](double rad) { return rad * 180.0 / M_PI; };
      std::printf("%g s after your first ENTER the %s moves by itself, "
                  "slowly (at most %g rad/s), from where it is to the first "
                  "posture of the recorded motion (joint %d at %.1f "
                  "degrees), and rests there for %g s.\n"
                  "Then it follows the recorded motion for %.1f s (joint %d "
                  "between %.1f and %.1f degrees, at up to %.2f rad/s) and "
                  "holds the motion's last posture until the run ends.\n"
                  "The other six joints only float.\n"
                  "Keep your hands off the arm from the first ENTER on.\n",
                  elbow_pd::kTrackStartDelayS, spec.name,
                  elbow_pd::kTrackHomePeakSpeed, spec.joint,
                  deg(c.first_rad), elbow_pd::kTrackHomeRestS, c.duration_s,
                  spec.joint, deg(c.min_rad), deg(c.max_rad),
                  c.peak_speed_rad_s);
      std::printf("NOT ARRIVED: if in the last %g s of that rest the %s is "
                  "more than %.0f degrees from the first posture, or moves "
                  "faster than %g rad/s, the motion does not start; the %s "
                  "stays powered and holds where it is.\n"
                  "TRACK LOST: if on the way to the first posture or during "
                  "the motion the %s stays more than %.0f degrees off its "
                  "moving reference for %g s, the track ends there; the %s "
                  "stays powered and holds where it is.\n",
                  elbow_pd::kTrackArrivalDwellS, spec.name,
                  deg(elbow_pd::kTrackArrivalTolRad),
                  elbow_pd::kTrackArrivalSpeed, spec.name, spec.name,
                  deg(elbow_pd::kTrackLossErrorRad), elbow_pd::kTrackLossTimeS,
                  spec.name);
      std::printf("The motion's feedforward adds up to %.2f Nm outside the "
                  "feedback's cap, and the two together are bounded at %.2f "
                  "Nm.\n"
                  "With the %s outside its limits at your first ENTER, or a "
                  "move to the first posture too long for the window, the "
                  "track is refused and the %s just holds.\n",
                  spec.figures->track_ff_limit_nm, pd->trackEffortLimitNm(),
                  spec.name, spec.name);
    }
    if (pd->step()) {
      // Candidate A's reference step (--step), from its constants. The
      // direction is the joint's sign, as --breakaway names it on the elbow,
      // with what the operator sees the joint do (PdJointSpec::step_*_does)
      // and what moves (PdJointSpec::moving_*).
      const double degrees = spec.candidate_a_step_rad * 180.0 / M_PI;
      std::printf("%.0f s after your first ENTER the program moves the %s's "
                  "reference by %.0f degrees in the %s direction of joint "
                  "%d (%s), all at once.\n"
                  "The %s then %s about %.0f degrees that way by itself, "
                  "fast (%s), or does not move at all if the joint's "
                  "friction holds it: the PD then keeps pushing with %.1f Nm "
                  "until the run ends, and the %s may %s when it is "
                  "touched.\n"
                  "Keep your hands off the arm from your first ENTER until "
                  "the run is over.\n"
                  "With less than %.0f degrees of room to the joint's limit "
                  "on that side at your first ENTER, the step is refused "
                  "and the %s just holds.\n",
                  spec.candidate_a_step_delay_s, spec.name, degrees,
                  directionName(pd->step_sign), spec.joint,
                  pd->step_sign > 0 ? spec.step_positive_does
                                    : spec.step_negative_does,
                  spec.moving_part, spec.moving_verb, degrees,
                  pdSpeedNote(*pd).c_str(),
                  // what the PD asks for on a step that does not start:
                  // the gain times the step, or the cap when that is less
                  std::min(pd->capNm(), pd->kp * spec.candidate_a_step_rad),
                  spec.moving_part, spec.moving_verb_base,
                  (spec.candidate_a_step_rad +
                   spec.candidate_a_step_clearance_rad) *
                      180.0 / M_PI,
                  spec.name);
      if (pd->lift_only) {
        // --lift-only (the tilt only): the step must lift the arm against
        // gravity (stepIsLift, decided at the first ENTER and again by
        // JointPd in the update that would take the step).
        std::printf("With --lift-only the step is also refused unless at "
                    "your first ENTER the %s leans %s (a %s reading) and its "
                    "gravity term is %s: the step must lift the arm against "
                    "gravity; otherwise the %s just holds.\n",
                    spec.name, pd->step_sign > 0 ? "forward" : "back",
                    directionName(-pd->step_sign),
                    directionName(pd->step_sign), spec.name);
        std::printf("The same is checked again when the step's time comes, "
                    "and a step that would no longer lift the arm is not "
                    "taken: the %s keeps holding.\n",
                    spec.name);
      }
      // The step's rest check (JointPd::startStep; reviewer, 2026-12-03).
      std::printf("The step is taken only if the %s has stayed within %d "
                  "count%s of where it was at your first ENTER for the last "
                  "%g s before it; otherwise there is no step and the %s "
                  "just holds.\n",
                  spec.name, spec.candidate_a_step_rest_counts,
                  spec.candidate_a_step_rest_counts == 1 ? "" : "s",
                  spec.candidate_a_step_rest_s, spec.name);
    }
    if (pd->move) {
      std::printf("%.0f s after your first ENTER %s about %.0f degrees "
                  "(%.1f rad) out and back, slowly (at most %.1f rad/s), "
                  "once. The direction is chosen at that ENTER from the "
                  "room to the joint's limits, and announced then; with too "
                  "little room either way the motion is refused and the %s "
                  "just holds.\n",
                  kMoveDelayS, spec.motion_intro,
                  spec.move_amplitude * 180.0 / M_PI, spec.move_amplitude,
                  spec.move_peak_speed, spec.name);
    }
    // The motion stop (gravity/motion_envelope.hpp), from its constants; a
    // track run's (attachTrack) on speed alone, at the run's speed stop.
    if (pd->track) {
      char speed[32];
      formatStopSpeed(speed, sizeof speed, pd->track_info.speed_stop_rad_s);
      std::printf("The run ends by itself, arm limp, if any arm joint moves "
                  "faster than %s rad/s averaged over %.0f ms; nothing in "
                  "this run stops it on how far a joint moves from where it "
                  "is at your first ENTER.\n",
                  speed, 1e3 * x7::gravity::kStopSpeedWindowS);
    } else {
      std::printf("The run ends by itself, arm limp, if any arm joint moves "
                  "more than %.0f degrees from where it is at your first "
                  "ENTER or faster than %g rad/s.\n",
                  x7::gravity::kStopDisplacementRad * 180.0 / M_PI,
                  x7::gravity::kStopSpeedRadS);
    }
  }
  if (feel) {
    std::printf("Without ENTER the run ends %.0f s after the start and the "
                "arm then goes limp. After ENTER, TORQUE REMAINS ENABLED "
                "until the outer deadline (%.0f s): back-drive each joint "
                "and press ENTER at each notch to log an EVENT MARK; the "
                "arm then goes limp.\n",
                kMarkerDeadlineS, duration_s);
  } else if (pd != nullptr && pd->track) {
    // x7_pd --track ends as a step run does (reviewer, 2026-12-03 and
    // 2026-12-04): with the arm untouched, the second ENTER a request,
    // RUN OVER the only confirmation. At its end the joint may still push,
    // towards a posture it could not reach, with up to the effort limit.
    std::printf("To end the run, do NOT take hold of the arm first. The %s "
                "may still be pushing with up to %.2f Nm (towards a posture "
                "it could not reach), and a touch can set the %s "
                "moving.\n"
                "Press ENTER a second time with the arm untouched: this "
                "asks the program to end the run and switch the torque "
                "off, and the whole arm goes limp when it does, normally "
                "within a moment, so stay ready for it. Only RUN OVER "
                "confirms that the torque is off: handle the arm freely "
                "only after it is printed, and treat the arm as powered if "
                "the program reports a shutdown fault instead (an ENTER "
                "within %.0f s of another is ignored).\n"
                "Without a second ENTER the run ends %.1f s after the "
                "first; without any ENTER it ends %.0f s after the start. "
                "A timeout also requests shutdown. Treat the arm as "
                "powered until RUN OVER confirms torque-off.\n",
                pd->spec->name, pd->trackEffortLimitNm(),
                pd->spec->moving_part, kEndGuardS, evaluation_window_s,
                kMarkerDeadlineS);
  } else if (pd != nullptr && pd->step()) {
    // A step run ends with the arm untouched (reviewer, 2026-12-03): at
    // its end the joint may still be pushed by the PD, after a step it
    // could not follow (up to the cap) or after a step not taken with the
    // joint off its anchor, and a hand on the arm can break it loose. The
    // second ENTER is a request: torque-off is confirmed by RUN OVER only,
    // and the wording must not present the keypress as that confirmation
    // (reviewer, 2026-12-04). How the arm is caught is the operator's own
    // procedure and is not prescribed here.
    std::printf("To end the run, do NOT take hold of the arm first. The %s "
                "may still be pushing with up to %.2f Nm (a step it could "
                "not follow, or a step not taken with the %s off its "
                "place), and a touch can set the %s moving.\n"
                "Press ENTER a second time with the arm untouched: this "
                "asks the program to end the run and switch the torque "
                "off, and the whole arm goes limp when it does, normally "
                "within a moment, so stay ready for it. Only RUN OVER "
                "confirms that the torque is off: handle the arm freely "
                "only after it is printed, and treat the arm as powered if "
                "the program reports a shutdown fault instead (an ENTER "
                "within %.0f s of another is ignored).\n"
                "Without a second ENTER the run ends %.1f s after the "
                "first; without any ENTER it ends %.0f s after the start. "
                "A timeout also requests shutdown. Treat the arm as "
                "powered until RUN OVER confirms torque-off.\n",
                pd->spec->name, pd->capNm(), pd->spec->name,
                pd->spec->moving_part, kEndGuardS, evaluation_window_s,
                kMarkerDeadlineS);
  } else {
    std::printf("To end the run, take hold of the arm again and then press "
                "ENTER a second time: the arm goes limp in your hands (an "
                "ENTER within %.0f s of another is ignored).\n"
                "Without a second ENTER the run ends %.1f s after the "
                "first; without any ENTER it ends %.0f s after the start. "
                "Either way the arm then goes limp: stay ready to catch "
                "it.\n",
                kEndGuardS, evaluation_window_s, kMarkerDeadlineS);
  }
}

// x7_pd --joint all: the operator's instructions, printed before the switch
// to current mode in place of printInstructions' (reply only). The same
// protocol, said for seven joints: who is held from the first ENTER and
// with which figures (one line per joint, those set with --gains marked
// with candidate A's figures they replace), with a track the one home move
// of every joint (its length is known only at the first ENTER), the
// motion, the ends that keep the arm powered (NOT ARRIVED, TRACK LOST, on
// any joint), the refusals at the first ENTER, the motion stop (the
// track's or the hold's, in printInstructions' words), and the end of the
// run with the arm untouched (every joint is held, the hold's too), in the
// words of printInstructions' track ending. Nothing tells the operator to
// let go.
void printInstructionsAll(double duration_s, double evaluation_window_s,
                          const PdRun& run) {
  const auto deg = [](double rad) { return rad * 180.0 / M_PI; };
  int own = 0;
  for (int j = 0; j < kPdJointSpecCount; ++j) {
    if (run.gains_all.own[j]) ++own;
  }
  char own_words[64] = "";
  if (own > 0) {
    std::snprintf(own_words, sizeof own_words,
                  ", %d of them with their own gains", own);
  }
  std::printf("all-joint PD DEMONSTRATION on the reply-paced loop, candidate "
              "A on all seven arm joints%s%s (outer deadline %.0f s).\n",
              own_words, run.track ? ", following a recorded motion" : "",
              duration_s);
  // (printInstructions' words)
  std::printf("KEEP SUPPORTING THE ARM. This program never tells you when "
              "to let go.\n"
              "After READY appears the float is active. When the arm is "
              "steady, press ENTER as you release it yourself: ENTER only "
              "marks the time, and it is accepted only while the run is "
              "live (keys pressed before READY are discarded).\n");
  const std::string options = pdOptionWords(run);
  std::printf("From your first ENTER on, all seven arm joints are held where "
              "they are at that moment, each by its own PD controller "
              "(candidate A%s); until then the arm floats, and the gripper "
              "floats throughout. Each joint's figures%s:\n",
              options.empty() ? "" : ("; " + options).c_str(),
              run.track ? " (with the motion's friction feedforward and its "
                          "bound, and the effort limit: the bound on "
                          "feedback and feedforward together)"
                        : "");
  for (int j = 0; j < kPdJointSpecCount; ++j) {
    const PdJointSpec& spec = *kPdJointSpecs[j];
    const x7::gravity::PdGains& g = run.gains_all.gains[j];
    std::string line = "  " + pdAllJointTitle(spec);
    char figures[256];
    std::snprintf(figures, sizeof figures,
                  ": Kp %g Nm/rad, Kd %g Nm s/rad, cap %g Nm", g.kp(), g.kd(),
                  g.capNm());
    line += figures;
    if (run.track) {
      std::snprintf(figures, sizeof figures,
                    ", friction feedforward %g Nm (bound %g Nm), effort "
                    "limit %g Nm",
                    g.ffFrictionNm(), spec.figures->track_ff_limit_nm,
                    g.effortNm());
      line += figures;
    }
    if (run.gains_all.own[j]) {
      line += "; its own gains (--gains): " + x7::gravity::pdGainsText(g, g) +
              " in place of candidate A's " +
              x7::gravity::pdGainsText(g, x7::gravity::pdTableGains(j));
    }
    std::printf("%s\n", line.c_str());
  }
  std::printf("Each joint's feedback can reach its cap and may return the "
              "joint quickly once it moves (how fast is not known with every "
              "arm joint under the PD).\n");
  if (!run.track) {
    std::printf("A fast return can trip the motion stop (%g rad/s averaged "
                "over %.0f ms, %.0f degrees), which ends the run with the "
                "whole arm limp.\n",
                x7::gravity::kStopSpeedRadS,
                1e3 * x7::gravity::kStopSpeedWindowS,
                x7::gravity::kStopDisplacementRad * 180.0 / M_PI);
  }
  if (run.track) {
    // The track's procedure (the shared elbow_pd::kTrack*), for all seven
    // joints together: the one home move's duration is the farthest
    // joint's, known only from the anchors at the first ENTER.
    int fastest = 0;
    for (int j = 1; j < kPdJointSpecCount; ++j) {
      if (run.track_info.columns[j].peak_speed_rad_s >
          run.track_info.columns[fastest].peak_speed_rad_s) {
        fastest = j;
      }
    }
    const x7::gravity::TrackColumn& c = run.track_info.columns[fastest];
    std::printf("%g s after your first ENTER all seven arm joints move by "
                "themselves, together and slowly, from where they are to "
                "the first posture of the recorded motion, and rest there "
                "for %g s. That move takes as long as the joint farthest "
                "from its first posture needs at no more than %g rad/s (and "
                "%g rad/s^2), so its length is known only at your first "
                "ENTER, and it is printed then.\n"
                "Then they follow the recorded motion for %.1f s (the "
                "fastest joint, %s, at up to %.2f rad/s) and hold the "
                "motion's last posture until the run ends.\n",
                elbow_pd::kTrackStartDelayS, elbow_pd::kTrackHomeRestS,
                elbow_pd::kTrackHomePeakSpeed, elbow_pd::kTrackHomePeakAccel,
                c.duration_s,
                pdAllJointTitle(*kPdJointSpecs[fastest]).c_str(),
                c.peak_speed_rad_s);
  }
  std::printf("Keep your hands off the arm from the first ENTER on.\n");
  if (run.track) {
    std::printf("NOT ARRIVED: if in the last %g s of that rest any arm joint "
                "is more than %.0f degrees from its first posture, or moves "
                "faster than %g rad/s, the motion does not start; every arm "
                "joint stays powered and holds where it is.\n"
                "TRACK LOST: if on the way to the first posture or during "
                "the motion any arm joint stays more than %.0f degrees off "
                "its moving reference for %g s, the track ends there; every "
                "arm joint stays powered and holds where it is.\n"
                "TRACK STALLED: if on the way to the first posture or "
                "during the motion any arm joint's feedback stays at its "
                "cap for %g s without the joint moving %.1f degrees the "
                "way it is pushed, the track ends there; every arm joint "
                "stays powered and holds where it is.\n",
                elbow_pd::kTrackArrivalDwellS,
                deg(elbow_pd::kTrackArrivalTolRad),
                elbow_pd::kTrackArrivalSpeed,
                deg(elbow_pd::kTrackLossErrorRad), elbow_pd::kTrackLossTimeS,
                elbow_pd::kTrackStallTimeS,
                deg(elbow_pd::kTrackStallProgressRad));
    std::printf("On each joint the motion's feedforward adds up to its bound "
                "outside the feedback's cap, and the two together are "
                "bounded at the joint's effort limit.\n"
                "With any arm joint outside its limits at your first ENTER, "
                "or a move to the first posture too long for the window, "
                "the track is refused and every arm joint just holds.\n");
    // The motion stop: the track's (attachTrack), as printInstructions
    // says it.
    char speed[32];
    formatStopSpeed(speed, sizeof speed, run.track_info.speed_stop_rad_s);
    std::printf("The run ends by itself, arm limp, if any arm joint moves "
                "faster than %s rad/s averaged over %.0f ms; nothing in "
                "this run stops it on how far a joint moves from where it "
                "is at your first ENTER.\n",
                speed, 1e3 * x7::gravity::kStopSpeedWindowS);
  } else {
    std::printf("The run ends by itself, arm limp, if any arm joint moves "
                "more than %.0f degrees from where it is at your first "
                "ENTER or faster than %g rad/s.\n",
                x7::gravity::kStopDisplacementRad * 180.0 / M_PI,
                x7::gravity::kStopSpeedRadS);
  }
  // The end with the arm untouched, in printInstructions' track words: at
  // the end every joint may still push, towards a posture it could not
  // reach (a track) or towards its anchor (a hold).
  std::printf("To end the run, do NOT take hold of the arm first. Every arm "
              "joint may still be pushing, with up to its %s (%s), and a "
              "touch can set the arm moving.\n"
              "Press ENTER a second time with the arm untouched: this "
              "asks the program to end the run and switch the torque "
              "off, and the whole arm goes limp when it does, normally "
              "within a moment, so stay ready for it. Only RUN OVER "
              "confirms that the torque is off: handle the arm freely "
              "only after it is printed, and treat the arm as powered if "
              "the program reports a shutdown fault instead (an ENTER "
              "within %.0f s of another is ignored).\n"
              "Without a second ENTER the run ends %.1f s after the "
              "first; without any ENTER it ends %.0f s after the start. "
              "A timeout also requests shutdown. Treat the arm as "
              "powered until RUN OVER confirms torque-off.\n",
              run.track ? "effort limit" : "cap",
              run.track ? "towards a posture it could not reach"
                        : "towards where it was at your first ENTER",
              kEndGuardS, evaluation_window_s, kMarkerDeadlineS);
}

// fopen only — BEFORE any bus contact, so a bad path fails without
// ever torquing the arm. EXCLUSIVE creation ("x"): an existing file
// is refused, never truncated — the unique-filename-per-attempt rule
// is enforced, not advisory (review finding: the stated un-parking
// condition was not enforced). The headers need the loaded config
// (the scales), so they are written separately once it exists.
std::FILE* openFloatLogFile(const std::string& path) {
  return std::fopen(path.c_str(), "wx");
}

// x7_pd --joint all: the header's PD lines, in place of the single joint's
// "# pd:", "# track:" and "# motion_stop:" lines. "# pd:" carries the
// shared settings (the first spec's: pdJointSpecsShareSettings) and ends
// with gains=own when any joint set its own figures; the delay is the
// track's (move_delay_s=3) or, in a hold, kMoveDelayS as a single joint's
// hold logs it. One "# pd_joint:" line per arm joint gives its figures in
// force (gains=table or own) and, with a track, its column on the 1 ms
// grid and its feedforward and effort limit. "# track:" keeps only the
// keys every joint shares, in the single joint's order. "# motion_stop:"
// is the single joint's line, the track's or the hold's.
void appendPdAllHeaderLines(rtctrl::util::AsyncWriter& log,
                            const PdRun& pd) {
  const PdJointSpec& shared = *kPdJointSpecs[0];
  const PdTrack& track = pd.track_info;
  log.appendf(
      "# pd: joints=0-%d level=A vel_tau_s=%.9g vel_hyst_rad=%.9g "
      "vel_res_tau_s=%.9g ramp_s=%.9g motion=%s move_delay_s=%.9g "
      "anchor=release%s\n",
      kPdJointSpecCount - 1, shared.velocity_filter_tau,
      pd.velocity_hysteresis ? shared.velocity_hysteresis_rad : 0.0,
      pd.velocity_hysteresis ? shared.velocity_residual_tau : 0.0,
      shared.ramp_s, pd.track ? "track" : "hold",
      pd.track ? elbow_pd::kTrackStartDelayS : kMoveDelayS,
      pd.anyOwnGains() ? " gains=own" : "");
  for (int j = 0; j < kPdJointSpecCount; ++j) {
    const PdJointSpec& spec = *kPdJointSpecs[j];
    const x7::gravity::PdGains& g = pd.gains_all.gains[j];
    log.appendf("# pd_joint: joint=%d name=%s kp=%.9g kd=%.9g cap_nm=%.9g "
                "gains=%s",
                j, spec.name, g.kp(), g.kd(), g.capNm(),
                pd.gains_all.own[j] ? "own" : "table");
    if (pd.track) {
      const x7::gravity::TrackColumn& c = track.columns[j];
      log.appendf(
          " first_rad=%.9g last_rad=%.9g min_rad=%.9g max_rad=%.9g "
          "peak_speed_rad_s=%.9g peak_accel_rad_s2=%.9g ff_rotor_kgm2=%.9g "
          "ff_friction_nm=%.9g ff_limit_nm=%.9g effort_limit_nm=%.9g",
          c.first_rad, c.last_rad, c.min_rad, c.max_rad, c.peak_speed_rad_s,
          c.peak_accel_rad_s2, spec.figures->track_ff_rotor,
          g.ffFrictionNm(), spec.figures->track_ff_limit_nm, g.effortNm());
    }
    log.appendf("\n");
  }
  if (pd.track) {
    const arm::JointPd::TrackFeedforward ff_defaults;
    log.appendf(
        "# track: file_sha256=%s frames=%zu frame_dt_s=%.9g "
        "duration_s=%.9g speed=%.9g smooth_window=%d smooth_passes=%d "
        "rest_frames=%d start_delay_s=%.9g home_peak_speed_rad_s=%.9g "
        "home_peak_accel_rad_s2=%.9g home_rest_s=%.9g "
        "arrival_tol_rad=%.9g arrival_dwell_s=%.9g "
        "arrival_speed_rad_s=%.9g loss_error_rad=%.9g loss_time_s=%.9g "
        "stall_time_s=%.9g stall_progress_rad=%.9g "
        "ff_model=1 ff_blend_rad_s=%.9g speed_stop_rad_s=%.9g "
        "tail_s=%.9g\n",
        track.sha256.c_str(), track.file_frames, track.frame_dt_s,
        track.columns[0].duration_s, track.options.speed,
        track.options.smooth_window, track.options.smooth_passes,
        track.rest_frames, elbow_pd::kTrackStartDelayS,
        elbow_pd::kTrackHomePeakSpeed, elbow_pd::kTrackHomePeakAccel,
        elbow_pd::kTrackHomeRestS, elbow_pd::kTrackArrivalTolRad,
        elbow_pd::kTrackArrivalDwellS, elbow_pd::kTrackArrivalSpeed,
        elbow_pd::kTrackLossErrorRad, elbow_pd::kTrackLossTimeS,
        elbow_pd::kTrackStallTimeS, elbow_pd::kTrackStallProgressRad,
        ff_defaults.blend, track.speed_stop_rad_s, elbow_pd::kTrackTailS);
    log.appendf(
        "# motion_stop: displacement_rad=none speed_rad_s=%g "
        "speed_window_s=%g joints=0-%d from=release\n",
        track.speed_stop_rad_s, x7::gravity::kStopSpeedWindowS,
        x7::gravity::kStopJoints - 1);
  } else {
    log.appendf(
        "# motion_stop: displacement_rad=%.6f speed_rad_s=%g "
        "speed_window_s=%g joints=0-%d from=release\n",
        x7::gravity::kStopDisplacementRad, x7::gravity::kStopSpeedRadS,
        x7::gravity::kStopSpeedWindowS, x7::gravity::kStopJoints - 1);
  }
}

// x7_pd --joint all: the "# events per row:" line's account of the PD
// columns, in place of the single joint's.
void appendPdAllEventsText(rtctrl::util::AsyncWriter& log, const PdRun& pd) {
  log.appendf(
      " For every arm joint J (0..%d; the gripper has no PD), "
      "pd_q_refJ/pd_dq_refJ/pd_vJ/pd_tauJ are joint J's PD telemetry from "
      "THIS CYCLE'S update: its reference, the reference speed, the host "
      "velocity estimate and the feedback torque after its cap (included in "
      "tau_requestJ); pd_flagsJ has bit 0 set when the cap acted, bit 1 when "
      "the feedforward's bound acted and bit 2 when the effort limit acted. "
      "Until the PD engages (the sample after the release marker, whose "
      "positions are the anchors) each reference is the row's own qJ and "
      "there is no feedback.",
      kPdJointSpecCount - 1);
  if (pd.track) {
    log.appendf(
        " Track run (--track; pd_tauJ with nine decimals): from THIS "
        "CYCLE'S update too, pd_ddq_refJ is the reference's acceleration; "
        "pd_ff_modelJ the chain model's feedforward term before its bound and "
        "the gain ramp (the rotor's and the friction's terms are not logged: "
        "they follow from pd_ddq_refJ, pd_dq_refJ and the joint's "
        "\"# pd_joint:\" figures); pd_tau_ffJ the feedforward added (bounded "
        "to +-ff_limit_nm, then ramped); pd_tau_appliedJ the torque added to "
        "the gravity term (pd_tauJ + pd_tau_ffJ, bounded to "
        "+-effort_limit_nm while a track exists: tau_requestJ = gravity + "
        "pd_tau_appliedJ); pd_track_state the track's state as this update "
        "left it (0 none, 1 pending, 2 home move, 3 rest on the first frame, "
        "4 following the motion, 5 done, 6 not arrived, 7 track lost: "
        "held), 0 on the engaging row (the track is set after its update).");
  }
}

// reply (--loop reply only) adds the reply-mode lines after run_mode; null
// leaves the grid header exactly as it was. pd (x7_pd only) makes the run
// mode <name>-pd (wrist-pd, elbow-pd, pan-pd, ...: --joint's value) and
// adds the "# pd:" and "# motion_stop:" lines
// and the PD columns; null leaves the float's header exactly as it was. A
// breakaway probe run (--breakaway) makes it elbow-breakaway, ends the
// "# motion_stop:" line with the probed joint's own limit, adds the
// "# probe:" line after it and the probe's columns after the PD's.
void writeFloatLogHeader(rtctrl::util::AsyncWriter& log,
                         const hw::Config& config, bool feel,
                         bool demonstration, double duration_s,
                         double evaluation_window_s, const ReplyLoop* reply,
                         const rtctrl::util::RealtimePolicy& realtime,
                         const PdRun* pd = nullptr) {
  // The log self-classifies: feel-check and non-default demonstration
  // windows must never be readable as acceptance evidence. The requested
  // duration and evaluation window let the checker prove that the selected
  // timing contract completed (review finding: without duration provenance
  // a truncated feel session passed validation). A PD log (wrist-pd,
  // elbow-pd) is evidence of no float protocol: every checker mode but --pd
  // refuses it.
  if (pd != nullptr && pd->all) {
    // x7_pd --joint all: every arm joint under the PD
    log.appendf("# run_mode: arm-pd\n");
  } else if (pd != nullptr && pd->breakaway()) {
    // x7_pd --breakaway: a measurement of the joint's breakaway torque, no
    // PD at all; evidence of no float protocol either.
    log.appendf("# run_mode: %s-breakaway\n", pd->spec->name);
  } else if (pd != nullptr) {
    log.appendf("# run_mode: %s-pd\n", pd->spec->name);
  } else {
    log.appendf("# run_mode: %s\n",
                feel ? "feel-check"
                     : (demonstration ? "demonstration" : "acceptance"));
  }
  // A reply-paced log is never M-GC3 evidence (defined at 100 Hz): the
  // checker refuses "# loop: reply" in every mode but --reply.
  if (reply != nullptr) {
    appendReplyLoopHeader(log, *reply, realtime, config.baudrate);
  }
  log.appendf("# duration_s: %.1f\n", duration_s);
  if (!feel) {
    log.appendf("# evaluation_window_s: %.17g\n", evaluation_window_s);
  }
  if (pd != nullptr && pd->all) {
    appendPdAllHeaderLines(log, *pd);
  } else if (pd != nullptr) {
    const PdJointSpec& spec = *pd->spec;
    // The tuning in force (crane_x7_tuning.hpp, the joint's table: a ladder
    // level, or level=A for candidate A with its own cap), and the motion:
    // its UNSIGNED amplitude, 0 for a hold (the direction is chosen at the
    // release marker; the summary records the signed amplitude started).
    // Candidate A's reference step (--step) is motion=step with the
    // unsigned step and the step's delay in move_delay_s (the same keys;
    // the summary records the signed step). peak_speed_rad_s is the
    // table's in every case (0 on a joint that offers no --move).
    // anchor=release: the reference is anchored at the sample after the
    // release marker, not at the first cycle (earlier logs carry no key).
    // --lift-only: lift_only=1 (after ref_grid_rad, before gains=own).
    // x7_pd --track: motion=track, the joint column's range in
    // amplitude_rad, its peak reference speed in peak_speed_rad_s and the
    // home move's delay in move_delay_s (the same keys, in the same order).
    const PdTrack& track = pd->track_info;
    const char* motion = pd->track     ? "track"
                         : pd->move    ? "move"
                         : pd->step()  ? "step"
                                       : "hold";
    const double amplitude =
        pd->track    ? track.column.max_rad - track.column.min_rad
        : pd->move   ? spec.move_amplitude
        : pd->step() ? spec.candidate_a_step_rad
                     : 0.0;
    const double peak_speed =
        pd->track ? track.column.peak_speed_rad_s : spec.move_peak_speed;
    const double delay = pd->track    ? elbow_pd::kTrackStartDelayS
                         : pd->step() ? spec.candidate_a_step_delay_s
                                      : kMoveDelayS;
    log.appendf(
        "# pd: joint=%d level=%s kp=%.9g kd=%.9g cap_nm=%.9g "
        "vel_tau_s=%.9g vel_hyst_rad=%.9g vel_res_tau_s=%.9g ramp_s=%.9g "
        "motion=%s amplitude_rad=%.9g "
        "peak_speed_rad_s=%.9g move_delay_s=%.9g anchor=release%s%s%s\n",
        spec.joint, pdLevelToken(*pd).c_str(), pd->kp, pd->kd, pd->capNm(),
        spec.velocity_filter_tau,
        pd->velocity_hysteresis ? spec.velocity_hysteresis_rad : 0.0,
        pd->velocity_hysteresis ? spec.velocity_residual_tau : 0.0,
        spec.ramp_s, motion, amplitude, peak_speed, delay,
        // --rest-on-grid: the key appears only with the option (logs
        // without it are as they always were)
        pd->rest_on_grid ? pdGridKey().c_str() : "",
        // --lift-only: the key appears only with the option, after
        // ref_grid_rad and before gains=own
        pd->lift_only ? " lift_only=1" : "",
        // --gains: level=A stays, kp, kd and cap_nm carry the values in
        // force, and gains=own is the line's last key, only with the option
        pd->own_gains ? " gains=own" : "");
    if (pd->track) {
      // x7_pd --track: the motion as loaded (the file's SHA-256, never its
      // path or name; its frames and their spacing; the spline's duration,
      // rests included, and its options), the joint's column on the 1 ms
      // grid, and every track setting in force (the shared elbow_pd::kTrack*
      // and the joint's arm_pd feedforward and effort limit; with --gains
      // the run's own friction level and effort limit) with the run's speed
      // stop, and last the friction level's load shares (0 unless --gains
      // sets them; a log without the two keys predates them and means 0).
      const x7::gravity::TrackColumn& c = track.column;
      const arm::JointPd::TrackFeedforward ff_defaults;
      log.appendf(
          "# track: file_sha256=%s frames=%zu frame_dt_s=%.9g "
          "duration_s=%.9g speed=%.9g smooth_window=%d smooth_passes=%d "
          "rest_frames=%d first_rad=%.9g last_rad=%.9g min_rad=%.9g "
          "max_rad=%.9g peak_speed_rad_s=%.9g peak_accel_rad_s2=%.9g "
          "start_delay_s=%.9g home_peak_speed_rad_s=%.9g "
          "home_peak_accel_rad_s2=%.9g home_rest_s=%.9g "
          "arrival_tol_rad=%.9g arrival_dwell_s=%.9g "
          "arrival_speed_rad_s=%.9g loss_error_rad=%.9g loss_time_s=%.9g "
          "ff_model=1 ff_rotor_kgm2=%.9g ff_friction_nm=%.9g "
          "ff_blend_rad_s=%.9g ff_limit_nm=%.9g effort_limit_nm=%.9g "
          "speed_stop_rad_s=%.9g tail_s=%.9g ff_load_lift=%.9g "
          "ff_load_lower=%.9g\n",
          track.sha256.c_str(), track.file_frames, track.frame_dt_s,
          c.duration_s, track.options.speed, track.options.smooth_window,
          track.options.smooth_passes, track.rest_frames, c.first_rad,
          c.last_rad, c.min_rad, c.max_rad, c.peak_speed_rad_s,
          c.peak_accel_rad_s2, elbow_pd::kTrackStartDelayS,
          elbow_pd::kTrackHomePeakSpeed, elbow_pd::kTrackHomePeakAccel,
          elbow_pd::kTrackHomeRestS, elbow_pd::kTrackArrivalTolRad,
          elbow_pd::kTrackArrivalDwellS, elbow_pd::kTrackArrivalSpeed,
          elbow_pd::kTrackLossErrorRad, elbow_pd::kTrackLossTimeS,
          spec.figures->track_ff_rotor, pd->trackFfFrictionNm(),
          ff_defaults.blend, spec.figures->track_ff_limit_nm,
          pd->trackEffortLimitNm(), track.speed_stop_rad_s,
          elbow_pd::kTrackTailS, pd->trackFfLoadLift(),
          pd->trackFfLoadLower());
    }
    // The motion stop's limits (gravity/motion_envelope.hpp), measured on
    // the arm joints from the release posture (the engaging sample). Its
    // presence marks this header generation (earlier logs carry no line).
    // x7_pd --track: no displacement limit, the run's speed stop.
    if (pd->track) {
      log.appendf(
          "# motion_stop: displacement_rad=none speed_rad_s=%g "
          "speed_window_s=%g joints=0-%d from=release",
          track.speed_stop_rad_s, x7::gravity::kStopSpeedWindowS,
          x7::gravity::kStopJoints - 1);
    } else {
      log.appendf(
          "# motion_stop: displacement_rad=%.6f speed_rad_s=%g "
          "speed_window_s=%g joints=0-%d from=release",
          x7::gravity::kStopDisplacementRad, x7::gravity::kStopSpeedRadS,
          x7::gravity::kStopSpeedWindowS, x7::gravity::kStopJoints - 1);
    }
    if (pd->breakaway()) {
      // x7_pd --breakaway: the probed joint's own displacement limit, and
      // the probe's constants (gravity/breakaway_probe.hpp) with the run's
      // ceiling and the ceiling asked for on a line of their own (%g: every
      // valid ceiling has at most four significant digits, so the text
      // round-trips; %.15g for the request, which may be any whole number
      // of steps).
      log.appendf(" probe_joint=%d probe_displacement_rad=%.6f\n",
                  spec.joint, x7::gravity::kProbeExcursionRad);
      // legs: 1, or 2 for both directions in one launch (sign is the first
      // leg's), whose second leg's posture gate adds its tolerances
      // (BreakawayProbe::Gate); logs from before the two-direction run carry
      // no legs key.
      log.appendf(
          "# probe: joint=%d sign=%+d step_nm=%g step_s=%g ceiling_nm=%g "
          "ceiling_requested_nm=%.15g "
          "still_window_s=%g still_counts=%d still_deadline_s=%g "
          "onset_counts=%d onset_sustain_s=%g other_counts=%d legs=%d",
          spec.joint, pd->breakaway_sign, x7::gravity::kProbeStepNm,
          x7::gravity::kProbeStepS, pd->breakaway_ceiling_nm,
          pd->breakaway_ceiling_requested_nm,
          x7::gravity::kProbeStillWindowS, x7::gravity::kProbeStillCounts,
          x7::gravity::kProbeStillDeadlineS, x7::gravity::kProbeOnsetCounts,
          x7::gravity::kProbeOnsetSustainS, x7::gravity::kProbeOtherCounts,
          pd->breakaway_legs);
      if (pd->breakaway_legs == 2) {
        log.appendf(" match_posture_rad=%.6f match_gravity_nm=%g "
                    "match_joints=%d-%d",
                    x7::gravity::kProbeMatchPostureRad,
                    x7::gravity::kProbeMatchGravityNm,
                    x7::gravity::kProbeMatchJointFirst,
                    x7::gravity::kProbeMatchJointLast);
      }
      // compare=counts: the probe's position comparisons are made in whole
      // encoder half-counts (breakaway_probe.hpp; reviewer, 2026-12-02).
      // Logs from before that carry no compare key: their comparisons were
      // made in floating-point radians, and a sample exactly on a threshold
      // fell on either side.
      // The upper-arm twist's own limit (breakaway_probe.hpp, the probe's
      // default Params): the joint, its limit near zero, and the range
      // around zero where that limit applies. Logs from before it carry no
      // twist keys: their limit was other_counts for every joint.
      log.appendf(" compare=counts twist_joint=%d twist_counts=%d "
                  "twist_range_rad=%.6f\n",
                  x7::gravity::kProbeTwistJoint,
                  x7::gravity::kProbeTwistCounts,
                  x7::gravity::kProbeTwistRangeRad);
    } else {
      log.appendf("\n");
    }
  }
  log.appendf(
      "# events per row: FEEDBACK (feedback_time/feedback_seq, "
      "q, dqservo, tau_meas) | THIS CYCLE'S REQUEST "
      "(submitted_seq/submission_time/accepted, tau_request — "
      "applied LATER) | LATEST APPLIED in the coherent "
      "snapshot (applied_valid/applied_seq/latest_apply_time, "
      "tau_applied, clamped/gated). feedback_minus_latest_apply "
      "is SIGNED: the producer reads before it writes, so the "
      "latest apply may post-date this row's feedback; applied "
      "fields are meaningful only when applied_valid=1. "
      "released flips to 1 at the operator's release marker "
      "(ENTER, pressed as the operator releases the arm). "
      "operator_event marks a later ENTER press on its row "
      "(the row's t is the operator's event timestamp): an "
      "event mark in a feel-check, otherwise the operator's "
      "end of the run, on the last row. goal_cnt/present_cnt "
      "are RAW servo current counts (goal from the LATEST "
      "APPLIED record, 0 while applied_valid=0; present from "
      "this row's feedback), reconstructed through the "
      "wire's own conversion at the 2.69 mA LSB.");
  if (pd != nullptr && pd->all) {
    appendPdAllEventsText(log, *pd);
  } else if (pd != nullptr) {
    const int joint = pd->spec->joint;
    log.appendf(
        " pd_q_ref/pd_dq_ref/pd_v/pd_tau/pd_clamped are the %s PD's "
        "telemetry from THIS CYCLE'S update (joint %d): its reference, the "
        "reference speed, the host velocity estimate, the feedback torque "
        "after the cap (included in tau_request%d) and whether the cap "
        "acted. Until the PD engages (the sample after the release "
        "marker, whose position is the anchor) the reference is the row's "
        "own q%d and there is no feedback.",
        pd->spec->name, joint, joint, joint);
    if (pd->track) {
      log.appendf(
          " Track run (--track; pd_tau with nine decimals): from THIS "
          "CYCLE'S update too, pd_ddq_ref is the reference's acceleration; "
          "pd_ff_model, pd_ff_rotor and pd_ff_friction the feedforward's "
          "three terms (the chain model's, the rotor's, the friction's) "
          "before its bound and the gain ramp; pd_tau_ff the feedforward "
          "added (bounded to +-ff_limit_nm, then ramped) and pd_ff_clamped "
          "whether its bound acted; pd_tau_applied the torque added to the "
          "gravity term (pd_tau + pd_tau_ff, bounded to +-effort_limit_nm "
          "while a track exists: tau_request%d = gravity + pd_tau_applied) "
          "and pd_effort_clamped whether that bound acted; pd_track_state "
          "the track's state as this update left it (0 none, 1 pending, 2 "
          "home move, 3 rest on the first frame, 4 following the motion, 5 "
          "done, 6 not arrived, 7 track lost: held), 0 on the engaging row "
          "(the track is set after its update).",
          joint);
    }
    if (pd->breakaway()) {
      log.appendf(
          " Breakaway probe (zero gains: pd_tau is 0): probe_gravity is the "
          "gravity term and probe_bias the bias in THIS CYCLE'S request for "
          "joint %d (tau_request%d = probe_gravity + pd_tau + probe_bias; "
          "the bias was decided on the previous row), probe_level and "
          "probe_state the probe's level and state after this row's sample "
          "(0 idle, 1 settling, 2 ramping, 3 onset, 4 ceiling, 5 not_still, "
          "6 reverse, 7 other_moved, 8 aborted).",
          joint, joint);
      log.appendf(
          " probe_leg is the leg those columns report: 0 before the probe "
          "starts, then 1, and in a two-direction run (legs=2) 2 from the "
          "row after the one that ended the first leg; probe_state 9 is "
          "inconclusive, 10 posture_changed.");
    }
  }
  log.appendf("\n");
  log.appendf("# command_torque_scale:");
  for (const auto& joint : config.joints) {
    log.appendf(" %.6f", joint.command_torque_scale);
  }
  log.appendf("\n");
  log.appendf(
      "t,feedback_time,feedback_seq,submitted_seq,"
      "submission_time,accepted,applied_valid,applied_seq,"
      "latest_apply_time,feedback_minus_latest_apply,"
      "released,operator_event");
  for (int i = 0; i < model::kCanonicalDof; ++i) {
    log.appendf(
        ",q%d,dqservo%d,tau_meas%d,tau_request%d,tau_applied%d,"
        "clamped%d,gated%d,goal_cnt%d,present_cnt%d",
        i, i, i, i, i, i, i, i, i);
  }
  if (pd != nullptr && pd->all) {
    // x7_pd --joint all: per arm joint J, in the rows' order
    for (int j = 0; j < kPdJointSpecCount; ++j) {
      log.appendf(",pd_q_ref%d,pd_dq_ref%d,pd_v%d,pd_tau%d", j, j, j, j);
      if (pd->track) {
        log.appendf(",pd_ddq_ref%d,pd_ff_model%d,pd_tau_ff%d,pd_tau_applied%d",
                    j, j, j, j);
      }
      log.appendf(",pd_flags%d", j);
    }
    if (pd->track) log.appendf(",pd_track_state");
  } else if (pd != nullptr) {
    log.appendf(",pd_q_ref,pd_dq_ref,pd_v,pd_tau,pd_clamped");
    if (pd->track) {
      log.appendf(",pd_ddq_ref,pd_ff_model,pd_ff_rotor,pd_ff_friction,"
                  "pd_tau_ff,pd_ff_clamped,pd_tau_applied,pd_effort_clamped,"
                  "pd_track_state");
    }
    if (pd->breakaway()) {
      log.appendf(",probe_gravity,probe_bias,probe_level,probe_state,"
                  "probe_leg");
    }
  }
  log.appendf("\n");
  (void)log.commitRow();  // the header block as one queued row
}

}  // namespace

int x7::floatAppMain(int argc, char* argv[], x7::FloatApp app) {
  // x7_pd (a joint PD on the float's skeleton: any one arm joint) or
  // x7_float: every branch on this flag is x7_pd's; with kFloat the program
  // is x7_float as ever.
  const bool wrist_pd_app = app == x7::FloatApp::kWristPd;
  const char* const prog = wrist_pd_app ? "x7_pd" : "x7_float";
  const auto cli = x7::parseCli(argc, argv);
  if (!cli.ok) return 1;
  double duration_s = wrist_pd_app ? kPdDefaultDurationS : 30.0;
  double evaluation_window_s = wrist_pd_app ? kPdDefaultEvaluationWindowS
                                            : kDefaultEvaluationWindowS;
  bool duration_given = false;
  bool evaluation_window_given = false;
  bool feel_mode = false;
  std::string log_path;
  std::string evaluation_window_token;
  bool reply = false;  // --loop reply
  bool loop_given = false;  // --loop (x7_pd requires it)
  rtctrl::util::RealtimePolicy realtime;
  bool realtime_given = false;
  PdRun pd_run;  // x7_pd only
  bool pd_level_given = false;
  std::string pd_level_token;  // --level's value, checked once the joint is
                               // known
  bool pd_joint_given = false;
  bool pd_feel_given = false;  // x7_pd refuses --feel once the joint is known
  bool pd_breakaway_given = false;  // --breakaway (x7_pd's breakaway probe)
  bool pd_ceiling_given = false;    // --breakaway-ceiling (its ceiling)
  std::string pd_ceiling_token;     // ... as given, for the messages
  bool pd_step_given = false;       // --step (candidate A's reference step)
  bool pd_lift_only_given = false;  // --lift-only (the tilt's step only)
  // --track (candidate A following a recorded motion): the file, loaded
  // and checked once the options are; never written to the log.
  std::string pd_track_path;
  bool pd_speed_stop_given = false;  // --speed-stop (the track's stop)
  std::string pd_speed_stop_token;   // ... as given, for the messages
  // --gains (candidate A's figures set for one run): the list as given,
  // parsed and checked once the joint, the level and --track are known.
  bool pd_gains_given = false;
  std::string pd_gains_list;
  // --joint all: every --gains value as given, in order (one per joint).
  std::vector<std::string> pd_gains_values;
  // The recorded motion (x7_pd --track): owned here, alive through the run.
  std::optional<model::SplineTrajectory> pd_track_motion;
  const auto& rest = cli.rest;
  // x7_pd --joint all named anywhere on the command line: --gains may then
  // be given once per joint (parsePdGainsAll refuses a joint named twice).
  // Without it a second --gains is refused where it stands, as always.
  // (Every option's value that starts with "--" is refused as a missing
  // value, so "--joint" followed by "all" is always --joint's value.)
  bool pd_joint_all_named = false;
  if (wrist_pd_app) {
    for (std::size_t i = 0; i + 1 < rest.size(); ++i) {
      if (std::strcmp(rest[i], "--joint") == 0 &&
          std::strcmp(rest[i + 1], "all") == 0) {
        pd_joint_all_named = true;
      }
    }
  }
  for (std::size_t i = 0; i < rest.size(); ++i) {
    if (std::strcmp(rest[i], "--feel") == 0) {
      if (wrist_pd_app) {
        pd_feel_given = true;
      } else {
        feel_mode = true;
      }
    } else if (wrist_pd_app && std::strcmp(rest[i], "--joint") == 0) {
      if (i + 1 >= rest.size() ||
          std::strncmp(rest[i + 1], "--", 2) == 0) {
        std::fprintf(stderr, "--joint requires a value (%s)\n",
                     pdJointNames().c_str());
        return 1;
      }
      if (pd_joint_given) {
        std::fprintf(stderr, "--joint given more than once\n");
        return 1;
      }
      const std::string joint = rest[++i];
      if (joint == "all") {
        // --joint all: every arm joint under the PD (PdRun::all; spec keeps
        // its default, used for no joint)
        pd_run.all = true;
        pd_joint_given = true;
        continue;
      }
      const PdJointSpec* named = nullptr;
      for (const PdJointSpec* spec : kPdJointSpecs) {
        if (joint == spec->name) named = spec;
      }
      if (named == nullptr) {
        std::fprintf(stderr, "--joint must be %s, not %s\n",
                     pdJointNames().c_str(), joint.c_str());
        return 1;
      }
      pd_run.spec = named;
      pd_joint_given = true;
    } else if (wrist_pd_app && std::strcmp(rest[i], "--level") == 0) {
      if (i + 1 >= rest.size() ||
          std::strncmp(rest[i + 1], "--", 2) == 0) {
        // (the joint named so far: --joint may come later)
        if (pd_run.spec->level_count > 0) {
          std::fprintf(stderr, "--level requires a value (1..%d)\n",
                       pd_run.spec->level_count);
        } else {
          std::fprintf(stderr, "--level requires a value (A)\n");
        }
        return 1;
      }
      if (pd_level_given) {
        std::fprintf(stderr, "--level given more than once\n");
        return 1;
      }
      pd_level_token = rest[++i];
      pd_level_given = true;
    } else if (wrist_pd_app && std::strcmp(rest[i], "--breakaway") == 0) {
      if (i + 1 >= rest.size() ||
          std::strncmp(rest[i + 1], "--", 2) == 0) {
        std::fprintf(stderr,
                     "--breakaway requires a value (positive, negative, "
                     "positive-negative or negative-positive)\n");
        return 1;
      }
      if (pd_breakaway_given) {
        std::fprintf(stderr, "--breakaway given more than once\n");
        return 1;
      }
      // One direction, or both in one launch (the first word's first).
      const std::string direction = rest[++i];
      if (direction == "positive") {
        pd_run.breakaway_sign = 1;
      } else if (direction == "negative") {
        pd_run.breakaway_sign = -1;
      } else if (direction == "positive-negative") {
        pd_run.breakaway_sign = 1;
        pd_run.breakaway_legs = 2;
      } else if (direction == "negative-positive") {
        pd_run.breakaway_sign = -1;
        pd_run.breakaway_legs = 2;
      } else {
        std::fprintf(stderr,
                     "--breakaway must be positive, negative, "
                     "positive-negative or negative-positive, not %s\n",
                     direction.c_str());
        return 1;
      }
      pd_breakaway_given = true;
    } else if (wrist_pd_app &&
               std::strcmp(rest[i], "--breakaway-ceiling") == 0) {
      // As --log: a flag-looking next token is a missing value (a negative
      // number is a value, refused below as a ceiling).
      if (i + 1 >= rest.size() ||
          std::strncmp(rest[i + 1], "--", 2) == 0) {
        std::fprintf(stderr,
                     "--breakaway-ceiling requires a value (the largest bias "
                     "in Nm, e.g. 0.6)\n");
        return 1;
      }
      if (pd_ceiling_given) {
        std::fprintf(stderr, "--breakaway-ceiling given more than once\n");
        return 1;
      }
      pd_ceiling_token = rest[++i];
      if (!x7::parseStrictDouble(pd_ceiling_token.c_str(),
                                 &pd_run.breakaway_ceiling_requested_nm)) {
        std::fprintf(stderr, "--breakaway-ceiling: not a number: %s\n",
                     pd_ceiling_token.c_str());
        return 1;
      }
      pd_ceiling_given = true;
    } else if (wrist_pd_app && std::strcmp(rest[i], "--step") == 0) {
      if (i + 1 >= rest.size() ||
          std::strncmp(rest[i + 1], "--", 2) == 0) {
        std::fprintf(stderr,
                     "--step requires a value (positive or negative)\n");
        return 1;
      }
      if (pd_step_given) {
        std::fprintf(stderr, "--step given more than once\n");
        return 1;
      }
      // The direction on the joint, in --breakaway's words and sign.
      const std::string direction = rest[++i];
      if (direction == "positive") {
        pd_run.step_sign = 1;
      } else if (direction == "negative") {
        pd_run.step_sign = -1;
      } else {
        std::fprintf(stderr, "--step must be positive or negative, not %s\n",
                     direction.c_str());
        return 1;
      }
      pd_step_given = true;
    } else if (wrist_pd_app && std::strcmp(rest[i], "--lift-only") == 0) {
      if (pd_lift_only_given) {
        std::fprintf(stderr, "--lift-only given more than once\n");
        return 1;
      }
      pd_run.lift_only = true;
      pd_lift_only_given = true;
    } else if (wrist_pd_app && std::strcmp(rest[i], "--track") == 0) {
      // As --log: a flag-looking next token is a missing value.
      if (i + 1 >= rest.size() ||
          std::strncmp(rest[i + 1], "--", 2) == 0) {
        std::fprintf(stderr,
                     "--track requires a value (the recorded motion, a .zvs "
                     "file)\n");
        return 1;
      }
      if (pd_run.track) {
        std::fprintf(stderr, "--track given more than once\n");
        return 1;
      }
      pd_track_path = rest[++i];
      pd_run.track = true;
    } else if (wrist_pd_app && std::strcmp(rest[i], "--speed-stop") == 0) {
      // As --log: a flag-looking next token is a missing value (a negative
      // number is a value, refused below as out of range).
      if (i + 1 >= rest.size() ||
          std::strncmp(rest[i + 1], "--", 2) == 0) {
        std::fprintf(stderr,
                     "--speed-stop requires a value (the track's speed stop "
                     "in rad/s)\n");
        return 1;
      }
      if (pd_speed_stop_given) {
        std::fprintf(stderr, "--speed-stop given more than once\n");
        return 1;
      }
      pd_speed_stop_token = rest[++i];
      if (!x7::parseStrictDouble(pd_speed_stop_token.c_str(),
                                 &pd_run.track_info.speed_stop_rad_s)) {
        std::fprintf(stderr, "--speed-stop: not a number: %s\n",
                     pd_speed_stop_token.c_str());
        return 1;
      }
      pd_speed_stop_given = true;
    } else if (wrist_pd_app && std::strcmp(rest[i], "--move") == 0) {
      pd_run.move = true;
    } else if (wrist_pd_app &&
               std::strcmp(rest[i], "--velocity-hysteresis") == 0) {
      pd_run.velocity_hysteresis = true;
    } else if (wrist_pd_app && std::strcmp(rest[i], "--rest-on-grid") == 0) {
      pd_run.rest_on_grid = true;
    } else if (wrist_pd_app && std::strcmp(rest[i], "--gains") == 0) {
      // As --log: a flag-looking next token is a missing value (an empty
      // list is a value, refused below with the list's other refusals).
      if (i + 1 >= rest.size() ||
          std::strncmp(rest[i + 1], "--", 2) == 0) {
        if (pd_joint_all_named) {
          std::fprintf(stderr,
                       "--gains requires a value (with --joint all "
                       "NAME:KEY=VALUE[,KEY=VALUE...], once per joint; the "
                       "keys are kp, kd, cap, ff_friction and effort)\n");
        } else {
          std::fprintf(stderr,
                       "--gains requires a value (KEY=VALUE[,KEY=VALUE...]; "
                       "the keys are kp, kd, cap, ff_friction, effort, "
                       "ff_lift and ff_lower)\n");
        }
        return 1;
      }
      // (with --joint all, once per joint: parsePdGainsAll below)
      if (pd_gains_given && !pd_joint_all_named) {
        std::fprintf(stderr, "--gains given more than once\n");
        return 1;
      }
      pd_gains_list = rest[++i];
      pd_gains_values.push_back(pd_gains_list);
      pd_gains_given = true;
    } else if (std::strcmp(rest[i], "--loop") == 0) {
      // As --log: a flag-looking next token is a missing value.
      if (i + 1 >= rest.size() ||
          std::strncmp(rest[i + 1], "--", 2) == 0) {
        std::fprintf(stderr, "--loop requires a value (grid or reply)\n");
        return 1;
      }
      const std::string loop = rest[++i];
      if (loop != "grid" && loop != "reply") {
        std::fprintf(stderr, "--loop must be grid or reply, not %s\n",
                     loop.c_str());
        return 1;
      }
      reply = loop == "reply";
      loop_given = true;
    } else if (std::strcmp(rest[i], "--rt-priority") == 0 ||
               std::strcmp(rest[i], "--rt-cpu") == 0) {
      const bool priority = std::strcmp(rest[i], "--rt-priority") == 0;
      long value = 0;
      // A negative cpu is a value here, not a flag: parsed strictly.
      if (i + 1 >= rest.size() ||
          std::strncmp(rest[i + 1], "--", 2) == 0) {
        std::fprintf(stderr, "%s requires a value\n", rest[i]);
        return 1;
      }
      if (!x7::parseStrictLong(rest[i + 1], &value) || value < -1000 ||
          value > 100000) {
        std::fprintf(stderr, "%s: not a valid integer: %s\n", rest[i],
                     rest[i + 1]);
        return 1;
      }
      ++i;
      (priority ? realtime.priority : realtime.cpu) =
          static_cast<int>(value);
      realtime_given = true;
    } else if (std::strcmp(rest[i], "--log") == 0) {
      // A flag-looking next token is a MISSING value, not a filename —
      // otherwise "--log --bogus" silently creates ./--bogus and
      // proceeds toward the hardware session (review finding). A
      // genuinely flag-like filename can be written as ./--name.
      if (i + 1 >= rest.size() ||
          std::strncmp(rest[i + 1], "--", 2) == 0) {
        std::fprintf(stderr, "--log requires a value\n");
        return 1;
      }
      log_path = rest[++i];
    } else if (std::strcmp(rest[i], "--evaluation-time") == 0) {
      if (i + 1 >= rest.size() ||
          std::strncmp(rest[i + 1], "--", 2) == 0) {
        std::fprintf(stderr, "--evaluation-time requires a value\n");
        return 1;
      }
      evaluation_window_token = rest[++i];
      if (!x7::parseStrictDouble(evaluation_window_token.c_str(),
                                 &evaluation_window_s)) {
        std::fprintf(stderr, "invalid evaluation time: %s\n", rest[i]);
        return 1;
      }
      evaluation_window_given = true;
    } else if (rest[i][0] == '-' && rest[i][1] == '-') {
      std::fprintf(stderr, "unknown argument: %s\n", rest[i]);
      return 1;
    } else if (duration_given) {
      if (wrist_pd_app) {
        std::fprintf(stderr, "usage: x7_pd [--config path] [--port dev] "
                             "[--log out.csv] [--joint pan|tilt|twist|elbow|"
                             "forearm|flex|wrist] "
                             "--level N|A [--move] "
                             "[--step positive|negative] [--lift-only] "
                             "[--velocity-hysteresis] [--rest-on-grid] "
                             "[--gains KEY=VALUE[,KEY=VALUE...]] "
                             "[--evaluation-time seconds] --loop "
                             "grid|reply [--rt-priority N --rt-cpu C] "
                             "[seconds] (--loop grid: the wrist at --level 1 "
                             "only, no --velocity-hysteresis; every other "
                             "joint: --loop reply only; --level N: the wrist "
                             "and the elbow only; --level A: candidate A, "
                             "every joint, --loop reply only, no --move; "
                             "--velocity-hysteresis: with --level A on every "
                             "joint, at a level N on the wrist only; "
                             "--rest-on-grid: with --level A only, in a hold "
                             "or with --step; --gains: with --level A only, "
                             "sets candidate A's kp, kd and cap for the run "
                             "(and with --track ff_friction, effort and, on "
                             "the four large joints, ff_lift and ff_lower); "
                             "--step "
                             "positive|negative: with --level A only; "
                             "--lift-only: with --joint tilt --step only, "
                             "the step taken only when it lifts the arm "
                             "against gravity)\n"
                             "       x7_pd [--config path] [--port dev] "
                             "[--log out.csv] [--joint NAME] --level A "
                             "--track motion.zvs [--speed-stop rad/s] "
                             "[--velocity-hysteresis] "
                             "[--gains KEY=VALUE[,KEY=VALUE...]] "
                             "[--evaluation-time seconds] --loop reply "
                             "[--rt-priority N --rt-cpu C] [seconds] "
                             "(candidate A following a recorded motion: no "
                             "--move, --step or --breakaway)\n"
                             "       x7_pd [--config path] [--port dev] "
                             "[--log out.csv] --joint all --level A "
                             "[--track motion.zvs [--speed-stop rad/s]] "
                             "[--velocity-hysteresis] "
                             "[--gains NAME:KEY=VALUE[,KEY=VALUE...]]... "
                             "[--evaluation-time seconds] --loop reply "
                             "[--rt-priority N --rt-cpu C] [seconds] "
                             "(candidate A on every arm joint, a hold or a "
                             "recorded motion: no --move, --step, "
                             "--lift-only, --rest-on-grid or --breakaway; "
                             "--gains once per joint, without ff_lift and "
                             "ff_lower)\n"
                             "       x7_pd [--config path] [--port dev] "
                             "[--log out.csv] --joint elbow --breakaway "
                             "positive|negative|positive-negative|"
                             "negative-positive [--breakaway-ceiling Nm] "
                             "[--evaluation-time seconds] "
                             "--loop reply [--rt-priority N --rt-cpu C] "
                             "[seconds] (the breakaway probe: no --level, "
                             "--move or --velocity-hysteresis)\n");
      } else {
        std::fprintf(stderr, "usage: x7_float [--config path] [--port dev] "
                             "[--log out.csv] [--evaluation-time seconds] "
                             "[--feel] [--loop grid|reply [--rt-priority N "
                             "--rt-cpu C]] [seconds]\n");
      }
      return 1;
    } else if (!x7::parseStrictDouble(rest[i], &duration_s)) {
      std::fprintf(stderr, "invalid duration: %s\n", rest[i]);
      return 1;
    } else {
      duration_given = true;
    }
  }

  // x7_pd --joint all: candidate A on every arm joint, a hold or --track, on
  // the reply-paced loop. Checked first, so that each refusal names the
  // option that is only offered with one joint under the PD (or the level
  // or loop it needs), before any bus contact and before the log is
  // created; every check below that names a joint is then never reached
  // with --joint all (it would name the wrist, spec's default).
  if (wrist_pd_app && pd_run.all) {
    if (pd_run.breakaway()) {
      std::fprintf(stderr,
                   "x7_pd --joint all refuses --breakaway: the breakaway "
                   "probe runs on the elbow alone (--joint elbow)\n");
      return 1;
    }
    if (pd_ceiling_given) {
      std::fprintf(stderr,
                   "x7_pd --joint all refuses --breakaway-ceiling: it is the "
                   "breakaway probe's, which runs on the elbow alone "
                   "(--joint elbow)\n");
      return 1;
    }
    if (pd_run.step()) {
      std::fprintf(stderr,
                   "x7_pd --joint all refuses --step: the reference step is "
                   "offered with one joint under the PD only (--joint "
                   "NAME)\n");
      return 1;
    }
    if (pd_run.lift_only) {
      std::fprintf(stderr,
                   "x7_pd --joint all refuses --lift-only: it is the tilt's "
                   "step's, with one joint under the PD (--joint tilt "
                   "--step)\n");
      return 1;
    }
    if (pd_run.move) {
      std::fprintf(stderr,
                   "x7_pd --joint all refuses --move: the reference motion "
                   "is the wrist's and the elbow's, at a gain level, with "
                   "one joint under the PD\n");
      return 1;
    }
    if (pd_run.rest_on_grid) {
      std::fprintf(stderr,
                   "x7_pd --joint all refuses --rest-on-grid: references at "
                   "rest on the encoder grid are offered with one joint "
                   "under the PD only (--joint NAME)\n");
      return 1;
    }
    if (pd_feel_given) {
      std::fprintf(stderr,
                   "x7_pd --joint all refuses --feel: x7_pd has no "
                   "feel-check mode (--feel is x7_float's), and an all-joint "
                   "PD run is a demonstration\n");
      return 1;
    }
    if (!pd_level_given || pd_level_token != "A") {
      const std::string given =
          pd_level_given ? " (given: --level " + pd_level_token + ")" : "";
      std::fprintf(stderr,
                   "x7_pd --joint all requires --level A: candidate A on "
                   "every arm joint (the gain ladders are the wrist's and "
                   "the elbow's alone)%s\n",
                   given.c_str());
      return 1;
    }
    if (!loop_given || !reply) {
      std::fprintf(stderr,
                   "x7_pd --joint all requires --loop reply: every arm "
                   "joint's PD runs on the reply-paced loop only%s\n",
                   loop_given ? " (given: --loop grid)" : "");
      return 1;
    }
  }
  // x7_pd: the joint is known now (--joint, wrist by default), and the
  // options that depend on it are checked against its table.
  const PdJointSpec& pd_spec = *pd_run.spec;
  // x7_pd --track: candidate A following a recorded motion, on any arm joint
  // at --level A on the reply-paced loop only, with no other reference change.
  // Checked first, so that each refusal names the track's own reason, before
  // any bus contact and before the log is created (the file itself is
  // loaded and checked below, once the window is known). --speed-stop is
  // the track's alone.
  if (wrist_pd_app && pd_speed_stop_given) {
    if (!pd_run.track) {
      std::fprintf(stderr,
                   "x7_pd --speed-stop applies to --track only (the speed "
                   "limit of a track run's motion stop)\n");
      return 1;
    }
    const double x = pd_run.track_info.speed_stop_rad_s;
    if (!(std::isfinite(x) && x >= elbow_pd::kTrackSpeedStopMinRadS &&
          x <= elbow_pd::kTrackSpeedStopMaxRadS)) {
      std::fprintf(stderr,
                   "--speed-stop must be within [%g, %g] rad/s, not %s\n",
                   elbow_pd::kTrackSpeedStopMinRadS,
                   elbow_pd::kTrackSpeedStopMaxRadS,
                   pd_speed_stop_token.c_str());
      return 1;
    }
  }
  if (wrist_pd_app && pd_run.track) {
    if (pd_run.step()) {
      std::fprintf(stderr,
                   "x7_pd --track refuses --step: one reference change per "
                   "run, the recorded motion or the step\n");
      return 1;
    }
    if (pd_run.move) {
      std::fprintf(stderr,
                   "x7_pd --track refuses --move: one reference change per "
                   "run, the recorded motion or the move\n");
      return 1;
    }
    if (pd_run.breakaway()) {
      std::fprintf(stderr,
                   "x7_pd --track refuses --breakaway: the breakaway probe "
                   "has no feedback and no reference to follow\n");
      return 1;
    }
    if (!pd_level_given || pd_level_token != "A") {
      const std::string given =
          pd_level_given ? " (given: --level " + pd_level_token + ")" : "";
      std::fprintf(stderr,
                   "x7_pd --track requires --level A: the recorded motion is "
                   "candidate A's trial, not a gain level's%s\n",
                   given.c_str());
      return 1;
    }
    if (loop_given && !reply) {
      std::fprintf(stderr,
                   "x7_pd --track requires --loop reply: the recorded motion "
                   "is followed on the reply-paced loop only\n");
      return 1;
    }
  }
  // x7_pd --step: candidate A's reference step, on any arm joint at --level A
  // only (hence the reply-paced loop, checked below for A). Checked first,
  // so that each refusal names the step's own reason, before any bus
  // contact and before the log is created.
  if (wrist_pd_app && pd_run.step()) {
    if (pd_run.breakaway()) {
      std::fprintf(stderr,
                   "x7_pd --step refuses --breakaway: the breakaway probe has "
                   "no feedback and no reference to step\n");
      return 1;
    }
    if (!pd_level_given || pd_level_token != "A") {
      const std::string given =
          pd_level_given ? " (given: --level " + pd_level_token + ")" : "";
      std::fprintf(stderr,
                   "x7_pd --step requires --level A: the reference step is "
                   "candidate A's trial, not a gain level's%s\n",
                   given.c_str());
      return 1;
    }
    if (pd_run.move) {
      std::fprintf(stderr,
                   "x7_pd --step refuses --move: one reference change per "
                   "run, the step or the motion\n");
      return 1;
    }
  }
  // x7_pd --breakaway-ceiling: the breakaway probe's own setting.
  if (wrist_pd_app && pd_ceiling_given && !pd_run.breakaway()) {
    std::fprintf(stderr,
                 "x7_pd --breakaway-ceiling applies to --breakaway only (the "
                 "largest bias of the breakaway probe)\n");
    return 1;
  }
  // x7_pd --breakaway: the breakaway probe (no PD: no level, no motion, no
  // velocity estimate of its own) on the elbow, on the reply-paced loop.
  // Each refusal names its own reason, before any bus contact and before
  // the log is created; its defaults replace the PD runs' where not given.
  if (wrist_pd_app && pd_run.breakaway()) {
    if (!pd_spec.breakaway_offered) {
      std::fprintf(stderr,
                   "x7_pd --breakaway is offered on the elbow only (--joint "
                   "elbow), not on the %s\n",
                   pd_spec.name);
      return 1;
    }
    if (!reply) {
      std::fprintf(stderr,
                   "x7_pd --breakaway requires --loop reply: the breakaway "
                   "probe runs on the reply-paced loop only\n");
      return 1;
    }
    if (pd_level_given) {
      std::fprintf(stderr,
                   "x7_pd --breakaway refuses --level: the breakaway probe "
                   "has no gain level (the %s floats, with no feedback)\n",
                   pd_spec.name);
      return 1;
    }
    if (pd_run.move) {
      std::fprintf(stderr,
                   "x7_pd --breakaway refuses --move: the breakaway probe has "
                   "no reference motion\n");
      return 1;
    }
    if (pd_run.velocity_hysteresis) {
      std::fprintf(stderr,
                   "x7_pd --breakaway refuses --velocity-hysteresis: the "
                   "breakaway probe has no feedback to estimate a velocity "
                   "for\n");
      return 1;
    }
    if (pd_run.rest_on_grid) {
      std::fprintf(stderr,
                   "x7_pd --breakaway refuses --rest-on-grid: the breakaway "
                   "probe has no reference\n");
      return 1;
    }
    if (pd_gains_given) {
      std::fprintf(stderr,
                   "x7_pd --breakaway refuses --gains: the breakaway probe "
                   "has no feedback gains\n");
      return 1;
    }
    if (pd_run.lift_only) {
      std::fprintf(stderr,
                   "x7_pd --breakaway refuses --lift-only: the breakaway "
                   "probe has no reference step\n");
      return 1;
    }
    if (pd_feel_given) {
      std::fprintf(stderr,
                   "x7_pd --breakaway refuses --feel: x7_pd has no "
                   "feel-check mode (--feel is x7_float's), and the "
                   "breakaway probe is a measurement, never acceptance "
                   "evidence\n");
      return 1;
    }
    if (!x7::gravity::probeCeilingWellFormed(
            pd_run.breakaway_ceiling_requested_nm)) {
      std::fprintf(stderr,
                   "--breakaway-ceiling must be a multiple of %g Nm, at least "
                   "%g Nm, not %s\n",
                   x7::gravity::kProbeStepNm, x7::gravity::kProbeStepNm,
                   pd_ceiling_token.c_str());
      return 1;
    }
    // Above the maximum: capped, never refused, and said at once (before
    // any bus contact; the instructions and the closing block say it too).
    pd_run.breakaway_ceiling_nm = x7::gravity::probeCeilingCapped(
        pd_run.breakaway_ceiling_requested_nm,
        &pd_run.breakaway_ceiling_capped);
    if (pd_run.breakaway_ceiling_capped) {
      std::fprintf(stderr,
                   "WARNING: --breakaway-ceiling %.3f Nm is above the "
                   "maximum; this run's ceiling is capped at %.3f Nm\n",
                   pd_run.breakaway_ceiling_requested_nm,
                   pd_run.breakaway_ceiling_nm);
    }
    // The defaults follow the ceiling and the legs (probeDefaultWindowS); an
    // explicit window is kept, with a warning when the staircase (with two
    // legs, the second) may not fit in it. A two-leg default above the
    // reviewed maximum window is refused here, by name (the range check
    // below would refuse it too).
    const int legs = pd_run.breakaway_legs;
    const double needed =
        probeNeededWindowS(pd_run.breakaway_ceiling_nm, legs);
    if (!evaluation_window_given) {
      evaluation_window_s =
          probeDefaultWindowS(pd_run.breakaway_ceiling_nm, legs);
      if (evaluation_window_s > kMaxEvaluationWindowS) {
        std::fprintf(stderr,
                     "x7_pd --breakaway %s: two staircases up to %.3f Nm "
                     "need a default window of %g s, above the reviewed "
                     "%.0f s maximum (choose a lower ceiling, or an "
                     "--evaluation-time of at most %.0f s)\n",
                     pd_run.breakaway_sign > 0 ? "positive-negative"
                                               : "negative-positive",
                     pd_run.breakaway_ceiling_nm, evaluation_window_s,
                     kMaxEvaluationWindowS, kMaxEvaluationWindowS);
        return 1;
      }
    } else if (evaluation_window_s < needed) {
      std::fprintf(stderr,
                   "WARNING: the window of %g s can end the run before the "
                   "%sstaircase reaches its ceiling (needs up to %g s)\n",
                   evaluation_window_s, legs == 2 ? "second " : "", needed);
    }
    if (!duration_given) {
      duration_s = evaluation_window_s + kProbeDurationOverWindowS;
    }
  }
  // x7_pd --lift-only: the shoulder tilt's step only (reviewer, 2026-12-08),
  // so with --step (which brings --level A and the reply-paced loop, checked
  // with --step above and for A below) on joint 1; --breakaway refused it
  // above. Each refusal names its own reason, before any bus contact and
  // before the log is created.
  if (wrist_pd_app && pd_run.lift_only) {
    if (pd_run.track) {
      std::fprintf(stderr,
                   "x7_pd --track refuses --lift-only: the option is offered "
                   "with --step only\n");
      return 1;
    }
    if (!pd_run.step()) {
      std::fprintf(stderr,
                   "x7_pd --lift-only applies to --step only (the step is "
                   "taken only when it lifts the arm against gravity)\n");
      return 1;
    }
    if (pd_spec.joint != kTiltPdSpec.joint) {
      std::fprintf(stderr,
                   "x7_pd --lift-only is offered on the tilt only (--joint "
                   "tilt), not on the %s\n",
                   pd_spec.name);
      return 1;
    }
  }
  if (wrist_pd_app && pd_feel_given) {
    std::fprintf(stderr,
                 "x7_pd has no feel-check mode (--feel is x7_float's): "
                 "%s %s PD run is a demonstration\n",
                 pd_spec.article, pd_spec.name);
    return 1;
  }
  if (wrist_pd_app && !pd_run.breakaway() && !pd_level_given) {
    if (pd_spec.level_count > 0) {
      std::fprintf(stderr,
                   "x7_pd requires --level N, one of the %s PD's gain "
                   "levels 1..%d (softest first), or --level A (candidate "
                   "A)\n",
                   pd_spec.name, pd_spec.level_count);
    } else {
      std::fprintf(stderr,
                   "x7_pd requires --level A (candidate A) on the %s: the %s "
                   "PD has no gain levels\n",
                   pd_spec.name, pd_spec.name);
    }
    return 1;
  }
  // A breakaway probe run keeps level 0 and zero gains (PdRun). --level A,
  // the capital letter only, selects candidate A (level 0, the joint's own
  // gains and cap, arm_pd::kJoints): on every arm joint, as a hold (the
  // reference motion is not part of its first trial), on the reply-paced
  // loop (checked below), with the default velocity estimate or, with
  // --velocity-hysteresis, the hysteresis variant.
  if (wrist_pd_app && !pd_run.breakaway() && pd_level_token == "A") {
    if (pd_run.move) {
      std::fprintf(stderr,
                   "x7_pd --level A refuses --move: candidate A's first "
                   "trial is a hold, with no reference motion\n");
      return 1;
    }
    pd_run.candidate_a = true;
    pd_run.kp = pd_spec.figures->candidate_a.kp;
    pd_run.kd = pd_spec.figures->candidate_a.kd;
  } else if (wrist_pd_app && !pd_run.breakaway()) {
    long value = 0;
    if (pd_spec.level_count == 0) {
      // a joint with no ladder: candidate A is its only setting
      std::fprintf(stderr,
                   "--level must be A (candidate A, the capital letter only) "
                   "on the %s, not %s: the %s PD has no gain levels\n",
                   pd_spec.name, pd_level_token.c_str(), pd_spec.name);
      return 1;
    }
    if (!x7::parseStrictLong(pd_level_token.c_str(), &value) || value < 1 ||
        value > pd_spec.level_count) {
      std::fprintf(stderr,
                   "--level must be one of the %s PD's gain levels "
                   "1..%d, not %s (candidate A is --level A, the capital "
                   "letter only)\n",
                   pd_spec.name, pd_spec.level_count,
                   pd_level_token.c_str());
      return 1;
    }
    pd_run.level = static_cast<int>(value);
    pd_run.kp = pd_spec.levels[value - 1].kp;
    pd_run.kd = pd_spec.levels[value - 1].kd;
  }
  // x7_pd: every joint but the wrist runs on the reply-paced loop only (the
  // 100 Hz grid loop is not offered there), and at a ladder level the
  // velocity hysteresis is the wrist's. With candidate A it is offered on
  // every joint (the owner's direction of 2026-12-07, after the shoulder
  // pan's first hold): the same estimate, arm_pd::kVelocityHysteresis.
  if (wrist_pd_app && !pd_spec.grid_loop_offered && !reply) {
    std::fprintf(stderr,
                 "x7_pd --joint %s requires --loop reply: the 100 Hz grid "
                 "loop is not offered on the %s, whose PD is qualified in "
                 "simulation on the reply-paced loop only\n",
                 pd_spec.name, pd_spec.name);
    return 1;
  }
  if (wrist_pd_app && pd_run.velocity_hysteresis && !pd_run.candidate_a &&
      !pd_spec.velocity_hysteresis_offered) {
    std::fprintf(stderr,
                 "x7_pd --joint %s refuses --velocity-hysteresis at a ladder "
                 "level: on the %s the hysteresis is offered with --level A "
                 "only\n",
                 pd_spec.name, pd_spec.name);
    return 1;
  }
  // x7_pd: the loop is always named, and the 100 Hz grid loop runs only
  // what was qualified on it (review finding): level 1 with the default
  // velocity estimate. Candidate A runs on the reply-paced loop only (on
  // the wrist too: every other joint is refused the grid loop above).
  if (wrist_pd_app && !loop_given) {
    std::fprintf(stderr,
                 "x7_pd requires --loop grid or --loop reply: every %s "
                 "PD run names its loop\n",
                 pd_spec.name);
    return 1;
  }
  if (wrist_pd_app && !reply && pd_run.candidate_a) {
    std::fprintf(stderr,
                 "x7_pd --level A requires --loop reply: candidate A runs on "
                 "the reply-paced loop only\n");
    return 1;
  }
  if (wrist_pd_app && !reply && pd_run.level != 1) {
    std::fprintf(stderr,
                 "x7_pd --loop grid runs --level 1 only, not --level %d: "
                 "levels 2 and 3 are qualified in simulation on the "
                 "reply-paced loop only (at 100 Hz, level 3 oscillates "
                 "against the cap in simulation)\n",
                 pd_run.level);
    return 1;
  }
  // x7_pd --rest-on-grid: candidate A's, in a hold or with --step. Not yet
  // with --track: the log checker does not replay a track's reference on
  // the grid.
  if (wrist_pd_app && pd_run.rest_on_grid && !pd_run.candidate_a) {
    std::fprintf(stderr,
                 "x7_pd --rest-on-grid requires --level A: references at "
                 "rest on the encoder grid are offered with candidate A "
                 "only\n");
    return 1;
  }
  if (wrist_pd_app && pd_run.rest_on_grid && pd_run.track) {
    std::fprintf(stderr,
                 "x7_pd --track refuses --rest-on-grid: the option is "
                 "offered in a hold and with --step only\n");
    return 1;
  }
  // x7_pd --gains: candidate A's figures set for one run, with --level A
  // only (in a hold, with --step and with --track); --breakaway refused it
  // above. The list, the option's bounds and the refusals that depend on
  // --track are gravity/pd_gains_option.hpp's (parsePdGains). Before the
  // log is created and before any bus contact.
  if (wrist_pd_app && pd_gains_given && !pd_run.candidate_a) {
    std::fprintf(stderr,
                 "x7_pd --gains requires --level A: the option sets "
                 "candidate A's figures for one run, not a gain level's "
                 "(given: --level %s)\n",
                 pd_level_token.c_str());
    return 1;
  }
  if (wrist_pd_app && pd_gains_given && !pd_run.all) {
    std::string why;
    if (!x7::gravity::parsePdGains(pd_gains_list, pd_spec.joint, pd_spec.name,
                                   pd_run.track, &pd_run.gains, &why)) {
      std::fprintf(stderr, "%s\n", why.c_str());
      return 1;
    }
    pd_run.own_gains = true;
    pd_run.kp = pd_run.gains.kp();
    pd_run.kd = pd_run.gains.kd();
  }
  // x7_pd --joint all: every arm joint's figures in force, the table's
  // where no --gains value names the joint (none given: all the table's),
  // by --joint's names (gravity/pd_gains_option.hpp: parsePdGainsAll, which
  // also refuses ff_lift and ff_lower). Before the log is created and
  // before any bus contact.
  if (wrist_pd_app && pd_run.all) {
    x7::gravity::PdJointName names[kPdJointSpecCount];
    for (int j = 0; j < kPdJointSpecCount; ++j) {
      names[j].name = kPdJointSpecs[j]->name;
      names[j].joint = kPdJointSpecs[j]->joint;
    }
    std::string why;
    if (!x7::gravity::parsePdGainsAll(pd_gains_values, names,
                                      kPdJointSpecCount, pd_run.track,
                                      &pd_run.gains_all, &why)) {
      std::fprintf(stderr, "%s\n", why.c_str());
      return 1;
    }
  }
  if (wrist_pd_app && !reply && pd_run.velocity_hysteresis) {
    std::fprintf(stderr,
                 "x7_pd --loop grid refuses --velocity-hysteresis: the "
                 "hysteresis is qualified in simulation on the reply-paced "
                 "loop only\n");
    return 1;
  }
  // PD runs are demonstrations: the float's 10 s acceptance window is not
  // theirs to select (any other reviewed window is).
  if (wrist_pd_app && evaluation_window_s == kDefaultEvaluationWindowS) {
    std::fprintf(stderr,
                 "x7_pd refuses the %.0f s evaluation window: it is the "
                 "float's acceptance window, and PD runs are "
                 "demonstrations, never acceptance evidence (choose another "
                 "window in [%.0f, %.0f] s)\n",
                 kDefaultEvaluationWindowS, kMinEvaluationWindowS,
                 kMaxEvaluationWindowS);
    return 1;
  }
  if (evaluation_window_s < kMinEvaluationWindowS ||
      evaluation_window_s > kMaxEvaluationWindowS) {
    std::fprintf(stderr,
                 "evaluation time %s s is outside the reviewed "
                 "[%.0f, %.0f] s range\n",
                 evaluation_window_token.c_str(), kMinEvaluationWindowS,
                 kMaxEvaluationWindowS);
    return 1;
  }
  if (feel_mode && evaluation_window_given) {
    std::fprintf(stderr,
                 "--evaluation-time is not used with --feel; set the "
                 "feel session duration instead\n");
    return 1;
  }
  const bool demonstration_mode =
      !feel_mode && evaluation_window_s != kDefaultEvaluationWindowS;

  // Normal mode needs room for the marker deadline plus the selected
  // evaluation window and margin. The margin guarantees that the outer
  // deadline cannot truncate a window whose marker lands at the deadline's
  // edge. Feel mode runs to its outer deadline and retains its reviewed
  // 15 s minimum. Rejected BEFORE bus contact.
  const double min_duration_s =
      feel_mode ? kMinFeelDurationS
                : kMarkerDeadlineS + evaluation_window_s +
                      kDurationMarginS;
  if (duration_s < min_duration_s) {
    if (feel_mode) {
      std::fprintf(stderr,
                   "duration %.1f s is shorter than the reviewed feel "
                   "session minimum (%.1f s)\n",
                   duration_s, min_duration_s);
    } else {
      std::fprintf(stderr,
                   "duration %.1f s is shorter than the marker deadline "
                   "+ evaluation window + margin (%.1f s minimum) — "
                   "the marker-anchored protocol requires at least "
                   "that\n",
                   duration_s, min_duration_s);
    }
    return 1;
  }
  if (duration_s > kMaxDurationS) {
    std::fprintf(stderr,
                 "duration %.0f s exceeds the reviewed %.0f s bound — "
                 "normal runs end at the selected evaluation time, one "
                 "feel joint per run needs no more, and a torqued "
                 "session with a healthy command stream never trips a "
                 "watchdog\n",
                 duration_s, kMaxDurationS);
    return 1;
  }
  // The real-time policy is the reply-paced loop's (its thread does the
  // bus IO); the grid loop's background thread has none. Checked here,
  // before any bus contact; applied after the log writer starts (below).
  if (realtime_given && !reply) {
    std::fprintf(stderr, "--rt-priority and --rt-cpu apply to --loop "
                         "reply only\n");
    return 1;
  }
  if (realtime_given) {
    realtime.fine_timer_slack = true;  // as the bus timing probe ran
    const std::string why = rtctrl::util::validateRealtimePolicy(realtime);
    if (!why.empty()) {
      std::fprintf(stderr, "%s\n", why.c_str());
      return 1;
    }
  }
  // x7_pd --track: the recorded motion, loaded and checked here, before the
  // log is created and before any bus contact (gravity/track_support.hpp,
  // on a 1 ms grid): model::ZvsTrajectory then the spline with its default
  // options (any exception refuses, with its text); the joint's column
  // within the model's joint limits less kTrackClearanceRad (the servo's
  // own limits are known only after the activation, and are checked again
  // there); its peak reference speed at most half the speed stop; and the
  // evaluation window long enough for the wait, the shortest home move, the
  // rest, the motion and the tail (the home move from the release posture
  // is checked at the marker). The file's SHA-256 is taken here too, for
  // the log's "# track:" line; the log never names the file.
  if (wrist_pd_app && pd_run.track && !pd_run.all) {
    PdTrack& track = pd_run.track_info;
    double model_lo = 0.0;
    double model_hi = 0.0;
    try {
      model::ChainModel chain("models/crane_x7/crane_x7.ztk");
      model::JointMap map(chain);
      const model::ZvsTrajectory zvs(pd_track_path, map);
      pd_track_motion.emplace(
          model::SplineTrajectory::fromZvs(zvs, track.options));
      track.file_frames = zvs.frames();
      track.frame_dt_s =
          model::SplineTrajectory::evenSpacing(zvs.frameTimes());
      track.rest_frames = pd_track_motion->restFrames();
      track.motion = &*pd_track_motion;
      track.column = x7::gravity::trackColumn(*pd_track_motion, pd_spec.joint);
      model_lo = chain.jointMin(map.linkId(pd_spec.joint));
      model_hi = chain.jointMax(map.linkId(pd_spec.joint));
    } catch (const std::exception& e) {
      std::fprintf(stderr,
                   "x7_pd --track cannot use the recorded motion: %s\n",
                   e.what());
      return 1;
    }
    const std::string clearance = x7::gravity::trackClearanceRefusal(
        track.column, model_lo, model_hi, elbow_pd::kTrackClearanceRad,
        "the model's", pd_spec.name);
    if (!clearance.empty()) {
      std::fprintf(stderr, "x7_pd --track refuses this motion: %s\n",
                   clearance.c_str());
      return 1;
    }
    const std::string speed = x7::gravity::trackSpeedRefusal(
        track.column, track.speed_stop_rad_s, pd_spec.name);
    if (!speed.empty()) {
      std::fprintf(stderr, "x7_pd --track refuses this motion: %s\n",
                   speed.c_str());
      return 1;
    }
    const double needed = x7::gravity::trackNeededWindowS(
        x7::gravity::kTrackHomeMinS, track.column.duration_s);
    if (!(evaluation_window_s >= needed)) {
      const std::string given =
          evaluation_window_given
              ? "the " + evaluation_window_token + " s given"
              : "the default " + x7::gravity::shortestText(evaluation_window_s) +
                    " s";
      std::fprintf(stderr,
                   "x7_pd --track: this motion needs an evaluation window of "
                   "at least %s s (the %g s wait after the first ENTER, a "
                   "home move of at least %g s, the %g s rest, the motion's "
                   "%s s and %g s after it), more than %s\n",
                   x7::gravity::shortestText(needed).c_str(),
                   elbow_pd::kTrackStartDelayS, x7::gravity::kTrackHomeMinS,
                   elbow_pd::kTrackHomeRestS,
                   x7::gravity::shortestText(track.column.duration_s).c_str(),
                   elbow_pd::kTrackTailS, given.c_str());
      return 1;
    }
    if (!x7::gravity::sha256OfFile(pd_track_path, &track.sha256)) {
      std::fprintf(stderr,
                   "x7_pd --track cannot read the recorded motion's file to "
                   "hash it\n");
      return 1;
    }
    const x7::gravity::TrackColumn& c = track.column;
    std::printf("track: %zu frames %g s apart (%.3f s with its rests), the "
                "%s from %.2f to %.2f degrees (first %.2f, last %.2f), "
                "peak speed %.4f rad/s, peak acceleration %.4f rad/s^2; "
                "sha256 %s\n",
                track.file_frames, track.frame_dt_s, c.duration_s,
                pd_spec.name, c.min_rad * 180.0 / M_PI,
                c.max_rad * 180.0 / M_PI,
                c.first_rad * 180.0 / M_PI, c.last_rad * 180.0 / M_PI,
                c.peak_speed_rad_s, c.peak_accel_rad_s2,
                track.sha256.c_str());
  }
  // x7_pd --joint all --track: the same, for every arm joint's column of the
  // one motion: loaded once, then per joint in canonical order its column's
  // clearance to the model's limits and its peak speed (each refusal naming
  // the joint, as one joint's does), then the window with the shortest home
  // move (the common move from the release posture is decided at the
  // marker: decideCommonTrackStart), and the file's SHA-256.
  if (wrist_pd_app && pd_run.track && pd_run.all) {
    PdTrack& track = pd_run.track_info;
    double model_lo[kPdJointSpecCount] = {};
    double model_hi[kPdJointSpecCount] = {};
    try {
      model::ChainModel chain("models/crane_x7/crane_x7.ztk");
      model::JointMap map(chain);
      const model::ZvsTrajectory zvs(pd_track_path, map);
      pd_track_motion.emplace(
          model::SplineTrajectory::fromZvs(zvs, track.options));
      track.file_frames = zvs.frames();
      track.frame_dt_s =
          model::SplineTrajectory::evenSpacing(zvs.frameTimes());
      track.rest_frames = pd_track_motion->restFrames();
      track.motion = &*pd_track_motion;
      for (int j = 0; j < kPdJointSpecCount; ++j) {
        track.columns[j] = x7::gravity::trackColumn(*pd_track_motion, j);
        model_lo[j] = chain.jointMin(map.linkId(j));
        model_hi[j] = chain.jointMax(map.linkId(j));
      }
    } catch (const std::exception& e) {
      std::fprintf(stderr,
                   "x7_pd --track cannot use the recorded motion: %s\n",
                   e.what());
      return 1;
    }
    for (int j = 0; j < kPdJointSpecCount; ++j) {
      const char* name = kPdJointSpecs[j]->name;
      const std::string clearance = x7::gravity::trackClearanceRefusal(
          track.columns[j], model_lo[j], model_hi[j],
          elbow_pd::kTrackClearanceRad, "the model's", name);
      if (!clearance.empty()) {
        std::fprintf(stderr, "x7_pd --track refuses this motion: %s\n",
                     clearance.c_str());
        return 1;
      }
      const std::string speed = x7::gravity::trackSpeedRefusal(
          track.columns[j], track.speed_stop_rad_s, name);
      if (!speed.empty()) {
        std::fprintf(stderr, "x7_pd --track refuses this motion: %s\n",
                     speed.c_str());
        return 1;
      }
    }
    const double duration = track.columns[0].duration_s;
    const double needed = x7::gravity::trackNeededWindowS(
        x7::gravity::kTrackHomeMinS, duration);
    if (!(evaluation_window_s >= needed)) {
      const std::string given =
          evaluation_window_given
              ? "the " + evaluation_window_token + " s given"
              : "the default " + x7::gravity::shortestText(evaluation_window_s) +
                    " s";
      std::fprintf(stderr,
                   "x7_pd --track: this motion needs an evaluation window of "
                   "at least %s s (the %g s wait after the first ENTER, a "
                   "home move of at least %g s, the %g s rest, the motion's "
                   "%s s and %g s after it), more than %s\n",
                   x7::gravity::shortestText(needed).c_str(),
                   elbow_pd::kTrackStartDelayS, x7::gravity::kTrackHomeMinS,
                   elbow_pd::kTrackHomeRestS,
                   x7::gravity::shortestText(duration).c_str(),
                   elbow_pd::kTrackTailS, given.c_str());
      return 1;
    }
    if (!x7::gravity::sha256OfFile(pd_track_path, &track.sha256)) {
      std::fprintf(stderr,
                   "x7_pd --track cannot read the recorded motion's file to "
                   "hash it\n");
      return 1;
    }
    std::printf("track: %zu frames %g s apart (%.3f s with its rests), every "
                "arm joint's column; sha256 %s\n",
                track.file_frames, track.frame_dt_s, duration,
                track.sha256.c_str());
    for (int j = 0; j < kPdJointSpecCount; ++j) {
      const x7::gravity::TrackColumn& c = track.columns[j];
      std::printf("  %s: from %.2f to %.2f degrees (first %.2f, last %.2f), "
                  "peak speed %.4f rad/s, peak acceleration %.4f rad/s^2\n",
                  pdAllJointTitle(*kPdJointSpecs[j]).c_str(),
                  c.min_rad * 180.0 / M_PI, c.max_rad * 180.0 / M_PI,
                  c.first_rad * 180.0 / M_PI, c.last_rad * 180.0 / M_PI,
                  c.peak_speed_rad_s, c.peak_accel_rad_s2);
    }
  }
  const ReplyLoop loop = replyLoop();
  // Reply mode: the console the control thread writes its few lines on,
  // never blocking (common/operator_console.hpp). Set up before any bus
  // contact; a standard output it cannot write that way (a regular file,
  // whose write can wait on its storage, among them) refuses the run here.
  x7::OperatorConsole console;
  if (reply) {
    std::string why;
    if (!console.open(STDOUT_FILENO, &why)) {
      std::fprintf(stderr,
                   "--loop reply writes its console lines without ever "
                   "blocking and refuses this standard output: %s\n",
                   why.c_str());
      return 1;
    }
  }

  // Declared outside the try so every exit path drains the queue.
  std::unique_ptr<rtctrl::util::AsyncWriter> log;
  try {
    // EVERY session requires the approved vendor vector BEFORE any
    // bus contact (un-parking decision 2026-07-31): default-scale
    // adoption was DECLINED, so the repo default config remains the
    // known-failed all-1.0 float configuration — an un-parked
    // x7_float must not be runnable against it by accident. (The
    // gate began as feel-only — a review finding on torque held to
    // the outer deadline — and is now mode-independent.)
    {
      const auto probe = hw::Config::load(cli.config_path);
      // Not merely "< 1.0" (review finding: 0.999 is effectively the
      // failed calibration, and 0.5 would under-support): the APPROVED
      // vendor vector, within a fixed tolerance.
      if (const auto mismatch = x7::gravity::calibrationMismatch(probe)) {
        const auto& joint = probe.joints[mismatch->joint];
        std::fprintf(stderr,
                     "%s requires the APPROVED vendor "
                     "calibration (%.6f for this servo model); "
                     "joint '%s' carries %.6f — use "
                     "config/crane_x7_vendor_scale.toml\n",
                     prog, mismatch->expected, joint.name.c_str(),
                     mismatch->actual);
        return 1;
      }
    }
    // The log is REQUIRED and opened BEFORE any bus contact
    // (un-parking condition, review finding: "unique --log per
    // attempt" was stated but not enforced): an unlogged hardware
    // attempt and an accidental overwrite are both refused here.
    if (log_path.empty()) {
      std::fprintf(stderr,
                   "--log is REQUIRED: every %s attempt records "
                   "telemetry under a unique filename\n",
                   prog);
      return 1;
    }
    std::FILE* log_file = openFloatLogFile(log_path);
    if (log_file == nullptr) {
      if (errno == EEXIST) {
        std::fprintf(stderr,
                     "log file %s already exists — never overwritten; "
                     "use a unique --log filename per attempt\n",
                     log_path.c_str());
      } else {
        std::fprintf(stderr, "cannot open log file %s\n",
                     log_path.c_str());
      }
      return 1;
    }
    if (reply) {
      // 1000 rows/s (see replyLoop): the queue holds the whole session.
      rtctrl::util::AsyncWriter::Options log_options;
      log_options.capacity_bytes = loop.log_capacity_bytes;
      log = std::make_unique<rtctrl::util::AsyncWriter>(
          log_file, rtctrl::util::AsyncWriter::AdoptStream{}, log_options);
    } else {
      log = std::make_unique<rtctrl::util::AsyncWriter>(
          log_file, rtctrl::util::AsyncWriter::AdoptStream{});
    }
    if (reply) {
      // THREADS: the log's writer thread exists from here on, and it is
      // the only other thread of this process in reply mode (dxl::Port and
      // CraneX7 start none without the background cycle, which this loop
      // never starts). It was created under the normal policy and keeps
      // it. Only now may this thread take the real-time policy: a thread
      // created after it would inherit SCHED_FIFO and the CPU pin and
      // starve behind the busy-polling control loop (dropped log rows).
      // Applied before any bus contact, so a refusal never reaches the arm.
      if (!realtime.isDefault()) {
        std::string why;
        if (!rtctrl::util::applyRealtimePolicy(realtime, &why)) {
          std::fprintf(stderr, "real-time policy refused: %s\n",
                       why.c_str());
          return 1;
        }
        std::printf("control thread: %s\n",
                    rtctrl::util::describeRealtimeState(
                        rtctrl::util::currentRealtimeState())
                        .c_str());
      }
      if (realtime.priority == 0) {
        std::printf("WARNING: --loop reply without --rt-priority runs "
                    "under normal scheduling: its timing is not "
                    "representative of the arm's loop\n");
      }
    }
    // POSITION-mode session: activation holds the arm (goals snap to
    // the present posture) — no free-fall instant. The switch to
    // current mode below carries the calibrated gravity preload.
    // Reply mode arms the bounded Fast Sync Read at that activation.
    auto session = x7::openSession(
        cli, /*operating_mode_override=*/3, {},
        reply ? loop.session : hw::CraneX7::Options{});
    if (log != nullptr) {
      writeFloatLogHeader(*log, session.config, feel_mode,
                          demonstration_mode, duration_s,
                          evaluation_window_s, reply ? &loop : nullptr,
                          realtime, wrist_pd_app ? &pd_run : nullptr);
    }
    if (reply) {
      std::printf("loop: reply-paced (no host timer, nominal %.1f ms); "
                  "bounded Fast Sync Read (budget %.0f ms, guard %.0f "
                  "ms), motion-only with the full window every %.0f ms\n",
                  1e3 * loop.arm.nominal_period_s,
                  1e3 * std::chrono::duration<double>(
                            loop.session.bounded_read.budget)
                            .count(),
                  1e3 * std::chrono::duration<double>(
                            loop.session.bounded_read.guard)
                            .count(),
                  1e3 * loop.session.feedback_read.aux_interval_s);
    }
    std::printf("command_torque_scale:");
    for (const auto& joint : session.config.joints) {
      std::printf(" %.6f", joint.command_torque_scale);
    }
    std::printf("\n");

    model::ChainModel chain("models/crane_x7/crane_x7.ztk");
    model::JointMap map(chain);

    if (!session.arm->activate()) {
      std::fprintf(stderr, "position activation failed: %s\n",
                   session.arm->lastError().c_str());
      return 1;
    }
    x7::ShutdownGuard shutdown{*session.arm};
    // A refusal between the activation and the switch to current mode: the
    // arm is torqued in position mode by then, so the exit gives the
    // operator the same confirmation every other end gives (review
    // finding: this path returned without one, and a run sheet that says
    // "powered until RUN OVER" had nothing to wait for). On an unclean
    // shutdown the guard's SHUTDOWN FAULT is all that is printed.
    const auto refusedAfterActivation = [&shutdown]() {
      if (shutdown.run()) {
        std::printf("RUN OVER: the verified shutdown completed; torque is "
                    "off and the arm is limp\n");
      }
      return 1;
    };

    // Held posture — the preload's evaluation point.
    const auto fb = session.arm->lastFeedback();
    if (static_cast<int>(fb.size()) != model::kCanonicalDof) {
      std::fprintf(stderr, "held-posture read failed — aborting\n");
      return refusedAfterActivation();
    }
    // Refuse a float from inside the soft-limit margin band, as
    // x7_track does: the current gate would cut the gravity support in
    // one whole direction there.
    if (const auto violation = x7::gravity::startLimitViolation(
            fb, session.arm->softLimitLo(), session.arm->softLimitHi())) {
      std::fprintf(stderr,
                   "joint %zu is at %.3f rad, within its soft-limit "
                   "margin band [%.3f, %.3f] — reposition mid-range "
                   "and rerun\n",
                   violation->joint, violation->position, violation->lower,
                   violation->upper);
      return refusedAfterActivation();
    }
    // x7_pd --track: the motion's clearance once more, against the servo's
    // own soft limits (its position limit registers, read at the
    // activation, with the config's margin): refused as a posture outside
    // them is, before the switch to current mode.
    if (wrist_pd_app && pd_run.track && !pd_run.all) {
      const std::string clearance = x7::gravity::trackClearanceRefusal(
          pd_run.track_info.column, session.arm->softLimitLo()[pd_spec.joint],
          session.arm->softLimitHi()[pd_spec.joint],
          elbow_pd::kTrackClearanceRad, "the servo's", pd_spec.name);
      if (!clearance.empty()) {
        std::fprintf(stderr, "x7_pd --track refuses this motion: %s\n",
                     clearance.c_str());
        return refusedAfterActivation();
      }
    }
    // x7_pd --joint all --track: the same for every arm joint's column, in
    // canonical order, each against its servo's own soft limits.
    if (wrist_pd_app && pd_run.track && pd_run.all) {
      for (int j = 0; j < kPdJointSpecCount; ++j) {
        const std::string clearance = x7::gravity::trackClearanceRefusal(
            pd_run.track_info.columns[j], session.arm->softLimitLo()[j],
            session.arm->softLimitHi()[j], elbow_pd::kTrackClearanceRad,
            "the servo's", kPdJointSpecs[j]->name);
        if (!clearance.empty()) {
          std::fprintf(stderr, "x7_pd --track refuses this motion: %s\n",
                       clearance.c_str());
          return refusedAfterActivation();
        }
      }
    }
    // x7_pd --move: no direction is chosen here. The joint may be moved
    // before the release marker, so the observer chooses it from the
    // anchor the PD takes after the marker (and refuses the motion when
    // there is no room either way from there).

    // Calibrated gravity preload from the HELD posture, through THE
    // shared torque boundary (scale applied exactly once).
    const auto preload = x7::gravity::gravityPreload(
        session.config, chain, map, fb);
    // ORDER AROUND TORQUE in reply mode: no background thread retransmits
    // the preload after the switch, and the servos' Bus Watchdog (100 ms)
    // stops them once no instruction packet arrives. So the arm (no bus
    // access until its first read), the controller and the observer are
    // built and the operator is told BEFORE the switch. Between the
    // switch's return and the first read there is only the arm's
    // activation (no bus traffic) and the runner's setup: no output, no
    // file I/O. The grid loop builds its arm after the switch, as before
    // (its thread starts retransmitting the preload at once); only its
    // instructions moved before the switch, with the release protocol.
    ReleaseMarker marker;
    std::optional<arm::ReplyPacedArm> reply_arm;
    std::optional<arm::GravityComp> reply_controller;
    std::optional<arm::JointPd> reply_pd;  // x7_pd's controller
    arm::Controller* reply_control = nullptr;
    std::optional<FloatLogObserver> reply_observer;
    if (reply) {
      reply_arm.emplace(*session.arm, loop.arm);
      reply_observer.emplace(log.get(), &marker, &session.config, feel_mode,
                             duration_s, evaluation_window_s, &console);
      if (wrist_pd_app && pd_run.all) {
        // x7_pd --joint all: every arm joint under the PD, each with its
        // soft limits and, with a track, its first frame
        reply_pd.emplace(chain, map);
        configurePdAll(*reply_pd, pd_run);
        double lo[kPdJointSpecCount];
        double hi[kPdJointSpecCount];
        for (int j = 0; j < kPdJointSpecCount; ++j) {
          lo[j] = session.arm->softLimitLo()[j];
          hi[j] = session.arm->softLimitHi()[j];
        }
        reply_observer->attachPdAll(&*reply_pd, lo, hi);
        if (pd_run.track) {
          const PdTrack& track = pd_run.track_info;
          double first[kPdJointSpecCount];
          for (int j = 0; j < kPdJointSpecCount; ++j) {
            first[j] = track.columns[j].first_rad;
          }
          reply_observer->attachTrackAll(track.motion, first,
                                         track.columns[0].duration_s,
                                         track.speed_stop_rad_s);
        }
        reply_control = &*reply_pd;
      } else if (wrist_pd_app) {
        reply_pd.emplace(chain, map);
        configurePd(*reply_pd, pd_run);
        reply_observer->attachPd(&*reply_pd, pd_run.spec, pd_run.move,
                                 session.arm->softLimitLo()[pd_spec.joint],
                                 session.arm->softLimitHi()[pd_spec.joint]);
        if (pd_run.step()) {
          reply_observer->attachStep(pd_run.step_sign, pd_run.lift_only);
        }
        if (pd_run.track) {
          const PdTrack& track = pd_run.track_info;
          reply_observer->attachTrack(track.motion, track.column.first_rad,
                                      track.column.duration_s,
                                      track.speed_stop_rad_s);
        }
        if (pd_run.breakaway()) {
          reply_observer->attachProbe(pd_run.breakaway_sign,
                                      pd_run.breakaway_ceiling_nm,
                                      pd_run.breakaway_legs);
        }
        reply_control = &*reply_pd;
      } else {
        reply_controller.emplace(chain, map);
        reply_control = &*reply_controller;
      }
    }
    // Both loops: the operator reads the whole protocol before any torque
    // in current mode.
    if (wrist_pd_app && pd_run.all) {
      printInstructionsAll(duration_s, evaluation_window_s, pd_run);
    } else {
      printInstructions(reply, feel_mode, demonstration_mode, duration_s,
                        evaluation_window_s,
                        wrist_pd_app ? &pd_run : nullptr);
    }
    std::printf("switching to current mode in place (calibrated gravity "
                "preload armed)...\n");
    // Everything stdio holds goes out now, before the switch. In reply
    // mode the console lines are written past stdio, and must never
    // overtake buffered text (stdout to a pipe is fully buffered); nothing
    // is printed between the switch and the first cycle.
    std::fflush(stdout);
    if (!session.arm->switchToCurrentModeWithPreload(preload)) {
      std::fprintf(stderr, "mode switch failed: %s\n",
                   session.arm->lastError().c_str());
      // Two distinct hardware states: a PRE-sequence refusal (state
      // read, clipped/gated preload) leaves the arm ACTIVE and HELD in
      // position mode — deactivate and verify; a mid-sequence failure
      // has already best-effort released it, but that release may be
      // unconfirmed (its error says).
      if (session.arm->activated()) {
        // "deactivated" only when the verified shutdown actually
        // SUCCEEDED — a false reassurance after a SHUTDOWN FAULT
        // could send the operator toward a still-torqued arm (review
        // finding); on failure the guard has already reported the
        // fault and silenced the bus.
        if (shutdown.run()) {
          std::fprintf(stderr, "the switch was refused before any "
                               "torque-off; the arm has been "
                               "deactivated\n");
        }
      } else if (shutdown.run()) {
        // The verified shutdown repeats every stop write and checks it
        // (review finding: "released the arm" was printed even when a
        // torque-off write of the switch's own release had failed).
        std::fprintf(stderr, "the switch failed mid-sequence; the verified "
                             "shutdown then confirmed the arm limp (zero "
                             "current and torque off on every servo) — "
                             "check it before rerunning\n");
      } else {
        // The guard has printed the SHUTDOWN FAULT instructions and
        // silenced the bus.
        std::fprintf(stderr, "the switch failed mid-sequence and the arm's "
                             "state is NOT confirmed: treat it as possibly "
                             "torqued (see the SHUTDOWN FAULT above)\n");
      }
      return 1;
    }
    for (auto& joint : session.config.joints) joint.operating_mode = 0;

    arm::RunReport report;
    bool ran = false;
    x7::ArmEndState arm_end;
    arm::ReplyPacedArm::Stats loop_stats;
    arm::ReplyPacedArm::Stop loop_stop = arm::ReplyPacedArm::Stop::kNone;
    bool clean = false;
    PdOutcome pd_outcome;  // x7_pd only
    ProbeOutcome probe_outcome;  // x7_pd --breakaway only
    if (reply) {
      // Already active: begins the inline cycles, with no bus traffic.
      if (!reply_arm->activate()) {
        std::fprintf(stderr, "reply-paced loop start failed: %s\n",
                     session.arm->lastError().c_str());
        shutdown.run();
        return 1;
      }
      // x7_pd --breakaway: the servos' temperatures before the first cycle
      // (on this thread; the "# servo_temperature_c:" line's start).
      std::array<double, model::kCanonicalDof> probe_temp_start{};
      const bool probe_temp_start_taken =
          pd_run.breakaway() &&
          servoTemperatures(*session.arm, &probe_temp_start);
      ran = arm::run(*reply_arm, *reply_control, duration_s,
                     &*reply_observer, &report, loop.policy);
      arm_end = x7::captureArmEnd(*session.arm);
      loop_stats = reply_arm->stats();
      loop_stop = reply_arm->stop();
      clean = shutdown.run();
      if (wrist_pd_app && pd_run.all) {
        pd_outcome = pdOutcomeAll(*reply_pd, pd_run, *reply_observer);
      } else if (wrist_pd_app) {
        pd_outcome = pdOutcome(*reply_pd, pd_run, *reply_observer);
      }
      if (pd_run.breakaway()) {
        probe_outcome = probeOutcome(*reply_observer, pd_run);
        probe_outcome.temp_start_taken = probe_temp_start_taken;
        probe_outcome.temp_start = probe_temp_start;
        probe_outcome.temp_end_taken =
            servoTemperatures(*session.arm, &probe_outcome.temp_end);
      }
      // The outcome, after the release: queued in memory like the rows.
      if (log != nullptr) {
        (void)appendReplyFooter(*log, loop_stats, loop_stop, report, marker,
                                *reply_observer);
        if (wrist_pd_app && pd_run.all) {
          // x7_pd --joint all: the PD's lines, then the motion stop's
          (void)appendPdSummaryAll(*log, pd_outcome);
          if (pd_run.track) (void)appendTrackSummaryAll(*log, pd_outcome);
          (void)appendMotionStopSummary(*log,
                                        reply_observer->motionEnvelope());
        } else if (wrist_pd_app) {
          (void)appendPdSummary(*log, pd_outcome);
          if (pd_run.lift_only) {
            (void)appendPdLift(*log, pd_outcome, pd_run.step_sign);
          }
          if (pd_run.track) (void)appendTrackSummary(*log, pd_outcome);
          if (pd_run.breakaway()) {
            (void)appendProbeSummary(*log, probe_outcome);
            (void)appendServoTemperature(*log, probe_outcome);
          }
          (void)appendMotionStopSummary(*log,
                                        reply_observer->motionEnvelope());
        }
      }
    } else {
      arm::RealArm robot(*session.arm);
      if (!robot.activate()) {  // already active: starts the thread,
                                // which retransmits the preload
        std::fprintf(stderr, "thread start failed: %s\n",
                     session.arm->lastError().c_str());
        shutdown.run();
        return 1;
      }
      if (wrist_pd_app) {
        Reporting<arm::JointPd> controller(chain, map);
        configurePd(controller, pd_run);
        FloatLogObserver observer(log.get(), &marker, &session.config,
                                  feel_mode, duration_s, evaluation_window_s);
        observer.attachPd(&controller, pd_run.spec, pd_run.move,
                          session.arm->softLimitLo()[pd_spec.joint],
                          session.arm->softLimitHi()[pd_spec.joint]);
        if (pd_run.step()) {
          observer.attachStep(pd_run.step_sign, pd_run.lift_only);
        }
        ran = arm::run(robot, controller, duration_s, &observer, &report);
        arm_end = x7::captureArmEnd(*session.arm);
        clean = shutdown.run();
        pd_outcome = pdOutcome(controller, pd_run, observer);
        // After the rows, queued like them: the grid log's last lines.
        if (log != nullptr) {
          (void)appendPdSummary(*log, pd_outcome);
          if (pd_run.lift_only) {
            (void)appendPdLift(*log, pd_outcome, pd_run.step_sign);
          }
          (void)appendMotionStopSummary(*log, observer.motionEnvelope());
        }
      } else {
        ReportingGravityComp controller(chain, map);
        FloatLogObserver observer(log.get(), &marker, &session.config,
                                  feel_mode, duration_s, evaluation_window_s);
        ran = arm::run(robot, controller, duration_s, &observer, &report);
        arm_end = x7::captureArmEnd(*session.arm);
        clean = shutdown.run();
      }
    }
    // Drains the queued rows: file I/O only after the arm is released.
    const bool log_ok = log == nullptr || log->close();
    // Verdict. Normal mode: a completed evaluation window or the
    // operator's own end of the run (the second ENTER) is success, and
    // ONLY a completed window can be acceptance evidence (review finding:
    // a ran-based form could print "done" after a marker whose window the
    // outer deadline truncated). Feel-check: success is the marker
    // followed by the session reaching its outer deadline. Marker timeout
    // and runner failure abort in both modes. x7_pd: a run the motion stop
    // ended is unsuccessful, even when the operator's end press came in the
    // same cycle.
    const bool success_pending =
        !marker.motionStopped() &&
        (feel_mode ? (ran && marker.released && !marker.marker_timeout)
                   : (marker.window_complete || marker.operator_end));
    // Any attempt that did not succeed says why the run ended. A
    // completed window also ends the run through the observer, so the
    // runner's result alone cannot decide this. The reply loop has no
    // background CycleStats; its own summary follows in every case.
    if (!success_pending) {
      if (reply) {
        x7::printRunEndReason(report, arm_end);
      } else {
        x7::printRunEnd(report, arm_end);
      }
    }
    if (reply) {
      // Ordinary stdio output again, now that the arm has been released.
      printReplySummary(loop_stats, loop_stop, report, loop.policy,
                        session.port ? &session.port->boundedReadStats()
                                     : nullptr);
    }
    if (pd_run.breakaway()) {
      printProbeSummary(probe_outcome, pd_outcome, pd_run);
    } else if (wrist_pd_app && pd_run.all) {
      printPdSummaryAll(pd_outcome, pd_run);
    } else if (wrist_pd_app) {
      printPdSummary(pd_outcome, pd_run);
    }
    if (!clean) {
      std::printf("SHUTDOWN FAULT (run %s)\n",
                  success_pending ? "done" : "ABORTED");
      return 1;
    }
    // A reader that sees READY late sees this after it.
    std::printf("RUN OVER: the verified shutdown completed; torque is off "
                "and the arm is limp\n");
    // x7_pd: the motion stop's closing block (an unsuccessful run: exit
    // status 1 below, as every other unsuccessful end); a failed log write
    // is still reported after it.
    if (marker.motionStopped()) {
      printMotionStopEnd(marker, log_path, log_ok, pd_run.breakaway());
    }
    if (!log_ok) {
      std::printf("LOG INCOMPLETE: writing %s failed — the telemetry of "
                  "this attempt is not complete (void attempt)\n",
                  log_path.c_str());
      return 1;
    }
    if (marker.motionStopped()) return 1;
    if (marker.marker_timeout) {
      if (!marker.ready) {
        std::printf("standard input never went quiet (keys or data kept "
                    "arriving, or the terminal could not be read): READY "
                    "was never issued and no key was accepted\n");
      }
      std::printf("NO release marker within %.0f s — aborted test "
                  "(void attempt, arm deactivated)\n",
                  kMarkerDeadlineS);
      return 1;
    }
    if (feel_mode) {
      if (success_pending) {
        std::printf("feel-check session complete (marker at %.2f s; "
                    "NOT acceptance evidence) — done\n",
                    marker.t_released);
        return 0;
      }
      std::printf("ABORTED\n");
      return 1;
    }
    if (marker.operator_end) {
      // The operator's command, not a completed window: never acceptance
      // evidence, whatever the run mode.
      std::printf("run ended by the operator at t=%.2f s, %.2f s after the "
                  "release marker (marker at %.2f s; NOT acceptance "
                  "evidence) — done\n",
                  marker.t_end, marker.t_end - marker.t_released,
                  marker.t_released);
      return 0;
    }
    if (marker.window_complete) {
      if (demonstration_mode) {
        std::printf("demonstration window complete (marker at %.2f s; "
                    "NOT acceptance evidence) — done\n",
                    marker.t_released);
      } else {
        std::printf("evaluation window complete (marker at %.2f s) — "
                    "done\n",
                    marker.t_released);
      }
      return 0;
    }
    if (marker.released) {
      std::printf("evaluation window INCOMPLETE (marker at %.2f s, "
                  "run ended before marker + %.1f s) — aborted "
                  "attempt\n",
                  marker.t_released, evaluation_window_s);
      return 1;
    }
    std::printf("ABORTED\n");
    return 1;
  } catch (const std::exception& e) {
    std::fprintf(stderr, "error: %s\n", e.what());
    return 1;
  }
}
