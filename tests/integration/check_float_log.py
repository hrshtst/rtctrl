"""Validates an x7_float --log CSV: the event-semantics and scale
headers, the column contract, numeric/Boolean well-formedness with
finiteness for every declared column, acceptance on every submission,
applied telemetry becoming and staying valid after startup, the STRICT
pre-submission sequencing invariant, the signed feedback-to-apply
offset's self-consistency, and the release-marker column (monotone
0 -> 1).

Two column contracts are admitted: v1 (11 shared + 7 per joint — the
pre-instrumentation format of every archived 2026-07-30 session) and
v2 (v1 plus operator_event and per-joint goal_cnt/present_cnt — the
reviewer-directed notch-correlation instrumentation; every log the
current binary writes). On v2 the added invariants are enforced:
operator_event STRICTLY after the release-marker row (the transition
row itself is rejected), and both raw-count columns consistent with
their SI torque columns through the nominal torque constant and the
2.69 mA LSB (half a count plus print-rounding tolerance).

With --gate-free (docs/records/history.md gravity calibration, disposition revision
2026-07-31): any gate event on ANY axis fails validation — the next
instrumented j1 notch-correlation session is VOID on one, because a
cross-axis gate discontinuity (j3 zeroing ~1 Nm during the archived
j1 session) is a plausible confounder for the felt notch.

With --vendor (docs/records/history.md gravity calibration M-GC1/M-GC2), the current
10-second acceptance protocol is required. With --demo, a non-default
5..50-second demonstration protocol is required and can never validate
as acceptance. Both additionally require the vendor-equivalent scales,
a released transition, marker-anchored termination at the declared
evaluation_window_s, and tau_applied == scale * tau_request on every
applied row. The archived five-second acceptance protocol remains valid
only through --legacy --vendor.

With --operator-end (added to --vendor or --demo), the run is one the
operator ended with a second ENTER before its evaluation window completed
(x7_float, both loops, since 2026-11-29): the last row, and only that row,
carries operator_event, at least 1 s after the marker (the app ignores an
earlier press) and before the window's end. Such a log is NEVER acceptance
evidence: --vendor and --demo without the flag refuse a log whose last row
carries operator_event, and with the flag the summary says so.

A reply-paced log (x7_float --loop reply: its header carries
"# loop: reply") is NEVER M-GC3 evidence, whose acceptance was defined at
100 Hz: every mode above refuses it, and only --reply validates it (on its
own; --gate-free may be added). --reply refuses a log without that line and
checks, besides the structural checks above and the header contract of its
declared run_mode: the vendor scales; the "# reply_loop:" parameter line;
the "# reply_paced: key=value ..." footer, consistent with the rows (row
count, cycle count by end reason, failure counts by end reason, first and
last feedback stamps, largest interval); feedback_seq and submitted_seq
strictly +1 per row and feedback_time strictly increasing; the applied
record on each row is exactly the previous row's submission, and its
torque is scale * that row's request on every joint the limiter left alone;
the marker outcome the footer reports (completed window, marker timeout,
the operator's end of the run, feel-check deadline); why the arm stopped
(stop=, consistent with the end and the refusal counters); and the
operator's release protocol: released is never set on the first row (keys
typed before the run was live are discarded there); outside a feel-check
the only operator_event is the operator's end of the run, on the last row
of a run whose footer says operator_end=1, at least 1 s after the marker;
and no more console lines were dropped than the run wrote (READY, the
marker's acknowledgement, one per ignored press, one per feel-check event
mark).

A wrist-PD log (x7_pd: its header says "# run_mode: wrist-pd") is evidence
of no float protocol: every mode above refuses it, and only --pd validates
it (on its own; --gate-free may be added). --pd refuses any other log and
reads the loop from the header itself. A reply-paced PD log gets every
--reply check above; a grid-paced one the demonstration checks (vendor
scales, a declared window other than 10 s, the run's end at that window
after the marker) except that, as with --reply, the run's end may also be
the operator's (the second ENTER, on the last row, accepted and reported
as such) or the marker timeout (no marker, the run ended at the 8 s
deadline: a void attempt, reported as such). On both loops every applied
record is paired with the submission it names (applied_seq) and its
torque is scale * that request on every joint the limiter left alone, and
the PD's own contract holds: the "# pd:" line matches the wrist_pd tuning
table (crane_x7_tuning.hpp) for its level; the five columns pd_q_ref,
pd_dq_ref, pd_v, pd_tau, pd_clamped follow the per-joint columns, finite,
pd_clamped 0 or 1; pd_tau is the declared law (gains, ramp, cap) applied to
the row's own q6, reference and velocity estimate, within print precision,
never above the cap, and pd_clamped says when the cap acted; a hold keeps
the reference at the anchor; a move keeps it there until 2 s after the
marker, then follows the declared minimum-jerk motion out and back (within
anchor..anchor + amplitude, the speed within the peak) and is back at the
anchor once the motion is over; the final "# pd_summary:" line agrees with
the rows (clamped count, whether and when the motion started). Where the
anchor is depends on the header's generation:
  * anchor at start (no "anchor" key on the "# pd:" line: the logs of the
    wrist sittings of 2026-11-30, without the velocity-estimate keys in the
    first, with them in the second): the first row's feedback torque is 0
    and its reference is that row's q6 (the anchor), the gains ramp in from
    t = 0, and amplitude_rad is the signed amplitude of the motion;
  * anchor at release ("anchor=release", always with the velocity-estimate
    keys): the PD engages at the sample after the release marker. Every
    row up to and including that engaging row (the first after the marker
    row) has no feedback (pd_tau, pd_clamped and pd_dq_ref 0) and its own
    q6 as the reference; the engaging row's q6 is the anchor, the summary's
    engage_t is its t, and the gains ramp in from engage_t. Without a
    marker the PD never engages (engaged=0, no feedback on any row, no
    motion). amplitude_rad is the motion's magnitude: the direction is
    chosen at the engaging row from the anchor and the soft limits, the
    signed amplitude started is the summary's move_amplitude, and a motion
    with too little room either way, or from an anchor outside the soft
    limits, is refused (move_refused=1, the reference stays at the anchor;
    the log does not say which of the two it was); a move run whose PD
    engaged on a logged row either started or refused its motion, never
    both. The summary's
    limiter_clamped_rows and limiter_gated_rows count the rows on which
    clamped6 and gated6 are set;
  * motion stop (anchor=release and a "# motion_stop:" line right after
    the "# pd:" line; the newest generation, both joints): the header line
    declares the stop's limits, which must be the constants of
    apps/gravity/motion_envelope.hpp (displacement_rad=0.523599,
    speed_rad_s=2, speed_window_s=0.05, joints=0-6, from=release), and a
    "# motion_stop_summary:" line follows the "# pd_summary:" line as the
    log's last. The envelope is recomputed from the rows as
    motion_envelope.hpp computes it: anchored at the engaging row, each
    later row's displacement of joints 0..6 from it, and its speed over the
    newest earlier row at least one window back (times from the
    feedback_time stamps), within print rounding. stopped=0: no row trips;
    stopped=1: no row trips before the last, and the last row trips with
    the summary's kind, joint and value (its t is that row's); armed is
    whether the PD engaged on a logged row; the largest displacement and
    speed per joint agree with the rows. A run the motion stop ended is a
    valid log of an unsuccessful run, as a marker timeout is: it validates,
    and the summary line says the motion stop ended it.
An elbow-PD log (x7_pd --joint elbow: "# run_mode: elbow-pd") is read the
same way against the elbow's table (rtctrl::arm::tuning::elbow_pd: joint 3,
its own ladder, amplitude and peak speed, no velocity hysteresis at a
ladder level); it
exists only on the reply-paced loop and in the newest generation, and every
mode but --pd refuses it as the wrist's is refused. Every PD check above
reads the selected joint's columns (q3, clamped3 and gated3 on the elbow).
x7_pd runs on every arm joint (--joint pan, tilt, twist, elbow, forearm,
flex or wrist: joints 0 to 6, "# run_mode: <name>-pd"). The five joints
other than the wrist and the elbow have no gain ladder, no --move and no
probe: their logs say level=A only, exist only
on the reply-paced loop and in the newest generation, and every mode but
--pd refuses them as the wrist's is refused. Every log is read against its
run mode's joint (the "# pd:" line's joint must be that joint) and that
joint's columns (q0 on the pan, q3, clamped3 and gated3 on the elbow).
A PD log may say level=A (x7_pd --level A: candidate A, the joint's row of
arm_pd::kJoints, ARM_PD_JOINTS here: one setting outside any ladder with its
own cap): accepted on every joint, with exactly that row's kp, kd and cap
(kp=8 kd=0.25 cap_nm=1 on the elbow) and motion=hold, step or track (refused
with other gains or another cap, with motion=move, or on the grid loop), and
checked as a ladder log with A's gains and with A's cap wherever the
ladder's applies (the law recomputed, pd_tau never above it, pd_clamped
when it acted). A log of a joint without a ladder at any other level is
refused. The summary line names the setting: "elbow PD candidate A
verified" where a ladder log says "elbow PD level N verified".
With x7_pd --gains (candidate A's figures set for one run) the "# pd:" line
ends with gains=own (its last key, after ref_grid_rad and lift_only when
they are there; absent without the option, and such logs are checked
exactly as before):
accepted at level=A only. The joint ran with its own gains: kp, kd and
cap_nm, and in a track log the "# track:" line's ff_friction_nm,
effort_limit_nm and (when the line declares them) ff_load_lift and
ff_load_lower, need not be the row's but must lie within the option's
bounds (PD_GAIN_LIMITS, mirroring arm_pd::kGainLimits: on the four large
joints kp 1 to 40, kd 0.05 to 1, cap 0.1 to 3, friction 0 to 1, an
effort limit of at most 4 Nm and load shares 0 to 0.6; on the three small
ones 1 to 20, 0.05 to 0.5, 0.1 to 1, 0 to 0.2 and 1.5, and the load
shares not offered: 0), a track log's effort limit at least its
cap, and at least one of them must differ from the row (refused
otherwise; the row's load shares are 0). Every check and replay then uses
the declared values, and the
summary line says "pan PD with its own gains (kp=8 kd=0.125 cap_nm=1;
candidate A: kp=8 kd=0.25 cap_nm=1) verified" in place of "candidate A
verified".
A candidate-A log may also say motion=step (x7_pd --level A --step: one
reference step, the joint's own size, arm_pd::kJoints' step_rad, 8 s after
the marker, elbow_pd::kCandidateAStepDelayS, shared by every joint):
accepted at level=A only (refused at a ladder level), with exactly the
joint's amplitude_rad (0.174532925, 10 degrees, on the four large joints;
0.0872664626, 5 degrees, on the forearm twist, the wrist flex and the
wrist rotation; unsigned) and move_delay_s=8.
With x7_pd --rest-on-grid the "# pd:" line also carries ref_grid_rad (one
encoder count, 2 pi / 4096; the key is absent without the option): at
level=A only, in a hold or a step. The stepped reference is then the
anchor plus the step rounded to a whole number of counts.
With x7_pd --lift-only the "# pd:" line also carries lift_only=1 (the
line's last key, or the last but one before gains=own, so after
ref_grid_rad; 1 its only value; the key is absent without the option, and
such logs are checked exactly as before): on a step log (motion=step) of
the shoulder tilt (joint 1) only, refused on any other joint and with any
other motion. The step must then lift the arm against gravity
(include/rtctrl/arm/joint_pd.hpp's stepIsLift, lift_holds here: a positive
step needs a reading < 0 and a gravity term > 0, a negative step a reading
> 0 and a gravity term < 0, both strictly), decided twice: at the
engagement (x7_pd: refused, move_refused=1, when not a lift) and again at
the step's time (JointPd, in the update that would take it, once the rest
check passed: dropped, move_refused=3, when not a lift then). Such a log
has exactly one "# pd_lift:" line, right after the "# pd_summary:" line
(refused without lift_only=1, and missing with it), with exactly the keys
engage_checked engage_q_rad engage_tau_g_nm engage_lift step_checked
step_q_rad step_tau_g_nm step_lift sign in that order: each decision's
reading [rad] and gravity term [Nm] at full precision (%.17g), its result,
and the step's sign (+1 or -1, move_amplitude's once set; the only record
of it for a step refused at the engagement). A decision not evaluated
says checked=0 with 0, 0 and 0 (at the engagement: the PD never engaged
on a row, or the room refused first; at the step's time: refused at the
engagement, dropped as not at rest, or pending when the run ended), and
every evaluated result must be lift_holds on its own logged values, which
decide it (the rows cannot, within their print of zero). The values are
tied to the row each decision was made on within the rows' print only:
the reading to that row's q1 (%.6f: 5e-7 rad), the gravity term to its
tau_request1 - pd_tau (both %.4f: 1e-4 Nm); the engagement's to the
engaging row, the step's time's to the deciding row (a taken step's first
stepped row; for move_refused=3 a row that may decide it by the rest
check's replay below, the check passing there). And: not a lift at the
engagement is move_refused=1, a lift there never is, and a step set was a
lift there; a step taken was evaluated at its time and was a lift; one
dropped as not a lift (move_refused=3, with lift_only=1 only, never with
move_started=1) was evaluated, was not a lift, its rest check passes on
its deciding row, and its reference is the anchor on every row;
move_refused=1 or 2 and a step pending at the end were not evaluated at
the step's time. The summary line then adds "lift only: a lift at the
engaging row (q1 ... degrees, gravity term ... Nm), a lift at the step's
time (q1 ..., ...)" with the logged values (NOT a lift, or not evaluated
at the engagement or at the step's time, as the line says).
The summary records the step in the move's keys. Refused at the
engagement: move_refused=1 (no room on the step's side at the anchor, the
anchor outside the soft limits, or with lift_only=1 not a lift),
move_t0=-1 and move_amplitude=0. Otherwise, once
the PD engaged on a logged row, the step is set: move_t0 8 s after the
marker and |move_amplitude| = the joint's step (the sign is the operator's
choice), and JointPd's rest check decides it at the first update after
move_t0: taken (move_started=1) only when every reading of the elbow in the
0.5 s up to and including that update lay within 1 encoder count of the
anchor's (elbow_pd::kCandidateAStepRestCounts, kCandidateAStepRestS),
otherwise dropped as not at rest (move_refused=2), and with lift_only=1
at rest but not a lift then (move_refused=3, move_t0 and move_amplitude
as for 2); move_started=0 and move_refused=0 with the step set when the
run ended before that update. move_refused=2 is refused on a log that is
not a step log and together with move_started=1. A refusal at the
engagement (move_refused=1) is not recomputed: the soft limits are not in
the log (with lift_only=1 the "# pd_lift:" line says whether the lift
refused it, engage_lift=0, or the room did, engage_checked=0). The
rest check is recomputed from the rows as JointPd makes it: the deciding
row is the first whose run time is after move_t0, the window every row
whose run time is within 0.5 s before it, its own included (one row per
update; run times by the feedback stamps, printed to the microsecond), and
each reading in counts from the engaging row's (whole counts: the band is
1.5 counts in rad); the step must be taken (in force from the deciding row)
when every reading in the window lies within the band and must not be
taken otherwise, the outcome accepted either way only where it depends on
a row within the stamps' rounding of the step time or of the window's
start. The reference is recomputed as JointPd takes it: the anchor on
every row through the step time (the marker's run time + 8 s), anchor + the
signed move_amplitude from the first row after it on, and never back (a row
within the stamps' rounding of the step time may be either); with the step
refused, dropped or not yet decided, the anchor on every row; pd_dq_ref 0
throughout; and the law with A's cap on every row. The summary line says
"step of +0.174533 rad at t=... s" (or "step refused", "step not taken (not
at rest: N counts away)" with N the deciding row's distance from the
anchor in counts, "step not taken (not a lift at its time)", "step never
started") where a move says "move of ...".
A candidate-A log may also say motion=track (x7_pd --level A --track: the
joint follows its column of a recorded motion after a home move,
JointPd::startTrack, on the reply-paced loop only; refused at a ladder
level). Its
rows carry nine more columns after the PD's (pd_ddq_ref, pd_ff_model,
pd_ff_rotor, pd_ff_friction, pd_tau_ff, pd_ff_clamped, pd_tau_applied,
pd_effort_clamped, pd_track_state), a "# track:" line comes right after the
"# pd:" line, and a "# track_summary:" line right before the
"# motion_stop_summary:" line; a log of any other motion carrying either
line is refused. Every figure is compared within its own print (%.9g on the
header lines, %.9f for pd_tau and the track's torques and acceleration,
%.6f for positions, speeds, stamps and the summary's times; run times from
the feedback stamps, 1 us), and a comparison that print cannot decide may
fall either way. --pd checks, besides everything above (A's gains, cap and
law on every row):
  * the "# track:" line: its keys in order, the file's SHA-256 as 64
    lowercase hex digits, frames a whole number of at least 2, every other
    figure finite; duration_s the spline's, (frames - 1 + 2 rest_frames) x
    frame_dt_s / speed; min_rad <= first_rad, last_rad <= max_rad; the
    settings those of elbow_pd's kTrack* constants (shared by every joint),
    SplineTrajectory's option defaults and TrackFeedforward's blend, and
    the feedforward's rotor inertia, friction level and bound and the
    effort limit the joint's own (ARM_PD_JOINTS; the elbow's earlier
    friction level, 0.5 Nm, still accepted on the elbow; with gains=own the
    friction level and the effort limit the run's own, within
    PD_GAIN_LIMITS, the effort limit at least the cap); speed_stop_rad_s (the
    run's) within [0.5, 4] with peak_speed_rad_s at most half of it; and
    the window at least the CLI's shortest (3 + 0.2 + 1 + duration_s + 1 s).
    The line's last two keys, ff_load_lift and ff_load_lower (the friction
    level's shares of the gravity term while the reference lifts and while
    it lowers, JointPd::TrackFeedforward's load_lift and load_lower), are
    declared by logs since 2026-12-09: both or neither (a log without them
    predates them and means 0 for both), each 0 without gains=own and
    within PD_GAIN_LIMITS with it (0 to 0.6 on the four large joints, 0 on
    the three small ones).
    On the "# pd:" line amplitude_rad is max_rad - min_rad, peak_speed_rad_s
    the track's and move_delay_s 3; the "# pd_summary:" line's move keys stay
    at their no-motion values. The "# motion_stop:" line follows the track's
    and says displacement_rad=none (refused in any other log) and
    speed_rad_s the track's speed stop, and the motion stop is recomputed
    with no displacement limit and that speed limit;
  * pd_track_state, from 0 to 7: 0 through the engaging row (with every
    track column 0 there); with the track set, 1 on the next row and then
    only 1 -> 2 (the first row after t_start, the marker's run time + 3 s),
    2 -> 3 (from t_start + home_T) or 2 -> 7, 3 -> 4 or 3 -> 6 (from
    t_start + home_T + 1 s), 4 -> 5 (from the motion's duration after its
    first row, or on a bad sample) or 4 -> 7; 5, 6 and 7 are final; a track
    refused or not set is 0 on every row;
  * the reference: the anchor at rest in states 0 and 1; the minimum-jerk
    home move recomputed in state 2 (from the anchor, first_rad and home_T,
    within its peaks); first_rad at rest in state 3 and on the motion's
    first row; in state 4 within [min_rad, max_rad] and the peak speed, and
    no farther from the row before than that speed allows (the spline may
    pass the app's 1 ms grid figures between grid points, bounded from
    peak_accel_rad_s2 and the frame spacing); last_rad at rest in state 5
    (with bad_sample=1, the last tracking row's reference); the entry row's
    own reading, at rest, in states 6 and 7;
  * the torques: pd_tau the law within the positions' and speeds' print
    times the gains; the feedforward 0 in states 0 and 1 and its three terms
    0 in states 3, 5, 6 and 7; pd_ff_rotor = ff_rotor_kgm2 x pd_ddq_ref,
    pd_ff_friction = level x tanh(pd_dq_ref / ff_blend_rad_s) with the
    level ff_friction_nm (a log without the load shares, or with both 0:
    checked exactly as before them) or ff_friction_nm + share x |gravity|,
    the gravity term the row's tau_request<j> - pd_tau_applied (one %.4f
    and one %.9f rounding) and the share ff_load_lift when pd_dq_ref x
    gravity > 0 (the reference lifts), else ff_load_lower; where the print
    cannot decide that sign (pd_dq_ref printed 0, or the gravity term
    within its rounding of 0), either share is accepted;
    pd_tau_ff the three terms' sum bounded at ff_limit_nm, times the gain
    ramp, with pd_ff_clamped when the bound acted; pd_tau_applied = pd_tau +
    pd_tau_ff bounded at effort_limit_nm while a track exists, with
    pd_effort_clamped when it acted; and the joint's request = gravity +
    pd_tau_applied as far as the log allows: the gravity term is not
    logged, so tau_request3 (on the elbow) - pd_tau_applied must be one
    value (within two
    %.4f and two %.9f roundings) on every row of the same printed posture
    q0..q7 (whole encoder counts: the same reading), the held row 1 left
    out. pd_ff_model itself is not recomputed (no model here);
  * the arrival watch and the loss watch recomputed from the rows: the
    deciding row goes to 4 only when no watched reading (state 3 rows from
    t_start + home_T + 0.5 s, and the deciding row) lay more than 5 degrees
    from first_rad or read a velocity estimate above 0.5 rad/s, and to 6
    otherwise; a row stays in 2 or 4 only while the joint has not been more
    than 20 degrees off its reference on every update for 0.5 s (the run of
    such errors survives the rest between the two), and a row enters 7
    only at the end of such a run;
  * the "# track_summary:" line against the rows: set and refused (refused=2
    when the home move from the anchor, the rest, the motion and the tail
    need more than the window, recomputed; refused=1, the anchor outside the
    soft limits, cannot be: the limits are not logged; set=0 refused=0 with
    an engaging row is the controller's own refusal, accepted and named),
    state the last row's, t_start the marker's run time + 3 s, home_T
    JointPd's formula from the anchor's distance to first_rad, motion_t0 the
    first state-4 row's run time, the arrival reading's row, kind and value,
    the loss's start, row and error (beyond 20 degrees, against the home
    move's reference or a motion reference next to the row before), and the
    two bounds' counts; every key at its default with the track not set. A
    last update with no row (a command the arm refused) may have moved the
    summary one step past the last row;
  * the console lines dropped: the track adds one in the engaging cycle and
    one per change to states 2..7 (none on the motion stop's row).
The summary line then states the track's outcome: "track set" with its home
move and "motion followed ... to its end", "NOT ARRIVED (...)", "TRACK LOST
at t=... during the home move" (or "the motion"), "the run ended before the
motion" (or "before its home move", "during it"), "track refused at the
engaging row (...)", "track NOT set (the controller refused it)" or "track
never set (no engaging row)".
The summary line says "anchor at release" or "anchor at start", and ends
with "NEVER acceptance evidence".

An elbow breakaway-probe log (x7_pd --joint elbow --breakaway: "# run_mode:
elbow-breakaway"; the newest generation, reply-paced loop only) is an
elbow-PD log of zero gains with the probe of apps/gravity/breakaway_probe.hpp
on top, and every mode but --pd refuses it the same way. --pd checks
everything above (against the elbow's table, with level=0 kp=0 kd=0 and
motion=hold), and:
  * the "# motion_stop:" line ends with probe_joint=3
    probe_displacement_rad=0.087266 (5 degrees), and the motion stop is
    recomputed with that limit on joint 3; a "# probe:" line follows it with
    the probe's constants (joint 3, sign +1 or -1, 0.025 Nm every 0.5 s up to
    the run's ceiling_nm, still within 2 counts for 2 s by 8 s, onset 3
    counts for 5 ms, other joints 6 counts); the ceiling is the run's own
    setting (x7_pd --breakaway-ceiling, 0.6 Nm by default) and must be a
    multiple of 0.025 Nm from 0.025 to 2.0 Nm, and the probe's rules below
    climb to it; ceiling_requested_nm, right after ceiling_nm, is the
    ceiling asked for: a multiple of 0.025 Nm, at least 0.025, and either
    ceiling_nm itself or, above 2.0 Nm (the app caps such a request),
    greater, with ceiling_nm exactly 2.0; four columns follow the PD's
    (probe_gravity,
    probe_bias, probe_level, probe_state); a "# probe_summary:" line comes
    between the "# pd_summary:" and "# motion_stop_summary:" lines;
  * pd_tau and pd_clamped are 0 on every row; tau_request3 is probe_gravity
    + pd_tau + probe_bias within print precision; probe_bias is 0 on every
    row up to and including the engaging row, and on every row the bias the
    probe decided on the row before (sign * probe_level * 0.025 Nm, 0 when
    not ramping);
  * the probe's rules, re-implemented here, run over the rows from the
    engaging row (its start) with the run time from the feedback stamps and
    q0..q6: their state and level equal probe_state and probe_level on every
    row. A comparison the print rounding cannot decide (a margin within
    1 us of a time limit or 2 urad of a position limit; positions are whole
    encoder counts and a still position can sit at a half count, exactly on
    a limit) is decided as the following rows require: the log is refused
    only when no choice reproduces it (a compare=counts log decides every
    position comparison: see below). aborted is reproduced only where the
    row's applied record has clamped3 or gated3 set or the motion stop
    tripped on the row (the app ends the probe there), never from positions;
    inconclusive (code 9) where the staircase reached its end with a
    displacement pending (an unconfirmed one along or against the bias:
    pending +1 or -1), with the levels below the last held;
  * the "# probe_summary:" line agrees with the recomputation: state, sign,
    the start, staircase, end, onset and pending times, the levels held, the
    first commanded bias with a sustained displacement detected and the
    levels with none detected (detected_nm, undetected_nm), the pending
    displacement's direction, the other joint, the largest displacement
    after the end (from the end's sample, or the sample after it, through
    the last row: the motion stop's row too, which the app records), the
    gravity term of the row that began the staircase, the still position,
    and the release posture q_release (the engaging row's q0..q6, zeros
    without one).
Since the two-direction probe every probe log's "# probe:" line ends with
legs=1 or legs=2 and its rows carry probe_leg after probe_state (a log
without the legs key, the earlier format, is checked exactly as above). A
one-direction log (legs=1) is checked as above, and its probe_leg is 0
before the engaging row and 1 from it on. A two-direction log
(x7_pd --breakaway positive-negative|negative-positive, legs=2) declares
the posture gate after legs: match_posture_rad=0.052360
match_gravity_nm=0.05 match_joints=1-5, which must be the constants of
apps/gravity/breakaway_probe.hpp (kProbeMatchPostureRad,
kProbeMatchGravityNm, kProbeMatchJointFirst to kProbeMatchJointLast), and
is checked against apps/gravity/breakaway_sequence.hpp, recomputed from the
rows: leg 1 as above in the header's direction (sign); when it ends as
onset or ceiling, leg 2 starts on that row in the other direction, with a
still window of its own and a deadline counted from leg 1's end, and when
that window completes, the gate decides: the still positions of joints 1..5
each within match_posture_rad of leg 1's, and probe_gravity on that row
within match_gravity_nm of probe_gravity on the row that completed leg 1's
window, start its staircase, anything else ends it as posture_changed
(state 10: no staircase, no bias); every other end of leg 1 ends the probe
(no leg 2). The gate's comparisons follow the same convention for what the
print cannot decide (positions within 2 urad, gravity terms within 1 uNm).
probe_leg, probe_state and probe_level equal the recomputed leg (0 before
the engaging row, 1, and 2 from the row after the one that ended leg 1),
its state and level on every row; the bias on each row is the one decided
on the row before, in the direction of the leg that row reported (none
between the legs, none in a posture_changed leg 2); aborted is reproduced
only where the limiter or the motion stop ended the running leg. Leg 1's
largest displacement after its end is taken over the rows up to the one
that began leg 2's staircase, and through the last row when it never began
(BreakawaySequence feeds leg 1 until then: the row of an abort of a
settling leg 2, the motion stop's tripping row, is leg 1's travel), leg 2's
as one leg's. The "# probe_summary:" line
is leg 1's; a "# probe_summary2:" line right after it is leg 2's, with the
same keys (sign the other direction; state=idle with every key at its
default, q_release zeros, when leg 2 never started; q_release the engaging
row's once it did) and three more, each against the recomputation:
excursion_rad (leg 2's still position of the probed joint less leg 1's;
nan when leg 2 took none: its staircase never began and its gate never
decided), gate_joint and gate_diff (the gate's finding, rad or Nm; -1 and
0 unless posture_changed). The console lines are counted per leg (its
staircase's start and its own end).
Since the comparisons in encoder counts (reviewer, 2026-12-02) every probe
log's "# probe:" line ends with compare=counts: the line's last key, after
legs (and after the match keys with legs=2). Any other value, the key
anywhere else (before legs, or in a line without legs) and the key given
twice are refused. A log without the key (every earlier format) is checked
exactly as above, so a copy with the key removed is checked by those rules
and is not refused for that alone. With compare=counts the probe's position
comparisons are those of apps/gravity/breakaway_probe.hpp, in whole encoder
half-counts from the probe's anchor: the positions q0..q6 of the row the
probe started on (the engaging row; for leg 2 of a two-direction run, the
row that ended leg 1, on which BreakawaySequence starts it). A position's
count n is the nearest whole number of counts from its anchor, and the log
is refused where a position is not within 0.05 count of a whole count from
it (the print leaves at most 0.001 count on a real log; every position from
the engaging row on is checked against that row's, and leg 2's against its
own anchor as its rules take them). The comparisons are then decided on
every row, never left open: the still band (hi - lo at most still_counts),
the still position still2 = lo + hi in half-counts, the onset (sign * (2n -
still2) at least 2 * onset_counts - 1, the tie included) and the reverse
(at most minus that), and another joint (|2n - still2| more than 2 *
other_counts + 1, the tie excluded). The summary's still position is the
anchor plus still2 / 2 counts, within 2 urad as above. The time comparisons
stay undecided within the stamps' rounding, and the posture gate and the
displacement after the end stay in radians, exactly as above. The summary
line then says "probe recomputed in encoder counts on N rows (M with a time
comparison the print cannot decide)" ("a time or posture-gate comparison"
with legs=2) where a log without the key says "probe recomputed on N rows
(M with a comparison the print cannot decide)".
Since the upper-arm twist's own limit (reviewer and owner, 2026-12-02) the
"# probe:" line ends with twist_joint=2 twist_counts=12
twist_range_rad=0.174533, the constants of apps/gravity/breakaway_probe.hpp
(kProbeTwistJoint, kProbeTwistCounts, kProbeTwistRangeRad): the three keys
together, in that order, as the line's last keys after compare=counts. A key
alone, in another order or place, repeated or with another value, and the
keys in a line without compare=counts, are refused. A log without the twist
keys (every earlier format) is checked exactly as above, its limit
other_counts for every joint, and its summary lines must not carry the
summary keys below nor the log a "# servo_temperature_c:" line. With the
twist keys the probe's rules decide each leg's limit for joint 2 as the
probe does when its still window completes: twist_counts when its
recomputed still position is within twist_range_rad of zero (in radians, as
the posture gate's comparisons: undecided within 2 urad, which a position a
whole number of counts from zero never is), other_counts otherwise. In the
staircase joint 2 is compared against that limit (more than limit + 0.5
counts from its still position ends it, the tie excluded) and every other
joint against other_counts; under the wider limit the first row on which
joint 2 is more than other_counts + 0.5 counts from its still position is
recorded, with the level in force (the one decided on the row before),
before anything on that row can end the staircase, as the probe does it
(the record does not depend on what ends it): a row beyond both limits at
once, with no row between them before it, is recorded as the earlier
limit's crossing and ends the staircase (other_moved, joint 2, old_limit_t
its end time), and so is a row on which it ends for another reason
(another joint, the elbow, the ceiling); otherwise the staircase goes on.
Each summary line ends with that
leg's twist_limit_counts, old_limit_t and old_limit_level, checked against the
recomputation (old_limit_t within the tolerance of the summary's other
times; 0, -1 and 0 for a leg whose still window never completed, -1 and 0
when the earlier limit was not passed). Exactly one "# servo_temperature_c:"
line comes right before the "# motion_stop_summary:" line: start and end,
in that order, eight whole numbers each (the servos' temperatures in
degrees C, canonical order), each from 0 to 100. The summary line then
ends the probe's part with "upper-arm twist limit 12 counts (earlier 6 not
passed)", "... (earlier 6 passed at t=T s, level N)", "... (earlier 6
passed at t=T s, level N, by the sample beyond 12 that ended the
staircase)" (the row that passed the earlier limit ended the staircase as
other_moved on joint 2), "... (earlier 6 passed at t=T s, level N, on the
sample that ended the staircase for the reason above)" (it ended there for
another reason, the one the outcome states), "6 counts (still position
outside 10 degrees)" or "none (no staircase)", for legs=2
"upper-arm twist limit: leg 1 ..., leg 2 ...".
The summary line states the probe's outcome in the review's words
("breakaway probe positive: sustained displacement first detected at 0.150
Nm (none through 0.125 Nm)", "none detected through 0.600 Nm, the ceiling
(not a lower bound)", "INCONCLUSIVE at the ceiling 0.600 Nm (a displacement
pending)", or why there is no result: a detection is no bracket of the
friction; for two legs "breakaway probe positive then negative: leg 1 ...;
leg 2 ...", with leg 2's still position from leg 1's when it took one),
and ends with "NEVER acceptance evidence"."""
import csv
import hashlib
import math
import os
import sys

DOF = 8
SHARED = ("t", "feedback_time", "feedback_seq", "submitted_seq",
          "submission_time", "accepted", "applied_valid", "applied_seq",
          "latest_apply_time", "feedback_minus_latest_apply", "released")
PER_JOINT = ("q", "dqservo", "tau_meas", "tau_request", "tau_applied",
             "clamped", "gated")
SHARED_V2 = SHARED + ("operator_event",)
PER_JOINT_V2 = PER_JOINT + ("goal_cnt", "present_cnt")
# x7_pd's columns, after every per-joint column (wrist PD telemetry).
PD_COLUMNS = ("pd_q_ref", "pd_dq_ref", "pd_v", "pd_tau", "pd_clamped")
# x7_pd --track's, after the PD's (the columns that hold a value, then the
# whole row's nine).
TRACK_VALUE_COLUMNS = ("pd_ddq_ref", "pd_ff_model", "pd_ff_rotor",
                       "pd_ff_friction", "pd_tau_ff", "pd_tau_applied")
TRACK_COLUMNS = ("pd_ddq_ref", "pd_ff_model", "pd_ff_rotor", "pd_ff_friction",
                 "pd_tau_ff", "pd_ff_clamped", "pd_tau_applied",
                 "pd_effort_clamped", "pd_track_state")
# x7_pd --breakaway's, after the PD's.
PROBE_COLUMNS = ("probe_gravity", "probe_bias", "probe_level", "probe_state")
# x7_pd --joint all (run_mode arm-pd): after every per-joint column, each arm
# joint J's (0..6) PD columns with J appended, a track's four after them,
# then its flags (pd_flagsJ: bit 0 its cap acted, bit 1 its feedforward's
# bound, bit 2 its effort limit; the rotor's and the friction's terms are
# not logged), and with a track pd_track_state last (apps/gravity/
# float_app.cpp's row writer and appendPdAllEventsText).
ARM_JOINTS = 7
ARM_PD_COLUMNS = ("pd_q_ref", "pd_dq_ref", "pd_v", "pd_tau")
ARM_TRACK_COLUMNS = ("pd_ddq_ref", "pd_ff_model", "pd_tau_ff",
                     "pd_tau_applied")
ARM_FLAG_CAP, ARM_FLAG_FF, ARM_FLAG_EFFORT = 1, 2, 4
BOOLEAN = {"accepted", "applied_valid", "released"} | {
    f"{c}{i}" for i in range(DOF) for c in ("clamped", "gated")}
INTEGER = {"feedback_seq", "submitted_seq", "applied_seq"}

# raw-count consistency (v2): nominal torque constants and the
# goal/present-current LSB mirror dxl/conversions.hpp; tolerance is
# half a count (lround's boundary) plus the %.4f torque print rounding
KT_NOMINAL = [1.783, 2.409] + [1.783] * 6
CURRENT_LSB_A = 0.00269
CNT_TOL = 0.52

VENDOR_SCALES = [0.810455] * DOF
VENDOR_SCALES[1] = 0.669167

# The ONLY files --legacy admits, bound by SHA-256 with a fixed role
# (review finding: an unbound --legacy let the archived back-drive log
# validate as acceptance evidence, and admitted arbitrary headerless
# files).
LEGACY_EVIDENCE = {
    # float2.csv — the M-GC3 acceptance run: legacy acceptance-vendor
    "de1f1a3b333b26534b5617d5494a9c194e6e9c4555e32fcbeb81c7b02141fbf1":
        "acceptance-vendor",
    # float3.csv — the back-drive session: NEVER acceptance evidence
    "f09057f289066be6d60a9154c97f71ba141e7daccd8b993670ba0df3da7726fd":
        "backdrive",
}

args = sys.argv[1:]
# x7_pd --joint all --track (run_mode arm-pd, motion=track): the recorded
# motion's file, --track-motion FILE.zvs, which the rows' references are
# replayed against (its value is not the log's path). An arm-pd track log
# is checked only with it; no other log takes it.
track_motion_path = None
if "--track-motion" in args:
    _k = args.index("--track-motion")
    assert _k + 1 < len(args) and not args[_k + 1].startswith("--"), (
        "--track-motion needs the recorded motion's file (FILE.zvs)")
    track_motion_path = args[_k + 1]
    args = args[:_k] + args[_k + 2:]
    assert "--track-motion" not in args, "--track-motion given more than once"
# TEST ONLY (pd_smoke.sh's swapped columns): every check of an arm-pd track
# log but the replay of its references against the recorded motion; the
# checker then exits 3 with a line that is NOT a verdict.
test_skip_replay = "--test-skip-replay" in args
vendor = "--vendor" in args
demo = "--demo" in args
feel = "--feel" in args
legacy = "--legacy" in args  # pre-run_mode archived evidence ONLY
gate_free = "--gate-free" in args  # instrumented j1 sessions: VOID on gates
reply = "--reply" in args  # reply-paced (--loop reply) logs, and only those
# A grid-paced run the operator ended with a second ENTER (never acceptance
# evidence); a reply-paced log says so in its footer instead.
operator_end = "--operator-end" in args
pd = "--pd" in args  # x7_pd's wrist-PD logs, and only those
assert not (pd and (vendor or demo or feel or legacy or reply
                    or operator_end)), (
    "--pd validates an x7_pd log on its own (never with --vendor, --demo, "
    "--feel, --legacy, --reply or --operator-end)")
assert sum((vendor, demo, feel)) <= 1, (
    "--vendor, --demo and --feel are mutually exclusive")
assert not (legacy and demo), "--legacy never validates as a demonstration"
assert not (reply and (vendor or demo or feel or legacy)), (
    "--reply validates a reply-paced log on its own (never with --vendor, "
    "--demo, --feel or --legacy)")
assert not operator_end or ((vendor or demo) and not legacy), (
    "--operator-end goes with --vendor or --demo (never --legacy, --feel "
    "or --reply)")
path = next(a for a in args if not a.startswith("--"))

with open(path, "rb") as f:
    raw = f.read()
lines = raw.decode().splitlines()
comments = []
while lines and lines[0].startswith("#"):
    comments.append(lines.pop(0))
footer = []  # a reply-paced log's trailing "# reply_paced:" lines
while lines and lines[-1].startswith("#"):
    footer.insert(0, lines.pop())
reply_loop = "# loop: reply" in comments
# A PD log (x7_pd: the wrist's or the elbow's) is evidence of no float
# protocol, and only --pd reads it: refused here, before any other check,
# in every other mode.
declared_modes = [c.split(":", 1)[1].strip() for c in comments
                  if c.startswith("# run_mode:")]
# x7_pd --joint's values, canonical arm joints 0..6 (apps/gravity/
# float_app.cpp's kPdJointSpecs): each run mode is "<name>-pd".
PD_JOINT_NAMES = ("pan", "tilt", "twist", "elbow", "forearm", "flex", "wrist")
# x7_pd --joint all: every arm joint under the PD at once (run_mode arm-pd).
PD_RUN_MODES = tuple(f"{name}-pd" for name in PD_JOINT_NAMES) + (
    "elbow-breakaway", "arm-pd")
# The newest PD header generation (the motion stop) carries this line.
pd_motion_stop_gen = any(c.startswith("# motion_stop:") for c in comments)
pd_probe = False  # x7_pd --breakaway: the breakaway probe's log
# x7_pd --breakaway: the "# probe:" line's legs key (None in the logs from
# before it: one direction, no probe_leg column, one summary line).
probe_legs_key = None
# x7_pd --breakaway: the upper-arm twist's own limit (since 2026-12-02): the
# "# probe:" line's twist keys (any of them makes the log one with the
# limit: its summary keys and its "# servo_temperature_c:" line), mirroring
# apps/gravity/breakaway_probe.hpp's kProbeTwistJoint, kProbeTwistCounts and
# kProbeTwistRangeRad.
PROBE_TWIST_KEYS = ("twist_joint", "twist_counts", "twist_range_rad")
probe_twist = False
SERVO_TEMPERATURE_TAG = "# servo_temperature_c:"
# x7_pd --lift-only: the lift's line (PD_LIFT_LINE_KEYS below).
PD_LIFT_LINE_TAG = "# pd_lift:"
# x7_pd --track: the "# pd:" line says motion=track (read here for the
# columns and the footer's shape; the line is checked in full below).
pd_track = False
# x7_pd --joint all (run_mode arm-pd): every arm joint's PD in one log.
pd_arm = False
assert pd or track_motion_path is None, (
    "--track-motion goes with --pd (an arm-pd track log's recorded motion)")
assert pd or not test_skip_replay, "--test-skip-replay goes with --pd"
if pd:
    assert len(declared_modes) == 1 and declared_modes[0] in PD_RUN_MODES, (
        f"--pd: not an x7_pd log (run_mode {declared_modes})")
    pd_run_mode = declared_modes[0]
    pd_probe = pd_run_mode == "elbow-breakaway"
    pd_arm = pd_run_mode == "arm-pd"
    assert pd_arm or track_motion_path is None, (
        f"--pd: --track-motion with a {pd_run_mode} log (the replay of a "
        "recorded motion is an arm-pd track log's: x7_pd --joint all "
        "--track)")
    assert pd_arm or not test_skip_replay, (
        f"--pd: --test-skip-replay with a {pd_run_mode} log (an arm-pd "
        "track log's test switch)")
    pd_track = any(token == "motion=track"
                   for c in comments if c.startswith("# pd:")
                   for token in c.split())
    if not pd_track:
        # The track's lines belong to a track log only.
        assert not any(c.startswith(("# track:", "# track_summary:"))
                       for c in comments + footer), (
            "--pd: a '# track:' or '# track_summary:' line in a log whose "
            "'# pd:' line does not say motion=track")
    if pd_probe:
        # Read here for the footer's shape; the line is checked in full
        # below.
        for c in comments:
            if c.startswith("# probe:"):
                tokens = c.split(":", 1)[1].split()
                legs_tokens = [tok.partition("=")[2] for tok in tokens
                               if tok.startswith("legs=")]
                if legs_tokens:
                    probe_legs_key = legs_tokens[0]
                probe_twist = any(tok.partition("=")[0] in PROBE_TWIST_KEYS
                                  for tok in tokens)
                break
    # The servos' temperatures: one line in a log with the twist keys (its
    # place below), none in any other.
    temperature_lines = [c for c in comments + footer
                         if c.startswith(SERVO_TEMPERATURE_TAG)]
    if not probe_twist:
        assert not temperature_lines, (
            "--pd: a '# servo_temperature_c:' line in a log without the "
            "twist keys on its '# probe:' line (the line came with them)")
    if pd_motion_stop_gen:
        # The motion stop's summary is the last line, after the PD's.
        assert footer and footer[-1].startswith("# motion_stop_summary:"), (
            "--pd: the '# motion_stop_summary:' line does not end the log")
        motion_stop_summary_line = footer.pop()
    if probe_twist:
        # Right before the motion stop's summary, after the probe's.
        assert len(temperature_lines) == 1, (
            f"--pd: {len(temperature_lines)} '# servo_temperature_c:' lines "
            "in a log with the twist keys, one expected")
        assert footer and footer[-1].startswith(SERVO_TEMPERATURE_TAG), (
            "--pd: the '# servo_temperature_c:' line (a log with the twist "
            "keys) does not come right before the '# motion_stop_summary:' "
            "line")
        servo_temperature_line = footer.pop()
    if pd_probe:
        # The breakaway probe's summary, between the PD's and the motion
        # stop's (the servos' temperatures in between, with the twist
        # keys); with both directions in one launch (legs=2) the second
        # leg's summary right after the first's.
        follows = ("the '# servo_temperature_c:' line" if probe_twist
                   else "the '# motion_stop_summary:' line")
        if probe_legs_key == "2":
            assert footer and footer[-1].startswith("# probe_summary2:"), (
                "--pd: the '# probe_summary2:' line (legs=2) does not come "
                f"right before {follows}")
            probe_summary2_line = footer.pop()
        assert footer and footer[-1].startswith("# probe_summary:"), (
            "--pd: the '# probe_summary:' line does not come right before "
            + ("the '# probe_summary2:' line" if probe_legs_key == "2"
               else follows))
        probe_summary_line = footer.pop()
    if pd_track:
        # The track's summary, between the PD's and the motion stop's.
        assert footer and footer[-1].startswith("# track_summary:"), (
            "--pd: the '# track_summary:' line (motion=track) does not come "
            "right before the '# motion_stop_summary:' line")
        track_summary_line = footer.pop()
    if pd_arm:
        # x7_pd --joint all: the arm joints' summaries, right after the PD's
        # (before the track's or the motion stop's); their number and order
        # are checked with the header below.
        pd_joint_summary_lines = []
        while footer and footer[-1].startswith("# pd_joint_summary:"):
            pd_joint_summary_lines.insert(0, footer.pop())
    # x7_pd --lift-only: the lift's line, right after the PD's summary (taken
    # off here where it stands; whether it belongs is checked with the
    # "# pd:" line below, and so is a line elsewhere).
    pd_lift_lines = [c for c in comments + footer
                     if c.startswith(PD_LIFT_LINE_TAG)]
    pd_lift_line = None
    if footer and footer[-1].startswith(PD_LIFT_LINE_TAG):
        pd_lift_line = footer.pop()
    # Its last line (but the motion stop's and the lift's), after the reply
    # loop's footer when there is one.
    assert footer and footer[-1].startswith("# pd_summary:"), (
        "--pd: the '# pd_summary:' line does not end the log")
    pd_summary_line = footer.pop()
    # The loop is the header's: a reply-paced PD log gets every --reply
    # check.
    reply = reply_loop
else:
    assert "wrist-pd" not in declared_modes, (
        "a wrist-PD log (x7_pd, run_mode: wrist-pd) is never float "
        "evidence (acceptance, demonstration, feel-check or reply-paced): "
        "validate it with --pd")
    assert "elbow-pd" not in declared_modes, (
        "an elbow-PD log (x7_pd --joint elbow, run_mode: elbow-pd) is never "
        "float evidence (acceptance, demonstration, feel-check or "
        "reply-paced): validate it with --pd")
    assert "elbow-breakaway" not in declared_modes, (
        "an elbow breakaway-probe log (x7_pd --breakaway, run_mode: "
        "elbow-breakaway) is never float evidence (acceptance, "
        "demonstration, feel-check or reply-paced): validate it with --pd")
    # ... nor the log of any other joint's PD (x7_pd --joint pan, tilt,
    # twist, forearm or flex).
    for name in PD_JOINT_NAMES:
        assert name in ("wrist", "elbow") \
            or f"{name}-pd" not in declared_modes, (
            f"a {name}-PD log (x7_pd --joint {name}, run_mode: {name}-pd) "
            "is never float evidence (acceptance, demonstration, feel-check "
            "or reply-paced): validate it with --pd")
    # ... nor the log of every arm joint's PD at once (x7_pd --joint all).
    assert "arm-pd" not in declared_modes, (
        "an arm-PD log (x7_pd --joint all, run_mode: arm-pd) is never float "
        "evidence (acceptance, demonstration, feel-check or reply-paced): "
        "validate it with --pd")
if reply:
    assert reply_loop, "--reply: not a reply-paced log (no '# loop: reply')"
else:
    # M-GC3 acceptance (and every protocol built on it) was defined at
    # 100 Hz: a reply-paced log must never pass as that evidence.
    assert not reply_loop, (
        "a reply-paced log (# loop: reply) is never M-GC3 evidence; "
        "validate it with --reply")
    assert not footer, "trailing comment lines in a grid-paced log"
assert any(c.startswith("# events per row:") for c in comments), \
    "semantics header missing"
scale_lines = [c for c in comments
               if c.startswith("# command_torque_scale:")]
assert scale_lines, "scale header missing"
scales = [float(v) for v in scale_lines[0].split(":", 1)[1].split()]
assert len(scales) == DOF
mode_lines = [c for c in comments if c.startswith("# run_mode:")]
run_mode = None
# The protocol the header must describe: the flag's, or with --reply the
# declared run_mode's (a reply-paced log is evidence of none of them).
is_feel, is_demo = feel, demo
if mode_lines:
    # a header-bearing log is NEVER legacy — --legacy must not weaken
    # classification for any new log (review finding)
    assert not legacy, "--legacy rejected: this log carries run_mode"
    run_mode = mode_lines[0].split(":", 1)[1].strip()
    if pd:
        # PD runs are demonstrations: never the acceptance window, never a
        # feel-check.
        is_feel, is_demo = False, True
    elif reply:
        assert run_mode in ("acceptance", "demonstration", "feel-check"), (
            run_mode)
        is_feel = run_mode == "feel-check"
        is_demo = run_mode == "demonstration"
    else:
        # Feel-check and demonstration logs must never pass as acceptance.
        expected_mode = (
            "feel-check" if feel
            else ("demonstration" if demo else "acceptance"))
        assert run_mode == expected_mode, run_mode
else:
    # --legacy admits ONLY the pre-run_mode archived evidence
    # (float2/float3, 2026-07-30); new logs always carry the header,
    # so classification is never weakened for them.
    assert not reply, "run_mode header missing"
    assert legacy, "run_mode header missing (use --legacy only for " \
                   "pre-run_mode archived evidence)"
    role = LEGACY_EVIDENCE.get(hashlib.sha256(raw).hexdigest())
    assert role is not None, (
        "--legacy admits ONLY the archived float2/float3 evidence "
        "(unknown SHA-256)")
    assert not feel, "--legacy never validates as a feel log"
    if role == "acceptance-vendor":
        assert vendor, "float2 must be validated with --vendor"
    else:
        assert not vendor, (
            "the archived back-drive log must NEVER validate as "
            "acceptance evidence")
dur_lines = [c for c in comments if c.startswith("# duration_s:")]
requested_s = float(dur_lines[0].split(":", 1)[1]) if dur_lines else None
window_lines = [
    c for c in comments if c.startswith("# evaluation_window_s:")]
evaluation_window_s = (
    float(window_lines[0].split(":", 1)[1]) if window_lines else None)
if not legacy:
    assert requested_s is not None, "duration_s header missing"
    if is_feel:
        assert evaluation_window_s is None, (
            "feel-check log must not declare an evaluation window")
    else:
        assert evaluation_window_s is not None, (
            "evaluation_window_s header missing")
        assert 5.0 <= evaluation_window_s <= 50.0, (
            f"evaluation window out of range: {evaluation_window_s}")
        if is_demo:
            assert evaluation_window_s != 10.0, (
                "demonstration log uses the acceptance window")
        else:
            assert evaluation_window_s == 10.0, (
                "acceptance log uses a non-default evaluation window")
        assert requested_s >= 8.0 + evaluation_window_s + 2.0, (
            "outer duration does not cover marker deadline + evaluation "
            "window + margin")

rows = list(csv.DictReader(lines))
expected_v1 = list(SHARED) + [
    f"{c}{i}" for i in range(DOF) for c in PER_JOINT]
expected_v2 = list(SHARED_V2) + [
    f"{c}{i}" for i in range(DOF) for c in PER_JOINT_V2]
header_row = list(rows[0].keys())
if pd and pd_arm:
    # x7_pd --joint all: the float's v2 columns, then each arm joint's
    # (ARM_PD_COLUMNS, a track's ARM_TRACK_COLUMNS, pd_flags), and a
    # track's state.
    expected = expected_v2 + [
        f"{c}{j}" for j in range(ARM_JOINTS)
        for c in ARM_PD_COLUMNS + (ARM_TRACK_COLUMNS if pd_track else ())
        + ("pd_flags",)] + (["pd_track_state"] if pd_track else [])
    assert header_row == expected, (
        "x7_pd column contract violated (run_mode arm-pd"
        + (", motion=track)" if pd_track else ", motion=hold)"))
    v2 = True
    # Every row has every field (a short or long row would shift the
    # columns: refused here, before any value is read).
    for k, r in enumerate(rows):
        count = len(expected) - list(r.values()).count(None) + len(
            r.get(None, ()))
        assert count == len(expected), (
            f"row {k} (t={r['t']}): {count} fields, {len(expected)} expected "
            "(a field missing or added)")
elif pd:
    # x7_pd: the float's v2 columns, then the wrist PD's five (and a
    # track's nine, or the breakaway probe's four, and since the legs key
    # probe_leg).
    expected = expected_v2 + list(PD_COLUMNS) + (
        list(TRACK_COLUMNS) if pd_track else []) + (
        list(PROBE_COLUMNS) if pd_probe else []) + (
        ["probe_leg"] if pd_probe and probe_legs_key is not None else [])
    assert header_row == expected, "x7_pd column contract violated"
    v2 = True
else:
    v2 = header_row == expected_v2
    assert v2 or header_row == expected_v1, "column contract violated"
    expected = expected_v2 if v2 else expected_v1
booleans = BOOLEAN | ({"operator_event"} if v2 else set()) | (
    {"pd_clamped"} if pd else set()) | (
    {"pd_ff_clamped", "pd_effort_clamped"} if pd_track else set())
integers = INTEGER | (
    {f"{c}{i}" for i in range(DOF) for c in ("goal_cnt", "present_cnt")}
    if v2 else set()) | (
    {"pd_track_state"} if pd_track else set()) | (
    {"probe_level", "probe_state"} if pd_probe else set()) | (
    {"probe_leg"} if pd_probe and probe_legs_key is not None else set()) | (
    {f"pd_flags{j}" for j in range(ARM_JOINTS)} if pd_arm else set())
assert len(rows) >= 100, f"only {len(rows)} rows"

STARTUP_ROWS = 2  # applied telemetry may lag activation briefly
valid_seen = 0
prev_released = 0
t_marker = None
event_rows = 0
for k, r in enumerate(rows):
    for col in expected:
        if col in booleans:
            assert r[col] in ("0", "1"), (k, col, r[col])
        elif col in integers:
            int(r[col])
        else:
            assert math.isfinite(float(r[col])), (
                f"row {k}: non-finite {col} = {r[col]}")
    assert r["accepted"] == "1", "unaccepted submission in a clean run"
    if gate_free:
        for i in range(DOF):
            assert r[f"gated{i}"] == "0", (
                f"row {k}: gate event on axis {i} — a gate-free session "
                "was required, this attempt is VOID")
    released = int(r["released"])
    assert released >= prev_released, f"row {k}: released went backward"
    if released == 1 and t_marker is None:
        t_marker = float(r["t"])
    prev_released = released
    if v2:
        # the marker protocol orders every operator event STRICTLY
        # after the release marker — the release-transition row itself
        # is not admissible (review finding: released == 1 alone let
        # a transition-row event pass); the raw counts must be the SI
        # torque columns re-expressed through the nominal constant
        # and the LSB
        if r["operator_event"] == "1":
            assert t_marker is not None and float(r["t"]) > t_marker, (
                f"row {k}: operator_event not strictly after the "
                "release marker")
            event_rows += 1
        for i in range(DOF):
            per_count = KT_NOMINAL[i] * CURRENT_LSB_A
            present = float(r[f"tau_meas{i}"]) / per_count
            assert abs(present - int(r[f"present_cnt{i}"])) <= CNT_TOL, (
                f"row {k}: present_cnt{i} inconsistent with tau_meas")
            if r["applied_valid"] == "1":
                goal = float(r[f"tau_applied{i}"]) / per_count
                assert abs(goal - int(r[f"goal_cnt{i}"])) <= CNT_TOL, (
                    f"row {k}: goal_cnt{i} inconsistent with tau_applied")
            else:
                assert r[f"goal_cnt{i}"] == "0", (
                    f"row {k}: goal_cnt{i} nonzero before applied_valid")
    if k >= STARTUP_ROWS:
        assert r["applied_valid"] == "1", (
            f"row {k}: applied telemetry still invalid after startup")
    if r["applied_valid"] == "1":
        valid_seen += 1
        assert int(r["applied_seq"]) < int(r["submitted_seq"]), (
            f"row {k}: applied record not strictly older than its own "
            "cycle's submission")
        recomputed = float(r["feedback_time"]) - float(
            r["latest_apply_time"])
        assert abs(recomputed - float(r["feedback_minus_latest_apply"])) \
            < 1e-5, f"row {k}: offset inconsistent with its parts"

assert valid_seen >= len(rows) - STARTUP_ROWS, "too few valid applied rows"


def key_values(line):
    """The key=value tokens after a comment line's first colon."""
    out = {}
    for token in line.split(":", 1)[1].split():
        key, sep, value = token.partition("=")
        assert sep and key and value, f"malformed key=value: {token!r}"
        assert key not in out, f"key {key} repeated"
        out[key] = value
    return out


# The reply-paced log's contract (x7_float --loop reply).
REPLY_LOOP_KEYS = (
    "nominal_period_s", "min_period_s", "max_read_failures",
    "max_feedback_gap_s", "max_seq_gap", "max_sample_interval_s",
    "long_sample_interval_s", "read_budget_s", "read_guard_s",
    "rt_priority", "rt_cpu")
REPLY_FOOTER_KEYS = (
    "cycles", "full_reads", "read_failures", "max_consecutive_read_failures",
    "write_failures", "stale_feedback_refusals", "floor_waits",
    "first_feedback_time_s", "last_feedback_time_s",
    "max_feedback_interval_s", "intervals_over_1_5_periods",
    "intervals_over_5_periods", "reply_to_write_count",
    "mean_reply_to_write_s", "max_reply_to_write_s", "max_write_to_read_s",
    "stop", "late_feedback_refusals", "first_feedback_delay_s",
    "end", "end_cycle", "long_intervals", "max_interval_s", "duplicates",
    "rows", "released", "window_complete", "marker_timeout",
    "operator_end", "ignored_presses", "console_lines_dropped")
# Runner ends whose final successful read gets no row (the run ends before
# the observer); every other end follows its last read's row, or a failed
# read.
NO_ROW_ENDS = {"completed", "command_rejected", "sample_interval",
               "sequence_gap", "backward_clock"}
ROW_ENDS = {"read_failed", "observer_veto", "step_failed", "cycle_cap"}
# Why the arm stopped (x7_float's stopToken), by the runner end it causes:
# a refused read, a refused write or a failed step; "none" for every end
# the runner decides on its own (no arm call returned false).
READ_STOPS = {"not_active", "quiesced", "escalated",
              "consecutive_read_failures", "feedback_gap", "late_feedback"}
WRITE_STOPS = {"not_active", "quiesced", "escalated", "no_feedback",
               "not_current_mode", "stale_command", "write_failed"}
STEP_STOPS = {"escalated", "deadman"}
ARM_ENDS = {"read_failed": READ_STOPS, "command_rejected": WRITE_STOPS,
            "step_failed": STEP_STOPS}
REPLY_TORQUE_TOL = 2e-4  # two %.4f print roundings, at most scale 1
# x7_float's kEndGuardS: an ENTER sooner than this after the previous ENTER
# (the release marker or an ignored press) is ignored, so the operator's end
# of a run is never earlier than this after the marker (the t column prints
# 0.1 ms).
END_GUARD_S = 1.0
STAMP_TOL = 2e-6         # %.6f stamps: one rounding at each end

# x7_pd's wrist PD (--pd): the tuning table it must declare, mirroring
# rtctrl::arm::tuning::wrist_pd (include/rtctrl/arm/crane_x7_tuning.hpp):
# (kp, kd) per level, softest first, and the rest of its constants.
WRIST_PD_JOINT = 6
WRIST_PD_LEVELS = ((1.2, 0.10), (2.5, 0.15), (5.0, 0.25))
WRIST_PD_CAP_NM = 0.5
WRIST_PD_VEL_TAU_S = 0.003
# --velocity-hysteresis: both values, or both zero (the default estimate).
# Logs from before the option (the wrist sitting of 2026-11-30) carry
# neither key and used the default estimate.
WRIST_PD_VEL_HYST_RAD = 1.01 * 2.0 * math.pi / 4096.0
WRIST_PD_VEL_RES_TAU_S = 0.030
WRIST_PD_RAMP_S = 0.5
WRIST_PD_AMPLITUDE_RAD = 0.3
WRIST_PD_PEAK_SPEED = 0.5
WRIST_PD_MOVE_DELAY_S = 2.0
WRIST_PD_MIN_LEG_S = 0.2  # JointPd::kMinMoveLegS
# x7_pd --joint elbow (--pd, run_mode elbow-pd): mirroring
# rtctrl::arm::tuning::elbow_pd. The move delay and the shortest leg are the
# app's and JointPd's, shared with the wrist; the velocity hysteresis is not
# offered at a ladder level (with candidate A it is, on every joint, with
# the wrist's two values: arm_pd::kVelocityHysteresis and
# kVelocityResidualTau).
ELBOW_PD_JOINT = 3
ELBOW_PD_LEVELS = ((0.6, 0.15), (1.0, 0.20), (1.5, 0.25))
ELBOW_PD_CAP_NM = 0.5
ELBOW_PD_VEL_TAU_S = 0.003
ELBOW_PD_RAMP_S = 0.5
ELBOW_PD_AMPLITUDE_RAD = 0.2
ELBOW_PD_PEAK_SPEED = 0.3
# x7_pd --joint elbow --level A (level=A): candidate A, one setting outside
# the ladder with its own cap, mirroring elbow_pd::kCandidateA and
# kCandidateATorqueCapNm; a hold, or with --step a hold with one reference
# step (x7_pd refuses --level A with --move).
ELBOW_PD_CANDIDATE_A = (8.0, 0.25)
ELBOW_PD_CANDIDATE_A_CAP_NM = 1.0
# x7_pd --level A --step (motion=step): candidate A's reference step,
# mirroring elbow_pd::kCandidateAStepRad (10 degrees, unsigned in the
# header, signed in the summary) and kCandidateAStepDelayS (after the
# release marker). Both print with %.9g (0.174532925): compared within that
# print's rounding.
ELBOW_PD_CANDIDATE_A_STEP_RAD = math.radians(10.0)
ELBOW_PD_CANDIDATE_A_STEP_DELAY_S = 8.0
PD_STEP_PRINT_TOL = 1e-9
# The step's rest check (JointPd::startStep), mirroring
# elbow_pd::kCandidateAStepRestCounts and kCandidateAStepRestS: taken only
# when every reading of the 0.5 s up to and including the deciding update
# lay within 1 encoder count of the anchor's (a band of 1.5 counts in rad).
# Not in the log: the checker's own constants.
ELBOW_PD_CANDIDATE_A_STEP_REST_COUNTS = 1
ELBOW_PD_CANDIDATE_A_STEP_REST_S = 0.5
# A summary's move_refused=2: the step dropped when its time came, the
# joint not at rest on its anchor (1: refused at the engagement; 3, with
# lift_only=1: at rest, but not a lift then, PD_STEP_NOT_A_LIFT).
PD_STEP_NOT_AT_REST = 2
# x7_pd --level A on every arm joint: candidate A and the track's per-joint
# figures, mirroring rtctrl::arm::tuning::arm_pd::kJoints
# (crane_x7_tuning.hpp) field by field and row by row: the joint, candidate
# A's (kp, kd) and its cap [Nm], the track's friction level [Nm], rotor
# inertia [kg m^2], feedforward bound [Nm] and effort limit [Nm], and the
# reference step's size [rad] (the elbow's 10 degrees on the shoulder tilt
# and the elbow; 5 on the other five joints, arm_pd::kSmallStepRad). The
# elbow's row is elbow_pd's, as there.
SMALL_STEP_RAD = math.radians(5.0)
_STEP_10 = ELBOW_PD_CANDIDATE_A_STEP_RAD
_STEP_5 = SMALL_STEP_RAD
ARM_PD_JOINTS = (
    (0, (8.0, 0.25), 1.0, 0.1, 0.02, 1.0, 1.5, _STEP_5),    # shoulder pan
    (1, (8.0, 0.25), 1.0, 0.2, 0.02, 1.0, 1.5, _STEP_10),   # shoulder tilt
    (2, (8.0, 0.25), 1.0, 0.1, 0.02, 1.0, 1.5, _STEP_5),    # upper-arm twist
    (ELBOW_PD_JOINT, ELBOW_PD_CANDIDATE_A, ELBOW_PD_CANDIDATE_A_CAP_NM,
     0.2, 0.02, 1.0, 1.5, _STEP_10),                        # the elbow
    (4, (5.0, 0.25), 0.5, 0.05, 0.01, 0.5, 1.0, _STEP_5),   # forearm twist
    (5, (5.0, 0.25), 0.5, 0.05, 0.01, 0.5, 1.0, _STEP_5),   # wrist flex
    (6, (5.0, 0.25), 0.5, 0.05, 0.01, 0.5, 1.0, _STEP_5),   # wrist rotation
)
assert all(row[0] == j for j, row in enumerate(ARM_PD_JOINTS))
# The "# track:" line's keys that carry a joint's own figure (the rest of
# the track's settings are shared, TRACK_SETTINGS below), in ARM_PD_JOINTS'
# columns 3 to 6.
TRACK_JOINT_KEYS = ("ff_friction_nm", "ff_rotor_kgm2", "ff_limit_nm",
                    "effort_limit_nm")


def arm_pd_track_figures(joint):
    """The joint's track figures (ARM_PD_JOINTS) by their "# track:" keys."""
    return dict(zip(TRACK_JOINT_KEYS, ARM_PD_JOINTS[joint][3:7]))


# x7_pd --level A --gains (the "# pd:" line's gains=own): the option's
# bounds per arm joint, mirroring rtctrl::arm::tuning::arm_pd::kGainLimits
# (crane_x7_tuning.hpp) field by field: a safety gate on what may be typed
# for a run, NOT recommendations. Each figure by the key the log declares
# it under ("# pd:" kp, kd and cap_nm; "# track:" ff_friction_nm,
# effort_limit_nm, ff_load_lift and ff_load_lower), as (lowest, highest)
# [the key's unit], inclusive; the effort limit's lowest is the log's cap
# (None here); the load shares (dimensionless) are not offered on the small
# joints (ff_load_offered false: (0, 0) here, the shares must be 0). No
# test reads the header to compare: keep the two in step by hand, as
# ARM_PD_JOINTS.
_LARGE_JOINT_GAIN_LIMITS = {
    "kp": (1.0, 40.0), "kd": (0.05, 1.0), "cap_nm": (0.1, 3.0),
    "ff_friction_nm": (0.0, 1.0), "effort_limit_nm": (None, 4.0),
    "ff_load_lift": (0.0, 0.6), "ff_load_lower": (0.0, 0.6)}
_SMALL_JOINT_GAIN_LIMITS = {
    "kp": (1.0, 20.0), "kd": (0.05, 0.5), "cap_nm": (0.1, 1.0),
    "ff_friction_nm": (0.0, 0.2), "effort_limit_nm": (None, 1.5),
    "ff_load_lift": (0.0, 0.0), "ff_load_lower": (0.0, 0.0)}
# The four large joints (shoulder pan, shoulder tilt, upper-arm twist, the
# elbow), then the three small ones (forearm twist, wrist flex, wrist
# rotation), as kGainLimits.
PD_GAIN_LIMITS = ((_LARGE_JOINT_GAIN_LIMITS,) * 4
                  + (_SMALL_JOINT_GAIN_LIMITS,) * 3)
assert len(PD_GAIN_LIMITS) == len(ARM_PD_JOINTS)
# Every row of ARM_PD_JOINTS within its joint's bounds (the unit test
# pd_gains_option_test.cpp checks the same of the header's tables).
assert all(
    lim["kp"][0] <= row[1][0] <= lim["kp"][1]
    and lim["kd"][0] <= row[1][1] <= lim["kd"][1]
    and lim["cap_nm"][0] <= row[2] <= lim["cap_nm"][1]
    and lim["ff_friction_nm"][0] <= row[3] <= lim["ff_friction_nm"][1]
    and row[2] <= row[6] <= lim["effort_limit_nm"][1]
    for row, lim in zip(ARM_PD_JOINTS, PD_GAIN_LIMITS))


def lift_holds(q_rad, tau_gravity_nm, sign):
    """include/rtctrl/arm/joint_pd.hpp's stepIsLift (x7_pd's at the
    engagement, JointPd's at the step's time): a step of sign (+1 or -1)
    from the reading q_rad lifts against the gravity term tau_gravity_nm
    when sign * q_rad < 0 and sign * tau_gravity_nm > 0, both strictly; a
    zero, a value that is not finite or another sign is not a lift."""
    if not (math.isfinite(q_rad) and math.isfinite(tau_gravity_nm)) \
            or sign not in (1, -1):
        return False
    return sign * q_rad < 0.0 and sign * tau_gravity_nm > 0.0


def candidate_a_step_of(joint):
    """Candidate A's step on the joint: its own size (ARM_PD_JOINTS) and
    the delay, rest counts and rest time shared by every joint
    (elbow_pd::kCandidateAStepDelayS, kCandidateAStepRest*)."""
    return (ARM_PD_JOINTS[joint][7],
            ELBOW_PD_CANDIDATE_A_STEP_DELAY_S,
            ELBOW_PD_CANDIDATE_A_STEP_REST_COUNTS,
            ELBOW_PD_CANDIDATE_A_STEP_REST_S)


# Each run mode's table (levels: the ladder's (kp, kd) per level, None on a
# joint without one, where cap is None too; candidate_a: (kp, kd) and its
# cap; candidate_a_step: the step's size, delay, rest counts and rest time).
PD_TABLES = {
    "wrist-pd": {
        "name": "wrist", "title": "the wrist rotation joint",
        "joint": WRIST_PD_JOINT, "levels": WRIST_PD_LEVELS,
        "cap": WRIST_PD_CAP_NM, "vel_tau": WRIST_PD_VEL_TAU_S,
        "hysteresis": True, "ramp": WRIST_PD_RAMP_S,
        "amplitude": WRIST_PD_AMPLITUDE_RAD,
        "peak_speed": WRIST_PD_PEAK_SPEED,
        "candidate_a": ARM_PD_JOINTS[WRIST_PD_JOINT][1],
        "candidate_a_cap": ARM_PD_JOINTS[WRIST_PD_JOINT][2],
        "candidate_a_step": candidate_a_step_of(WRIST_PD_JOINT)},
    "elbow-pd": {
        "name": "elbow", "title": "the elbow joint",
        "joint": ELBOW_PD_JOINT, "levels": ELBOW_PD_LEVELS,
        "cap": ELBOW_PD_CAP_NM, "vel_tau": ELBOW_PD_VEL_TAU_S,
        "hysteresis": False, "ramp": ELBOW_PD_RAMP_S,
        "amplitude": ELBOW_PD_AMPLITUDE_RAD,
        "peak_speed": ELBOW_PD_PEAK_SPEED,
        "candidate_a": ARM_PD_JOINTS[ELBOW_PD_JOINT][1],
        "candidate_a_cap": ARM_PD_JOINTS[ELBOW_PD_JOINT][2],
        "candidate_a_step": candidate_a_step_of(ELBOW_PD_JOINT)},
}
# The joints without a ladder (x7_pd's candidateAOnlySpec): candidate A
# only, the velocity filter and the gain ramp elbow_pd's, the velocity
# hysteresis with candidate A only (there is no ladder), and no --move (amplitude and peak speed 0, as the "# pd:"
# line declares them).
for _joint, _title in ((0, "the shoulder pan joint"),
                       (1, "the shoulder tilt joint"),
                       (2, "the upper-arm twist joint"),
                       (4, "the forearm twist joint"),
                       (5, "the wrist flex joint")):
    PD_TABLES[f"{PD_JOINT_NAMES[_joint]}-pd"] = {
        "name": PD_JOINT_NAMES[_joint], "title": _title, "joint": _joint,
        "levels": None, "cap": None, "vel_tau": ELBOW_PD_VEL_TAU_S,
        "hysteresis": False, "ramp": ELBOW_PD_RAMP_S,
        "amplitude": 0.0, "peak_speed": 0.0,
        "candidate_a": ARM_PD_JOINTS[_joint][1],
        "candidate_a_cap": ARM_PD_JOINTS[_joint][2],
        "candidate_a_step": candidate_a_step_of(_joint)}
assert sorted(t["joint"] for t in PD_TABLES.values()) == list(
    range(len(PD_JOINT_NAMES)))
assert all(PD_JOINT_NAMES[t["joint"]] == t["name"] for t in PD_TABLES.values())
# x7_pd --breakaway (run_mode elbow-breakaway): the elbow's table, run with
# zero gains (level 0) and the breakaway probe on top.
PD_TABLES["elbow-breakaway"] = dict(PD_TABLES["elbow-pd"], probe=True)
# The summary line's first words, per run mode.
PD_LABELS = {f"{name}-pd": f"{name}-PD" for name in PD_JOINT_NAMES}
PD_LABELS["elbow-breakaway"] = "elbow breakaway-probe"
PD_LABELS["arm-pd"] = "arm-PD"
# The breakaway probe (x7_pd --breakaway), mirroring
# apps/gravity/breakaway_probe.hpp: its constants, the motion stop's limit
# on the probed joint, and its states by their log code (probe_state).
PROBE_JOINT = 3
PROBE_STEP_NM = 0.025
PROBE_STEP_S = 0.5
# The largest ceiling a run may use (x7_pd --breakaway-ceiling; a request
# above it is capped at it); each run's own is its "# probe:" line's
# ceiling_nm (probe_ceiling_valid), the request its ceiling_requested_nm.
PROBE_MAX_CEILING_NM = 2.0
PROBE_STILL_WINDOW_S = 2.0
PROBE_STILL_COUNTS = 2
PROBE_STILL_DEADLINE_S = 8.0
PROBE_ONSET_COUNTS = 3
PROBE_ONSET_SUSTAIN_S = 0.005
PROBE_OTHER_COUNTS = 6
PROBE_EXCURSION_RAD = math.radians(5.0)
PROBE_JOINTS = 7
ENCODER_COUNT_RAD = 2.0 * math.pi / 4096.0
# Both directions in one launch (legs=2, apps/gravity/breakaway_sequence.hpp):
# the second leg's posture gate, mirroring kProbeMatchPostureRad,
# kProbeMatchGravityNm, kProbeMatchJointFirst and kProbeMatchJointLast (the
# "# probe:" line declares them: match_posture_rad, match_gravity_nm,
# match_joints).
PROBE_MATCH_POSTURE_RAD = math.radians(3.0)
PROBE_MATCH_GRAVITY_NM = 0.05
PROBE_MATCH_JOINT_FIRST = 1
PROBE_MATCH_JOINT_LAST = 5
# The joints' names in the summary line (canonical order).
PROBE_JOINT_NAMES = ("base", "shoulder tilt", "upper-arm twist", "elbow",
                     "forearm twist", "wrist bend", "wrist rotation")


def probe_ceiling_well_formed(ceiling_nm):
    """apps/gravity/breakaway_probe.hpp's probeCeilingWellFormed: finite,
    a whole number of steps, at least one."""
    if not math.isfinite(ceiling_nm):
        return False
    steps = ceiling_nm / PROBE_STEP_NM
    whole = round(steps)
    return whole >= 1 and abs(steps - whole) <= 1e-6


def probe_ceiling_valid(ceiling_nm):
    """apps/gravity/breakaway_probe.hpp's probeCeilingValid: well formed
    and at most PROBE_MAX_CEILING_NM."""
    return (probe_ceiling_well_formed(ceiling_nm)
            and ceiling_nm <= PROBE_MAX_CEILING_NM + 1e-9)


PROBE_STATES = ("idle", "settling", "ramping", "onset", "ceiling",
                "not_still", "reverse", "other_moved", "aborted",
                "inconclusive", "posture_changed")
(P_IDLE, P_SETTLING, P_RAMPING, P_ONSET, P_CEILING, P_NOT_STILL, P_REVERSE,
 P_OTHER_MOVED, P_ABORTED, P_INCONCLUSIVE,
 P_POSTURE_CHANGED) = range(len(PROBE_STATES))
PROBE_KEYS = ("joint", "sign", "step_nm", "step_s", "ceiling_nm",
              "ceiling_requested_nm", "still_window_s", "still_counts", "still_deadline_s",
              "onset_counts", "onset_sustain_s", "other_counts")
# Since the two-direction run: legs, and with legs=2 the posture gate.
PROBE_LEGS_KEYS = ("legs",)
PROBE_MATCH_KEYS = ("match_posture_rad", "match_gravity_nm", "match_joints")
# Since the comparisons in encoder counts (2026-12-02): compare=counts, the
# line's last key.
PROBE_COMPARE_KEYS = ("compare",)
# Since the upper-arm twist's own limit (2026-12-02): the twist keys
# (PROBE_TWIST_KEYS, above) after compare=counts, at the constants of
# apps/gravity/breakaway_probe.hpp: joint 2 may be 12 counts from its still
# position when that is within 10 degrees of zero (other_counts otherwise);
# each summary line's last keys; and the servos' temperatures line (start
# and end, eight whole degrees C each, from 0 to 100).
PROBE_TWIST_JOINT = 2
PROBE_TWIST_COUNTS = 12
PROBE_TWIST_RANGE_RAD = math.radians(10.0)
PROBE_SUMMARY_TWIST_KEYS = ("twist_limit_counts", "old_limit_t",
                            "old_limit_level")
SERVO_TEMPERATURE_KEYS = ("start", "end")
SERVO_TEMPERATURE_MAX_C = 100
PROBE_STOP_KEYS = ("probe_joint", "probe_displacement_rad")
PROBE_SUMMARY_KEYS = ("state", "sign", "t_start", "t_ramp", "t_end",
                      "steps_held", "undetected_nm", "detected_nm", "t_onset",
                      "pending", "t_pending", "other_joint", "peak_after_rad",
                      "gravity_at_ramp_nm", "q_still", "q_release")
# The second leg's "# probe_summary2:" line: the same keys, then these.
PROBE_SUMMARY2_KEYS = PROBE_SUMMARY_KEYS + ("excursion_rad", "gate_joint",
                                            "gate_diff")
# The probe's comparisons recomputed from printed values: positions (%.6f)
# within two roundings, run times from two %.6f feedback stamps within
# 1 us, gravity terms (%.6f) within two roundings. A margin inside these is
# a comparison the log cannot decide.
PROBE_Q_TOL = 2e-6
PROBE_T_TOL = 1e-6
PROBE_G_TOL = 1e-6
# compare=counts: a logged position is the servo's whole count printed to
# %.6f, so it is within two roundings (1e-6 rad, 0.00065 count) of a whole
# number of counts from its anchor; one further than this is refused.
PROBE_COUNT_TOL = 0.05
PROBE_SUMMARY_TOL = 5e-7  # the summary's %.6f
# tau_request3 (%.4f) against probe_gravity and probe_bias (%.6f each),
# pd_tau being exactly 0.
PROBE_TAU_TOL = 5e-5 + 2 * 5e-7
PROBE_BIAS_TOL = 1e-6
# Undecided comparisons can leave several consistent internal states at
# once; far fewer than this in practice (the log prunes them each row).
PROBE_MAX_HYPOTHESES = 256
# x7_pd's motion stop (the newest header generation), mirroring
# apps/gravity/motion_envelope.hpp: 30 degrees from the release posture, or
# a mean speed above 2 rad/s over at least 50 ms, on joints 0..6.
STOP_DISPLACEMENT_RAD = math.radians(30.0)
STOP_SPEED_RAD_S = 2.0
STOP_SPEED_WINDOW_S = 0.05
STOP_JOINTS = 7
MOTION_STOP_KEYS = ("displacement_rad", "speed_rad_s", "speed_window_s",
                    "joints", "from")
MOTION_STOP_SUMMARY_KEYS = ("stopped", "kind", "joint", "value", "limit",
                            "t", "armed", "max_displacement_rad",
                            "max_speed_rad_s")
STOP_D_TOL = 2e-6      # two %.6f roundings: the row's q and the anchor's
# Two %.6f feedback stamps: their difference is within 1 us of the loop's
# own (the run time is that stamp less the origin's, which cancels).
STOP_STAMP_TOL = 1e-6
# A speed from %.6f positions and stamps over at least 50 ms: 4e-5 rad/s
# from the positions, 2e-5 relative from the stamps (at up to 10 rad/s).
STOP_V_TOL = 5e-4
STOP_SUMMARY_D_TOL = 5e-7  # the summary's %.6f
STOP_SUMMARY_V_TOL = 5e-5  # the summary's %.4f speeds
PD_KEYS = ("joint", "level", "kp", "kd", "cap_nm", "vel_tau_s", "ramp_s",
           "motion", "amplitude_rad", "peak_speed_rad_s", "move_delay_s")
PD_ESTIMATOR_KEYS = ("vel_hyst_rad", "vel_res_tau_s")
# x7_pd --rest-on-grid: the key is on the "# pd:" line only with the
# option, and then carries the tuning table's grid (one encoder count).
PD_GRID_KEY = "ref_grid_rad"
PD_REFERENCE_GRID_RAD = 2.0 * math.pi / 4096.0
# x7_pd --gains: the "# pd:" line's last key, gains=own, only with the
# option (after ref_grid_rad when both are there); the run's own figures
# are then the line's kp, kd and cap_nm (and a track's friction level and
# effort limit), within PD_GAIN_LIMITS.
PD_GAINS_KEY = "gains"
# x7_pd --lift-only: lift_only=1 on the "# pd:" line only with the option
# (after ref_grid_rad, before gains=own), on a step log of the shoulder
# tilt only, and then one "# pd_lift:" line right after the
# "# pd_summary:" line (none without the option): the lift's two
# decisions (at the engagement, and JointPd's at the step's time), each
# with the reading and the gravity term it was made on at full precision
# (%.17g) and its result, and the step's sign (rtctrl/arm/joint_pd.hpp's
# stepIsLift, lift_holds above).
PD_LIFT_KEY = "lift_only"
PD_LIFT_JOINT = 1
PD_LIFT_LINE_KEYS = ("engage_checked", "engage_q_rad", "engage_tau_g_nm",
                     "engage_lift", "step_checked", "step_q_rad",
                     "step_tau_g_nm", "step_lift", "sign")
# A summary's move_refused=3 (x7_pd --step --lift-only): the step dropped
# when its time came, the joint at rest on its anchor but the step not a
# lift then (JointPd's kNotALift).
PD_STEP_NOT_A_LIFT = 3
# The "# pd_lift:" values against the row each decision was made on, within
# the rows' print only (the full-precision values decide the lift; the
# rows cannot, near zero): the reading is the row's q1, printed %.6f, so
# within half a unit of its sixth decimal, 5e-7 rad; the gravity term is
# the row's tau_request1 less its pd_tau (the request is the gravity term
# plus the feedback, nothing else in a step run), both printed %.4f, so
# within two half units of the fourth decimal, 1e-4 Nm (on the engaging
# row pd_tau prints 0.0000: one bound serves both rows). PD_LIFT_EPS
# absorbs the parse and the subtraction in binary.
PD_LIFT_Q_TOL = 5e-7
PD_LIFT_TAU_TOL = 1e-4
PD_LIFT_EPS = 1e-12
# The "# pd:" and "# track:" figures --gains sets, in that order.
PD_OWN_KEYS = ("kp", "kd", "cap_nm")
PD_OWN_TRACK_KEYS = ("ff_friction_nm", "effort_limit_nm")
PD_SUMMARY_KEYS = ("clamped_updates", "move_started", "move_t0")
# anchor=release logs (the PD engages at the sample after the release
# marker): the "# pd:" line adds the anchor key (and always carries the
# estimator keys), the summary these.
PD_RELEASE_SUMMARY_KEYS = PD_SUMMARY_KEYS + (
    "engaged", "engage_t", "move_amplitude", "move_refused",
    "limiter_clamped_rows", "limiter_gated_rows")
PD_Q_TOL = 2e-6     # two %.6f roundings
PD_TAU_TOL = 5e-5   # one %.4f rounding
# The law recomputed from printed values: the row's t (%.4f) in the ramp,
# the positions and velocities (%.6f) times the gains, and pd_tau (%.4f).
PD_LAW_TOL = 3e-4
# The reference against the declared motion at a row's t (%.4f): at most
# the peak speed (or the profile's largest acceleration) times half a
# 0.1 ms print step, with room.
PD_PROFILE_TOL = 2e-4
PD_TIME_TOL = 1e-4  # the t column's 0.1 ms print step

# x7_pd --track (motion=track: candidate A on the elbow following a recorded
# motion after a home move, JointPd::startTrack): the "# track:" line's
# keys (in order) and the "# track_summary:" line's (in order); its columns
# with the PD's, above.
TRACK_KEYS = ("file_sha256", "frames", "frame_dt_s", "duration_s", "speed",
              "smooth_window", "smooth_passes", "rest_frames", "first_rad",
              "last_rad", "min_rad", "max_rad", "peak_speed_rad_s",
              "peak_accel_rad_s2", "start_delay_s", "home_peak_speed_rad_s",
              "home_peak_accel_rad_s2", "home_rest_s", "arrival_tol_rad",
              "arrival_dwell_s", "arrival_speed_rad_s", "loss_error_rad",
              "loss_time_s", "ff_model", "ff_rotor_kgm2", "ff_friction_nm",
              "ff_blend_rad_s", "ff_limit_nm", "effort_limit_nm",
              "speed_stop_rad_s", "tail_s")
# The friction level's load shares (JointPd::TrackFeedforward's load_lift
# and load_lower), the "# track:" line's last two keys since 2026-12-09; a
# log without them predates them and means 0 for both. kJoints has none:
# 0 unless --gains sets them.
TRACK_LOAD_KEYS = ("ff_load_lift", "ff_load_lower")
TRACK_SUMMARY_KEYS = ("set", "refused", "state", "t_start", "home_T",
                      "motion_t0", "arrival_joint", "arrival_by_speed",
                      "arrival_value", "arrival_t", "loss_joint", "loss_error",
                      "loss_since", "loss_t", "bad_sample",
                      "ff_clamped_updates", "effort_clamped_updates")
# The settings the "# track:" line must declare, mirroring elbow_pd's
# kTrack* constants (crane_x7_tuning.hpp), SplineTrajectory::Options'
# defaults (model/spline_trajectory.hpp: x7_pd offers no option for them)
# and TrackFeedforward's blend (arm/joint_pd.hpp); whole numbers are
# compared as text, the rest within the %.9g print. The four figures of
# TRACK_JOINT_KEYS are the joint's own (ARM_PD_JOINTS: track_settings_of);
# the values here are the elbow's, whose row elbow_pd's kTrackFf* and
# kTrackEffortLimitNm fill.
TRACK_INTEGER_SETTINGS = {"smooth_window": 5, "smooth_passes": 3,
                          "rest_frames": 20, "ff_model": 1}
TRACK_SETTINGS = {
    "speed": 1.0,
    "start_delay_s": 3.0,                    # kTrackStartDelayS
    "home_peak_speed_rad_s": 0.25,           # kTrackHomePeakSpeed
    "home_peak_accel_rad_s2": 1.0,           # kTrackHomePeakAccel
    "home_rest_s": 1.0,                      # kTrackHomeRestS
    "arrival_tol_rad": 0.0872664625997164788,  # kTrackArrivalTolRad (5 deg)
    "arrival_dwell_s": 0.5,                  # kTrackArrivalDwellS
    "arrival_speed_rad_s": 0.5,              # kTrackArrivalSpeed
    "loss_error_rad": 0.349065850398865915,  # kTrackLossErrorRad (20 deg)
    "loss_time_s": 0.5,                      # kTrackLossTimeS
    "ff_rotor_kgm2": 0.02,                   # kTrackFfRotor
    "ff_friction_nm": 0.2,                   # kTrackFfFrictionNm
    "ff_blend_rad_s": 0.02,                  # TrackFeedforward::blend
    "ff_limit_nm": 1.0,                      # kTrackFfLimitNm
    "effort_limit_nm": 1.5,                  # kTrackEffortLimitNm
    "tail_s": 1.0,                           # kTrackTailS
}
assert arm_pd_track_figures(ELBOW_PD_JOINT) == {
    key: TRACK_SETTINGS[key] for key in TRACK_JOINT_KEYS}


def track_settings_of(joint):
    """The settings a track log of the joint must declare: TRACK_SETTINGS
    (in its order) with the joint's own figures (ARM_PD_JOINTS) for
    TRACK_JOINT_KEYS."""
    own = arm_pd_track_figures(joint)
    return {key: own.get(key, value) for key, value in TRACK_SETTINGS.items()}


# Earlier values of a setting that a log may still declare, per joint: the
# elbow's friction level was 0.5 Nm until sitting 11's run (2026-12-04)
# showed its sliding friction to be about 0.18 Nm (the elbow's logs only:
# no other joint ran a track before). The rows are checked against the
# level the log declares.
TRACK_EARLIER_SETTINGS = {ELBOW_PD_JOINT: {"ff_friction_nm": (0.5,)}}
# The run's speed stop (x7_pd --speed-stop): kTrackSpeedStopMinRadS to
# kTrackSpeedStopRadS, the default.
TRACK_SPEED_STOP_MIN = 0.5
TRACK_SPEED_STOP_MAX = 4.0
# The home move's shortest duration (JointPd::kMinMoveLegS,
# gravity/track_support.hpp's kTrackHomeMinS): the CLI's window check uses it.
TRACK_HOME_MIN_S = 0.2
# The grid the app takes the column's figures on (track_support.hpp's
# kTrackCheckGridS): the spline may pass them between two grid points.
TRACK_GRID_S = 1e-3
# JointPd::TrackState by its log code (pd_track_state), and the only
# changes from one update to the next (5, 6 and 7 are final).
TRACK_STATES = ("none", "pending", "home move", "rest on the first frame",
                "following the motion", "done", "not arrived", "track lost")
(T_NONE, T_PENDING, T_HOME, T_REST, T_TRACKING, T_DONE, T_NOT_ARRIVED,
 T_HELD) = range(len(TRACK_STATES))
TRACK_NEXT = {T_NONE: (T_PENDING,), T_PENDING: (T_HOME,),
              T_HOME: (T_REST, T_HELD), T_REST: (T_TRACKING, T_NOT_ARRIVED),
              T_TRACKING: (T_DONE, T_HELD), T_DONE: (), T_NOT_ARRIVED: (),
              T_HELD: ()}
# Print roundings: %.9g (the "# track:" and "# pd:" lines' figures: half a
# unit in the ninth significant digit, relative), %g (the motion stop's
# speed, the sixth), %.9f (pd_tau, pd_ddq_ref, the feedforward's columns
# and pd_tau_applied in a track log), %.6f (positions, speeds, stamps, the
# summary's values). A row's run time after another's is the difference of
# two %.6f stamps (1 us); a summary time against a row's run time adds
# engage_t's and its own %.6f rounding.
TRACK_G9_REL = 5e-9
TRACK_G_REL = 5e-6
TRACK_F9_TOL = 5e-10
TRACK_F6_TOL = 5e-7
TRACK_RUN_T_TOL = 1e-6
TRACK_SUMMARY_T_TOL = 2e-6
# Floating-point slack for sums and products of the printed values.
TRACK_EPS = 1e-12
# The elbow's request less pd_tau_applied (the gravity term at the row's
# posture) on two rows with the same printed posture: two %.4f roundings of
# tau_request3 and two %.9f of pd_tau_applied. The posture's readings are
# whole encoder counts, so equal text is the same reading and the same
# gravity term.
TRACK_GRAVITY_SPREAD_TOL = 2 * 5e-5 + 2 * TRACK_F9_TOL + TRACK_EPS
# One row's gravity term, tau_request<j> - pd_tau_applied: one %.4f and one
# %.9f rounding (the friction level that follows the load).
TRACK_GRAVITY_TOL = 5e-5 + TRACK_F9_TOL + TRACK_EPS

# x7_pd --joint all (run_mode arm-pd), mirroring apps/gravity/float_app.cpp's
# appendPdAllHeaderLines, appendPdSummaryAll and appendTrackSummaryAll: the
# "# pd:" line's keys (in order; gains=own last, when any joint set its own
# figures), each arm joint's "# pd_joint:" line's (in order; a track's
# column on the app's 1 ms grid and its feedforward and effort figures
# after them), the shared "# track:" line's (the single joint's keys but
# the joint's own figures, with the stall watch's two), the summary lines'.
ARM_PD_KEYS = ("joints", "level", "vel_tau_s", "vel_hyst_rad",
               "vel_res_tau_s", "ramp_s", "motion", "move_delay_s", "anchor")
ARM_JOINT_KEYS = ("joint", "name", "kp", "kd", "cap_nm", "gains")
ARM_JOINT_COLUMN_KEYS = ("first_rad", "last_rad", "min_rad", "max_rad",
                         "peak_speed_rad_s", "peak_accel_rad_s2")
ARM_JOINT_TRACK_KEYS = ARM_JOINT_COLUMN_KEYS + (
    "ff_rotor_kgm2", "ff_friction_nm", "ff_limit_nm", "effort_limit_nm")
ARM_TRACK_KEYS = ("file_sha256", "frames", "frame_dt_s", "duration_s", "speed",
                  "smooth_window", "smooth_passes", "rest_frames",
                  "start_delay_s", "home_peak_speed_rad_s",
                  "home_peak_accel_rad_s2", "home_rest_s", "arrival_tol_rad",
                  "arrival_dwell_s", "arrival_speed_rad_s", "loss_error_rad",
                  "loss_time_s", "stall_time_s", "stall_progress_rad",
                  "ff_model", "ff_blend_rad_s", "speed_stop_rad_s", "tail_s")
# The stall watch's settings (elbow_pd's kTrackStallTimeS and
# kTrackStallProgressRad, 0.5 degrees): the all-joint track's alone.
ARM_STALL_SETTINGS = {"stall_time_s": 1.0,
                      "stall_progress_rad": 0.00872664625997164788}
# The shared settings an arm-pd track log must declare: TRACK_SETTINGS but
# the joint's own figures (TRACK_JOINT_KEYS, on the "# pd_joint:" lines),
# and the stall watch's.
ARM_TRACK_SETTINGS = dict(
    {key: value for key, value in TRACK_SETTINGS.items()
     if key not in TRACK_JOINT_KEYS}, **ARM_STALL_SETTINGS)
ARM_PD_SUMMARY_KEYS = ("engaged", "engage_t")
ARM_JOINT_SUMMARY_KEYS = ("joint", "clamped_updates", "ff_clamped_updates",
                          "effort_clamped_updates", "limiter_clamped_rows",
                          "limiter_gated_rows")
ARM_TRACK_SUMMARY_KEYS = ("set", "refused", "state", "t_start", "home_T",
                          "motion_t0", "arrival_joint", "arrival_by_speed",
                          "arrival_value", "arrival_t", "loss_joint",
                          "loss_error", "loss_since", "loss_t", "stall_joint",
                          "stall_progress", "stall_error", "stall_since",
                          "stall_t", "bad_sample")
# The joints' names in the messages (the "# pd_joint:" lines' and --joint's).
ARM_TITLES = tuple(f"the {name} (joint {j})"
                   for j, name in enumerate(PD_JOINT_NAMES))
# The replay of an arm-pd track's references against the recorded motion
# (--track-motion; tests/integration/track_motion.py, which gives the
# app's doubles: track_motion_port_test.py finds no difference at all from
# the C++). A tracking row's motion time is its feedback stamp less the
# motion's first row's (JointPd: t - trk_t0_, both run times of the same
# origin): two %.6f stamps, so within TRACK_RUN_T_TOL of the app's, and
# ARM_REPLAY_T_TOL with the run times' own double rounding (stamps near
# 1e6 s: an ulp of 1.2e-10 s). The reference at a time off by dt is off by
# at most (|rate| + |acceleration|_max dt) dt, its rate by (|acceleration|
# + jerk_max dt) dt and its acceleration by jerk_max dt (the spline's
# acceleration is linear between knots: its largest magnitude is at a
# knot, its slope the jerk; Spline.jerk_bound), each plus its own print:
# %.6f for the reference and its rate, %.9f for the acceleration. With the
# motions x7_pd accepts (peak speed at most 2 rad/s) the reference's
# tolerance is at most 2.5e-6 rad: a column of another joint, a reference
# 10 ms early or late, or one 2e-4 rad off is far outside it.
ARM_REPLAY_T_TOL = TRACK_RUN_T_TOL + 1e-9
# The stall watch's hypotheses (comparisons within print rounding of their
# bound, each way): far fewer than this in practice.
ARM_MAX_HYPOTHESES = 256

pd_params = {}
pd_fields = {}
pd_anchor_release = False
pd_stop = None  # the motion stop's summary (the newest generation only)
pd_motion_stopped = False  # ... and it says the motion stop ended the run
# The motion stop's displacement limit per arm joint: the common one, but
# the breakaway probe's own on the probed joint.
stop_limits = [STOP_DISPLACEMENT_RAD] * STOP_JOINTS
probe_sign = 0  # x7_pd --breakaway: the header's direction
probe_ceiling = 0.0  # ... its ceiling [Nm]
probe_levels = 0  # ... and the staircase's number of levels
probe_requested = 0.0  # ... the ceiling asked for [Nm]
probe_capped = False  # ... and capped at the maximum
probe_fields = {}  # ... and its "# probe_summary:" line
# ... its legs (1, or 2: both directions in one launch), whether its rows
# carry probe_leg (the logs with the legs key), and with legs=2 its
# "# probe_summary2:" line
probe_legs = 1
probe_leg_column = False
probe_fields2 = {}
# ... and whether its "# probe:" line says compare=counts (the position
# comparisons made in whole encoder half-counts; radians without the key)
probe_counts = False
# x7_pd --track: the "# track:" line's figures (floats; the whole numbers as
# ints), its run's speed stop, and the "# track_summary:" line's fields;
# and the settings the log's joint must declare (track_settings_of).
track = {}
track_fields = {}
pd_track_settings = {}
# The motion stop's speed limit: the constant, or a track's own.
stop_speed_limit = STOP_SPEED_RAD_S
# x7_pd --joint all: each arm joint's figures in force (its "# pd_joint:"
# line's, checked against the table or the bounds of --gains), the
# recorded motion rebuilt from --track-motion, and whether the rows'
# references are replayed against it (all but --test-skip-replay).
arm = []
arm_motion = None
arm_replay = False
if pd and pd_arm:
    pd_lines = [c for c in comments if c.startswith("# pd:")]
    assert len(pd_lines) == 1, "--pd: one '# pd:' line expected"
    pd_params = key_values(pd_lines[0])
    pd_own_gains = PD_GAINS_KEY in pd_params
    pd_expected_keys = ARM_PD_KEYS + ((PD_GAINS_KEY,) if pd_own_gains else ())
    assert tuple(pd_params) == pd_expected_keys, (
        f"--pd: '# pd:' keys {list(pd_params)}, expected "
        f"{list(pd_expected_keys)} in that order (run_mode arm-pd)")
    # Every arm joint at candidate A, on the reply-paced loop, in the newest
    # header generation (the motion stop), engaged at the release marker.
    assert reply_loop and pd_motion_stop_gen, (
        "--pd: an arm-PD log on the grid loop or without the "
        "'# motion_stop:' line (x7_pd --joint all runs on the reply-paced "
        "loop only, in the newest header generation)")
    assert pd_params["joints"] == f"0-{ARM_JOINTS - 1}", (
        f"--pd: joints={pd_params['joints']}, not 0-{ARM_JOINTS - 1} (every "
        "arm joint)")
    assert pd_params["level"] == "A", (
        f"--pd: level={pd_params['level']} in an arm-PD log (x7_pd --joint "
        "all runs candidate A only: level=A)")
    assert pd_params["anchor"] == "release", (
        f"--pd: anchor={pd_params['anchor']}, not release")
    pd_anchor_release = True
    pd_motion = pd_params["motion"]
    assert pd_motion in ("hold", "track"), (
        f"--pd: motion={pd_motion} in an arm-PD log (a hold, or a recorded "
        "motion: track)")
    assert pd_track == (pd_motion == "track")
    if pd_own_gains:
        assert pd_params[PD_GAINS_KEY] == "own", (
            f"--pd: {PD_GAINS_KEY}={pd_params[PD_GAINS_KEY]} (own is the only "
            "value; without --gains the key is absent)")
    declared = {k: float(pd_params[k]) for k in
                ("vel_tau_s", "vel_hyst_rad", "vel_res_tau_s", "ramp_s",
                 "move_delay_s")}
    for key, value in declared.items():
        assert math.isfinite(value), f"--pd: {key} is not finite"
    # The shared settings: the first joint's spec's (the joints without a
    # ladder take elbow_pd's velocity filter and ramp), the move delay the
    # track's or, in a hold, kMoveDelayS as a single joint's hold logs it.
    pd_move_delay = (TRACK_SETTINGS["start_delay_s"] if pd_track
                     else WRIST_PD_MOVE_DELAY_S)
    for key, value in (("vel_tau_s", ELBOW_PD_VEL_TAU_S),
                       ("ramp_s", ELBOW_PD_RAMP_S),
                       ("move_delay_s", pd_move_delay)):
        assert abs(declared[key] - value) <= 1e-12, (
            f"--pd: an arm-PD log declares {key}={pd_params[key]}, the tuning "
            f"table says {value:g}")
    hyst, res_tau = declared["vel_hyst_rad"], declared["vel_res_tau_s"]
    pd_hysteresis = not (hyst == 0.0 and res_tau == 0.0)
    if pd_hysteresis:
        assert (abs(hyst - WRIST_PD_VEL_HYST_RAD) <= 1e-11
                and abs(res_tau - WRIST_PD_VEL_RES_TAU_S) <= 1e-12), (
            f"--pd: velocity estimate vel_hyst_rad={pd_params['vel_hyst_rad']}"
            f" vel_res_tau_s={pd_params['vel_res_tau_s']}: neither the "
            f"default (both 0) nor the tuning table's hysteresis "
            f"({WRIST_PD_VEL_HYST_RAD:.9g}, {WRIST_PD_VEL_RES_TAU_S:g})")
    # One "# pd_joint:" line per arm joint, right after the "# pd:" line, in
    # canonical order: its name, the figures in force (the table's, or its
    # own within the bounds of --gains, changing at least one), and with a
    # track its column and its feedforward and effort figures.
    k_pd_line = comments.index(pd_lines[0])
    joint_lines = [c for c in comments if c.startswith("# pd_joint:")]
    assert len(joint_lines) == ARM_JOINTS, (
        f"--pd: {len(joint_lines)} '# pd_joint:' lines, {ARM_JOINTS} expected "
        "(one per arm joint)"
        + "".join(f"; none for {ARM_TITLES[j]}" for j in range(ARM_JOINTS)
                  if not any(c.startswith(f"# pd_joint: joint={j} ")
                             for c in joint_lines)))
    assert comments[k_pd_line + 1:k_pd_line + 1 + ARM_JOINTS] == joint_lines, (
        "--pd: the '# pd_joint:' lines do not follow the '# pd:' line")
    joint_keys = ARM_JOINT_KEYS + (ARM_JOINT_TRACK_KEYS if pd_track else ())
    for j, line in enumerate(joint_lines):
        title = ARM_TITLES[j]
        raw = key_values(line)
        assert raw.get("joint") == str(j), (
            f"--pd: '# pd_joint:' line {j + 1} is joint={raw.get('joint')}, "
            f"not {title} (canonical order)")
        assert tuple(raw) == joint_keys, (
            f"--pd: {title}'s '# pd_joint:' keys {list(raw)}, expected "
            f"{list(joint_keys)} in that order")
        assert raw["name"] == PD_JOINT_NAMES[j], (
            f"--pd: joint {j}'s '# pd_joint:' line names it {raw['name']}, "
            f"not {PD_JOINT_NAMES[j]}")
        assert raw["gains"] in ("own", "table"), (
            f"--pd: {title}'s gains={raw['gains']}, not own or table")
        figures = {}
        for key in joint_keys[2:]:
            if key == "gains":
                continue
            figures[key] = float(raw[key])
            assert math.isfinite(figures[key]), (
                f"--pd: {title}'s {key}={raw[key]} is not finite")
        table = ARM_PD_JOINTS[j]
        table_figures = {"kp": table[1][0], "kd": table[1][1],
                         "cap_nm": table[2]}
        own_keys = PD_OWN_KEYS
        if pd_track:
            table_figures.update(arm_pd_track_figures(j))
            own_keys = PD_OWN_KEYS + PD_OWN_TRACK_KEYS
            # the rotor's inertia and the feedforward's bound are always the
            # table's (--gains offers neither)
            for key in ("ff_rotor_kgm2", "ff_limit_nm"):
                assert abs(figures[key] - table_figures[key]) \
                        <= TRACK_G9_REL * abs(table_figures[key]) + TRACK_EPS, (
                    f"--pd: {title}'s {key}={raw[key]}, the table says "
                    f"{table_figures[key]:g}")
        own = raw["gains"] == "own"
        if own:
            # --gains on the joint: its figures within the option's bounds
            # (PD_GAIN_LIMITS), the effort limit at least the cap, and at
            # least one of them not the table's (parsePdGains refuses a
            # --gains that changes nothing).
            limits = PD_GAIN_LIMITS[j]
            for key in own_keys:
                low, high = limits[key]
                low = figures["cap_nm"] if low is None else low
                assert low <= figures[key] <= high, (
                    f"--pd: {title} has gains=own with {key}={raw[key]}, "
                    f"outside its bounds for --gains, {low:g} to {high:g}")
            assert any(abs(figures[key] - table_figures[key]) > 1e-12
                       for key in own_keys), (
                f"--pd: {title} has gains=own but every figure is candidate "
                f"A's ({' '.join(f'{key}={raw[key]}' for key in own_keys)}):"
                " --gains must change something")
        else:
            # the table's figures, exactly as printed
            for key in own_keys:
                assert abs(figures[key] - table_figures[key]) \
                        <= TRACK_G9_REL * abs(table_figures[key]) + 1e-12, (
                    f"--pd: {title} has gains=table with {key}={raw[key]}, "
                    f"the table says {table_figures[key]:g}")
        joint = {"j": j, "name": PD_JOINT_NAMES[j], "title": title,
                 "own": own, "kp": figures["kp"], "kd": figures["kd"],
                 "cap": figures["cap_nm"], "text": raw}
        if pd_track:
            joint.update(
                rotor=figures["ff_rotor_kgm2"],
                friction=figures["ff_friction_nm"],
                ff_limit=figures["ff_limit_nm"],
                effort=figures["effort_limit_nm"],
                **{key: figures[key] for key in ARM_JOINT_COLUMN_KEYS})
            # the column (the %.9g print keeps the order of the values it
            # rounds, so these compare exactly)
            assert joint["min_rad"] <= joint["first_rad"] <= joint["max_rad"] \
                and joint["min_rad"] <= joint["last_rad"] <= joint["max_rad"], (
                f"--pd: {title}'s first_rad={raw['first_rad']} or last_rad="
                f"{raw['last_rad']} outside min_rad={raw['min_rad']}.."
                f"max_rad={raw['max_rad']}")
            assert joint["peak_speed_rad_s"] >= 0.0 \
                and joint["peak_accel_rad_s2"] >= 0.0, (
                f"--pd: {title}'s peak_speed_rad_s or peak_accel_rad_s2 "
                "negative")
        arm.append(joint)
    # gains=own on the "# pd:" line if and only if some joint has its own.
    own_joints = [a["title"] for a in arm if a["own"]]
    assert pd_own_gains == bool(own_joints), (
        f"--pd: {', '.join(own_joints)} gains=own on its '# pd_joint:' line, "
        f"but the '# pd:' line does not end with {PD_GAINS_KEY}=own"
        if own_joints else
        f"--pd: the '# pd:' line ends with {PD_GAINS_KEY}=own, but every "
        "'# pd_joint:' line says gains=table")
    pd_setting = ("candidate A, some joints with their own gains"
                  if pd_own_gains else "candidate A")
    if pd_track:
        # The shared "# track:" line, right after the last "# pd_joint:"
        # line (the motion stop's follows it).
        track_lines = [c for c in comments if c.startswith("# track:")]
        assert len(track_lines) == 1, (
            "--pd: one '# track:' line expected (motion=track)")
        k_last = k_pd_line + ARM_JOINTS
        assert comments[k_last + 1:k_last + 2] == track_lines, (
            "--pd: the '# track:' line does not follow the last "
            "'# pd_joint:' line")
        raw_track = key_values(track_lines[0])
        assert tuple(raw_track) == ARM_TRACK_KEYS, (
            f"--pd: '# track:' keys {list(raw_track)}, expected "
            f"{list(ARM_TRACK_KEYS)} in that order (run_mode arm-pd)")
        sha = raw_track["file_sha256"]
        assert len(sha) == 64 and all(ch in "0123456789abcdef" for ch in sha), (
            f"--pd: track file_sha256={sha} is not 64 lowercase hex digits")
        for key in ("frames",) + tuple(TRACK_INTEGER_SETTINGS):
            assert raw_track[key].isascii() and raw_track[key].isdigit(), (
                f"--pd: track {key}={raw_track[key]} is not a whole number")
            track[key] = int(raw_track[key])
        for key in ARM_TRACK_KEYS:
            if key == "file_sha256" or key in track:
                continue
            track[key] = float(raw_track[key])
            assert math.isfinite(track[key]), (
                f"--pd: track {key}={raw_track[key]} is not finite")
        for key, value in TRACK_INTEGER_SETTINGS.items():
            assert track[key] == value, (
                f"--pd: track {key}={raw_track[key]}, the setting is {value}")
        for key, value in ARM_TRACK_SETTINGS.items():
            assert abs(track[key] - value) <= TRACK_G9_REL * abs(value) \
                    + TRACK_EPS, (
                f"--pd: track {key}={raw_track[key]}, the setting is "
                f"{value:.9g}")
        assert track["frames"] >= 2, (
            f"--pd: track frames={track['frames']} (at least 2)")
        assert track["frame_dt_s"] > 0.0 and track["duration_s"] > 0.0, (
            "--pd: track frame_dt_s or duration_s not positive")
        spline_s = (track["frame_dt_s"]
                    * (track["frames"] - 1 + 2 * track["rest_frames"])
                    / track["speed"])
        assert abs(track["duration_s"] - spline_s) <= TRACK_G9_REL * (
                track["duration_s"] + spline_s) + TRACK_EPS, (
            f"--pd: track duration_s={raw_track['duration_s']}, the spline "
            f"of {track['frames']} frames {raw_track['frame_dt_s']} s apart "
            f"with {track['rest_frames']} rest frames at each end lasts "
            f"{spline_s:.9g} s")
        # The run's speed stop, within the CLI's range, every joint's peak
        # reference speed at most half of it (trackSpeedRefusal); the window
        # at least the CLI's shortest.
        speed_stop = track["speed_stop_rad_s"]
        assert TRACK_SPEED_STOP_MIN <= speed_stop <= TRACK_SPEED_STOP_MAX, (
            f"--pd: track speed_stop_rad_s={raw_track['speed_stop_rad_s']}, "
            f"outside [{TRACK_SPEED_STOP_MIN:g}, {TRACK_SPEED_STOP_MAX:g}]")
        for a in arm:
            assert a["peak_speed_rad_s"] <= 0.5 * speed_stop \
                    + TRACK_G9_REL * speed_stop + TRACK_EPS, (
                f"--pd: {a['title']}'s peak_speed_rad_s="
                f"{a['text']['peak_speed_rad_s']} above half the speed stop "
                f"{raw_track['speed_stop_rad_s']}")
        cli_needed = (TRACK_SETTINGS["start_delay_s"] + TRACK_HOME_MIN_S
                      + TRACK_SETTINGS["home_rest_s"] + track["duration_s"]
                      + TRACK_SETTINGS["tail_s"])
        assert evaluation_window_s >= cli_needed \
                - TRACK_G9_REL * track["duration_s"] - TRACK_EPS, (
            f"--pd: evaluation_window_s {evaluation_window_s:g} is shorter "
            f"than the {cli_needed:.9g} s the track needs at the least")
        # The recorded motion (--track-motion): its file's SHA-256 the
        # log's, and rebuilt as the app builds it (track_motion.py, the
        # header's speed and smoothing): its frames, spacing and duration
        # the line's, and every joint's column on the app's 1 ms grid its
        # "# pd_joint:" figures, each within its %.9g print.
        assert track_motion_path is not None, (
            "--pd: an arm-PD track log is checked only against its recorded "
            "motion: give the motion's file with --track-motion FILE.zvs "
            "(every joint's reference is replayed against it)")
        with open(track_motion_path, "rb") as f:
            motion_sha = hashlib.sha256(f.read()).hexdigest()
        assert motion_sha == sha, (
            f"--pd: --track-motion {track_motion_path} has SHA-256 "
            f"{motion_sha}, the log's file_sha256 is {sha} (not the motion "
            "this run followed)")
        sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
        import track_motion
        try:
            arm_motion, motion_frames, motion_dt = track_motion.from_zvs(
                track_motion_path, track["speed"], track["smooth_window"],
                track["smooth_passes"], track["rest_frames"])
        except track_motion.MotionError as e:
            raise AssertionError(
                f"--pd: the recorded motion cannot be rebuilt as the app "
                f"builds it: {e}") from None
        assert motion_frames == track["frames"], (
            f"--pd: track frames={track['frames']}, the motion's file has "
            f"{motion_frames}")
        for key, value in (("frame_dt_s", motion_dt),
                           ("duration_s", arm_motion.duration())):
            assert abs(track[key] - value) <= TRACK_G9_REL * abs(value) \
                    + TRACK_EPS, (
                f"--pd: track {key}={raw_track[key]}, the motion gives "
                f"{value:.9g}")
        arm_replay = not test_skip_replay
        if arm_replay:
            for a in arm:
                column = arm_motion.column(a["j"])
                for key in ARM_JOINT_COLUMN_KEYS:
                    assert abs(a[key] - column[key]) \
                            <= TRACK_G9_REL * abs(column[key]) + TRACK_EPS, (
                        f"--pd: {a['title']}'s {key}={a['text'][key]}, the "
                        f"recorded motion's column gives {column[key]:.9g}")
    else:
        assert track_motion_path is None, (
            "--pd: --track-motion with an arm-PD hold log (only a track "
            "follows a recorded motion)")
        assert not test_skip_replay, (
            "--pd: --test-skip-replay with an arm-PD hold log")
    # x7_pd --lift-only is the tilt's step's: never in an arm-PD log.
    assert not pd_lift_lines, (
        f"--pd: a '{PD_LIFT_LINE_TAG}' line in an arm-PD log")
    # The summaries: "# pd_summary:" with the engagement only, then one
    # "# pd_joint_summary:" per arm joint in order (each a count), against
    # the rows below.
    raw_fields = key_values(pd_summary_line)
    assert tuple(raw_fields) == ARM_PD_SUMMARY_KEYS, (
        f"--pd: '# pd_summary:' keys {list(raw_fields)}, expected "
        f"{list(ARM_PD_SUMMARY_KEYS)} in that order (run_mode arm-pd)")
    assert raw_fields["engaged"] in ("0", "1"), (
        "--pd: engaged is not 0 or 1")
    pd_fields = {"engaged": int(raw_fields["engaged"]),
                 "engage_t": float(raw_fields["engage_t"])}
    assert math.isfinite(pd_fields["engage_t"]), "--pd: engage_t not finite"
    summary_lines = [c for c in comments + footer + pd_joint_summary_lines
                     if c.startswith("# pd_joint_summary:")]
    assert len(pd_joint_summary_lines) == ARM_JOINTS \
        and len(summary_lines) == ARM_JOINTS, (
        f"--pd: {len(pd_joint_summary_lines)} '# pd_joint_summary:' lines "
        f"right after the '# pd_summary:' line ({len(summary_lines)} in "
        f"all), {ARM_JOINTS} expected (one per arm joint)")
    for j, line in enumerate(pd_joint_summary_lines):
        raw = key_values(line)
        assert tuple(raw) == ARM_JOINT_SUMMARY_KEYS, (
            f"--pd: '# pd_joint_summary:' keys {list(raw)}, expected "
            f"{list(ARM_JOINT_SUMMARY_KEYS)} in that order")
        assert raw["joint"] == str(j), (
            f"--pd: '# pd_joint_summary:' line {j + 1} is joint="
            f"{raw['joint']}, not {ARM_TITLES[j]} (canonical order)")
        for key in ARM_JOINT_SUMMARY_KEYS[1:]:
            assert raw[key].isascii() and raw[key].isdigit(), (
                f"--pd: {ARM_TITLES[j]}'s pd_joint_summary {key}={raw[key]} "
                "is not a count")
            arm[j][key] = int(raw[key])
    if pd_track:
        raw_track_fields = key_values(track_summary_line)
        assert tuple(raw_track_fields) == ARM_TRACK_SUMMARY_KEYS, (
            f"--pd: '# track_summary:' keys {list(raw_track_fields)}, "
            f"expected {list(ARM_TRACK_SUMMARY_KEYS)} in that order (run_mode "
            "arm-pd)")
        joints_allowed = ("-1",) + tuple(str(j) for j in range(ARM_JOINTS))
        for key, allowed in (("set", ("0", "1")), ("refused", ("0", "1", "2")),
                             ("state", tuple(str(s) for s in
                                             range(len(TRACK_STATES)))),
                             ("arrival_joint", joints_allowed),
                             ("arrival_by_speed", ("0", "1")),
                             ("loss_joint", joints_allowed),
                             ("stall_joint", joints_allowed),
                             ("bad_sample", ("0", "1"))):
            assert raw_track_fields[key] in allowed, (
                f"--pd: track_summary {key}={raw_track_fields[key]}, not one "
                f"of {', '.join(allowed)}")
            track_fields[key] = int(raw_track_fields[key])
        for key in ("t_start", "home_T", "motion_t0", "arrival_value",
                    "arrival_t", "loss_error", "loss_since", "loss_t",
                    "stall_progress", "stall_error", "stall_since",
                    "stall_t"):
            track_fields[key] = float(raw_track_fields[key])
            assert math.isfinite(track_fields[key]), (
                f"--pd: track_summary {key} is not finite")
        assert not (track_fields["set"] and track_fields["refused"]), (
            "--pd: track_summary set=1 together with refused="
            f"{track_fields['refused']}")
elif pd:
    pd_table = PD_TABLES[pd_run_mode]
    pd_joint = pd_table["joint"]
    pd_lines = [c for c in comments if c.startswith("# pd:")]
    assert len(pd_lines) == 1, "--pd: one '# pd:' line expected"
    pd_params = key_values(pd_lines[0])
    # The generation: anchor=release (the PD engages after the marker, the
    # estimator keys always present), or anchor at start (no anchor key;
    # the estimator keys present or not, as in the two wrist sittings).
    pd_anchor_release = "anchor" in pd_params
    if pd_anchor_release:
        assert pd_params["anchor"] == "release", (
            f"--pd: unknown anchor={pd_params['anchor']} (release is the "
            "only value; logs anchored at the first cycle carry no key)")
    pd_has_estimator = pd_anchor_release or any(
        k in pd_params for k in PD_ESTIMATOR_KEYS)
    pd_has_grid = PD_GRID_KEY in pd_params
    pd_own_gains = PD_GAINS_KEY in pd_params
    pd_lift_only = PD_LIFT_KEY in pd_params
    pd_expected_keys = (PD_KEYS
                        + (PD_ESTIMATOR_KEYS if pd_has_estimator else ())
                        + (("anchor",) if pd_anchor_release else ())
                        + ((PD_GRID_KEY,) if pd_has_grid else ())
                        + ((PD_LIFT_KEY,) if pd_lift_only else ())
                        + ((PD_GAINS_KEY,) if pd_own_gains else ()))
    assert tuple(sorted(pd_params)) == tuple(sorted(pd_expected_keys)), (
        f"--pd: '# pd:' keys {sorted(pd_params)}, expected "
        f"{sorted(pd_expected_keys)}")
    if pd_lift_only:
        # x7_pd --lift-only: lift_only=1, the line's last key, or the last
        # but one before gains=own (so after ref_grid_rad when both are
        # there).
        assert list(pd_params)[-2 if pd_own_gains else -1] == PD_LIFT_KEY, (
            f"--pd: {PD_LIFT_KEY}={pd_params[PD_LIFT_KEY]} is not where "
            "x7_pd writes it (the '# pd:' line's last key, or the last but "
            f"one before {PD_GAINS_KEY}=own)")
        assert pd_params[PD_LIFT_KEY] == "1", (
            f"--pd: {PD_LIFT_KEY}={pd_params[PD_LIFT_KEY]} (1 is the only "
            "value; without --lift-only the key is absent)")
    if pd_own_gains:
        # x7_pd --gains: gains=own, the line's last key (after ref_grid_rad
        # when both are there).
        assert pd_params[PD_GAINS_KEY] == "own", (
            f"--pd: {PD_GAINS_KEY}={pd_params[PD_GAINS_KEY]} (own is the only "
            "value; without --gains the key is absent)")
        assert list(pd_params)[-1] == PD_GAINS_KEY, (
            f"--pd: {PD_GAINS_KEY}=own is not the '# pd:' line's last key")
    # The motion stop came with anchor=release (its posture is the engaging
    # sample's); the elbow came with the motion stop, on the reply-paced
    # loop only.
    if pd_motion_stop_gen:
        assert pd_anchor_release, (
            "--pd: a '# motion_stop:' line without anchor=release")
    if pd_run_mode == "elbow-pd":
        assert pd_motion_stop_gen, (
            "--pd: an elbow-PD log without the '# motion_stop:' line (elbow "
            "logs exist only in the newest header generation)")
        assert reply_loop, (
            "--pd: an elbow-PD log of the grid loop (the elbow runs on the "
            "reply-paced loop only)")
    if pd_table["levels"] is None:
        # A joint without a ladder came with x7_pd's --joint on every arm
        # joint: the newest generation, on the reply-paced loop only.
        assert pd_motion_stop_gen, (
            f"--pd: a {PD_LABELS[pd_run_mode]} log without the "
            f"'# motion_stop:' line ({pd_table['name']} logs exist only in "
            "the newest header generation)")
        assert reply_loop, (
            f"--pd: a {PD_LABELS[pd_run_mode]} log of the grid loop (the "
            f"{pd_table['name']} runs on the reply-paced loop only)")
    if pd_probe:
        assert pd_motion_stop_gen, (
            "--pd: a breakaway-probe log without the '# motion_stop:' line "
            "(probe logs exist only in the newest header generation)")
        assert reply_loop, (
            "--pd: a breakaway-probe log of the grid loop (the probe runs on "
            "the reply-paced loop only)")
    assert pd_params["joint"] == str(pd_joint), (
        f"--pd: the PD is on joint {pd_params['joint']}, not "
        f"{pd_table['title']} {pd_joint} (run_mode {pd_run_mode})")
    if pd_probe:
        # No PD: level 0, zero gains, a hold.
        assert pd_params["level"] == "0", (
            f"--pd: a breakaway-probe log of gain level {pd_params['level']} "
            "(the probe runs with zero gains: level=0)")
        pd_level = 0
        level_kp, level_kd = 0.0, 0.0
        assert pd_params["motion"] == "hold", (
            f"--pd: a breakaway-probe log with motion={pd_params['motion']} "
            "(the probe has no reference motion: hold)")
    elif pd_params["level"] == "A":
        # Candidate A: every joint's (ARM_PD_JOINTS), with its own gains and
        # cap, and a hold (its first trial has no reference motion), or a
        # hold with its reference step (x7_pd --step), or a track (x7_pd
        # --track); on the reply-paced loop only (x7_pd refuses --level A
        # on the grid loop), hence in the newest generation.
        assert pd_params["motion"] in ("hold", "step", "track"), (
            f"--pd: a candidate-A log with motion={pd_params['motion']} "
            "(candidate A runs as a hold, or a hold with its reference "
            "step: never a move); or it follows a recorded motion "
            "(motion=track)")
        assert reply_loop and pd_motion_stop_gen, (
            f"--pd: a candidate-A log of {pd_table['title']} {pd_joint} "
            "on the grid loop or without the '# motion_stop:' line "
            "(candidate A runs on the reply-paced loop only, in the newest "
            "header generation)")
        pd_level = "A"
        level_kp, level_kd = pd_table["candidate_a"]
        pd_cap = pd_table["candidate_a_cap"]
    else:
        # A ladder level: the wrist's and the elbow's only.
        assert pd_table["levels"] is not None, (
            f"--pd: level={pd_params['level']} on {pd_table['title']} "
            f"{pd_joint}: the {pd_table['name']} PD has no gain levels "
            "(candidate A only: level=A)")
        assert pd_params["level"] in ("1", "2", "3"), (
            f"--pd: unknown gain level {pd_params['level']}")
        pd_level = int(pd_params["level"])
        level_kp, level_kd = pd_table["levels"][pd_level - 1]
        # The reference step is candidate A's (x7_pd --step requires
        # --level A). The two messages keep their words from when only the
        # elbow offered candidate A ("on the elbow"): only the wrist's and
        # the elbow's logs reach them, and their texts stay as they were.
        assert pd_params["motion"] != "step", (
            f"--pd: motion=step at level {pd_level} on "
            f"{pd_table['title']} {pd_joint}: the reference step is "
            "candidate A's only (level=A, on the elbow)")
        # So is the track (x7_pd --track requires --level A).
        assert pd_params["motion"] != "track", (
            f"--pd: motion=track at level {pd_level} on "
            f"{pd_table['title']} {pd_joint}: the track is candidate A's "
            "only (level=A, on the elbow)")
    if pd_level != "A":
        pd_cap = pd_table["cap"]
    # The verdict's and the messages' name of the setting.
    pd_setting = ("candidate A" if pd_level == "A"
                  else f"level {pd_level}")
    declared = {k: float(pd_params[k]) for k in pd_expected_keys
                if k not in ("joint", "level", "motion", "anchor",
                             PD_GAINS_KEY, PD_LIFT_KEY)}
    for key, value in declared.items():
        assert math.isfinite(value), f"--pd: {key} is not finite"
    # x7_pd --gains (gains=own): the joint ran with its own gains, candidate
    # A's figures set for the run, so at level=A only; its kp, kd and cap_nm
    # within the option's bounds (PD_GAIN_LIMITS) instead of the table's,
    # and every check and replay below uses them (a track log's friction
    # level and effort limit: with the "# track:" line, below).
    if pd_own_gains:
        assert pd_level == "A", (
            f"--pd: {PD_GAINS_KEY}=own at level {pd_level} on "
            f"{pd_table['title']} {pd_joint}: --gains sets candidate A's "
            "figures for one run (level=A only)")
        pd_limits = PD_GAIN_LIMITS[pd_joint]
        for key in PD_OWN_KEYS:
            low, high = pd_limits[key]
            assert low <= declared[key] <= high, (
                f"--pd: {PD_GAINS_KEY}=own declares {key}={pd_params[key]}, "
                f"outside the {pd_table['name']}'s bounds for --gains, "
                f"{low:g} to {high:g}")
        level_kp, level_kd, pd_cap = (declared[key] for key in PD_OWN_KEYS)
    pd_hysteresis = False
    if pd_has_estimator:
        hyst = declared["vel_hyst_rad"]
        res_tau = declared["vel_res_tau_s"]
        if hyst == 0.0 and res_tau == 0.0:
            pd_hysteresis = False
        else:
            # at a ladder level the hysteresis is the wrist's; with
            # candidate A it is offered on every joint (the same values)
            assert pd_table["hysteresis"] or pd_level == "A", (
                f"--pd: velocity estimate vel_hyst_rad="
                f"{pd_params['vel_hyst_rad']} vel_res_tau_s="
                f"{pd_params['vel_res_tau_s']} at level {pd_level} on the "
                f"{pd_table['name']}, which has the velocity hysteresis "
                "with candidate A only (both must be 0)")
            assert (abs(hyst - WRIST_PD_VEL_HYST_RAD) <= 1e-11
                    and abs(res_tau - WRIST_PD_VEL_RES_TAU_S) <= 1e-12), (
                f"--pd: velocity estimate vel_hyst_rad="
                f"{pd_params['vel_hyst_rad']} vel_res_tau_s="
                f"{pd_params['vel_res_tau_s']}: neither the default (both "
                f"0) nor the tuning table's hysteresis "
                f"({WRIST_PD_VEL_HYST_RAD:.9g}, {WRIST_PD_VEL_RES_TAU_S:g})")
            pd_hysteresis = True
    pd_motion = pd_params["motion"]
    assert pd_motion in ("hold", "move", "step", "track"), (
        f"--pd: unknown motion {pd_motion}")
    # References at rest on the encoder grid: candidate A's, in a hold or
    # a step (x7_pd refuses the option anywhere else). 0 without the key.
    pd_grid = 0.0
    if pd_has_grid:
        pd_grid = declared[PD_GRID_KEY]
        assert abs(pd_grid - PD_REFERENCE_GRID_RAD) <= 1e-11, (
            f"--pd: {PD_GRID_KEY}={pd_params[PD_GRID_KEY]} is not the "
            f"tuning table's grid ({PD_REFERENCE_GRID_RAD:.9g} rad, one "
            "encoder count; without the option the key is absent)")
        assert pd_level == "A", (
            f"--pd: {PD_GRID_KEY} at level {pd_level}: references at rest "
            "on the encoder grid are candidate A's only (level=A)")
        assert pd_anchor_release, (
            f"--pd: {PD_GRID_KEY} without anchor=release")
        assert pd_motion in ("hold", "step"), (
            f"--pd: {PD_GRID_KEY} with motion={pd_motion}: the option is "
            "offered in a hold and a step only")
    # x7_pd --lift-only: the shoulder tilt's step only (the step itself
    # brings level=A, anchor=release and the reply-paced loop, checked
    # above for every step log); a step set must have been a lift at the
    # engaging row (below, with the rows).
    if pd_lift_only:
        assert pd_joint == PD_LIFT_JOINT, (
            f"--pd: {PD_LIFT_KEY}=1 on {pd_table['title']} {pd_joint}: "
            "--lift-only is offered on the shoulder tilt joint "
            f"{PD_LIFT_JOINT} only")
        assert pd_motion == "step", (
            f"--pd: {PD_LIFT_KEY}=1 with motion={pd_motion}: --lift-only is "
            "a step's option (motion=step)")
    # ... and its "# pd_lift:" line: one, right after the "# pd_summary:"
    # line, with exactly PD_LIFT_LINE_KEYS in that order, only with
    # lift_only=1. Each decision is either evaluated (checked=1: its
    # values finite, its result 0 or 1) or not (checked=0: both values 0
    # and the result 0); the result must be lift_holds on the logged values
    # with the logged sign, exactly (they are the app's doubles, %.17g).
    pd_lift = None
    if not pd_lift_only:
        assert not pd_lift_lines, (
            f"--pd: a '{PD_LIFT_LINE_TAG}' line in a log whose '# pd:' line "
            f"does not carry {PD_LIFT_KEY}=1 (x7_pd writes it with "
            "--lift-only only)")
    else:
        assert pd_lift_lines, (
            f"--pd: {PD_LIFT_KEY}=1 but no '{PD_LIFT_LINE_TAG}' line (x7_pd "
            "--lift-only writes one, right after the '# pd_summary:' line)")
        assert len(pd_lift_lines) == 1, (
            f"--pd: {len(pd_lift_lines)} '{PD_LIFT_LINE_TAG}' lines, one "
            "expected")
        assert pd_lift_line is not None, (
            f"--pd: the '{PD_LIFT_LINE_TAG}' line does not come right after "
            "the '# pd_summary:' line")
        raw_lift = key_values(pd_lift_line)
        assert tuple(raw_lift) == PD_LIFT_LINE_KEYS, (
            f"--pd: '{PD_LIFT_LINE_TAG}' keys {list(raw_lift)}, expected "
            f"{list(PD_LIFT_LINE_KEYS)} in that order")
        assert raw_lift["sign"] in ("+1", "-1"), (
            f"--pd: pd_lift sign={raw_lift['sign']} (+1 or -1, the step's "
            "direction)")
        pd_lift = {"sign": int(raw_lift["sign"])}
        pd_lift_text = raw_lift  # the values as logged, for the messages
        for which in ("engage", "step"):
            for flag in (f"{which}_checked", f"{which}_lift"):
                assert raw_lift[flag] in ("0", "1"), (
                    f"--pd: pd_lift {flag}={raw_lift[flag]} is not 0 or 1")
                pd_lift[flag] = raw_lift[flag] == "1"
            for key in (f"{which}_q_rad", f"{which}_tau_g_nm"):
                try:
                    pd_lift[key] = float(raw_lift[key])
                except ValueError:
                    raise AssertionError(
                        f"--pd: pd_lift {key}={raw_lift[key]} is not a "
                        "number") from None
                assert math.isfinite(pd_lift[key]), (
                    f"--pd: pd_lift {key}={raw_lift[key]} is not finite")
            q_key, g_key = f"{which}_q_rad", f"{which}_tau_g_nm"
            if not pd_lift[f"{which}_checked"]:
                assert pd_lift[q_key] == 0.0 and pd_lift[g_key] == 0.0 \
                    and not pd_lift[f"{which}_lift"], (
                        f"--pd: pd_lift {which}_checked=0 with {q_key}="
                        f"{raw_lift[q_key]} {g_key}={raw_lift[g_key]} "
                        f"{which}_lift={raw_lift[f'{which}_lift']} (a decision "
                        "not evaluated has 0, 0 and 0)")
                continue
            holds = lift_holds(pd_lift[q_key], pd_lift[g_key],
                               pd_lift["sign"])
            assert pd_lift[f"{which}_lift"] == holds, (
                f"--pd: pd_lift {which}_lift={raw_lift[f'{which}_lift']}, "
                f"but {q_key}={raw_lift[q_key]} with {g_key}="
                f"{raw_lift[g_key]} is {'' if holds else 'not '}a lift for "
                f"a step of sign {raw_lift['sign']} (it needs "
                f"{'a negative' if pd_lift['sign'] > 0 else 'a positive'} "
                f"reading and a gravity term of the step's sign, both "
                "strictly)")
    # The delay after the marker: the motion's (shared by both joints), or
    # candidate A's step's (move_delay_s carries it in a step log), or the
    # track's home move's.
    pd_move_delay = (pd_table["candidate_a_step"][1] if pd_motion == "step"
                     else TRACK_SETTINGS["start_delay_s"] if pd_track
                     else WRIST_PD_MOVE_DELAY_S)
    if pd_track:
        # x7_pd --track: the "# track:" line, right after the "# pd:" line
        # (the motion stop's follows it): the motion as loaded, the joint's
        # column on the app's 1 ms grid, and the track's settings (the
        # shared ones and the joint's own figures).
        assert pd_anchor_release and reply_loop, (
            "--pd: a track log (motion=track) without anchor=release or on "
            "the grid loop (the track runs on the reply-paced loop only)")
        track_lines = [c for c in comments if c.startswith("# track:")]
        assert len(track_lines) == 1, (
            "--pd: one '# track:' line expected (motion=track)")
        k_pd_line = comments.index(pd_lines[0])
        assert comments[k_pd_line + 1:k_pd_line + 2] == track_lines, (
            "--pd: the '# track:' line does not follow the '# pd:' line")
        raw_track = key_values(track_lines[0])
        # Since 2026-12-09 the line ends with the two load shares; a log
        # without them predates them (both 0).
        track_load_keys = (TRACK_LOAD_KEYS
                           if tuple(raw_track) == TRACK_KEYS + TRACK_LOAD_KEYS
                           else ())
        assert tuple(raw_track) == TRACK_KEYS + track_load_keys, (
            f"--pd: '# track:' keys {list(raw_track)}, expected "
            f"{list(TRACK_KEYS + TRACK_LOAD_KEYS)} in that order (or, in a "
            f"log before 2026-12-09, without the last two)")
        sha = raw_track["file_sha256"]
        assert len(sha) == 64 and all(ch in "0123456789abcdef" for ch in sha), (
            f"--pd: track file_sha256={sha} is not 64 lowercase hex digits")
        for key in ("frames",) + tuple(TRACK_INTEGER_SETTINGS):
            assert raw_track[key].isascii() and raw_track[key].isdigit(), (
                f"--pd: track {key}={raw_track[key]} is not a whole number")
            track[key] = int(raw_track[key])
        for key in TRACK_KEYS + track_load_keys:
            if key == "file_sha256" or key in track:
                continue
            track[key] = float(raw_track[key])
            assert math.isfinite(track[key]), (
                f"--pd: track {key}={raw_track[key]} is not finite")
        for key in TRACK_LOAD_KEYS:
            track.setdefault(key, 0.0)
        for key, value in TRACK_INTEGER_SETTINGS.items():
            assert track[key] == value, (
                f"--pd: track {key}={raw_track[key]}, the setting is {value}")
        pd_track_settings = track_settings_of(pd_joint)
        if pd_own_gains:
            # x7_pd --gains: the run's own friction level and effort limit,
            # within the option's bounds, the effort limit at least the cap;
            # the replay (check_track) then uses them.
            low, high = pd_limits["ff_friction_nm"]
            assert low <= track["ff_friction_nm"] <= high, (
                f"--pd: {PD_GAINS_KEY}=own with track ff_friction_nm="
                f"{raw_track['ff_friction_nm']}, outside the "
                f"{pd_table['name']}'s bounds for --gains, {low:g} to "
                f"{high:g}")
            high = pd_limits["effort_limit_nm"][1]
            assert track["effort_limit_nm"] <= high, (
                f"--pd: {PD_GAINS_KEY}=own with track effort_limit_nm="
                f"{raw_track['effort_limit_nm']}, outside the "
                f"{pd_table['name']}'s bounds for --gains, at most {high:g}")
            assert track["effort_limit_nm"] >= pd_cap, (
                f"--pd: {PD_GAINS_KEY}=own with track effort_limit_nm="
                f"{raw_track['effort_limit_nm']} below cap_nm="
                f"{pd_params['cap_nm']} (the effort limit is at least the "
                "cap)")
            for key in PD_OWN_TRACK_KEYS:
                pd_track_settings[key] = track[key]
        # The load shares: 0 (kJoints has none) unless gains=own sets them,
        # then within the joint's bounds (0 on a joint that does not offer
        # them). A log without them: 0.
        for key in track_load_keys:
            low, high = (pd_limits[key] if pd_own_gains else (0.0, 0.0))
            assert low <= track[key] <= high, (
                f"--pd: track {key}={raw_track[key]}, "
                + (f"outside the {pd_table['name']}'s bounds for --gains, "
                   f"{low:g} to {high:g}"
                   + ("" if high > 0.0 else
                      " (the load shares are not offered on this joint)")
                   if pd_own_gains else
                   "the setting is 0 (only --gains sets a load share)"))
        earlier = TRACK_EARLIER_SETTINGS.get(pd_joint, {})
        for key, value in pd_track_settings.items():
            allowed = (value,) + earlier.get(key, ())
            assert any(abs(track[key] - v)
                       <= TRACK_G9_REL * abs(v) + TRACK_EPS
                       for v in allowed), (
                f"--pd: track {key}={raw_track[key]}, the setting is "
                f"{value:.9g}"
                + "".join(f" (earlier {v:.9g})" for v in allowed[1:]))
        # The motion: at least two frames, evenly spaced and positive, and
        # the spline's duration with its rests at both ends.
        assert track["frames"] >= 2, (
            f"--pd: track frames={track['frames']} (at least 2)")
        assert track["frame_dt_s"] > 0.0 and track["duration_s"] > 0.0, (
            "--pd: track frame_dt_s or duration_s not positive")
        spline_s = (track["frame_dt_s"]
                    * (track["frames"] - 1 + 2 * track["rest_frames"])
                    / track["speed"])
        assert abs(track["duration_s"] - spline_s) <= TRACK_G9_REL * (
                track["duration_s"] + spline_s) + TRACK_EPS, (
            f"--pd: track duration_s={raw_track['duration_s']}, the spline "
            f"of {track['frames']} frames {raw_track['frame_dt_s']} s apart "
            f"with {track['rest_frames']} rest frames at each end lasts "
            f"{spline_s:.9g} s")
        # The column (the %.9g print keeps the order of the values it
        # rounds, so these compare exactly).
        assert track["min_rad"] <= track["first_rad"] <= track["max_rad"] \
            and track["min_rad"] <= track["last_rad"] <= track["max_rad"], (
            f"--pd: track first_rad={raw_track['first_rad']} or last_rad="
            f"{raw_track['last_rad']} outside min_rad={raw_track['min_rad']} "
            f"..max_rad={raw_track['max_rad']}")
        assert track["peak_speed_rad_s"] >= 0.0 \
            and track["peak_accel_rad_s2"] >= 0.0, (
            "--pd: track peak_speed_rad_s or peak_accel_rad_s2 negative")
        # The run's speed stop, within the CLI's range, and the reference's
        # peak speed at most half of it (track_support.hpp's
        # trackSpeedRefusal); the window at least the CLI's shortest
        # (trackNeededWindowS with the shortest home move).
        speed_stop = track["speed_stop_rad_s"]
        assert TRACK_SPEED_STOP_MIN <= speed_stop <= TRACK_SPEED_STOP_MAX, (
            f"--pd: track speed_stop_rad_s={raw_track['speed_stop_rad_s']}, "
            f"outside [{TRACK_SPEED_STOP_MIN:g}, {TRACK_SPEED_STOP_MAX:g}]")
        assert track["peak_speed_rad_s"] <= 0.5 * speed_stop \
                + TRACK_G9_REL * speed_stop + TRACK_EPS, (
            f"--pd: track peak_speed_rad_s={raw_track['peak_speed_rad_s']} "
            f"above half the speed stop {raw_track['speed_stop_rad_s']}")
        cli_needed = (TRACK_SETTINGS["start_delay_s"] + TRACK_HOME_MIN_S
                      + TRACK_SETTINGS["home_rest_s"] + track["duration_s"]
                      + TRACK_SETTINGS["tail_s"])
        assert evaluation_window_s >= cli_needed \
                - TRACK_G9_REL * track["duration_s"] - TRACK_EPS, (
            f"--pd: evaluation_window_s {evaluation_window_s:g} is shorter "
            f"than the {cli_needed:.9g} s the track needs at the least")
    if pd_own_gains:
        # x7_pd --gains must change something: at least one of the figures
        # the log declares (kp, kd, cap_nm; a track's ff_friction_nm and
        # effort_limit_nm too, and its load shares when it declares them)
        # differs from candidate A's (ARM_PD_JOINTS; the load shares 0).
        # The verdict then names the run's own figures and candidate A's.
        own_text = {key: pd_params[key] for key in PD_OWN_KEYS}
        table_a = dict(zip(PD_OWN_KEYS, (*pd_table["candidate_a"],
                                         pd_table["candidate_a_cap"])))
        if pd_track:
            own_text.update((key, raw_track[key]) for key in PD_OWN_TRACK_KEYS)
            figures = arm_pd_track_figures(pd_joint)
            table_a.update((key, figures[key]) for key in PD_OWN_TRACK_KEYS)
            own_text.update((key, raw_track[key]) for key in track_load_keys)
            table_a.update((key, 0.0) for key in track_load_keys)
        own_words = " ".join(f"{key}={text}" for key, text in own_text.items())
        table_words = " ".join(f"{key}={value:g}"
                               for key, value in table_a.items())
        assert any(abs(float(own_text[key]) - table_a[key]) > 1e-12
                   for key in own_text), (
            f"--pd: {PD_GAINS_KEY}=own but every figure is candidate A's on "
            f"{pd_table['title']} {pd_joint} ({own_words}): --gains must "
            "change something")
        pd_setting = (f"with its own gains ({own_words}; candidate A: "
                      f"{table_words})")
    pd_peak_speed = (track["peak_speed_rad_s"] if pd_track
                     else pd_table["peak_speed"])
    for key, value in (("kp", level_kp), ("kd", level_kd),
                       ("cap_nm", pd_cap),
                       ("vel_tau_s", pd_table["vel_tau"]),
                       ("ramp_s", pd_table["ramp"]),
                       ("peak_speed_rad_s", pd_peak_speed),
                       ("move_delay_s", pd_move_delay)):
        assert abs(declared[key] - value) <= 1e-12, (
            f"--pd: {pd_setting} declares {key}={pd_params[key]}, the "
            f"tuning table says {value:g}")
    pd_amplitude = declared["amplitude_rad"]
    table_amplitude = pd_table["amplitude"]
    if pd_motion == "hold":
        assert pd_amplitude == 0.0, "--pd: a hold with a nonzero amplitude"
    elif pd_motion == "step":
        # Candidate A's step (level=A on the elbow, checked above), whose
        # size is the tuning table's, unsigned (its direction is the
        # operator's: the summary's move_amplitude carries the sign).
        assert pd_anchor_release, "--pd: a step log without anchor=release"
        step_rad = pd_table["candidate_a_step"][0]
        assert abs(pd_amplitude - step_rad) <= PD_STEP_PRINT_TOL, (
            f"--pd: a step of amplitude_rad={pd_params['amplitude_rad']}, "
            f"candidate A's step is {step_rad:.9g} rad "
            f"({math.degrees(step_rad):g} degrees, unsigned)")
    elif pd_motion == "track":
        # The elbow column's range (each figure printed with %.9g).
        span = track["max_rad"] - track["min_rad"]
        assert abs(pd_amplitude - span) <= TRACK_G9_REL * (
                abs(pd_amplitude) + abs(track["max_rad"])
                + abs(track["min_rad"])) + TRACK_EPS, (
            f"--pd: a track of amplitude_rad={pd_params['amplitude_rad']}, "
            f"the column's range max_rad - min_rad is {span:.9g}")
    elif pd_anchor_release:
        # The magnitude: the direction is chosen at the release.
        assert abs(pd_amplitude - table_amplitude) <= 1e-12, (
            f"--pd: a move of amplitude_rad={pd_amplitude} in an "
            "anchor=release log, the tuning table's magnitude is "
            f"{table_amplitude:g} (unsigned)")
    else:
        assert abs(abs(pd_amplitude) - table_amplitude) <= 1e-12, (
            f"--pd: a move of {pd_amplitude} rad, the tuning table says "
            f"+-{table_amplitude:g}")
    raw_fields = key_values(pd_summary_line)
    summary_keys = (PD_RELEASE_SUMMARY_KEYS if pd_anchor_release
                    else PD_SUMMARY_KEYS)
    assert tuple(sorted(raw_fields)) == tuple(sorted(summary_keys)), (
        f"--pd: '# pd_summary:' keys {sorted(raw_fields)}, expected "
        f"{sorted(summary_keys)}")
    counts = ("clamped_updates",) + (
        ("limiter_clamped_rows", "limiter_gated_rows")
        if pd_anchor_release else ())
    flags = ("move_started",) + (
        ("engaged", "move_refused") if pd_anchor_release else ())
    times_keys = ("move_t0",) + (
        ("engage_t", "move_amplitude") if pd_anchor_release else ())
    pd_fields = {}
    for key in counts:
        assert raw_fields[key].isdigit(), f"--pd: {key} is not a count"
        pd_fields[key] = int(raw_fields[key])
    for key in flags:
        if key == "move_refused" and raw_fields[key] == "2":
            # A step dropped when its time came (not at rest on the anchor):
            # a step log's only, and never together with the step taken.
            assert pd_motion == "step", (
                "--pd: pd_summary move_refused=2 (a step dropped as not at "
                f"rest) in a motion={pd_motion} log: only a step log "
                "(motion=step) drops its step")
            assert raw_fields["move_started"] != "1", (
                "--pd: pd_summary move_refused=2 (the step dropped as not "
                "at rest) together with move_started=1 (the step taken)")
            pd_fields[key] = PD_STEP_NOT_AT_REST
            continue
        if key == "move_refused" and raw_fields[key] == "3":
            # A step dropped when its time came as not a lift (at rest on the
            # anchor): x7_pd --lift-only's only, never with the step taken.
            assert pd_lift_only, (
                "--pd: pd_summary move_refused=3 (a step dropped as not a "
                f"lift) in a log without {PD_LIFT_KEY}=1: only x7_pd "
                "--lift-only drops a step as not a lift")
            assert raw_fields["move_started"] != "1", (
                "--pd: pd_summary move_refused=3 (the step dropped as not a "
                "lift) together with move_started=1 (the step taken)")
            pd_fields[key] = PD_STEP_NOT_A_LIFT
            continue
        assert raw_fields[key] in ("0", "1"), f"--pd: {key} is not 0 or 1"
        pd_fields[key] = int(raw_fields[key])
    for key in times_keys:
        pd_fields[key] = float(raw_fields[key])
        assert math.isfinite(pd_fields[key]), f"--pd: {key} not finite"
    if pd_track:
        # The track's summary: well formed here, against the rows below.
        raw_track_fields = key_values(track_summary_line)
        assert tuple(raw_track_fields) == TRACK_SUMMARY_KEYS, (
            f"--pd: '# track_summary:' keys {list(raw_track_fields)}, "
            f"expected {list(TRACK_SUMMARY_KEYS)} in that order")
        for key, allowed in (("set", ("0", "1")), ("refused", ("0", "1", "2")),
                             ("state", tuple(str(s) for s in
                                             range(len(TRACK_STATES)))),
                             ("arrival_joint", ("-1", str(pd_joint))),
                             ("arrival_by_speed", ("0", "1")),
                             ("loss_joint", ("-1", str(pd_joint))),
                             ("bad_sample", ("0", "1"))):
            assert raw_track_fields[key] in allowed, (
                f"--pd: track_summary {key}={raw_track_fields[key]}, not one "
                f"of {', '.join(allowed)}")
            track_fields[key] = int(raw_track_fields[key])
        for key in ("ff_clamped_updates", "effort_clamped_updates"):
            assert raw_track_fields[key].isascii() \
                and raw_track_fields[key].isdigit(), (
                f"--pd: track_summary {key} is not a count")
            track_fields[key] = int(raw_track_fields[key])
        for key in ("t_start", "home_T", "motion_t0", "arrival_value",
                    "arrival_t", "loss_error", "loss_since", "loss_t"):
            track_fields[key] = float(raw_track_fields[key])
            assert math.isfinite(track_fields[key]), (
                f"--pd: track_summary {key} is not finite")
        assert not (track_fields["set"] and track_fields["refused"]), (
            "--pd: track_summary set=1 together with refused="
            f"{track_fields['refused']}")
# Every x7_pd log of the newest generation, one joint's or every arm
# joint's (arm-pd: the line after the last "# pd_joint:" line, or a track's
# after its "# track:" line).
if pd:
    if pd_motion_stop_gen:
        # The motion stop's header line, right after the "# pd:" line (a
        # track's after its "# track:" line): the limits are
        # motion_envelope.hpp's constants (a track's: no displacement limit,
        # its own speed stop).
        ms_lines = [c for c in comments if c.startswith("# motion_stop:")]
        assert len(ms_lines) == 1, "--pd: one '# motion_stop:' line expected"
        k_pd_line = comments.index(pd_lines[0])
        if pd_arm:
            k_pd_line += ARM_JOINTS
        if pd_track:
            k_pd_line += 1
        assert comments[k_pd_line + 1:k_pd_line + 2] == ms_lines, (
            "--pd: the '# motion_stop:' line does not follow the "
            + ("'# track:' line" if pd_track
               else "last '# pd_joint:' line" if pd_arm else "'# pd:' line"))
        ms_params = key_values(ms_lines[0])
        ms_keys = MOTION_STOP_KEYS + (PROBE_STOP_KEYS if pd_probe else ())
        assert tuple(sorted(ms_params)) == tuple(sorted(ms_keys)), (
            f"--pd: '# motion_stop:' keys {sorted(ms_params)}, expected "
            f"{sorted(ms_keys)}")
        if pd_track:
            # attachTrack: no displacement limit (the motion carries the
            # elbow, and the other joints are the operator's), and the
            # run's speed stop (%g against the "# track:" line's %.9g).
            assert ms_params["displacement_rad"] == "none", (
                f"--pd: motion stop displacement_rad="
                f"{ms_params['displacement_rad']} in a track log (a track "
                "has no displacement limit: none)")
            stop_limits = [math.inf] * STOP_JOINTS
            stop_speed_limit = track["speed_stop_rad_s"]
            assert abs(float(ms_params["speed_rad_s"]) - stop_speed_limit) \
                    <= TRACK_G_REL * stop_speed_limit + TRACK_EPS, (
                f"--pd: motion stop speed_rad_s={ms_params['speed_rad_s']}, "
                f"the track's speed stop is {stop_speed_limit:.9g}")
        else:
            assert ms_params["displacement_rad"] != "none", (
                "--pd: motion stop displacement_rad=none in a log that is "
                "not a track's (only a track has no displacement limit)")
            assert abs(float(ms_params["displacement_rad"])
                       - STOP_DISPLACEMENT_RAD) <= STOP_SUMMARY_D_TOL, (
                f"--pd: motion stop displacement_rad="
                f"{ms_params['displacement_rad']}, the constant is "
                f"{STOP_DISPLACEMENT_RAD:.6f} (30 degrees)")
            assert float(ms_params["speed_rad_s"]) == STOP_SPEED_RAD_S, (
                f"--pd: motion stop speed_rad_s={ms_params['speed_rad_s']}, "
                f"the constant is {STOP_SPEED_RAD_S:g}")
        assert float(ms_params["speed_window_s"]) == STOP_SPEED_WINDOW_S, (
            f"--pd: motion stop speed_window_s={ms_params['speed_window_s']}"
            f", the constant is {STOP_SPEED_WINDOW_S:g}")
        assert ms_params["joints"] == f"0-{STOP_JOINTS - 1}", (
            f"--pd: motion stop joints={ms_params['joints']}, not 0-6")
        assert ms_params["from"] == "release", (
            f"--pd: motion stop from={ms_params['from']}, not release")
        probe_lines = [c for c in comments if c.startswith("# probe:")]
        if pd_probe:
            # The probed joint's own displacement limit, at the line's end,
            # then the probe's constants on the next line.
            assert ms_lines[0].endswith(
                " probe_joint={} probe_displacement_rad={}".format(
                    ms_params["probe_joint"],
                    ms_params["probe_displacement_rad"])), (
                "--pd: the motion stop's probe keys do not end its line")
            assert ms_params["probe_joint"] == str(PROBE_JOINT), (
                f"--pd: motion stop probe_joint={ms_params['probe_joint']}, "
                f"the breakaway probe runs on joint {PROBE_JOINT}")
            assert abs(float(ms_params["probe_displacement_rad"])
                       - PROBE_EXCURSION_RAD) <= STOP_SUMMARY_D_TOL, (
                f"--pd: motion stop probe_displacement_rad="
                f"{ms_params['probe_displacement_rad']}, the constant is "
                f"{PROBE_EXCURSION_RAD:.6f} (5 degrees)")
            stop_limits[PROBE_JOINT] = PROBE_EXCURSION_RAD
            assert len(probe_lines) == 1, "--pd: one '# probe:' line expected"
            k_ms_line = comments.index(ms_lines[0])
            assert comments[k_ms_line + 1:k_ms_line + 2] == probe_lines, (
                "--pd: the '# probe:' line does not follow the "
                "'# motion_stop:' line")
            probe_params = key_values(probe_lines[0])
            # The legs key (since the two-direction run; the logs from
            # before it have none, and are one direction): 1, or 2 with the
            # second leg's posture gate, whose tolerances are the constants.
            probe_keys = PROBE_KEYS
            if "legs" in probe_params:
                assert probe_params["legs"] in ("1", "2"), (
                    f"--pd: probe legs={probe_params['legs']}, not 1 or 2")
                probe_legs = int(probe_params["legs"])
                probe_leg_column = True
                probe_keys = PROBE_KEYS + PROBE_LEGS_KEYS + (
                    PROBE_MATCH_KEYS if probe_legs == 2 else ())
            # The compare key (since the comparisons in encoder counts; the
            # logs from before them have none, and are checked in radians):
            # counts, the only value, as the line's last key after legs. A
            # repeated key is refused by key_values, a misplaced one by the
            # order below.
            if "compare" in probe_params:
                assert probe_params["compare"] == "counts", (
                    f"--pd: probe compare={probe_params['compare']}, not "
                    "counts (the only value; a log comparing in radians "
                    "carries no compare key)")
                assert "legs" in probe_params, (
                    "--pd: probe compare=counts in a '# probe:' line without "
                    "the legs key (compare is the last key, after legs)")
                probe_counts = True
                probe_keys += PROBE_COMPARE_KEYS
            # The twist keys (since the upper-arm twist's own limit; the
            # logs from before it have none, and their limit is other_counts
            # for every joint): the three together, in that order, as the
            # line's last keys after compare=counts. A key alone, misplaced
            # or in another order is refused by the order below, a repeated
            # one by key_values, another value below.
            if probe_twist:
                assert probe_counts, (
                    "--pd: probe twist keys in a '# probe:' line without "
                    "compare=counts (the twist keys come last, after it)")
                probe_keys += PROBE_TWIST_KEYS
            assert tuple(probe_params) == probe_keys, (
                f"--pd: '# probe:' keys {list(probe_params)}, expected "
                f"{list(probe_keys)} in that order")
            if probe_twist:
                for key, value in (("twist_joint", PROBE_TWIST_JOINT),
                                   ("twist_counts", PROBE_TWIST_COUNTS)):
                    assert probe_params[key] == str(value), (
                        f"--pd: probe {key}={probe_params[key]}, the "
                        f"constant is {value}")
                assert abs(float(probe_params["twist_range_rad"])
                           - PROBE_TWIST_RANGE_RAD) <= PROBE_SUMMARY_TOL, (
                    f"--pd: probe twist_range_rad="
                    f"{probe_params['twist_range_rad']}, the constant is "
                    f"{PROBE_TWIST_RANGE_RAD:.6f} (10 degrees)")
            if probe_legs == 2:
                assert abs(float(probe_params["match_posture_rad"])
                           - PROBE_MATCH_POSTURE_RAD) <= PROBE_SUMMARY_TOL, (
                    f"--pd: probe match_posture_rad="
                    f"{probe_params['match_posture_rad']}, the constant is "
                    f"{PROBE_MATCH_POSTURE_RAD:.6f} (3 degrees)")
                assert float(probe_params["match_gravity_nm"]) \
                    == PROBE_MATCH_GRAVITY_NM, (
                    f"--pd: probe match_gravity_nm="
                    f"{probe_params['match_gravity_nm']}, the constant is "
                    f"{PROBE_MATCH_GRAVITY_NM:g}")
                assert probe_params["match_joints"] == (
                    f"{PROBE_MATCH_JOINT_FIRST}-{PROBE_MATCH_JOINT_LAST}"), (
                    f"--pd: probe match_joints="
                    f"{probe_params['match_joints']}, the constants are "
                    f"{PROBE_MATCH_JOINT_FIRST}-{PROBE_MATCH_JOINT_LAST}")
            assert probe_params["joint"] == str(PROBE_JOINT), (
                f"--pd: the probe is on joint {probe_params['joint']}, not "
                f"{PROBE_JOINT}")
            assert probe_params["sign"] in ("+1", "-1"), (
                f"--pd: probe sign={probe_params['sign']}, not +1 or -1")
            probe_sign = int(probe_params["sign"])
            for key, value in (("step_nm", PROBE_STEP_NM),
                               ("step_s", PROBE_STEP_S),
                               ("still_window_s", PROBE_STILL_WINDOW_S),
                               ("still_deadline_s", PROBE_STILL_DEADLINE_S),
                               ("onset_sustain_s", PROBE_ONSET_SUSTAIN_S)):
                assert float(probe_params[key]) == value, (
                    f"--pd: probe {key}={probe_params[key]}, the constant "
                    f"is {value:g}")
            # The run's ceiling: its own setting, within the rule; the
            # staircase's levels follow it (as BreakawayProbe counts them).
            probe_ceiling = float(probe_params["ceiling_nm"])
            assert probe_ceiling_valid(probe_ceiling), (
                f"--pd: probe ceiling_nm={probe_params['ceiling_nm']}: not a "
                f"multiple of {PROBE_STEP_NM:g} Nm from {PROBE_STEP_NM:g} to "
                f"{PROBE_MAX_CEILING_NM:g} Nm")
            probe_levels = math.floor(probe_ceiling / PROBE_STEP_NM + 1e-9)
            # The ceiling asked for: the ceiling itself, or a request above
            # the maximum, which the app capped at the maximum exactly
            # (probeCeilingCapped).
            probe_requested = float(probe_params["ceiling_requested_nm"])
            assert probe_ceiling_well_formed(probe_requested), (
                f"--pd: probe ceiling_requested_nm="
                f"{probe_params['ceiling_requested_nm']}: not a multiple of "
                f"{PROBE_STEP_NM:g} Nm, at least {PROBE_STEP_NM:g} Nm")
            assert probe_requested >= probe_ceiling, (
                f"--pd: probe ceiling_requested_nm="
                f"{probe_params['ceiling_requested_nm']} is below its "
                f"ceiling_nm={probe_params['ceiling_nm']}")
            probe_capped = probe_requested > PROBE_MAX_CEILING_NM + 1e-9
            if probe_capped:
                assert probe_ceiling == PROBE_MAX_CEILING_NM, (
                    f"--pd: probe ceiling_requested_nm="
                    f"{probe_params['ceiling_requested_nm']} is above the "
                    f"maximum, so ceiling_nm must be the maximum "
                    f"{PROBE_MAX_CEILING_NM:g}, not "
                    f"{probe_params['ceiling_nm']}")
            else:
                assert probe_requested == probe_ceiling, (
                    f"--pd: probe ceiling_requested_nm="
                    f"{probe_params['ceiling_requested_nm']} is not above "
                    f"the maximum, so ceiling_nm must be it, not "
                    f"{probe_params['ceiling_nm']}")
            for key, value in (("still_counts", PROBE_STILL_COUNTS),
                               ("onset_counts", PROBE_ONSET_COUNTS),
                               ("other_counts", PROBE_OTHER_COUNTS)):
                assert probe_params[key] == str(value), (
                    f"--pd: probe {key}={probe_params[key]}, the constant "
                    f"is {value}")
            # Its summary: well formed here, against the rows below. With
            # legs=2 the second leg's line too, whose sign is the other
            # direction.

            def probe_summary_fields(line, tag, keys, sign):
                raw_probe = key_values(line)
                assert tuple(raw_probe) == keys, (
                    f"--pd: '# {tag}:' keys {list(raw_probe)}, expected "
                    f"{list(keys)} in that order")
                assert raw_probe["state"] in PROBE_STATES, (
                    f"--pd: {tag} state={raw_probe['state']}")
                assert raw_probe["sign"] == sign, (
                    f"--pd: {tag} sign={raw_probe['sign']}, the header's "
                    f"is {probe_params['sign']}"
                    if tag == "probe_summary" else
                    f"--pd: {tag} sign={raw_probe['sign']}, the second "
                    f"leg's is {sign} (the header's is "
                    f"{probe_params['sign']})")
                fields = {"state": PROBE_STATES.index(raw_probe["state"])}
                for key in ("steps_held", "other_joint"):
                    fields[key] = int(raw_probe[key])
                assert raw_probe["pending"] in ("-1", "0", "1"), (
                    f"--pd: {tag} pending={raw_probe['pending']}, not -1, "
                    "0 or 1")
                fields["pending"] = int(raw_probe["pending"])
                for key in ("t_start", "t_ramp", "t_end", "undetected_nm",
                            "detected_nm", "t_onset", "t_pending",
                            "peak_after_rad", "gravity_at_ramp_nm"):
                    fields[key] = float(raw_probe[key])
                    assert math.isfinite(fields[key]), (
                        f"--pd: {tag} {key} is not finite")
                for key in ("q_still", "q_release"):
                    fields[key] = [
                        float(v) for v in raw_probe[key].split(",")]
                    assert len(fields[key]) == PROBE_JOINTS and all(
                        math.isfinite(v) for v in fields[key]), (
                        f"--pd: {tag}: seven finite {key} values "
                        "expected")
                if tag == "probe_summary2":
                    # The excursion: nan when the second leg took no still
                    # position (None here).
                    if raw_probe["excursion_rad"] == "nan":
                        fields["excursion_rad"] = None
                    else:
                        fields["excursion_rad"] = float(
                            raw_probe["excursion_rad"])
                        assert math.isfinite(fields["excursion_rad"]), (
                            f"--pd: {tag} excursion_rad is not finite")
                    fields["gate_joint"] = int(raw_probe["gate_joint"])
                    fields["gate_diff"] = float(raw_probe["gate_diff"])
                    assert math.isfinite(fields["gate_diff"]), (
                        f"--pd: {tag} gate_diff is not finite")
                if probe_twist:
                    # The leg's twist limit and its first sample beyond the
                    # earlier limit (-1 and 0 when none).
                    for key in ("twist_limit_counts", "old_limit_level"):
                        fields[key] = int(raw_probe[key])
                    fields["old_limit_t"] = float(raw_probe["old_limit_t"])
                    assert math.isfinite(fields["old_limit_t"]), (
                        f"--pd: {tag} old_limit_t is not finite")
                return fields

            # With the twist keys each summary line ends with the leg's
            # twist limit (PROBE_SUMMARY_TWIST_KEYS); without them it must
            # not carry those keys.
            twist_keys = PROBE_SUMMARY_TWIST_KEYS if probe_twist else ()
            probe_fields = probe_summary_fields(
                probe_summary_line, "probe_summary",
                PROBE_SUMMARY_KEYS + twist_keys, probe_params["sign"])
            if probe_legs == 2:
                probe_fields2 = probe_summary_fields(
                    probe_summary2_line, "probe_summary2",
                    PROBE_SUMMARY2_KEYS + twist_keys,
                    "-1" if probe_params["sign"] == "+1" else "+1")
            if probe_twist:
                # The servos' temperatures: start and end, in that order,
                # eight whole degrees C each (canonical order), each from 0
                # to 100.
                temperatures = key_values(servo_temperature_line)
                assert tuple(temperatures) == SERVO_TEMPERATURE_KEYS, (
                    f"--pd: '# servo_temperature_c:' keys "
                    f"{list(temperatures)}, expected "
                    f"{list(SERVO_TEMPERATURE_KEYS)} in that order")
                for key in SERVO_TEMPERATURE_KEYS:
                    values = temperatures[key].split(",")
                    assert len(values) == DOF and all(
                        v.isascii() and v.isdigit()
                        and int(v) <= SERVO_TEMPERATURE_MAX_C
                        for v in values), (
                        f"--pd: servo_temperature_c {key}="
                        f"{temperatures[key]}: {DOF} whole numbers from 0 "
                        f"to {SERVO_TEMPERATURE_MAX_C} expected")
        else:
            assert not probe_lines, (
                "--pd: a '# probe:' line in a log that is no breakaway "
                "probe's")
        # Its summary, the log's last line: self-consistent here, against
        # the rows below.
        ms_fields = key_values(motion_stop_summary_line)
        assert tuple(sorted(ms_fields)) == tuple(
            sorted(MOTION_STOP_SUMMARY_KEYS)), (
            f"--pd: '# motion_stop_summary:' keys {sorted(ms_fields)}, "
            f"expected {sorted(MOTION_STOP_SUMMARY_KEYS)}")
        for key in ("stopped", "armed"):
            assert ms_fields[key] in ("0", "1"), (
                f"--pd: motion_stop_summary {key} is not 0 or 1")
        assert ms_fields["kind"] in ("none", "displacement", "speed"), (
            f"--pd: motion_stop_summary kind={ms_fields['kind']}")
        pd_stop = {
            "stopped": ms_fields["stopped"] == "1",
            "armed": ms_fields["armed"] == "1",
            "kind": ms_fields["kind"],
            "joint": int(ms_fields["joint"]),
            "value": float(ms_fields["value"]),
            "limit": float(ms_fields["limit"]),
            "t": float(ms_fields["t"]),
            "max_d": [float(v) for v in
                      ms_fields["max_displacement_rad"].split(",")],
            "max_v": [float(v) for v in
                      ms_fields["max_speed_rad_s"].split(",")],
        }
        assert len(pd_stop["max_d"]) == STOP_JOINTS \
            and len(pd_stop["max_v"]) == STOP_JOINTS, (
            "--pd: motion_stop_summary: seven largest displacements and "
            "speeds expected")
        for key in ("value", "limit", "t"):
            assert math.isfinite(pd_stop[key]), (
                f"--pd: motion_stop_summary {key} is not finite")
        assert all(math.isfinite(v) and v >= 0.0
                   for v in pd_stop["max_d"] + pd_stop["max_v"]), (
            "--pd: motion_stop_summary: a largest displacement or speed "
            "that is negative or not finite")
        if pd_stop["stopped"]:
            assert pd_stop["kind"] != "none" \
                and 0 <= pd_stop["joint"] < STOP_JOINTS, (
                f"--pd: motion_stop_summary stopped=1 with kind="
                f"{pd_stop['kind']} joint={pd_stop['joint']}")
            assert not (pd_track and pd_stop["kind"] == "displacement"), (
                "--pd: motion_stop_summary kind=displacement in a track log "
                "(a track has no displacement limit)")
            limit = (stop_limits[pd_stop["joint"]]
                     if pd_stop["kind"] == "displacement"
                     else stop_speed_limit)
            # (a track's limit is its "# track:" line's %.9g figure)
            limit_tol = STOP_SUMMARY_D_TOL + (
                TRACK_G9_REL * limit if pd_track else 0.0)
            assert abs(pd_stop["limit"] - limit) <= limit_tol, (
                f"--pd: motion_stop_summary limit={ms_fields['limit']}, the "
                f"{pd_stop['kind']} limit is {limit:.6f}")
            assert abs(pd_stop["value"]) >= limit - limit_tol, (
                f"--pd: motion_stop_summary value={ms_fields['value']} is "
                f"inside the {pd_stop['kind']} limit {limit:.6f}")
            assert pd_stop["armed"], (
                "--pd: motion_stop_summary stopped=1 with armed=0")
        else:
            assert (pd_stop["kind"] == "none" and pd_stop["joint"] == -1
                    and pd_stop["value"] == 0.0 and pd_stop["limit"] == 0.0
                    and pd_stop["t"] == -1.0), (
                "--pd: motion_stop_summary stopped=0 with a stop's kind, "
                "joint, value, limit or time")
        if not pd_stop["armed"]:
            assert not any(pd_stop["max_d"] + pd_stop["max_v"]), (
                "--pd: motion_stop_summary armed=0 with a nonzero largest "
                "displacement or speed")
        pd_motion_stopped = pd_stop["stopped"]


def step_rest_candidates(rows, q_col, k_marker, k_engage, anchor, delay,
                         rest_counts, rest_s):
    """JointPd::startStep's rest check recomputed from a step log's rows
    (x7_pd --step), as the controller makes it: the deciding update is the
    first after the step time (the marker's run time + delay), and the
    joint was at rest when every reading of the rest_s seconds up to and
    including it (t - rest_s included) lay within rest_counts + 0.5 encoder
    counts of the anchor (readings are whole counts), every one of them
    watched (after the engaging row: the engaging cycle's observer set the
    step). Run times are differences of the feedback stamps (%.6f: within
    STAMP_TOL), positions are %.6f (within PD_Q_TOL), one row per update.

    Returns the rows that may be the deciding one, in order, each as (k,
    definite, at_rest, culprit): definite when row k lies after the step
    time beyond the stamps' rounding (the last of the list), otherwise
    within it (the next candidate decides when this one is not after);
    at_rest True or False, or None when the outcome depends on a row within
    the stamps' rounding of the window's start or on a reading within print
    rounding of the band's edge; culprit the row that keeps the joint from
    rest (the latest outside the band in the window, or such an undecided
    row), -1 when the window reaches the engaging row (not watched), None
    when at rest. An empty list: no row lies after the step time."""
    n = len(rows)
    ft = [float(r["feedback_time"]) for r in rows]
    limit = rest_counts + 0.5
    eps = PD_Q_TOL / ENCODER_COUNT_RAD

    def in_band(k):
        """True within the band, False outside it, None within print
        rounding of its edge."""
        d = abs(float(rows[k][q_col]) - anchor) / ENCODER_COUNT_RAD
        if d < limit - eps:
            return True
        if d > limit + eps:
            return False
        return None

    def at_rest(k_d):
        watched = ft[k_d] - ft[k_engage] - rest_s
        if watched < -STAMP_TOL:
            return False, -1
        result, culprit = True, None
        if watched <= STAMP_TOL:
            result, culprit = None, -1
        for k in range(k_d, k_engage, -1):
            gap = ft[k_d] - ft[k] - rest_s
            if gap > STAMP_TOL:
                break  # before the window, and so is every earlier row
            band = in_band(k)
            if band:
                continue
            if band is False and gap < -STAMP_TOL:
                return False, k
            result = None
            if culprit is None:
                culprit = k
        return result, culprit

    out = []
    for k in range(k_engage + 1, n):
        after = ft[k] - ft[k_marker] - delay
        if after <= -STAMP_TOL:
            continue
        definite = after > STAMP_TOL
        out.append((k, definite) + at_rest(k))
        if definite:
            break
    return out


def motion_stop_candidates(fb, history, lo, k):
    """The rows of `history` (in time order, from index lo on) the motion
    stop may have taken as row k's old sample, the newest at least one
    window back, allowing for the stamps' rounding; None when it may have
    had none yet. Returns (candidates, lo): rows before the new lo are
    surely a window back behind a newer one, and never a candidate again."""
    window = STOP_SPEED_WINDOW_S
    while lo + 1 < len(history) \
            and fb[k] - fb[history[lo + 1]] >= window + STOP_STAMP_TOL:
        lo += 1
    sure = fb[k] - fb[history[lo]] >= window + STOP_STAMP_TOL
    out = []
    i = lo
    while i < len(history) \
            and fb[k] - fb[history[i]] >= window - STOP_STAMP_TOL:
        out.append(history[i])
        i += 1
    if not sure:
        out.append(None)
    return out, lo


def check_motion_stop(rows, k_anchor, stop):
    """The motion stop recomputed from the rows (apps/gravity/
    motion_envelope.hpp, within print rounding) against its summary; a
    phrase for the summary line."""
    n = len(rows)
    if k_anchor is None:
        assert not stop["armed"] and not stop["stopped"], (
            "motion_stop_summary: armed=1 or stopped=1, but the PD never "
            "engaged on a logged row (the motion stop is armed there)")
        return "motion stop never armed (no engaging row)"
    assert stop["armed"], (
        f"motion_stop_summary armed=0, but the PD engaged on row {k_anchor} "
        "(the motion stop is armed there)")
    joints = range(STOP_JOINTS)
    fb = [float(r["feedback_time"]) for r in rows]
    q = [[float(r[f"q{j}"]) for j in joints] for r in rows]
    anchor = q[k_anchor]
    history = [k_anchor]
    lo = 0
    # Bounds on the summary's largest values: rows the app finished (every
    # row but a stop's) count toward the lower bound, every row toward the
    # upper one (the stop's row is finished up to its tripping joint).
    d_lo = [0.0] * STOP_JOINTS
    d_hi = [0.0] * STOP_JOINTS
    v_lo = [0.0] * STOP_JOINTS
    v_hi = [0.0] * STOP_JOINTS
    last = n - 1
    for k in range(k_anchor + 1, n):
        disp = [q[k][j] - anchor[j] for j in joints]
        # each joint against its own limit (the breakaway probe's joint has
        # a tighter one)
        d_certain = [abs(d) > stop_limits[j] + STOP_D_TOL
                     for j, d in enumerate(disp)]
        d_possible = [abs(d) > stop_limits[j] - STOP_D_TOL
                      for j, d in enumerate(disp)]
        cands, lo = motion_stop_candidates(fb, history, lo, k)
        speeds = {c: [(q[k][j] - q[c][j]) / (fb[k] - fb[c]) for j in joints]
                  for c in cands if c is not None}
        v_certain = {c: [abs(v) > stop_speed_limit + STOP_V_TOL for v in vs]
                     for c, vs in speeds.items()}
        v_possible = {c: [abs(v) > stop_speed_limit - STOP_V_TOL for v in vs]
                      for c, vs in speeds.items()}
        certain = any(d_certain) or (
            None not in cands and all(any(v_certain[c]) for c in speeds))
        possible = any(d_possible) or any(any(v_possible[c]) for c in speeds)
        t = rows[k]["t"]
        finished = k < last or not stop["stopped"]
        for j in joints:
            d_hi[j] = max(d_hi[j], abs(disp[j]))
            if finished:
                d_lo[j] = max(d_lo[j], abs(disp[j]))
            if speeds:
                v_hi[j] = max(v_hi[j], max(abs(vs[j])
                                           for vs in speeds.values()))
            if finished and None not in cands:
                v_lo[j] = max(v_lo[j], min(abs(vs[j])
                                           for vs in speeds.values()))
        if k < last or not stop["stopped"]:
            fastest = max((abs(v) for vs in speeds.values() for v in vs),
                          default=0.0)
            # the joint closest to (or furthest past) its own limit (with
            # one common limit: the largest displacement, as ever)
            jd = max(joints, key=lambda j: abs(disp[j]) - stop_limits[j])
            assert not certain, (
                f"row {k} (t={t}): the motion stop trips here (displacement "
                f"{abs(disp[jd]):.6f} rad"
                + (f" on joint {jd}" if pd_probe else "")
                + f", limit {stop_limits[jd]:.6f}; speed over the window "
                f"{fastest:.4f} rad/s, limit {stop_speed_limit:g}), but "
                + ("the run went on" if k < last
                   else "motion_stop_summary says stopped=0"))
        else:
            # The stop's row: it trips with the summary's kind, joint and
            # value, in the order the app checks (every joint's
            # displacement, then every joint's speed).
            assert possible, (
                f"row {k} (t={t}), the last: motion_stop_summary says "
                "stopped=1, but the row is inside the limits")
            joint = stop["joint"]
            if stop["kind"] == "displacement":
                ok = (d_possible[joint]
                      and not any(d_certain[j] for j in range(joint))
                      and abs(stop["value"] - disp[joint])
                      <= STOP_D_TOL + STOP_SUMMARY_D_TOL)
            else:
                ok = not any(d_certain) and any(
                    v_possible[c][joint]
                    and not any(v_certain[c][j] for j in range(joint))
                    and abs(stop["value"] - speeds[c][joint])
                    <= STOP_V_TOL + STOP_SUMMARY_D_TOL
                    for c in speeds)
            assert ok, (
                f"row {k} (t={t}), the last: motion_stop_summary says "
                f"kind={stop['kind']} joint={joint} value={stop['value']}, "
                "the rows say otherwise (displacements "
                f"{[round(d, 6) for d in disp]})")
            assert abs(stop["t"] - float(t)) <= 1e-9, (
                f"motion_stop_summary t={stop['t']}, the last row's t is {t}")
        if fb[k] > fb[history[-1]]:
            history.append(k)
    if stop["stopped"]:
        assert last > k_anchor, (
            "motion_stop_summary stopped=1, but no row follows the engaging "
            "row")
    for j in joints:
        assert d_lo[j] - STOP_D_TOL - STOP_SUMMARY_D_TOL <= stop["max_d"][j] \
            <= d_hi[j] + STOP_D_TOL + STOP_SUMMARY_D_TOL, (
            f"motion_stop_summary: joint {j}'s largest displacement "
            f"{stop['max_d'][j]}, the rows give {d_lo[j]:.6f}..{d_hi[j]:.6f}")
        assert v_lo[j] - STOP_V_TOL - STOP_SUMMARY_V_TOL <= stop["max_v"][j] \
            <= v_hi[j] + STOP_V_TOL + STOP_SUMMARY_V_TOL, (
            f"motion_stop_summary: joint {j}'s largest speed "
            f"{stop['max_v'][j]}, the rows give {v_lo[j]:.4f}..{v_hi[j]:.4f}")
    if stop["stopped"]:
        unit = "rad" if stop["kind"] == "displacement" else "rad/s"
        return (f"MOTION STOP ended the run (a valid log of an unsuccessful "
                f"run): joint {stop['joint']} {stop['kind']} "
                f"{abs(stop['value']):.4f} {unit} over the limit "
                f"{stop['limit']:g} at t={stop['t']:g} s")
    jd = max(joints, key=lambda j: stop["max_d"][j])
    jv = max(joints, key=lambda j: stop["max_v"][j])
    return (f"motion stop armed, not tripped (largest displacement "
            f"{stop['max_d'][jd]:.4f} rad on joint {jd}, largest speed "
            f"{stop['max_v'][jv]:.4f} rad/s on joint {jv})")


class ProbeDecisions:
    """The comparisons of one pass of the probe's rules over one row. A
    comparison whose margin is within its tolerance (the print rounding)
    cannot be decided from the log: it takes the value `forced` gives it, or
    False, and is listed in `open` so that the other value can be tried.
    (A compare=counts log's position comparisons, made in whole half-counts,
    are decided and never come here.)"""

    def __init__(self, forced):
        self.forced = forced
        self.trace = []
        self.open = []

    def holds(self, margin, tol):
        """True when the comparison holds (margin > 0)."""
        if margin > tol:
            value = True
        elif margin < -tol:
            value = False
        else:
            i = len(self.trace)
            if i < len(self.forced):
                value = self.forced[i]
            else:
                value = False
                self.open.append(i)
        self.trace.append(value)
        return value


def probe_count(k, j, q, anchor, anchor_row):
    """compare=counts: row k's position q of joint j as a whole number of
    encoder counts from the probe's anchor (the position on row anchor_row),
    as BreakawayProbe::toCount takes it; refused unless within
    PROBE_COUNT_TOL of a whole count."""
    x = (q - anchor) / ENCODER_COUNT_RAD
    n = round(x)
    assert abs(x - n) <= PROBE_COUNT_TOL, (
        f"row {k}: q{j} {q:.6f} is {x:+.4f} encoder counts from the probe's "
        f"anchor (q{j} {anchor:.6f} on row {anchor_row}), not within "
        f"{PROBE_COUNT_TOL:g} count of a whole count: in a compare=counts "
        "log every position is a whole number of counts from every other")
    return n


def probe_whole_counts(qs, k_engage):
    """compare=counts: every position from the engaging row on (q0..q6),
    against the engaging row's, the probe's anchor (leg 2's own anchor is
    checked as its rules take its positions)."""
    for k in range(k_engage, len(qs)):
        for j in range(PROBE_JOINTS):
            probe_count(k, j, qs[k][j], qs[k_engage][j], k_engage)


class ProbeRules:
    """apps/gravity/breakaway_probe.hpp's BreakawayProbe, rule for rule, on
    logged values: run times from the feedback stamps, positions q0..q6,
    and (a two-direction run's) the joint's gravity term probe_gravity. The
    displacement after the end (peak_after_rad) is checked separately, from
    the rows. A probe given a gate (the second leg of a two-direction run:
    the first leg's still posture and gravity term) starts its staircase
    only within the tolerances of both, and ends as posture_changed
    otherwise. In a compare=counts log (probe_counts) the positions are
    taken as whole encoder counts from the anchor, the positions of the row
    the probe started on: the still band (lo, hi) is in counts, the still
    position in half-counts (still2; q_still is the anchor plus half of it
    in radians), and the still band, the onset, the reverse and another
    joint's comparisons are decided in half-counts. Otherwise lo, hi and
    every position comparison are in radians, a margin within the print
    rounding undecided."""

    def __init__(self, joint, sign):
        self.joint = joint
        self.sign = sign
        self.state = P_IDLE
        self.level = 0
        self.onset_level = 0
        self.onset_since = -1.0
        self.reverse_since = -1.0
        self.window_start = 0.0
        self.lo = [0.0] * PROBE_JOINTS
        self.hi = [0.0] * PROBE_JOINTS
        self.t_start = -1.0
        self.t_ramp = -1.0
        self.t_end = -1.0
        self.q_still = [0.0] * PROBE_JOINTS
        self.steps_held = 0
        self.undetected_nm = 0.0
        self.detected_nm = 0.0
        self.pending = 0
        self.t_pending = -1.0
        self.t_onset = -1.0
        self.other_joint = -1
        # The gate (None, or the reference's still posture as a tuple and
        # gravity term), the gravity term of the row that completed the
        # still window (None while not taken, or when not given), and what
        # the gate found.
        self.gate = None
        self.gravity_still = None
        self.gate_joint = -1
        self.gate_diff = 0.0
        # compare=counts: the anchor (the positions of the row the probe
        # started on, and that row), and the still position in half-counts
        # from it.
        self.anchor = [0.0] * PROBE_JOINTS
        self.anchor_row = -1
        self.still2 = [0] * PROBE_JOINTS
        # With the twist keys: the limit that applied to the upper-arm twist
        # (0 until the still window completed), and under the wider one the
        # first sample beyond the earlier limit and the level then (-1 and 0
        # when none). Named as the summary's keys.
        self.twist_limit_counts = 0
        self.old_limit_t = -1.0
        self.old_limit_level = 0

    def copy(self):
        other = ProbeRules.__new__(ProbeRules)
        other.__dict__.update(self.__dict__)
        other.lo = list(self.lo)
        other.hi = list(self.hi)
        other.q_still = list(self.q_still)
        other.anchor = list(self.anchor)
        other.still2 = list(self.still2)
        return other

    def key(self):
        return (self.state, self.level, self.onset_level, self.onset_since,
                self.reverse_since, self.window_start, tuple(self.lo),
                tuple(self.hi), self.t_ramp, self.t_end, tuple(self.q_still),
                self.steps_held, self.detected_nm, self.t_onset,
                self.pending, self.t_pending,
                self.other_joint, self.gravity_still, self.gate_joint,
                self.gate_diff, tuple(self.anchor), self.anchor_row,
                tuple(self.still2), self.twist_limit_counts,
                self.old_limit_t, self.old_limit_level)

    def running(self):
        return self.state in (P_SETTLING, P_RAMPING)

    def counts(self, k, q):
        """compare=counts: row k's positions as whole counts from the
        anchor."""
        return [probe_count(k, j, q[j], self.anchor[j], self.anchor_row)
                for j in range(PROBE_JOINTS)]

    def start(self, k, t, q):
        """Settling from row k (run time t, positions q); with
        compare=counts that row's positions are the anchor."""
        self.state = P_SETTLING
        self.t_start = t
        self.window_start = t
        if probe_counts:
            self.anchor = list(q)
            self.anchor_row = k
            q = self.counts(k, q)
        self.lo = list(q)
        self.hi = list(q)

    def abort(self, t):
        if not self.running():
            return
        self.steps_held = max(self.level - 1, 0)
        self.end(P_ABORTED, t)

    def end(self, state, t):
        self.state = state
        self.t_end = t
        self.undetected_nm = self.steps_held * PROBE_STEP_NM
        self.level = 0

    def update(self, k, t, q, d, g=None):
        """Row k (its index names it in a refusal)."""
        if self.state == P_SETTLING:
            self.settle(k, t, q, d, g)
        elif self.state == P_RAMPING:
            self.ramp(k, t, q, d)

    def band_exceeded(self, j, d):
        """Joint j's band over the still window is wider than still_counts:
        in whole counts (compare=counts), or in radians beyond still_counts
        + 0.5 counts."""
        if probe_counts:
            return self.hi[j] - self.lo[j] > PROBE_STILL_COUNTS
        band = (PROBE_STILL_COUNTS + 0.5) * ENCODER_COUNT_RAD
        return d.holds(self.hi[j] - self.lo[j] - band, PROBE_Q_TOL)

    def other_moved(self, j, x, q, d):
        """Joint j more than other_counts + 0.5 counts from its still
        position: in half-counts, the tie excluded (compare=counts, x the
        row's counts), or in radians. With the twist keys the upper-arm
        twist's limit is its own (twist_limit_counts) instead."""
        if probe_counts:
            limit = (self.twist_limit_counts
                     if probe_twist and j == PROBE_TWIST_JOINT
                     else PROBE_OTHER_COUNTS)
            return abs(2 * x[j] - self.still2[j]) > 2 * limit + 1
        other_band = (PROBE_OTHER_COUNTS + 0.5) * ENCODER_COUNT_RAD
        return d.holds(abs(q[j] - self.q_still[j]) - other_band, PROBE_Q_TOL)

    def displaced(self, way, x, q, d):
        """The probed joint at least onset_counts - 0.5 counts from its still
        position along the bias (way +1) or against it (way -1): in
        half-counts, the tie included (compare=counts, x the row's counts),
        or in radians."""
        if probe_counts:
            d2 = self.sign * (2 * x[self.joint] - self.still2[self.joint])
            return way * d2 >= 2 * PROBE_ONSET_COUNTS - 1
        disp = self.sign * (q[self.joint] - self.q_still[self.joint])
        threshold = (PROBE_ONSET_COUNTS - 0.5) * ENCODER_COUNT_RAD
        return d.holds(way * disp - threshold, PROBE_Q_TOL)

    def gate_open(self, d):
        """The still posture just taken against the gate's reference
        (BreakawayProbe::gateOpen): joints 1..5, then the gravity term."""
        q_ref, g_ref = self.gate
        for j in range(PROBE_MATCH_JOINT_FIRST, PROBE_MATCH_JOINT_LAST + 1):
            diff = self.q_still[j] - q_ref[j]
            if d.holds(abs(diff) - PROBE_MATCH_POSTURE_RAD, PROBE_Q_TOL):
                self.gate_joint, self.gate_diff = j, diff
                return False
        diff = self.gravity_still - g_ref
        if d.holds(abs(diff) - PROBE_MATCH_GRAVITY_NM, PROBE_G_TOL):
            self.gate_joint, self.gate_diff = -1, diff
            return False
        return True

    def settle(self, k, t, q, d, g=None):
        still = True
        # the band in whole counts from the anchor (compare=counts), or in
        # radians
        x = self.counts(k, q) if probe_counts else q
        for j in range(PROBE_JOINTS):
            self.lo[j] = min(self.lo[j], x[j])
            self.hi[j] = max(self.hi[j], x[j])
            if self.band_exceeded(j, d):
                still = False
        if not still:
            # the window starts again from this sample
            self.window_start = t
            self.lo = list(x)
            self.hi = list(x)
            if d.holds(t - self.t_start - PROBE_STILL_DEADLINE_S,
                       PROBE_T_TOL):
                self.end(P_NOT_STILL, t)
            return
        if d.holds(t - self.window_start - PROBE_STILL_WINDOW_S,
                   PROBE_T_TOL):
            if probe_counts:
                # the middle of the band: a whole or a half count, exact in
                # half-counts
                self.still2 = [a + b for a, b in zip(self.lo, self.hi)]
                self.q_still = [a + 0.5 * s * ENCODER_COUNT_RAD
                                for a, s in zip(self.anchor, self.still2)]
            else:
                self.q_still = [0.5 * (a + b)
                                for a, b in zip(self.lo, self.hi)]
            self.gravity_still = g
            if probe_twist:
                # Which limit applies to the upper-arm twist in this probe:
                # the wider one only from a still position within the
                # declared range of zero (in radians, as BreakawayProbe
                # decides it, and as the gate's: a margin within the print
                # rounding is undecided).
                self.twist_limit_counts = PROBE_OTHER_COUNTS
                if (PROBE_TWIST_JOINT != self.joint
                        and PROBE_TWIST_COUNTS > PROBE_OTHER_COUNTS
                        and not d.holds(
                            abs(self.q_still[PROBE_TWIST_JOINT])
                            - PROBE_TWIST_RANGE_RAD, PROBE_Q_TOL)):
                    self.twist_limit_counts = PROBE_TWIST_COUNTS
            if self.gate is not None and not self.gate_open(d):
                # Not the reference posture: no staircase, no bias.
                self.end(P_POSTURE_CHANGED, t)
                return
            self.state = P_RAMPING
            self.t_ramp = t
            self.level = 1
            self.onset_since = self.reverse_since = -1.0
            return
        if d.holds(t - self.t_start - PROBE_STILL_DEADLINE_S, PROBE_T_TOL):
            self.end(P_NOT_STILL, t)

    def ramp(self, k, t, q, d):
        # the row's whole counts from the anchor (compare=counts)
        x = self.counts(k, q) if probe_counts else None
        # Under the upper-arm twist's wider limit: where the earlier one
        # would have ended the staircase (the first such row, recorded once,
        # with the level in force). Looked at before anything on this row
        # can end the staircase, as the probe does it, so that the record
        # does not depend on what ends it: a twist beyond both limits at
        # once (with no row between them before it), and a twist that
        # passes the earlier limit on the very row the staircase ends for
        # another reason (another joint, before the twist in the loop's
        # order or after it, the elbow, the ceiling), are crossings too.
        # (The probe records a finite sample only: every position of a log
        # read here is finite, refused otherwise before the rules run.)
        if (probe_twist and self.twist_limit_counts > PROBE_OTHER_COUNTS
                and self.old_limit_t < 0.0):
            j = PROBE_TWIST_JOINT
            if abs(2 * x[j] - self.still2[j]) > 2 * PROBE_OTHER_COUNTS + 1:
                self.old_limit_t = t
                self.old_limit_level = self.level
        for j in range(PROBE_JOINTS):
            if j == self.joint:
                continue
            if self.other_moved(j, x, q, d):
                self.other_joint = j
                self.steps_held = self.level - 1
                self.end(P_OTHER_MOVED, t)
                return
        if self.displaced(1, x, q, d):
            if self.onset_since < 0.0:
                self.onset_since = t
                self.onset_level = self.level
            if d.holds(t - self.onset_since - PROBE_ONSET_SUSTAIN_S,
                       PROBE_T_TOL):
                self.steps_held = self.onset_level - 1
                self.detected_nm = self.onset_level * PROBE_STEP_NM
                self.t_onset = self.onset_since
                self.end(P_ONSET, t)
                return
        else:
            self.onset_since = -1.0
        if self.displaced(-1, x, q, d):
            if self.reverse_since < 0.0:
                self.reverse_since = t
            if d.holds(t - self.reverse_since - PROBE_ONSET_SUSTAIN_S,
                       PROBE_T_TOL):
                self.steps_held = self.level - 1
                self.end(P_REVERSE, t)
                return
        else:
            self.reverse_since = -1.0
        # The level of this sample's time: level k from (k-1) to k steps
        # after the staircase began (a step boundary within the stamps'
        # rounding is undecided).
        x = (t - self.t_ramp) / PROBE_STEP_S + 1e-9
        m = round(x)
        if abs(x - m) <= PROBE_T_TOL / PROBE_STEP_S:
            whole = m if d.holds(x - m, PROBE_T_TOL / PROBE_STEP_S) else m - 1
        else:
            whole = math.floor(x)
        k = 1 + whole
        if k > probe_levels:
            # The staircase is over: a displacement still pending makes the
            # run inconclusive, no ceiling (its last level was not held
            # without one).
            if self.onset_since >= 0.0 or self.reverse_since >= 0.0:
                along = self.onset_since >= 0.0
                self.pending = 1 if along else -1
                self.t_pending = (self.onset_since if along
                                  else self.reverse_since)
                self.steps_held = probe_levels - 1
                self.end(P_INCONCLUSIVE, t)
                return
            self.steps_held = probe_levels
            self.end(P_CEILING, t)
            return
        self.level = k


def probe_successors(h, k, t, q, limiter_abort, stop_row):
    """Every state the probe can be in after row k, from state h: the
    app's order (a trip of the motion stop ends the probe instead of its
    sample; otherwise the limiter's abort, then the sample), one per
    combination of the comparisons the log cannot decide."""
    if stop_row:
        h2 = h.copy()
        h2.abort(t)
        return [h2], False
    out = []
    pending = [[]]
    while pending:
        forced = pending.pop()
        d = ProbeDecisions(forced)
        h2 = h.copy()
        if limiter_abort:
            h2.abort(t)
        h2.update(k, t, q, d)
        out.append(h2)
        pending.extend(d.trace[:i] + [True] for i in d.open)
    return out, len(out) > 1


def check_probe(rows, k_engage, stopped):
    """x7_pd --breakaway: the probe's columns and summary against its
    rules, recomputed from the rows (see the module's docstring); a phrase
    for the summary line."""
    n = len(rows)
    joint = PROBE_JOINT
    sign = probe_sign
    state = [int(r["probe_state"]) for r in rows]
    level = [int(r["probe_level"]) for r in rows]
    bias = [float(r["probe_bias"]) for r in rows]
    for k, r in enumerate(rows):
        assert 0 <= state[k] < len(PROBE_STATES), (
            f"row {k} (t={r['t']}): probe_state {state[k]} is no state")
        if state[k] == P_RAMPING:
            assert 1 <= level[k] <= probe_levels, (
                f"row {k} (t={r['t']}): ramping at probe_level {level[k]}")
        else:
            assert level[k] == 0, (
                f"row {k} (t={r['t']}): probe_level {level[k]} while "
                f"{PROBE_STATES[state[k]]}")
        # No PD at all, and the joint's request is its gravity term plus
        # the bias.
        assert float(r["pd_tau"]) == 0.0 and r["pd_clamped"] == "0", (
            f"row {k} (t={r['t']}): pd_tau {r['pd_tau']} (pd_clamped "
            f"{r['pd_clamped']}) in a breakaway-probe log (zero gains)")
        request = float(r[f"tau_request{joint}"])
        parts = float(r["probe_gravity"]) + bias[k]
        assert abs(request - parts) <= PROBE_TAU_TOL, (
            f"row {k} (t={r['t']}): tau_request{joint} {request} is not "
            f"probe_gravity + pd_tau + probe_bias ({parts:.6f})")
        # The bias in this row's command is the one the probe decided on
        # the row before (applied one cycle later), and none before that.
        decided = sign * level[k - 1] * PROBE_STEP_NM if k > 0 else 0.0
        if k_engage is None or k <= k_engage:
            assert bias[k] == 0.0, (
                f"row {k} (t={r['t']}): probe_bias {r['probe_bias']} up to "
                "the engaging row (the bias starts after it)")
        assert abs(bias[k] - decided) <= PROBE_BIAS_TOL, (
            f"row {k} (t={r['t']}): probe_bias {r['probe_bias']}, the "
            f"probe decided {decided:.6f} on the row before")
        # Since the legs key: probe_leg 0 before the engaging row, 1 from
        # it on (one direction: the only leg).
        if probe_leg_column:
            expected_leg = 0 if k_engage is None or k < k_engage else 1
            assert r["probe_leg"] == str(expected_leg), (
                f"row {k} (t={r['t']}): probe_leg {r['probe_leg']}, a "
                f"one-direction probe reports leg {expected_leg} there")
    f = probe_fields
    direction = "positive" if sign > 0 else "negative"
    if k_engage is None:
        # Never engaged: never started.
        bad = [k for k in range(n) if state[k] != P_IDLE]
        assert not bad, (
            f"row {bad[0]}: probe_state {state[bad[0]]} without an engaging "
            "row (the probe starts there)")
        assert f["state"] == P_IDLE and f["t_start"] == -1.0 \
            and f["t_ramp"] == -1.0 and f["t_end"] == -1.0 \
            and f["t_onset"] == -1.0 and f["steps_held"] == 0 \
            and f["undetected_nm"] == 0.0 and f["detected_nm"] == 0.0 \
            and f["pending"] == 0 and f["t_pending"] == -1.0 \
            and f["other_joint"] == -1 and f["peak_after_rad"] == 0.0 \
            and f["gravity_at_ramp_nm"] == 0.0 \
            and not any(f["q_still"]) and not any(f["q_release"]) \
            and probe_twist_defaults(f), (
            "probe_summary: a probe that never started reports a result")
        return (f"breakaway probe {direction}: never started (no engaging "
                "row)")
    for k in range(k_engage):
        assert state[k] == P_IDLE, (
            f"row {k} (t={rows[k]['t']}): probe_state {state[k]} before the "
            "engaging row (the probe starts there)")
    assert state[k_engage] == P_SETTLING, (
        f"row {k_engage} (t={rows[k_engage]['t']}), the engaging row: "
        f"probe_state {state[k_engage]}, the probe starts settling there")
    # The release posture the summary records is the motion stop's anchor:
    # the engaging row's positions, printed alike.
    q_engage = [float(rows[k_engage][f"q{j}"]) for j in range(PROBE_JOINTS)]
    assert all(abs(a - b) <= 1e-9
               for a, b in zip(f["q_release"], q_engage)), (
        f"probe_summary q_release={f['q_release']}, the engaging row "
        f"(t={rows[k_engage]['t']}) has {q_engage}")
    # The run time t of a row is its feedback stamp less row 1's (the
    # runner's origin); the probe compares differences of it.
    fb = [float(r["feedback_time"]) for r in rows]
    times = [0.0] + [fb[k] - fb[1] for k in range(1, n)]
    qs = [[float(r[f"q{j}"]) for j in range(PROBE_JOINTS)] for r in rows]
    if probe_counts:
        probe_whole_counts(qs, k_engage)
    h0 = ProbeRules(joint, sign)
    h0.start(k_engage, times[k_engage], qs[k_engage])
    hyps = [h0]
    undecided_rows = 0
    for k in range(k_engage + 1, n):
        r = rows[k]
        stop_row = stopped and k == n - 1
        limiter_abort = r["applied_valid"] == "1" and (
            r[f"clamped{joint}"] == "1" or r[f"gated{joint}"] == "1")
        logged = (state[k], level[k])
        kept = {}
        first = None
        undecided = False
        for h in hyps:
            succ, branched = probe_successors(h, k, times[k], qs[k],
                                              limiter_abort, stop_row)
            undecided = undecided or branched
            for h2 in succ:
                if first is None:
                    first = h2
                if (h2.state, h2.level) == logged:
                    kept[h2.key()] = h2
        undecided_rows += undecided
        assert kept, (
            f"row {k} (t={r['t']}): the probe's rules give "
            f"{PROBE_STATES[first.state]} at level {first.level}, the log "
            f"says {PROBE_STATES[state[k]]} at level {level[k]}"
            + (" (aborted only where the limiter clamped or gated joint "
               f"{joint}'s applied command, or the motion stop tripped)"
               if state[k] == P_ABORTED else ""))
        assert len(kept) <= PROBE_MAX_HYPOTHESES, (
            f"row {k}: {len(kept)} probe states consistent with the log "
            "(too many undecided comparisons)")
        hyps = list(kept.values())
    # The summary against the recomputation: some consistent state matches
    # it in every field.
    k_ramp = next((k for k in range(n) if state[k] == P_RAMPING), None)
    k_end = next((k for k in range(n) if state[k] > P_RAMPING), None)
    gravity_at_ramp = (float(rows[k_ramp]["probe_gravity"])
                       if k_ramp is not None else 0.0)
    # The displacement after the end, signed along the bias: from the
    # sample after the end on (from the end's own when an abort ended it,
    # the limiter's or the motion stop's: the app gives the ended probe that
    # sample after the abort), through the last row, the motion stop's too
    # (review finding 3: the tripping sample is recorded).
    peak_rows = []
    if k_end is not None:
        peak_rows = range(k_end if state[k_end] == P_ABORTED else k_end + 1,
                          n)

    def mismatch(h):
        """The first summary field the state h disagrees with, or None."""
        return probe_leg_mismatch(f, h, sign, qs, peak_rows)

    misses = [mismatch(h) for h in hyps]
    assert None in misses, (
        f"probe_summary {misses[0]}={probe_summary_value(misses[0])}, the "
        f"rows give {probe_recomputed(hyps[0], misses[0])}")
    assert abs(f["gravity_at_ramp_nm"] - gravity_at_ramp) <= 1e-9, (
        f"probe_summary gravity_at_ramp_nm={f['gravity_at_ramp_nm']}, the "
        f"row that began the staircase has probe_gravity {gravity_at_ramp}")
    h = hyps[misses.index(None)]
    # Its outcome, in the words of the app's closing block.
    bias_at_end = (level[k_end - 1] * PROBE_STEP_NM if k_end is not None
                   else 0.0)
    outcome = probe_outcome(h, gravity_at_ramp, bias_at_end,
                            stopped and k_end == n - 1)
    capped = (f"; capped at the maximum from the {probe_requested:.3f} Nm "
              "asked for" if probe_capped else "")
    twist = (f"; {PROBE_JOINT_NAMES[PROBE_TWIST_JOINT]} limit "
             f"{probe_twist_phrase(h)}" if probe_twist else "")
    return (f"breakaway probe {direction}: {outcome}; ceiling "
            f"{probe_ceiling:.3f} Nm ({probe_levels} levels{capped}); "
            + probe_recomputation(n - k_engage, undecided_rows, "a time")
            + twist)


def probe_twist_defaults(f):
    """A summary of a leg that never started: with the twist keys, its twist
    limit, old_limit_t and old_limit_level at their defaults (0, -1, 0)."""
    return not probe_twist or (f["twist_limit_counts"] == 0
                               and f["old_limit_t"] == -1.0
                               and f["old_limit_level"] == 0)


def probe_twist_phrase(h):
    """With the twist keys: the upper-arm twist's limit in one leg's
    staircase, and whether it passed the earlier limit under the wider one
    (the first sample's time and the level then), for the summary line;
    when that sample also ended the staircase it says so, as the app's
    closing block does: by the twist itself (other_moved on the twist: a
    jump beyond both limits at once), or for the reason the outcome
    states (another joint, the elbow)."""
    if h.t_ramp < 0.0:
        return "none (no staircase)"
    if h.twist_limit_counts <= PROBE_OTHER_COUNTS:
        return (f"{h.twist_limit_counts} counts (still position outside "
                f"{math.degrees(PROBE_TWIST_RANGE_RAD):g} degrees)")
    if h.old_limit_t < 0.0:
        return (f"{h.twist_limit_counts} counts (earlier "
                f"{PROBE_OTHER_COUNTS} not passed)")
    same_sample = h.t_end == h.old_limit_t
    if (same_sample and h.state == P_OTHER_MOVED
            and h.other_joint == PROBE_TWIST_JOINT):
        ended = (f", by the sample beyond {h.twist_limit_counts} that ended "
                 "the staircase")
    elif same_sample:
        ended = (", on the sample that ended the staircase for the reason "
                 "above")
    else:
        ended = ""
    return (f"{h.twist_limit_counts} counts (earlier {PROBE_OTHER_COUNTS} "
            f"passed at t={h.old_limit_t:.4f} s, level {h.old_limit_level}"
            f"{ended})")


def probe_recomputation(n_rows, undecided_rows, open_kinds):
    """The summary line's account of the recomputation: in a compare=counts
    log only the comparisons named by open_kinds ("a time", or "a time or
    posture-gate") can be left open, a log without the key may leave any
    (its wording unchanged)."""
    if probe_counts:
        return (f"probe recomputed in encoder counts on {n_rows} rows "
                f"({undecided_rows} with {open_kinds} comparison the print "
                "cannot decide)")
    return (f"probe recomputed on {n_rows} rows ({undecided_rows} with a "
            "comparison the print cannot decide)")


def probe_time_ok(summary, recomputed):
    """A summary time (-1 when not reached) against the recomputed one."""
    if recomputed < 0.0:
        return summary == -1.0
    return abs(summary - recomputed) <= PROBE_T_TOL + PROBE_SUMMARY_TOL


def probe_leg_mismatch(f, h, sign, qs, peak_rows):
    """The first field of one probe summary (f) the probe state h
    disagrees with, or None. The largest displacement after the end is
    taken over peak_rows, signed along the bias (sign)."""
    joint = PROBE_JOINT
    if f["state"] != h.state:
        return "state"
    for key in ("t_start", "t_ramp", "t_end", "t_onset", "t_pending"):
        if not probe_time_ok(f[key], getattr(h, key)):
            return key
    if f["steps_held"] != h.steps_held:
        return "steps_held"
    if f["pending"] != h.pending:
        return "pending"
    for key in ("undetected_nm", "detected_nm"):
        if abs(f[key] - getattr(h, key)) > PROBE_SUMMARY_TOL + 1e-12:
            return key
    if f["other_joint"] != h.other_joint:
        return "other_joint"
    if any(abs(a - b) > PROBE_Q_TOL
           for a, b in zip(f["q_still"], h.q_still)):
        return "q_still"
    # no still position, no aftermath: a staircase that never began
    ds = ([] if h.t_ramp < 0.0 else
          [sign * (qs[k][joint] - h.q_still[joint]) for k in peak_rows])
    largest = max((abs(x) for x in ds), default=0.0)
    peak = f["peak_after_rad"]
    tol = PROBE_Q_TOL + PROBE_SUMMARY_TOL
    if abs(abs(peak) - largest) > tol or (
            largest > tol and not any(abs(x - peak) <= tol for x in ds)):
        return "peak_after_rad"
    if probe_twist:
        # The upper-arm twist's limit and where the earlier one was passed
        # (old_limit_t within the tolerance of the summary's other times).
        if f["twist_limit_counts"] != h.twist_limit_counts:
            return "twist_limit_counts"
        if not probe_time_ok(f["old_limit_t"], h.old_limit_t):
            return "old_limit_t"
        if f["old_limit_level"] != h.old_limit_level:
            return "old_limit_level"
    return None


def probe_outcome(h, gravity_at_ramp, bias_at_end, by_stop, leg=0):
    """A probe's outcome in the words of the app's closing block (review
    finding 1: the first commanded bias with a sustained displacement
    detected, never a bracket of the friction; a ceiling is no lower bound;
    inconclusive is neither). leg 2: the second leg of a two-direction run,
    whose own ends are worded as such."""
    if h.state == P_ONSET:
        return (f"sustained displacement first detected at "
                f"{h.detected_nm:.3f} Nm (none through "
                f"{h.undetected_nm:.3f} Nm); staircase from "
                f"t={h.t_ramp:.4f} s at a gravity term of "
                f"{gravity_at_ramp:.3f} Nm, displacement first seen at "
                f"t={h.t_onset:.4f} s")
    if h.state == P_CEILING:
        return (f"none detected through {h.undetected_nm:.3f} Nm, the "
                "ceiling (not a lower bound)")
    if h.state == P_INCONCLUSIVE:
        return (f"INCONCLUSIVE at the ceiling {probe_ceiling:.3f} Nm (a "
                f"displacement pending, "
                f"{'along' if h.pending > 0 else 'against'} the bias, "
                f"first seen at t={h.t_pending:.4f} s); no result")
    if h.state == P_NOT_STILL:
        return (f"not started (the arm was not still for "
                f"{PROBE_STILL_WINDOW_S:g} s within "
                f"{PROBE_STILL_DEADLINE_S:g} s"
                + (" of the first leg's end" if leg == 2 else "")
                + "); no result")
    if h.state == P_REVERSE:
        return (f"ended at t={h.t_end:.4f} s, the joint moved against the "
                f"bias at {bias_at_end:.3f} Nm; no result")
    if h.state == P_OTHER_MOVED:
        return (f"ended at t={h.t_end:.4f} s, joint {h.other_joint} moved "
                f"at {bias_at_end:.3f} Nm of bias; no result")
    if h.state == P_ABORTED:
        why = "the motion stop" if by_stop else "the limiter"
        return (f"ended at t={h.t_end:.4f} s by {why} at "
                f"{bias_at_end:.3f} Nm of bias; no result")
    if h.state == P_POSTURE_CHANGED:
        if h.gate_joint >= 0:
            what = (f"{PROBE_JOINT_NAMES[h.gate_joint]} "
                    f"{math.degrees(h.gate_diff):+.2f} degrees")
        else:
            what = f"gravity term {h.gate_diff:+.3f} Nm"
        return (f"posture_changed at t={h.t_end:.4f} s, not started (the "
                f"posture changed between the two directions: {what}); no "
                "result")
    return (f"still {PROBE_STATES[h.state]} when the run ended; no "
            "result")


class SequenceRules:
    """apps/gravity/breakaway_sequence.hpp's BreakawaySequence of two legs,
    over ProbeRules: leg 1 in the first direction; when it ends as onset or
    ceiling, leg 2 starts in the same row in the other direction, settling
    afresh (its deadline from that row, and with compare=counts its anchor
    that row's positions), with leg 1's still posture and
    gravity term as its gate. Every other end of leg 1 ends the sequence.
    What a row reports (probe_leg, probe_state, probe_level) is leg(): 2
    from the row after the one that ended leg 1. Leg 1 takes the rows after
    its end (its travel, peak_after_rad) until leg 2's staircase begins,
    through the last row when it never does. Per leg, the
    rows that began the staircase (k_ramp) and ended the leg (k_end), and
    the last row leg 1 took after its end (aft1_last), are recorded."""

    def __init__(self, joint, sign):
        self.first = ProbeRules(joint, sign)
        self.second = ProbeRules(joint, -sign)  # idle until started
        self.second_started = False
        self.reported = 1
        self.k_ramp = [None, None]
        self.k_end = [None, None]
        self.aft1_last = None

    def copy(self):
        other = SequenceRules.__new__(SequenceRules)
        other.first = self.first.copy()
        other.second = self.second.copy()
        other.second_started = self.second_started
        other.reported = self.reported
        other.k_ramp = list(self.k_ramp)
        other.k_end = list(self.k_end)
        other.aft1_last = self.aft1_last
        return other

    def key(self):
        return (self.first.key(), self.second.key(), self.second_started,
                self.reported, tuple(self.k_ramp), tuple(self.k_end),
                self.aft1_last)

    def leg(self):
        return 0 if self.first.state == P_IDLE else self.reported

    def current(self):
        return self.second if self.reported == 2 else self.first

    def _note(self, i, probe, before, k):
        if before != P_RAMPING and probe.state == P_RAMPING:
            self.k_ramp[i] = k
        if before in (P_SETTLING, P_RAMPING) and probe.state > P_RAMPING:
            self.k_end[i] = k

    def abort(self, k, t):
        """The running leg ends (a no-op when none is running)."""
        i = 1 if self.second_started else 0
        probe = self.second if self.second_started else self.first
        before = probe.state
        probe.abort(t)
        self._note(i, probe, before, k)

    def update(self, k, t, q, g, d):
        if self.second_started:
            self.reported = 2
            if self.second.t_ramp < 0.0:
                # leg 1's travel after its end: until leg 2's staircase
                # begins (this row included when it begins here)
                self.aft1_last = k
            before = self.second.state
            self.second.update(k, t, q, d, g)
            self._note(1, self.second, before, k)
            return
        before = self.first.state
        was_running = self.first.running()
        self.first.update(k, t, q, d, g)
        self._note(0, self.first, before, k)
        if was_running and self.first.state in (P_ONSET, P_CEILING):
            self.second.gate = (tuple(self.first.q_still),
                                self.first.gravity_still)
            self.second.start(k, t, q)
            self.second_started = True


def sequence_successors(h, k, t, q, g, limiter_abort, stop_row):
    """Every state the two-leg sequence can be in after row k, from state h,
    in the app's order: on the motion stop's row (or one whose applied
    record the limiter clamped or gated) the running leg ends first; then
    the sequence takes the row with its gravity term. One per combination
    of the comparisons the log cannot decide."""
    out = []
    pending = [[]]
    while pending:
        forced = pending.pop()
        d = ProbeDecisions(forced)
        h2 = h.copy()
        if stop_row or limiter_abort:
            h2.abort(k, t)
        h2.update(k, t, q, g, d)
        out.append(h2)
        pending.extend(d.trace[:i] + [True] for i in d.open)
    return out, len(out) > 1


def check_probe_sequence(rows, k_engage, stopped):
    """x7_pd --breakaway positive-negative|negative-positive (legs=2): the
    probe's columns and both summaries against the rules of
    BreakawaySequence, recomputed from the rows (see the module's
    docstring); a phrase for the summary line."""
    n = len(rows)
    joint = PROBE_JOINT
    sign = probe_sign
    leg_sign = (0, sign, -sign)
    state = [int(r["probe_state"]) for r in rows]
    level = [int(r["probe_level"]) for r in rows]
    bias = [float(r["probe_bias"]) for r in rows]
    leg = [int(r["probe_leg"]) for r in rows]
    for k, r in enumerate(rows):
        assert leg[k] in (0, 1, 2), (
            f"row {k} (t={r['t']}): probe_leg {leg[k]}, not 0, 1 or 2")
        assert 0 <= state[k] < len(PROBE_STATES), (
            f"row {k} (t={r['t']}): probe_state {state[k]} is no state")
        if state[k] == P_RAMPING:
            assert 1 <= level[k] <= probe_levels, (
                f"row {k} (t={r['t']}): ramping at probe_level {level[k]}")
        else:
            assert level[k] == 0, (
                f"row {k} (t={r['t']}): probe_level {level[k]} while "
                f"{PROBE_STATES[state[k]]}")
        # No PD at all, and the joint's request is its gravity term plus
        # the bias.
        assert float(r["pd_tau"]) == 0.0 and r["pd_clamped"] == "0", (
            f"row {k} (t={r['t']}): pd_tau {r['pd_tau']} (pd_clamped "
            f"{r['pd_clamped']}) in a breakaway-probe log (zero gains)")
        request = float(r[f"tau_request{joint}"])
        parts = float(r["probe_gravity"]) + bias[k]
        assert abs(request - parts) <= PROBE_TAU_TOL, (
            f"row {k} (t={r['t']}): tau_request{joint} {request} is not "
            f"probe_gravity + pd_tau + probe_bias ({parts:.6f})")
        # The bias in this row's command is the one the probe decided on
        # the row before (applied one cycle later), in the direction of the
        # leg that row reported, and none before the engaging row.
        decided = (leg_sign[leg[k - 1]] * level[k - 1] * PROBE_STEP_NM
                   if k > 0 else 0.0)
        if k_engage is None or k <= k_engage:
            assert bias[k] == 0.0, (
                f"row {k} (t={r['t']}): probe_bias {r['probe_bias']} up to "
                "the engaging row (the bias starts after it)")
        assert abs(bias[k] - decided) <= PROBE_BIAS_TOL, (
            f"row {k} (t={r['t']}): probe_bias {r['probe_bias']}, the "
            f"probe decided {decided:.6f} on the row before (leg "
            f"{leg[k - 1] if k > 0 else 0})")
    f1, f2 = probe_fields, probe_fields2
    head = (f"breakaway probe {'positive' if sign > 0 else 'negative'} then "
            f"{'negative' if sign > 0 else 'positive'}")
    if k_engage is None:
        # Never engaged: neither leg started.
        bad = [k for k in range(n) if state[k] != P_IDLE or leg[k] != 0]
        assert not bad, (
            f"row {bad[0]}: probe_state {state[bad[0]]}, probe_leg "
            f"{leg[bad[0]]} without an engaging row (the probe starts "
            "there)")
        for tag, f in (("probe_summary", f1), ("probe_summary2", f2)):
            assert f["state"] == P_IDLE and f["t_start"] == -1.0 \
                and f["t_ramp"] == -1.0 and f["t_end"] == -1.0 \
                and f["t_onset"] == -1.0 and f["steps_held"] == 0 \
                and f["undetected_nm"] == 0.0 and f["detected_nm"] == 0.0 \
                and f["pending"] == 0 and f["t_pending"] == -1.0 \
                and f["other_joint"] == -1 and f["peak_after_rad"] == 0.0 \
                and f["gravity_at_ramp_nm"] == 0.0 \
                and not any(f["q_still"]) and not any(f["q_release"]) \
                and probe_twist_defaults(f), (
                f"{tag}: a probe that never started reports a result")
        assert f2["excursion_rad"] is None and f2["gate_joint"] == -1 \
            and f2["gate_diff"] == 0.0, (
            "probe_summary2: a probe that never started reports an "
            "excursion or a gate finding")
        return f"{head}: never started (no engaging row)"
    for k in range(k_engage):
        assert state[k] == P_IDLE and leg[k] == 0, (
            f"row {k} (t={rows[k]['t']}): probe_state {state[k]}, probe_leg "
            f"{leg[k]} before the engaging row (the probe starts there)")
    assert state[k_engage] == P_SETTLING and leg[k_engage] == 1, (
        f"row {k_engage} (t={rows[k_engage]['t']}), the engaging row: "
        f"probe_state {state[k_engage]}, probe_leg {leg[k_engage]}; the "
        "first leg starts settling there")
    # The release posture the first summary records is the motion stop's
    # anchor: the engaging row's positions, printed alike.
    q_engage = [float(rows[k_engage][f"q{j}"]) for j in range(PROBE_JOINTS)]
    assert all(abs(a - b) <= 1e-9
               for a, b in zip(f1["q_release"], q_engage)), (
        f"probe_summary q_release={f1['q_release']}, the engaging row "
        f"(t={rows[k_engage]['t']}) has {q_engage}")
    # The run time t of a row is its feedback stamp less row 1's (the
    # runner's origin); the probe compares differences of it.
    fb = [float(r["feedback_time"]) for r in rows]
    times = [0.0] + [fb[k] - fb[1] for k in range(1, n)]
    qs = [[float(r[f"q{j}"]) for j in range(PROBE_JOINTS)] for r in rows]
    gs = [float(r["probe_gravity"]) for r in rows]
    if probe_counts:
        probe_whole_counts(qs, k_engage)
    h0 = SequenceRules(joint, sign)
    h0.first.start(k_engage, times[k_engage], qs[k_engage])
    hyps = [h0]
    undecided_rows = 0
    for k in range(k_engage + 1, n):
        r = rows[k]
        stop_row = stopped and k == n - 1
        limiter_abort = r["applied_valid"] == "1" and (
            r[f"clamped{joint}"] == "1" or r[f"gated{joint}"] == "1")
        logged = (leg[k], state[k], level[k])
        kept = {}
        first = None
        undecided = False
        for h in hyps:
            succ, branched = sequence_successors(h, k, times[k], qs[k], gs[k],
                                                 limiter_abort, stop_row)
            undecided = undecided or branched
            for h2 in succ:
                if first is None:
                    first = h2
                if (h2.leg(), h2.current().state,
                        h2.current().level) == logged:
                    kept[h2.key()] = h2
        undecided_rows += undecided
        assert kept, (
            f"row {k} (t={r['t']}): the probe's rules give leg "
            f"{first.leg()} {PROBE_STATES[first.current().state]} at level "
            f"{first.current().level}, the log says leg {leg[k]} "
            f"{PROBE_STATES[state[k]]} at level {level[k]}"
            + (" (aborted only where the limiter clamped or gated joint "
               f"{joint}'s applied command, or the motion stop tripped)"
               if state[k] == P_ABORTED else ""))
        assert len(kept) <= PROBE_MAX_HYPOTHESES, (
            f"row {k}: {len(kept)} probe states consistent with the log "
            "(too many undecided comparisons)")
        hyps = list(kept.values())

    def after_rows(probe, k_end):
        """An ended leg's travel after its end: from the row after the end
        (the end's own when an abort ended it), through the last row."""
        if k_end is None:
            return []
        return range(k_end if probe.state == P_ABORTED else k_end + 1, n)

    def gravity_at(k_ramp):
        return gs[k_ramp] if k_ramp is not None else 0.0

    def has_still(h):
        """Leg 2 took a still position (BreakawaySequence::excursion)."""
        return h.second_started and (h.second.t_ramp >= 0.0
                                     or h.second.state == P_POSTURE_CHANGED)

    def mismatch(h):
        """The first summary field (line, key) the state h disagrees with,
        or None."""
        # Leg 1's travel after its end: up to the row that began leg 2's
        # staircase; through the last row when it never began, or when
        # there is no leg 2.
        if h.second_started:
            rows1 = range(h.k_end[0] + 1,
                          (h.aft1_last if h.aft1_last is not None
                           else h.k_end[0]) + 1)
        else:
            rows1 = after_rows(h.first, h.k_end[0])
        miss = probe_leg_mismatch(f1, h.first, sign, qs, rows1)
        if miss is not None:
            return "probe_summary", miss
        if abs(f1["gravity_at_ramp_nm"] - gravity_at(h.k_ramp[0])) > 1e-9:
            return "probe_summary", "gravity_at_ramp_nm"
        miss = probe_leg_mismatch(f2, h.second, -sign, qs,
                                  after_rows(h.second, h.k_end[1]))
        if miss is not None:
            return "probe_summary2", miss
        if abs(f2["gravity_at_ramp_nm"] - gravity_at(h.k_ramp[1])) > 1e-9:
            return "probe_summary2", "gravity_at_ramp_nm"
        # The release posture once leg 2 started, zeros (its default)
        # otherwise.
        q_release2 = q_engage if h.second_started else [0.0] * PROBE_JOINTS
        if any(abs(a - b) > 1e-9 for a, b in zip(f2["q_release"],
                                                 q_release2)):
            return "probe_summary2", "q_release"
        if has_still(h):
            excursion = h.second.q_still[joint] - h.first.q_still[joint]
            if f2["excursion_rad"] is None or abs(
                    f2["excursion_rad"] - excursion) > (PROBE_Q_TOL
                                                        + PROBE_SUMMARY_TOL):
                return "probe_summary2", "excursion_rad"
        elif f2["excursion_rad"] is not None:
            return "probe_summary2", "excursion_rad"
        if f2["gate_joint"] != h.second.gate_joint:
            return "probe_summary2", "gate_joint"
        tol = (PROBE_Q_TOL if h.second.gate_joint >= 0 else PROBE_G_TOL) \
            + PROBE_SUMMARY_TOL
        if abs(f2["gate_diff"] - h.second.gate_diff) > tol:
            return "probe_summary2", "gate_diff"
        return None

    misses = [mismatch(h) for h in hyps]
    if None not in misses:
        tag, key = misses[0]
        h = hyps[0]
        probe = h.first if tag == "probe_summary" else h.second
        if key == "excursion_rad":
            recomputed = (h.second.q_still[joint] - h.first.q_still[joint]
                          if has_still(h) else "nan (no still position)")
        elif key in ("gate_joint", "gate_diff", "state", "peak_after_rad") \
                or hasattr(probe, key):
            recomputed = probe_recomputed(probe, key)
        else:
            recomputed = "another value"
        value = probe_summary_value(
            key, f1 if tag == "probe_summary" else f2)
        if value is None:
            value = "nan"  # an excursion the log leaves undefined
        raise AssertionError(f"{tag} {key}={value}, the rows give "
                             f"{recomputed}")
    h = hyps[misses.index(None)]

    def bias_at(k_end):
        return level[k_end - 1] * PROBE_STEP_NM if k_end is not None else 0.0

    outcome1 = probe_outcome(h.first, gravity_at(h.k_ramp[0]),
                             bias_at(h.k_end[0]),
                             stopped and h.k_end[0] == n - 1)
    if h.second_started:
        outcome2 = probe_outcome(h.second, gravity_at(h.k_ramp[1]),
                                 bias_at(h.k_end[1]),
                                 stopped and h.k_end[1] == n - 1, leg=2)
    elif h.first.running():
        outcome2 = "not run (leg 1 was still running when the run ended)"
    else:
        outcome2 = ("not run (leg 1 ended without a completed "
                    "observation)")
    excursion = ""
    if has_still(h):
        deg = math.degrees(h.second.q_still[joint] - h.first.q_still[joint])
        excursion = f"; leg 2's still position {deg:+.2f} degrees from leg 1's"
    capped = (f"; capped at the maximum from the {probe_requested:.3f} Nm "
              "asked for" if probe_capped else "")
    twist = (f"; {PROBE_JOINT_NAMES[PROBE_TWIST_JOINT]} limit: leg 1 "
             f"{probe_twist_phrase(h.first)}, leg 2 "
             f"{probe_twist_phrase(h.second)}" if probe_twist else "")
    return (f"{head}: leg 1 {outcome1}; leg 2 {outcome2}{excursion}; ceiling "
            f"{probe_ceiling:.3f} Nm ({probe_levels} levels{capped}); "
            + probe_recomputation(n - k_engage, undecided_rows,
                                  "a time or posture-gate")
            + twist)


def probe_summary_value(key, fields=None):
    value = (probe_fields if fields is None else fields)[key]
    return PROBE_STATES[value] if key == "state" else value


def probe_recomputed(h, key):
    if key == "state":
        return PROBE_STATES[h.state]
    if key == "peak_after_rad":
        return "another largest displacement after the end"
    return getattr(h, key)


def track_home_duration(distance):
    """JointPd::startTrack's home move duration for one joint's distance
    [rad] (track_support.hpp's trackHomeDurationS), term by term in its
    order."""
    d = abs(distance)
    by_speed = (15.0 / 8.0) * d / TRACK_SETTINGS["home_peak_speed_rad_s"]
    by_accel = math.sqrt((10.0 / math.sqrt(3.0)) * d
                         / TRACK_SETTINGS["home_peak_accel_rad_s2"])
    return max(TRACK_HOME_MIN_S, max(by_speed, by_accel))


def track_needed_window(home_s, motion_s):
    """track_support.hpp's trackNeededWindowS, added in its order."""
    return (TRACK_SETTINGS["start_delay_s"] + home_s
            + TRACK_SETTINGS["home_rest_s"] + motion_s
            + TRACK_SETTINGS["tail_s"])


def track_clamp(x, bound):
    return min(bound, max(-bound, x))


class TrackHome:
    """JointPd's home move (minimum jerk from the anchor to the first frame
    over home_T, from t_start) and its tolerances against a row: the run
    time since t_start from two stamps (1 us), home_T and the anchor (the
    engaging row's q3) printed with %.6f, first_rad with %.9g, and the
    row's own print (%.6f; the acceleration %.9f). The profile's rate and
    acceleration never exceed the home move's peaks (home_T is at least
    the duration that keeps them within), nor its jerk 60 d / T^3."""

    def __init__(self, anchor, first, T):
        self.anchor, self.d, self.T = anchor, first - anchor, T
        v_h = TRACK_SETTINGS["home_peak_speed_rad_s"]
        a_h = TRACK_SETTINGS["home_peak_accel_rad_s2"]
        dt = TRACK_RUN_T_TOL + TRACK_EPS
        dT = TRACK_F6_TOL
        dd = TRACK_F6_TOL + TRACK_G9_REL * abs(first)
        jerk = 60.0 * abs(self.d) / T ** 3
        self.tol_q = (v_h * (dt + dT) + dd + TRACK_F6_TOL + TRACK_EPS)
        self.tol_dq = (a_h * dt + (v_h / T + a_h) * dT + 1.875 / T * dd
                       + TRACK_F6_TOL + TRACK_EPS)
        self.tol_ddq = (jerk * dt + (2.0 * a_h / T + jerk) * dT
                        + (10.0 / math.sqrt(3.0)) / T ** 2 * dd
                        + TRACK_F9_TOL + TRACK_EPS)

    def at(self, since_start):
        """The reference, its rate and acceleration since_start [s] after
        t_start (JointPd's blend, blendRate and blendAcc)."""
        u = since_start / self.T
        blend = u * u * u * (10.0 + u * (-15.0 + 6.0 * u))
        rate = 30.0 * u * u * (1.0 - u) * (1.0 - u)
        acc = 60.0 * u * (1.0 - u) * (1.0 - 2.0 * u)
        return (self.anchor + self.d * blend, self.d * rate / self.T,
                self.d * acc / (self.T * self.T))


def track_load_friction(friction, load_lift, load_lower, blend, dq_ref,
                        gravity):
    """The friction term JointPd's track feedforward gives a row whose
    printed reference rate is dq_ref (%.6f) and whose gravity term,
    tau_request<j> - pd_tau_applied, is gravity (TRACK_GRAVITY_TOL): the
    level friction + share x |g| (share load_lift when dq_ref x g > 0, the
    reference lifting, else load_lower) times tanh(dq_ref / blend), as the
    range (lowest, highest) those prints allow, with words naming the
    share(s) taken. Where the prints cannot decide the sign of dq_ref x g
    (dq_ref printed 0, or g within its rounding of 0) both shares are
    taken."""
    g_lo = max(0.0, abs(gravity) - TRACK_GRAVITY_TOL)
    g_hi = abs(gravity) + TRACK_GRAVITY_TOL
    dq_sign = (0 if abs(dq_ref) <= TRACK_F6_TOL
               else 1 if dq_ref > 0.0 else -1)
    g_sign = (0 if abs(gravity) <= TRACK_GRAVITY_TOL
              else 1 if gravity > 0.0 else -1)
    if dq_sign == 0 or g_sign == 0:
        shares = {"ff_load_lift": load_lift, "ff_load_lower": load_lower}
    elif dq_sign * g_sign > 0:
        shares = {"ff_load_lift": load_lift}
    else:
        shares = {"ff_load_lower": load_lower}
    level_lo = friction + min(shares.values()) * g_lo
    level_hi = friction + max(shares.values()) * g_hi
    # level x tanh(rate / blend) is bilinear in the level and the tanh, so
    # its range over the two intervals lies at their corners
    corners = [level * math.tanh(rate / blend)
               for level in (level_lo, level_hi)
               for rate in (dq_ref - TRACK_F6_TOL, dq_ref + TRACK_F6_TOL)]
    words = (f"{friction:g} + " + " or ".join(
        f"{key} {value:g}" for key, value in shares.items())
        + f" x |gravity {gravity:.9f}|")
    return min(corners), max(corners), words


def posture_keys(rows):
    """Each row's posture as printed (q0..q7: whole encoder counts, so
    equal text is the same reading and the same gravity term)."""
    return [tuple(r[f"q{i}"] for i in range(DOF)) for r in rows]


def gravity_per_posture(rows, keys, gravity, tol, where, what, why):
    """The gravity term (not logged) recovered as gravity[k] on every row,
    one value per posture (keys[k], posture_keys) within tol; what names
    the expression, why the failure. The repeated initial row (row 1,
    held: it repeats row 0's request) is left out. Returns the number of
    postures."""
    held_row = len(rows) > 1 and float(rows[0]["t"]) == 0.0 \
        and float(rows[1]["t"]) == 0.0
    postures = {}
    for k in range(len(rows)):
        if k == 1 and held_row:
            continue
        key = keys[k]
        g = gravity[k]
        if key not in postures:
            postures[key] = [g, k, g, k]
        else:
            seen = postures[key]
            if g < seen[0]:
                seen[0:2] = [g, k]
            if g > seen[2]:
                seen[2:4] = [g, k]
    for key, (g_lo, k_lo, g_hi, k_hi) in postures.items():
        assert g_hi - g_lo <= tol, (
            f"{what} (the gravity term) is "
            f"{g_lo:.6f} on {where(k_lo)} and {g_hi:.6f} on {where(k_hi)}, "
            f"at the same posture q0..q7 = {','.join(key)}: {why}")
    return len(postures)


def check_track(rows, j, k_marker, k_engage, engage_t, gains, rowless,
                window):
    """x7_pd --track: the rows' track columns and the "# track_summary:"
    line recomputed as JointPd and the app make them (module docstring);
    a phrase for the summary line. j is the PD joint's index (its figures
    are pd_track_settings, its name pd_table's), gains (kp, kd, cap, ramp_s)
    candidate A's, rowless whether the run's last update has no row (a
    refused command), window the evaluation window."""
    n = len(rows)
    name = pd_table["name"]  # "the elbow" in the texts, as the app says
    ff_limit = pd_track_settings["ff_limit_nm"]
    effort = pd_track_settings["effort_limit_nm"]
    f = track_fields
    kp, kd, cap, ramp_s = gains
    q_col = f"q{j}"
    fb = [float(r["feedback_time"]) for r in rows]
    st = [int(r["pd_track_state"]) for r in rows]
    q = [float(r[q_col]) for r in rows]
    qref = [float(r["pd_q_ref"]) for r in rows]
    dqref = [float(r["pd_dq_ref"]) for r in rows]
    ddqref = [float(r["pd_ddq_ref"]) for r in rows]
    vel = [float(r["pd_v"]) for r in rows]
    tau = [float(r["pd_tau"]) for r in rows]
    tau_ff = [float(r["pd_tau_ff"]) for r in rows]
    applied = [float(r["pd_tau_applied"]) for r in rows]
    for k in range(n):
        assert 0 <= st[k] < len(TRACK_STATES), (
            f"row {k}: pd_track_state {st[k]}, not 0..{len(TRACK_STATES) - 1}")

    def where(k):
        return f"row {k} (t={rows[k]['t']}, pd_track_state {st[k]})"

    # Every row's own bounds.
    for k in range(n):
        assert abs(tau_ff[k]) <= ff_limit + TRACK_F9_TOL, (
            f"{where(k)}: pd_tau_ff {rows[k]['pd_tau_ff']} above the "
            f"feedforward's {ff_limit:g} Nm bound")
        assert abs(applied[k]) <= effort + TRACK_F9_TOL, (
            f"{where(k)}: pd_tau_applied {rows[k]['pd_tau_applied']} above "
            f"the {effort:g} Nm effort limit")
    # The joint's request is the gravity term at the row's posture plus
    # pd_tau_applied (JointPd adds it to chain_.gravityTorque of the
    # readings). The gravity term is not logged: on rows with the same
    # posture it must be one value (gravity_per_posture).
    postures = gravity_per_posture(
        rows, posture_keys(rows),
        [float(rows[k][f"tau_request{j}"]) - applied[k] for k in range(n)],
        TRACK_GRAVITY_SPREAD_TOL, where, f"tau_request{j} - pd_tau_applied",
        f"the {name}'s request is not the gravity term + pd_tau_applied")
    # Through the engaging row (every row without one): no track, and every
    # column of the track's 0 (startTrack runs after the engaging update).
    quiet_to = n - 1 if k_engage is None else k_engage
    for k in range(quiet_to + 1):
        r = rows[k]
        assert st[k] == T_NONE and all(
            float(r[c]) == 0.0 for c in TRACK_VALUE_COLUMNS) \
            and r["pd_ff_clamped"] == "0" \
            and r["pd_effort_clamped"] == "0", (
            f"{where(k)}: a track column is not 0 "
            + ("up to and including the engaging row" if k_engage is not None
               else "(the PD never engaged on a logged row)"))

    set_, refused = f["set"], f["refused"]
    first, last = track["first_rad"], track["last_rad"]
    dur = track["duration_s"]
    dur_tol = TRACK_G9_REL * dur
    if k_engage is None:
        assert not set_ and not refused, (
            f"track_summary set={set_} refused={refused}, but the PD never "
            "engaged on a logged row (the track is decided in the engaging "
            "cycle)")
        anchor = None
    else:
        # The decision in the engaging cycle (decideTrackStart): refused 2
        # when the track does not fit in the window from this anchor.
        # Refused 1 (the anchor outside the soft limits) cannot be
        # recomputed: the limits are not logged.
        anchor = q[k_engage]
        d_rad = first - anchor
        dd = TRACK_F6_TOL + TRACK_G9_REL * abs(first)
        home_lo = track_home_duration(max(0.0, abs(d_rad) - dd))
        home_hi = track_home_duration(abs(d_rad) + dd)
        need_lo = track_needed_window(home_lo, dur - dur_tol) - TRACK_EPS
        need_hi = track_needed_window(home_hi, dur + dur_tol) + TRACK_EPS
        if refused == 2:
            assert need_hi > window, (
                "track_summary refused=2 (the track does not fit in the "
                f"window), but from the anchor {rows[k_engage][q_col]} (the "
                f"engaging row's) the home move takes at most {home_hi:.6f} "
                f"s and the track needs at most {need_hi:.6f} s, within the "
                f"{window:g} s window")
        elif refused == 0:
            assert need_lo <= window, (
                f"track_summary refused=0, but from the anchor "
                f"{rows[k_engage][q_col]} (the engaging row's) the home move "
                f"takes at least {home_lo:.6f} s and the track needs at "
                f"least {need_lo:.6f} s, more than the {window:g} s window "
                "(the app refuses it there: refused=2)")
    # Ramps and run times by the feedback stamps (1 us; the t column has
    # 0.1 ms): a row's run time is engage_t plus its stamp less the engaging
    # row's, its time after the marker its stamp less the marker row's.

    def rt(k):
        return engage_t + fb[k] - fb[k_engage]

    def since_marker(k):
        return fb[k] - fb[k_marker]

    def ramp_range(k):
        since = fb[k] - fb[k_engage]
        return (min(1.0, max(0.0, (since - TRACK_RUN_T_TOL) / ramp_s)),
                min(1.0, max(0.0, (since + TRACK_RUN_T_TOL) / ramp_s)))

    def near(value, k):
        return abs(value - rt(k)) <= TRACK_SUMMARY_T_TOL

    # The feedforward, the effort limit and the law on every row after the
    # engaging one (nine decimals: the law within the positions' and the
    # speeds' %.6f times the gains).
    rotor = pd_track_settings["ff_rotor_kgm2"]
    friction = track["ff_friction_nm"]  # as declared (TRACK_EARLIER_SETTINGS)
    blend = TRACK_SETTINGS["ff_blend_rad_s"]
    # The level's load shares (0 in a log without them: the level is then
    # friction on every row, checked as before them).
    load_lift = track["ff_load_lift"]
    load_lower = track["ff_load_lower"]
    load_following = load_lift > 0.0 or load_lower > 0.0
    law_tol = 2 * TRACK_F6_TOL * (kp + kd)
    ff_rows = effort_rows = 0
    for k in range(quiet_to + 1, n):
        r = rows[k]
        c = st[k]
        r_lo, r_hi = ramp_range(k)
        unramped = kp * (qref[k] - q[k]) + kd * (dqref[k] - vel[k])
        raw_lo = min(r_lo * unramped, r_hi * unramped) - r_hi * law_tol
        raw_hi = max(r_lo * unramped, r_hi * unramped) + r_hi * law_tol
        assert track_clamp(raw_lo, cap) - TRACK_F9_TOL - TRACK_EPS <= tau[k] \
            <= track_clamp(raw_hi, cap) + TRACK_F9_TOL + TRACK_EPS, (
            f"{where(k)}: pd_tau {r['pd_tau']} is not the law's "
            f"{track_clamp(raw_lo, cap):.9f}..{track_clamp(raw_hi, cap):.9f}")
        if raw_lo > cap or raw_hi < -cap:
            assert r["pd_clamped"] == "1", (
                f"{where(k)}: the cap acted, pd_clamped says not")
        elif -cap < raw_lo and raw_hi < cap:
            assert r["pd_clamped"] == "0", (
                f"{where(k)}: pd_clamped, but the law is within the cap")
        ff_rows += r["pd_ff_clamped"] == "1"
        effort_rows += r["pd_effort_clamped"] == "1"
        terms = [float(r[c_]) for c_ in ("pd_ff_model", "pd_ff_rotor",
                                         "pd_ff_friction")]
        if c in (T_NONE, T_PENDING):
            # no feedforward before the home move (JointPd: from the first
            # update after t_start), and no reference acceleration
            assert ddqref[k] == 0.0 and not any(terms) \
                and tau_ff[k] == 0.0 and r["pd_ff_clamped"] == "0", (
                f"{where(k)}: a feedforward or a reference acceleration "
                "before the home move")
        else:
            assert abs(terms[1] - rotor * ddqref[k]) \
                    <= TRACK_F9_TOL * (1.0 + rotor) + TRACK_EPS, (
                f"{where(k)}: pd_ff_rotor {r['pd_ff_rotor']} is not "
                f"{rotor:g} x pd_ddq_ref {r['pd_ddq_ref']}")
            if not load_following:
                lo = friction * math.tanh((dqref[k] - TRACK_F6_TOL) / blend)
                hi = friction * math.tanh((dqref[k] + TRACK_F6_TOL) / blend)
                assert lo - TRACK_F9_TOL - TRACK_EPS <= terms[2] \
                        <= hi + TRACK_F9_TOL + TRACK_EPS, (
                    f"{where(k)}: pd_ff_friction {r['pd_ff_friction']} is "
                    f"not {friction:g} x tanh(pd_dq_ref {r['pd_dq_ref']} / "
                    f"{blend:g}) ({lo:.9f}..{hi:.9f})")
            else:
                lo, hi, words = track_load_friction(
                    friction, load_lift, load_lower, blend, dqref[k],
                    float(r[f"tau_request{j}"]) - applied[k])
                assert lo - TRACK_F9_TOL - TRACK_EPS <= terms[2] \
                        <= hi + TRACK_F9_TOL + TRACK_EPS, (
                    f"{where(k)}: pd_ff_friction {r['pd_ff_friction']} is "
                    f"not the level ({words}) x tanh(pd_dq_ref "
                    f"{r['pd_dq_ref']} / {blend:g}) ({lo:.9f}..{hi:.9f})")
            if c in (T_REST, T_DONE, T_NOT_ARRIVED, T_HELD):
                # at rest: the model's term too (its inverse dynamics less
                # gravity at zero rate and acceleration)
                assert all(abs(x) <= TRACK_F9_TOL for x in terms), (
                    f"{where(k)}: a feedforward term at rest (pd_ff_model "
                    f"{r['pd_ff_model']}, pd_ff_rotor {r['pd_ff_rotor']}, "
                    f"pd_ff_friction {r['pd_ff_friction']})")
            total = sum(terms)
            bounded = track_clamp(total, ff_limit)
            sum_tol = 3 * TRACK_F9_TOL + TRACK_EPS
            ff_lo = min(r_lo * bounded, r_hi * bounded) - r_hi * sum_tol
            ff_hi = max(r_lo * bounded, r_hi * bounded) + r_hi * sum_tol
            assert ff_lo - TRACK_F9_TOL <= tau_ff[k] <= ff_hi + TRACK_F9_TOL, (
                f"{where(k)}: pd_tau_ff {r['pd_tau_ff']} is not the terms' "
                f"sum {total:.9f} bounded at {ff_limit:g} Nm and ramped "
                f"({ff_lo:.9f}..{ff_hi:.9f})")
            if abs(total) > ff_limit + sum_tol:
                assert r["pd_ff_clamped"] == "1", (
                    f"{where(k)}: the feedforward's terms sum to {total:.9f}"
                    f", past its bound, and pd_ff_clamped says not")
            elif abs(total) < ff_limit - sum_tol:
                assert r["pd_ff_clamped"] == "0", (
                    f"{where(k)}: pd_ff_clamped, but the terms sum to "
                    f"{total:.9f}, within the bound")
        # The torque added to gravity: pd_tau + pd_tau_ff, bounded at the
        # effort limit while a track exists (never in state 0).
        total = tau[k] + tau_ff[k]
        sum_tol = 2 * TRACK_F9_TOL + TRACK_EPS
        if c == T_NONE:
            assert r["pd_effort_clamped"] == "0", (
                f"{where(k)}: pd_effort_clamped with no track")
            expected = total
        else:
            expected = track_clamp(total, effort)
            if abs(total) > effort + sum_tol:
                assert r["pd_effort_clamped"] == "1", (
                    f"{where(k)}: pd_tau + pd_tau_ff = {total:.9f}, past the "
                    "effort limit, and pd_effort_clamped says not")
            elif abs(total) < effort - sum_tol:
                assert r["pd_effort_clamped"] == "0", (
                    f"{where(k)}: pd_effort_clamped, but pd_tau + pd_tau_ff "
                    f"= {total:.9f} is within the effort limit")
        assert abs(applied[k] - expected) <= sum_tol + TRACK_F9_TOL, (
            f"{where(k)}: pd_tau_applied {r['pd_tau_applied']} is not "
            f"pd_tau + pd_tau_ff = {total:.9f} bounded at {effort:g} Nm "
            f"({expected:.9f})")
    # The summary's counts: every update has its row, but a last one whose
    # command the arm refused.
    for key, flagged in (("ff_clamped_updates", ff_rows),
                         ("effort_clamped_updates", effort_rows)):
        assert flagged <= f[key] <= flagged + (1 if rowless else 0), (
            f"track_summary {key}={f[key]}, {flagged} rows with its flag")

    if not set_:
        # No track: state 0 on every row, the reference the anchor at rest
        # (a hold), and every summary key at its default.
        moved = next((k for k in range(n) if st[k] != T_NONE), None)
        assert moved is None, (
            f"{where(moved)}: a track state, but track_summary says set=0")
        for k in range(quiet_to + 1, n):
            assert abs(qref[k] - anchor) <= 1e-9 and dqref[k] == 0.0, (
                f"{where(k)}: the reference {rows[k]['pd_q_ref']} (rate "
                f"{rows[k]['pd_dq_ref']}) is not the anchor "
                f"{rows[k_engage][q_col]} at rest (no track)")
        for key, value in (("state", T_NONE), ("t_start", -1.0),
                           ("home_T", -1.0), ("motion_t0", -1.0),
                           ("arrival_joint", -1), ("arrival_by_speed", 0),
                           ("arrival_value", 0.0), ("arrival_t", -1.0),
                           ("loss_joint", -1), ("loss_error", 0.0),
                           ("loss_since", -1.0), ("loss_t", -1.0),
                           ("bad_sample", 0)):
            assert f[key] == value, (
                f"track_summary {key}={f[key]}, but the track was never set "
                f"({value:g} expected)")
        if k_engage is None:
            return "track never set (no engaging row)"
        if refused == 1:
            return ("track refused at the engaging row (the anchor outside "
                    "the soft limits: not recomputed, the limits are not "
                    f"logged), the {name} held at the anchor")
        if refused == 2:
            return (f"track refused at the engaging row (from the anchor "
                    f"the track needs {need_lo:.3f}..{need_hi:.3f} s, more "
                    f"than the {window:g} s window), the {name} held at "
                    "the anchor")
        return (f"track NOT set (the controller refused it), the {name} "
                "held at the anchor")

    # The track is set: pending from the row after the engaging one.
    assert k_engage is not None
    if k_engage + 1 < n:
        assert st[k_engage + 1] == T_PENDING, (
            f"{where(k_engage + 1)}: the row after the engaging one, with "
            "the track set, is not pending (1)")
    T = f["home_T"]
    assert home_lo - TRACK_F6_TOL <= T <= home_hi + TRACK_F6_TOL, (
        f"track_summary home_T={T:.6f}, JointPd's formula gives "
        f"{home_lo:.6f}..{home_hi:.6f} s for the anchor "
        f"{rows[k_engage][q_col]}'s distance to first_rad {first:.9g}")
    marker_rt = engage_t - (fb[k_engage] - fb[k_marker])
    delay = TRACK_SETTINGS["start_delay_s"]
    assert abs(f["t_start"] - delay - marker_rt) <= TRACK_SUMMARY_T_TOL, (
        f"track_summary t_start={f['t_start']:.6f}, not the marker's run "
        f"time {marker_rt:.6f} + {delay:g} s")
    home = TrackHome(anchor, first, T)
    rest = TRACK_SETTINGS["home_rest_s"]
    home_end = delay + T  # after the marker
    decide = home_end + rest
    watch_from = decide - TRACK_SETTINGS["arrival_dwell_s"]
    tol_T = TRACK_RUN_T_TOL + TRACK_F6_TOL + TRACK_EPS  # home_T's %.6f
    tol_D = TRACK_RUN_T_TOL + TRACK_EPS
    tol_M = TRACK_RUN_T_TOL + dur_tol + TRACK_EPS  # the duration's %.9g
    # In state 4 the reference is the spline at the time since the motion's
    # start: within the column's range and peak speed, which the app took on
    # a 1 ms grid. The spline's acceleration is linear between its knots
    # (frame_dt_s / speed apart), so between two grid points its position
    # may pass the grid's range by a_max (0.5 ms)^2 / 2 and its rate the
    # grid's peak by jerk (0.5 ms)^2 / 2, with a_max at most the grid's
    # peak / (1 - grid / spacing) and the jerk at most 2 a_max / spacing.
    spacing = track["frame_dt_s"] / track["speed"]
    if spacing > 2.0 * TRACK_GRID_S:
        a_max = track["peak_accel_rad_s2"] / (1.0 - TRACK_GRID_S / spacing)
        half = 0.5 * TRACK_GRID_S
        over_q = a_max * half * half / 2.0
        over_v = 2.0 * a_max / spacing * half * half / 2.0
    else:
        over_q = over_v = math.inf  # (no bound from the grid)
    peak_v = track["peak_speed_rad_s"] * (1.0 + TRACK_G9_REL) + over_v
    lo_q = track["min_rad"] - TRACK_G9_REL * abs(track["min_rad"]) - over_q \
        - TRACK_F6_TOL - TRACK_EPS
    hi_q = track["max_rad"] + TRACK_G9_REL * abs(track["max_rad"]) + over_q \
        + TRACK_F6_TOL + TRACK_EPS
    tol_first = TRACK_F6_TOL + TRACK_G9_REL * abs(first) + TRACK_EPS
    tol_last = TRACK_F6_TOL + TRACK_G9_REL * abs(last) + TRACK_EPS

    def at_rest(k, value, tol, what):
        assert abs(qref[k] - value) <= tol and dqref[k] == 0.0 \
            and ddqref[k] == 0.0, (
            f"{where(k)}: the reference {rows[k]['pd_q_ref']} (rate "
            f"{rows[k]['pd_dq_ref']}, acceleration {rows[k]['pd_ddq_ref']}) "
            f"is not {what} {value:.9g} at rest")

    def in_motion_range(k, value, extra=0.0):
        assert lo_q - extra <= value <= hi_q + extra, (
            f"{where(k)}: the motion's reference {value:.6f} outside its "
            f"column's range [{track['min_rad']:.9g}, "
            f"{track['max_rad']:.9g}]")

    def motion_step_ok(k, k_prev, value, extra=0.0):
        step = abs(value - qref[k_prev])
        bound = peak_v * (fb[k] - fb[k_prev] + TRACK_RUN_T_TOL) \
            + 2 * TRACK_F6_TOL + TRACK_EPS + extra
        assert step <= bound, (
            f"{where(k)}: the motion's reference moved {step:.6f} rad since "
            f"{where(k_prev)}, more than its peak speed allows "
            f"({bound:.6f})")

    # The states row by row: only JointPd's changes, each at its time (a
    # boundary within the stamps' rounding may fall either way), and the
    # reference each state gives; the arrival and loss watches alongside.
    k_track = k_decide = k_done = k_hold = None
    watched = []  # (row, surely watched, position fails, speed fails)
    losses = {None}  # the loss watch's possible start rows (None: off)
    loss_rows = []  # the loss's possible start rows at its entry row
    for k in range(k_engage + 1, n):
        p, c = (st[k - 1] if k > k_engage + 1 else T_PENDING), st[k]
        s = since_marker(k)
        if c != p:
            assert c in TRACK_NEXT[p], (
                f"{where(k)}: pd_track_state {p} -> {c} "
                f"({TRACK_STATES[p]} -> {TRACK_STATES[c]}), not a change "
                "JointPd makes")
        if p == T_PENDING:
            if c == p:
                assert s - delay <= tol_D, (
                    f"{where(k)}: still pending {s - delay:.6f} s after "
                    "t_start")
            else:
                assert s - delay > -tol_D, (
                    f"{where(k)}: the home move started "
                    f"{delay - s:.6f} s before t_start")
        elif p == T_HOME:
            if c == T_REST:
                assert s - home_end > -tol_T, (
                    f"{where(k)}: at rest {home_end - s:.6f} s before the "
                    "home move's end")
            else:  # still in the home move (staying, or lost there)
                assert s - home_end < tol_T, (
                    f"{where(k)}: still in the home move "
                    f"{s - home_end:.6f} s after its end")
        elif p == T_REST:
            if c == p:
                assert s - decide < tol_T, (
                    f"{where(k)}: still at rest {s - decide:.6f} s after the "
                    "deciding time")
            else:
                assert s - decide > -tol_T, (
                    f"{where(k)}: decided {decide - s:.6f} s before the "
                    "deciding time")
        elif p == T_TRACKING:
            elapsed = fb[k] - fb[k_track]
            if c == T_DONE and not f["bad_sample"]:
                assert elapsed - dur > -tol_M, (
                    f"{where(k)}: the motion over {dur - elapsed:.6f} s "
                    "before its duration")
            elif c != T_DONE:
                assert elapsed - dur < tol_M, (
                    f"{where(k)}: still following the motion "
                    f"{elapsed - dur:.6f} s after its duration")
        if c != p:
            if c in (T_TRACKING, T_NOT_ARRIVED):
                k_decide = k
            if c == T_TRACKING:
                k_track = k
            elif c == T_DONE:
                k_done = k
            elif c in (T_NOT_ARRIVED, T_HELD):
                k_hold = k
        # The arrival watch: the rest's rows from its start (dwell before the
        # deciding time) and the deciding row.
        if c == T_REST or k == k_decide:
            sure = k == k_decide or s - watch_from >= tol_T
            if sure or s - watch_from > -tol_T:
                off = q[k] - first
                tol_a = TRACK_SETTINGS["arrival_tol_rad"]
                spd = TRACK_SETTINGS["arrival_speed_rad_s"]
                watched.append((
                    k, sure,
                    (abs(off) > tol_a + tol_first,
                     abs(off) > tol_a - tol_first),
                    (abs(vel[k]) > spd + TRACK_F6_TOL + TRACK_EPS,
                     abs(vel[k]) > spd - TRACK_F6_TOL - TRACK_EPS)))
        # The loss watch: every update in the home move or the motion (the
        # state after this update's changes, before its own loss); its run
        # of errors over the limit survives the rest between them.
        loss_limit = TRACK_SETTINGS["loss_error_rad"]
        loss_time = TRACK_SETTINGS["loss_time_s"]
        err_tol = 2 * TRACK_F6_TOL + TRACK_EPS
        if c in (T_HOME, T_TRACKING):
            err = q[k] - qref[k]
            within = abs(err) <= loss_limit - err_tol
            over = abs(err) > loss_limit + err_tol
            after = set()
            for h in losses:
                if not over:
                    after.add(None)
                if not within:
                    after.add(k if h is None else h)
            # the row stayed in its state: no loss on it
            losses = {h for h in after if h is None
                      or fb[k] - fb[h] - loss_time < TRACK_RUN_T_TOL}
            assert losses, (
                f"{where(k)}: the {name} has been more than "
                f"{loss_limit:.6f} rad off its reference since "
                f"{where(min(h for h in after if h is not None))}, for "
                f"{loss_time:g} s: JointPd's loss watch holds it here (7)")
        elif c == T_HELD and k == k_hold:
            loss_rows = [h for h in losses if h is not None
                         and fb[k] - fb[h] - loss_time > -TRACK_RUN_T_TOL]
            assert loss_rows, (
                f"{where(k)}: the track lost, but the {name} had not been "
                f"more than {loss_limit:.6f} rad off its reference for "
                f"{loss_time:g} s")
        # The reference each state gives.
        if c in (T_NONE, T_PENDING):
            at_rest(k, anchor, 1e-9, "the anchor")
        elif c == T_HOME:
            ref, dref, ddref = home.at(s - delay)
            assert abs(qref[k] - ref) <= home.tol_q \
                and abs(dqref[k] - dref) <= home.tol_dq \
                and abs(ddqref[k] - ddref) <= home.tol_ddq, (
                f"{where(k)}: the reference {rows[k]['pd_q_ref']} (rate "
                f"{rows[k]['pd_dq_ref']}, acceleration "
                f"{rows[k]['pd_ddq_ref']}) is not the home move's "
                f"{ref:.6f} ({dref:.6f}, {ddref:.9f}) "
                f"{s - delay:.6f} s after t_start")
            assert abs(dqref[k]) <= TRACK_SETTINGS["home_peak_speed_rad_s"] \
                + TRACK_F6_TOL + TRACK_EPS \
                and abs(ddqref[k]) \
                <= TRACK_SETTINGS["home_peak_accel_rad_s2"] \
                + TRACK_F9_TOL + TRACK_EPS, (
                f"{where(k)}: the home move's rate {rows[k]['pd_dq_ref']} or "
                f"acceleration {rows[k]['pd_ddq_ref']} past its peaks")
        elif c == T_REST:
            at_rest(k, first, tol_first, "first_rad")
        elif c == T_TRACKING:
            if k == k_track:
                # the motion's time 0: its first frame, at rest
                assert abs(qref[k] - first) <= tol_first \
                    and abs(dqref[k]) <= TRACK_F6_TOL + TRACK_EPS, (
                    f"{where(k)}: the motion's first reference "
                    f"{rows[k]['pd_q_ref']} (rate {rows[k]['pd_dq_ref']}) is "
                    f"not first_rad {first:.9g} at rest")
            else:
                motion_step_ok(k, k - 1, qref[k])
            in_motion_range(k, qref[k])
            assert abs(dqref[k]) <= peak_v + TRACK_F6_TOL + TRACK_EPS, (
                f"{where(k)}: the motion's rate {rows[k]['pd_dq_ref']} above "
                f"its peak {track['peak_speed_rad_s']:.9g}")
        elif c == T_DONE:
            if f["bad_sample"]:
                # the reference of the update before, at rest
                at_rest(k, qref[k_done - 1] if k == k_done else qref[k_done],
                        1e-9, "the last tracking row's reference")
            else:
                at_rest(k, last, tol_last, "last_rad")
        else:  # not arrived, or lost: the entry row's reading, at rest
            at_rest(k, q[k_hold], 1e-9, "the reading of the row that held it")

    # The arrival watch's outcome: the motion started (4) when no watched
    # reading left the first frame's band or read a velocity estimate past
    # the arrival speed, not arrived (6) otherwise, with the first such
    # reading recorded (its position before its speed).
    def clean(entry):
        _, sure, pos, spd = entry
        return not sure or not (pos[0] or spd[0])

    # The state the run ended in: the last row's (pending when that row is
    # the engaging one: the track is set after its update).
    last_state = T_PENDING if k_engage == n - 1 else st[-1]
    last_rowless = rowless and f["state"] != last_state
    if f["arrival_joint"] < 0:
        assert f["arrival_by_speed"] == 0 and f["arrival_value"] == 0.0 \
            and f["arrival_t"] == -1.0, (
            "track_summary: no arrival joint, but an arrival kind, value or "
            "time")
        bad = next((e for e in watched if not clean(e)), None)
        assert bad is None, (
            f"{where(bad[0])}: the {name} read {rows[bad[0]][q_col]} "
            f"({q[bad[0]] - first:+.6f} rad off the first frame), velocity "
            f"estimate {rows[bad[0]]['pd_v']}, in the arrival watch, but "
            "track_summary records no arrival reading")
        assert k_decide is None or st[k_decide] == T_TRACKING, (
            f"{where(k_decide)}: not arrived, but track_summary records no "
            "arrival reading")
        arrival = ""
    else:
        k_a = next((e[0] for e in watched if near(f["arrival_t"], e[0])),
                   None)
        if k_a is None:
            assert last_rowless and f["arrival_t"] > rt(n - 1) \
                - TRACK_SUMMARY_T_TOL, (
                f"track_summary arrival_t={f['arrival_t']:.6f}, no row of "
                "the arrival watch has that run time")
        else:
            entries = {e[0]: e for e in watched}
            bad = next((e for e in watched
                        if e[0] < k_a and not clean(e)), None)
            assert bad is None, (
                f"{where(bad[0])}: a reading that broke the arrival watch "
                f"before the one track_summary records ({where(k_a)})")
            _, _, pos, spd = entries[k_a]
            if f["arrival_by_speed"]:
                ok = not pos[0] and spd[1] and abs(
                    f["arrival_value"] - vel[k_a]) \
                    <= 2 * TRACK_F6_TOL + TRACK_EPS
            else:
                ok = pos[1] and abs(f["arrival_value"] - (q[k_a] - first)) \
                    <= tol_first + TRACK_F6_TOL
            assert ok, (
                f"track_summary arrival_by_speed={f['arrival_by_speed']} "
                f"arrival_value={f['arrival_value']:.6f}: {where(k_a)} reads "
                f"{rows[k_a][q_col]} ({q[k_a] - first:+.6f} rad off the "
                f"first frame), velocity estimate {rows[k_a]['pd_v']}")
            assert k_decide is None or st[k_decide] == T_NOT_ARRIVED, (
                f"{where(k_decide)}: the motion started although "
                f"track_summary records an arrival reading ({where(k_a)})")
        arrival = (("velocity estimate" if f["arrival_by_speed"]
                    else "position") + f" {f['arrival_value']:+.6f} at "
                   f"t={f['arrival_t']:.3f} s")
    # The loss: its entry row, its start, its error.
    if f["loss_joint"] < 0:
        assert f["loss_error"] == 0.0 and f["loss_since"] == -1.0 \
            and f["loss_t"] == -1.0, (
            "track_summary: no loss joint, but a loss error or time")
        assert k_hold is None or st[k_hold] != T_HELD, (
            f"{where(k_hold)}: the track lost, but track_summary records no "
            "loss")
        lost = ""
    elif k_hold is None or st[k_hold] != T_HELD:
        assert last_rowless and f["state"] == T_HELD \
            and f["loss_t"] > rt(n - 1) - TRACK_SUMMARY_T_TOL, (
            "track_summary records a loss, but no row is held by it (7)")
        lost = f"; TRACK LOST at t={f['loss_t']:.3f} s (no row)"
    else:
        k = k_hold
        loss_limit = TRACK_SETTINGS["loss_error_rad"]
        assert near(f["loss_t"], k), (
            f"track_summary loss_t={f['loss_t']:.6f}, the held row's run "
            f"time is {rt(k):.6f}")
        assert any(near(f["loss_since"], h) for h in loss_rows), (
            f"track_summary loss_since={f['loss_since']:.6f}, the run of "
            "errors over the limit may have started at "
            + ", ".join(f"{rt(h):.6f}" for h in sorted(loss_rows)))
        assert abs(f["loss_error"]) > loss_limit - TRACK_F6_TOL - TRACK_EPS, (
            f"track_summary loss_error={f['loss_error']:.6f}, within the "
            f"{loss_limit:.6f} rad limit")
        # The reference the error was taken against (the row shows the
        # hold): the home move's, or the motion's next to the row before.
        ref = q[k] - f["loss_error"]
        ref_tol = 2 * TRACK_F6_TOL + TRACK_EPS
        if st[k - 1] == T_HOME:
            expected = home.at(since_marker(k) - delay)[0]
            assert abs(ref - expected) <= home.tol_q + ref_tol, (
                f"track_summary loss_error={f['loss_error']:.6f}: the "
                f"reference it implies ({ref:.6f}) is not the home move's "
                f"{expected:.6f} at {where(k)}")
        else:
            in_motion_range(k, ref, ref_tol)
            motion_step_ok(k, k - 1, ref, ref_tol)
        lost = (f"; TRACK LOST at t={f['loss_t']:.3f} s during the "
                + ("home move" if st[k - 1] == T_HOME else "motion")
                + f" ({f['loss_error']:+.4f} rad off since "
                f"t={f['loss_since']:.3f} s)")
    # The summary's state and times.
    assert f["state"] == last_state or (
        rowless and f["state"] in TRACK_NEXT[last_state]), (
        f"track_summary state={f['state']}, the last row's is {last_state}")
    if k_track is not None:
        assert near(f["motion_t0"], k_track), (
            f"track_summary motion_t0={f['motion_t0']:.6f}, the motion's "
            f"first row's run time is {rt(k_track):.6f}")
    else:
        assert f["motion_t0"] == -1.0 or (
            last_rowless and f["motion_t0"] > rt(n - 1)
            - TRACK_SUMMARY_T_TOL), (
            f"track_summary motion_t0={f['motion_t0']:.6f}, but no row "
            "follows the motion (4)")
    if f["bad_sample"]:
        assert f["state"] == T_DONE, (
            f"track_summary bad_sample=1 with state={f['state']} (a bad "
            "sample ends the track as done, 5)")
    track_phrase = (f"track set (t_start={f['t_start']:.3f} s, home move of "
                    f"{math.degrees(abs(first - anchor)):.1f} degrees over "
                    f"{T:.3f} s)")
    final = f["state"]
    if final == T_PENDING:
        outcome = "; the run ended before its home move"
    elif final in (T_HOME, T_REST):
        outcome = "; the run ended before the motion" + (
            f" (an arrival reading recorded: {arrival})" if arrival else "")
    elif final == T_TRACKING:
        outcome = (f"; motion from t={f['motion_t0']:.3f} s, the run ended "
                   "during it")
    elif final == T_DONE:
        outcome = (f"; motion followed from t={f['motion_t0']:.3f} s to its "
                   + ("end on a bad sample (held there)" if f["bad_sample"]
                      else "end, its last posture held"))
    elif final == T_NOT_ARRIVED:
        outcome = f"; NOT ARRIVED ({arrival}), held at the deciding reading"
    else:
        outcome = lost + ", held there"
    return (f"{track_phrase}{outcome}; feedforward bound on {ff_rows} rows, "
            f"effort limit on {effort_rows} rows, {len(watched)} arrival-"
            f"watch rows, gravity term one value per posture over "
            f"{postures} postures")


reply_summary = ""
if reply:
    for i, s in enumerate(scales):
        assert abs(s - VENDOR_SCALES[i]) < 1e-9, (
            f"reply-paced run without vendor scales (j{i} = {s})")
    loop_lines = [c for c in comments if c.startswith("# reply_loop:")]
    assert len(loop_lines) == 1, "one '# reply_loop:' parameter line expected"
    params = key_values(loop_lines[0])
    for key in REPLY_LOOP_KEYS:
        assert key in params, f"reply_loop parameter {key} missing"
    fields = {}
    for line in footer:
        assert line.startswith("# reply_paced:"), (
            f"unexpected footer line: {line[:60]}")
        for key, value in key_values(line).items():
            assert key not in fields, f"footer key {key} repeated"
            fields[key] = value
    assert footer, "the '# reply_paced:' footer is missing"
    for key in REPLY_FOOTER_KEYS:
        assert key in fields, f"footer key {key} missing"
    # Every footer value but the end, the stop and the times (_s) is an
    # integer.
    count = {k: int(v) for k, v in fields.items()
             if k not in ("end", "stop") and not k.endswith("_s")}
    n = len(rows)
    end = fields["end"]
    assert end in NO_ROW_ENDS | ROW_ENDS, f"unknown run end {end}"
    # Why the arm stopped: only a false arm call ends the run on a read,
    # a write or a step, and each names its own kind of stop.
    stop = fields["stop"]
    assert stop in READ_STOPS | WRITE_STOPS | STEP_STOPS | {"none"}, (
        f"unknown arm stop {stop}")
    if end in ARM_ENDS:
        assert stop in ARM_ENDS[end], f"end {end} with arm stop {stop}"
    else:
        assert stop == "none", f"end {end} with arm stop {stop}"
    late = count["late_feedback_refusals"]
    assert late == (1 if stop == "late_feedback" else 0), (
        f"{late} late-feedback refusals with arm stop {stop}")
    assert (count["stale_feedback_refusals"] == 1) == (
        stop == "stale_command"), "stale-command refusal and stop disagree"
    if stop == "write_failed":
        assert count["write_failures"] == 1, "write_failed without a failure"
    if stop == "consecutive_read_failures":
        assert count["max_consecutive_read_failures"] == int(
            params["max_read_failures"]), "read-failure stop below the limit"
    # The first sample came within the freshness deadline of activation
    # (it has a row, so the arm accepted it).
    delay = float(fields["first_feedback_delay_s"])
    assert 0.0 <= delay <= float(params["max_feedback_gap_s"]) + 1e-9, (
        f"first feedback {delay} s after activation")
    # Every row the observer logged reached the file; each successful
    # read has its row, except a final one that ended the run first or
    # came past the freshness deadline.
    rowless = end in NO_ROW_ENDS or late == 1
    assert count["rows"] == n, f"footer rows {count['rows']}, file {n}"
    assert count["cycles"] == n + (1 if rowless else 0), (
        f"{count['cycles']} cycles for {n} rows ending {end}")
    assert count["duplicates"] == 0, "duplicate samples in a reply loop"
    # Failures by end reason: there is no write retry, so a failed or
    # refused write ends the run; a run that ended on a read had one.
    refused = count["write_failures"] + count["stale_feedback_refusals"]
    assert refused <= 1, "more than one failed or refused write"
    assert (refused == 1) == (end == "command_rejected"), (
        f"{refused} failed or refused writes, end {end}")
    if end == "read_failed" and count["read_failures"] == 0:
        # A run that ended on a read had a failed read, with one documented
        # exception: the arm refused to SEND a read that could no longer
        # leave within the freshness deadline (ReplyPacedArm's check before
        # every transmission, stop feedback_gap). After a delay on the host
        # between the last write and that read no transaction failed at
        # all (the sitting of 2026-12-01, b8-neg-08-2). Behind every other
        # stop this end still needs a counted failed read, as before.
        assert stop == "feedback_gap", (
            f"read_failed without a failed read, arm stop {stop}")
    assert count["max_consecutive_read_failures"] <= min(
        count["read_failures"], int(params["max_read_failures"])), (
        "longest failure run inconsistent")
    # Sequences and stamps: one fresh sample and one submission per row.
    times = [float(r["feedback_time"]) for r in rows]
    for k in range(1, n):
        assert int(rows[k]["feedback_seq"]) == int(
            rows[k - 1]["feedback_seq"]) + 1, f"row {k}: feedback_seq gap"
        assert times[k] > times[k - 1], f"row {k}: feedback_time not after"
        assert int(rows[k]["submitted_seq"]) == int(
            rows[k - 1]["submitted_seq"]) + 1, f"row {k}: submitted_seq gap"
    assert rows[0]["applied_valid"] == "0", (
        "row 0: an applied record before the loop's first write")
    assert fields["first_feedback_time_s"] == rows[0]["feedback_time"], (
        "footer first_feedback_time_s is not row 0's feedback_time")
    last = float(fields["last_feedback_time_s"])
    if rowless:
        assert last > times[-1], "the row-less final read is not the latest"
    else:
        assert fields["last_feedback_time_s"] == rows[-1]["feedback_time"], (
            "footer last_feedback_time_s is not the last row's")
    intervals = [times[k] - times[k - 1] for k in range(1, n)]
    largest = max(intervals) if intervals else 0.0
    assert largest <= float(fields["max_feedback_interval_s"]) + STAMP_TOL, (
        f"a row interval {largest} exceeds the footer's largest")
    assert largest <= float(params["max_sample_interval_s"]) + STAMP_TOL, (
        f"a row interval {largest} exceeds the stop limit")
    # The applied record on row k is row k - 1's submission, and the
    # calibration applies exactly once: tau_applied = scale * the request,
    # on every joint the limiter did not clamp or gate (its flags say so).
    checked = limited = 0
    for k in range(1, n):
        r, p = rows[k], rows[k - 1]
        assert r["applied_valid"] == "1", f"row {k}: applied record invalid"
        assert r["applied_seq"] == p["submitted_seq"], (
            f"row {k}: applied_seq {r['applied_seq']} is not the previous "
            f"row's submission {p['submitted_seq']}")
        assert r["latest_apply_time"] == p["submission_time"], (
            f"row {k}: latest_apply_time is not the previous submission's")
        for i in range(DOF):
            if r[f"clamped{i}"] == "1" or r[f"gated{i}"] == "1":
                limited += 1
                continue
            tau_req = float(p[f"tau_request{i}"])
            tau_app = float(r[f"tau_applied{i}"])
            assert abs(tau_app - scales[i] * tau_req) <= REPLY_TORQUE_TOL, (
                f"row {k} j{i}: tau_applied {tau_app} != {scales[i]} * "
                f"{tau_req} (previous row's request)")
            checked += 1
    assert checked > 100, "too few scaled-torque comparisons"
    # The marker outcome the footer reports, against the rows.
    t_end = float(rows[-1]["t"])
    assert count["released"] == (0 if t_marker is None else 1), (
        "footer released disagrees with the rows")
    if count["window_complete"]:
        assert not is_feel and t_marker is not None, (
            "window_complete without a marker, or in a feel-check")
        assert end == "observer_veto", f"window_complete, end {end}"
        assert evaluation_window_s - 0.2 <= t_end - t_marker \
            <= evaluation_window_s + 0.3, (
            f"run did not terminate ~{evaluation_window_s:g} s after the "
            f"marker (marker {t_marker}, end {t_end})")
    if count["marker_timeout"]:
        assert t_marker is None and end == "observer_veto", (
            "marker_timeout with a marker, or another end")
        # The app ends the run on the first sample with t > 8 s. The t
        # column prints 0.1 ms, which a 1 kHz row just past the deadline
        # rounds down to 8.0000, so the run time is taken from the
        # feedback stamps (1 us): t counts from the second row's sample,
        # the runner's origin.
        t_end_stamps = (float(rows[-1]["feedback_time"]) -
                        float(rows[1]["feedback_time"]))
        assert 8.0 < t_end_stamps <= 8.3, (
            f"marker timeout ended at {t_end_stamps:.6f} s")
    # The operator's end of the run: the second ENTER, outside feel-check.
    # Its row is the last one and carries the press as operator_event; in
    # any other non-feel run no row carries one (a post-marker press
    # either ends the run or is ignored).
    if count["operator_end"]:
        assert not is_feel and t_marker is not None, (
            "operator_end without a marker, or in a feel-check")
        assert end == "observer_veto", f"operator_end, end {end}"
        assert rows[-1]["operator_event"] == "1" and event_rows == 1, (
            "operator_end: the press is not the last row's only "
            "operator_event")
        assert END_GUARD_S - 1e-4 <= t_end - t_marker \
            <= evaluation_window_s + 0.3, (
            f"operator end {t_end - t_marker:.4f} s after the marker")
    elif not is_feel:
        assert event_rows == 0, (
            f"{event_rows} operator_event rows in a run that is neither a "
            "feel-check nor ended by the operator")
    assert count["window_complete"] + count["marker_timeout"] \
        + count["operator_end"] <= 1, "contradictory marker outcomes"
    if pd_stop is not None:
        # x7_pd's motion stop (the newest generation): it ends the run
        # through the observer, after its row, before the window and never
        # without a marker (the operator's end press may share its cycle);
        # every observer end has its reason.
        if pd_motion_stopped:
            assert end == "observer_veto" and t_marker is not None \
                and not count["window_complete"] \
                and not count["marker_timeout"], (
                f"motion_stop_summary stopped=1 with end {end}, "
                f"window_complete={count['window_complete']}, "
                f"marker_timeout={count['marker_timeout']}")
        elif end == "observer_veto":
            assert count["window_complete"] + count["marker_timeout"] \
                + count["operator_end"] == 1, (
                "the observer ended the run without a reason (no window, "
                "marker timeout, operator end or motion stop)")
    assert count["ignored_presses"] == 0 or t_marker is not None, (
        "ignored presses without a marker")
    # The operator's release protocol (x7_float --loop reply): whatever was
    # waiting on standard input in the first cycle was typed before the run
    # was live and is discarded, so released is never set on row 0; the
    # marker sets released in the cycle of the ENTER press.
    assert rows[0]["released"] == "0", (
        "row 0: released set in the first cycle (keys typed before the run "
        "never count)")
    # The console lines the run writes, each droppable once: READY in the
    # first cycle, the marker's acknowledgement, one per ignored press, and
    # in a feel-check one per event mark (the operator's end of a run
    # writes none).
    dropped = count["console_lines_dropped"]
    # x7_pd --move adds one: the PD motion's start (at the marker, or with
    # anchor=release at the engaging row), or its refusal; the motion stop
    # adds its line.
    # x7_pd --breakaway adds one line when the staircase began and one when
    # the probe ended by its own rules (the motion stop's end has none); a
    # two-direction run (legs=2) as many for each leg, by the rows that
    # report it (probe_leg; checked against the rules below).
    probe_written = 0
    if pd_probe:
        logged = [int(r["probe_state"]) for r in rows]
        for leg_rows in ([[k for k in range(n) if rows[k]["probe_leg"] == L]
                          for L in ("1", "2")] if probe_legs == 2
                         else [range(n)]):
            probe_written += any(logged[k] == P_RAMPING for k in leg_rows)
            k_end = next((k for k in leg_rows if logged[k] > P_RAMPING),
                         None)
            if k_end is not None and not (
                    pd_motion_stopped and k_end == n - 1
                    and logged[k_end] == P_ABORTED):
                probe_written += 1
    # x7_pd --step writes no line when it is set, but one in the cycle that
    # decided it, taken or dropped as not at rest or (--lift-only) as not a
    # lift (the first row after the
    # marker + the step's delay, by the feedback stamps; none when the run
    # ended before it or the motion stop tripped on that row), or its
    # refusal at the engaging row (move_refused=1; a move's refusal too).
    # (x7_pd --joint all has neither: no move, no step)
    started_written = pd_fields["move_started"] if pd and not pd_arm else 0
    refused_written = (1 if pd and not pd_arm and pd_anchor_release
                       and pd_fields["move_refused"] == 1 else 0)
    if pd and pd_motion == "step" and (
            started_written
            or pd_fields.get("move_refused") in (PD_STEP_NOT_AT_REST,
                                                 PD_STEP_NOT_A_LIFT)):
        started_written = 0
        k_m = next((k for k, r in enumerate(rows) if r["released"] == "1"),
                   None)
        if k_m is not None:
            ft_m = float(rows[k_m]["feedback_time"])
            k_s = next((k for k in range(k_m, n)
                        if float(rows[k]["feedback_time"]) - ft_m
                        > pd_move_delay - STAMP_TOL), None)
            if k_s is not None and not (pd_motion_stopped and k_s == n - 1):
                started_written = 1
    # x7_pd --track writes one line in the engaging cycle (set, refused or
    # not set), then one in each cycle whose update changed the track's
    # state to 2..7, unless the motion stop tripped on that row.
    track_written = 0
    if pd_track:
        k_m = next((k for k, r in enumerate(rows) if r["released"] == "1"),
                   None)
        if k_m is not None and k_m + 1 < n:
            track_written = 1
            for k in range(k_m + 2, n):
                s_k = int(rows[k]["pd_track_state"])
                if s_k != int(rows[k - 1]["pd_track_state"]) \
                        and s_k >= T_HOME \
                        and not (pd_motion_stopped and k == n - 1):
                    track_written += 1
    written = (1 + (0 if t_marker is None else 1) + count["ignored_presses"]
               + (event_rows if is_feel else 0)
               + started_written + refused_written
               + (1 if pd_motion_stopped else 0) + probe_written
               + track_written)
    assert dropped <= written, (
        f"{dropped} console lines dropped, {written} written")
    if is_feel and t_marker is not None and end == "completed":
        assert t_end >= requested_s - 0.5, (
            f"feel session ended at {t_end} s, requested {requested_s} s")
    marker = (f"marker at {t_marker:g} s" if t_marker is not None
              else "no marker")
    if pd_motion_stopped:
        marker += (f", ended by the motion stop {t_end - t_marker:.2f} s "
                   "later" + (" (the operator's end press in the same cycle)"
                              if count["operator_end"] else ""))
    elif count["operator_end"]:
        marker += f", ended by the operator {t_end - t_marker:.2f} s later"
    reply_summary = (
        f", reply-paced loop verified ({count['cycles']} cycles, end {end}, "
        f"arm stop {stop}, {marker}, {dropped} of {written} console lines "
        f"dropped, {checked} scaled-torque pairs, {limited} limited "
        "skipped)")
elif pd:
    # A grid-paced wrist-PD log (x7_pd --loop grid): the demonstration
    # checks, and the run's end may also be the operator's or the marker
    # timeout, as the footer of a reply-paced log would say.
    for i, s in enumerate(scales):
        assert abs(s - VENDOR_SCALES[i]) < 1e-9, (
            f"scale j{i} = {s}, expected {VENDOR_SCALES[i]}")
    # Keys typed before the run was live never count (the first cycle only
    # drains them).
    assert rows[0]["released"] == "0", (
        "row 0: released set in the first cycle (keys typed before the run "
        "never count)")
    t_end = float(rows[-1]["t"])
    if t_marker is None:
        # The marker timeout: the run ended on the first row past the 8 s
        # deadline (the t column prints 0.1 ms; a 100 Hz row is 10 ms).
        assert event_rows == 0, "operator_event rows without a marker"
        assert 8.0 <= t_end <= 8.3, (
            f"no marker, and the run did not end at the 8 s marker "
            f"deadline (last row t={t_end})")
        grid_outcome = "marker timeout (void attempt)"
    elif pd_motion_stopped:
        # x7_pd's motion stop ended the run on its last row (checked against
        # the rows below), before the window's end; the operator's end
        # press may share that row, and no other row carries one.
        end_press = rows[-1]["operator_event"] == "1"
        assert event_rows == (1 if end_press else 0), (
            f"{event_rows} operator_event rows in a run the motion stop "
            "ended")
        assert (END_GUARD_S - 1e-4 if end_press else 0.0) <= t_end - t_marker \
            <= evaluation_window_s + 0.3, (
            f"motion stop {t_end - t_marker:.4f} s after the marker")
        grid_outcome = (f"marker at {t_marker:g} s, ended by the motion stop "
                        f"{t_end - t_marker:.2f} s later"
                        + (" (the operator's end press in the same cycle)"
                           if end_press else ""))
    elif rows[-1]["operator_event"] == "1":
        # The operator's end: the second ENTER, on the last row only.
        assert event_rows == 1, (
            "operator end: the last row is not the run's only "
            "operator_event")
        assert END_GUARD_S - 1e-4 <= t_end - t_marker \
            <= evaluation_window_s + 0.3, (
            f"operator end {t_end - t_marker:.4f} s after the marker")
        grid_outcome = (f"marker at {t_marker:g} s, ended by the operator "
                        f"{t_end - t_marker:.2f} s later")
    else:
        assert event_rows == 0, (
            f"{event_rows} operator_event rows in a run the operator did not "
            "end")
        assert evaluation_window_s - 0.2 <= t_end - t_marker \
            <= evaluation_window_s + 0.3, (
            f"run did not terminate ~{evaluation_window_s:g} s after the "
            f"marker (marker {t_marker}, end {t_end})")
        grid_outcome = (f"marker at {t_marker:g} s, the "
                        f"{evaluation_window_s:g} s window complete")
    # The calibration applies exactly once, as for a demonstration (the
    # applied record lags a cycle; a small margin covers it at hold), on
    # every joint but the PD's, whose torque changes by up to its gains
    # times the reference speed per cycle; the pairing below covers it.
    checked = 0
    for r in rows:
        if r["applied_valid"] != "1":
            continue
        for i in range(DOF):
            if i == pd_joint:
                continue
            tau_req = float(r[f"tau_request{i}"])
            if abs(tau_req) < 0.05:
                continue
            tau_app = float(r[f"tau_applied{i}"])
            assert abs(tau_app - scales[i] * tau_req) < 0.02, (
                f"j{i}: tau_applied {tau_app} != {scales[i]} * "
                f"{tau_req}")
            checked += 1
    assert checked > 100, "too few scaled-torque comparisons"
    # Each applied record names the submission it applied (applied_seq):
    # its torque is scale * that row's request, on every joint the limiter
    # left alone (its flags say so).
    by_submission = {r["submitted_seq"]: r for r in rows}
    paired = limited = 0
    for k, r in enumerate(rows):
        if r["applied_valid"] != "1":
            continue
        p = by_submission.get(r["applied_seq"])
        assert p is not None, (
            f"row {k}: applied_seq {r['applied_seq']} names no logged "
            "submission")
        for i in range(DOF):
            if r[f"clamped{i}"] == "1" or r[f"gated{i}"] == "1":
                limited += 1
                continue
            tau_req = float(p[f"tau_request{i}"])
            tau_app = float(r[f"tau_applied{i}"])
            assert abs(tau_app - scales[i] * tau_req) <= REPLY_TORQUE_TOL, (
                f"row {k} j{i}: tau_applied {tau_app} != {scales[i]} * "
                f"{tau_req} (the request of submission {r['applied_seq']})")
            paired += 1
    assert paired > 100, "too few paired scaled-torque comparisons"
    reply_summary = (
        f", grid-paced ({grid_outcome}, {paired} paired scaled-torque "
        f"pairs, {limited} limited skipped)")
elif vendor or demo:
    for i, s in enumerate(scales):
        assert abs(s - VENDOR_SCALES[i]) < 1e-9, (
            f"scale j{i} = {s}, expected {VENDOR_SCALES[i]}")
    assert t_marker is not None, "no release marker recorded"
    t_end = float(rows[-1]["t"])
    expected_window = 5.0 if legacy else evaluation_window_s
    if operator_end:
        # The operator's second ENTER ended the run: its row is the last
        # one, the only operator_event, between the app's guard and the
        # window's end. Never acceptance evidence.
        assert v2 and rows[-1]["operator_event"] == "1" \
            and event_rows == 1, (
            "--operator-end: the last row is not the run's only "
            "operator_event")
        assert END_GUARD_S - 1e-4 <= t_end - t_marker \
            <= expected_window + 0.3, (
            f"operator end {t_end - t_marker:.4f} s after the marker")
    else:
        # A run the operator ended is never window evidence, even when the
        # press came within the tolerance of the window's end.
        assert legacy or not v2 or rows[-1]["operator_event"] != "1", (
            "the operator ended this run (operator_event on the last "
            "row): never acceptance or demonstration evidence; validate "
            "it with --operator-end")
        assert expected_window - 0.2 <= t_end - t_marker \
            <= expected_window + 0.3, (
            f"run did not terminate ~{expected_window:g} s after the "
            f"marker (marker {t_marker}, end {t_end})")
    # the calibration applies EXACTLY once: applied torque (reconverted
    # through the nominal constant) equals scale * requested torque.
    # The applied record lags a cycle; gravity varies slowly at hold,
    # so a small margin covers it plus the current LSB.
    checked = 0
    for r in rows:
        if r["applied_valid"] != "1":
            continue
        for i in range(DOF):
            tau_req = float(r[f"tau_request{i}"])
            if abs(tau_req) < 0.05:
                continue
            tau_app = float(r[f"tau_applied{i}"])
            assert abs(tau_app - scales[i] * tau_req) < 0.02, (
                f"j{i}: tau_applied {tau_app} != {scales[i]} * "
                f"{tau_req}")
            checked += 1
    assert checked > 100, "too few scaled-torque comparisons"
elif feel:
    # feel mode is M-GC3-specific: the vendor scales are mandatory
    # (the all-1.0 default is the known-failed configuration)
    for i, s in enumerate(scales):
        assert abs(s - VENDOR_SCALES[i]) < 1e-9, (
            f"feel run without vendor scales (j{i} = {s})")
    assert t_marker is not None, "feel-check run without a marker"
    t_end = float(rows[-1]["t"])
    # the session must have reached its REQUESTED deadline — a
    # truncated session must not pass (review finding)
    assert requested_s is not None
    assert t_end >= requested_s - 0.5, (
        f"feel session ended at {t_end} s, requested {requested_s} s")
else:
    # phase-1 smoke expectation only — legacy archived evidence may
    # legitimately carry a marker (float3's back-drive session)
    assert legacy or t_marker is None, \
        "unexpected release marker in phase 1"

def pd_release_engagement(rows):
    """x7_pd's engagement at release (anchor=release): the marker row's
    observer asks the PD to engage, and the next sample (the engaging row)
    anchors it. Returns the release marker's row (None without one), the
    engaging row (None when the PD never engaged on a logged row) and the
    verdict's words, against the "# pd_summary:" line's engaged and
    engage_t."""
    engaged = pd_fields["engaged"] == 1
    engage_t = pd_fields["engage_t"]
    k_marker = next((k for k, r in enumerate(rows)
                     if r["released"] == "1"), None)
    k_engage = None
    if k_marker is None:
        assert not engaged and engage_t == -1.0, (
            f"pd_summary: the PD engaged (engaged="
            f"{pd_fields['engaged']}, engage_t={engage_t}) without a "
            "release marker")
        engagement = "anchor at release, never engaged (no marker)"
    elif k_marker + 1 < len(rows):
        k_engage = k_marker + 1
        t_engage_row = float(rows[k_engage]["t"])
        assert engaged, (
            "pd_summary: engaged=0, but the release marker has a next "
            f"row (t={t_engage_row}), whose sample engages the PD")
        assert abs(engage_t - t_engage_row) <= PD_TIME_TOL, (
            f"pd_summary engage_t={engage_t} is not the engaging row's "
            f"t={t_engage_row} (the row after the marker)")
        engagement = f"anchor at release, engaged at t={engage_t:g} s"
    elif engaged:
        # The marker on the last row: its successor engaged the PD
        # without a row only when the arm refused that cycle's command
        # (the run ends there, before the observer).
        assert reply and fields["end"] == "command_rejected", (
            "pd_summary: the PD engaged after a marker on the last row, "
            "and the run did not end on a refused command")
        assert engage_t > t_marker, (
            f"pd_summary engage_t={engage_t} is not after the marker "
            f"at {t_marker}")
        engagement = (f"anchor at release, engaged at t={engage_t:g} s "
                      "with no row (command rejected)")
    else:
        assert engage_t == -1.0, (
            f"pd_summary: engaged=0 with engage_t={engage_t}")
        engagement = "anchor at release, never engaged (marker on the " \
            "last row)"
    return k_marker, k_engage, engagement


def check_unengaged_rows(rows, law_from, joints):
    """Every row up to and including law_from (the engaging one; every row,
    when the PD never engaged on a logged row): no feedback, and each PD
    joint's reference is the row's own position. One row is held instead,
    the runner's duplicate initial control time (arm/runner.hpp): the very
    first read and the first fresh sample are both controlled at t = 0,
    JointPd takes the second for a repeated sample and holds its state and
    its output, so row 1 carries row 0's reference and repeats row 0's
    request on every joint, whatever its own position (the sitting of
    2026-12-01, b7-pos-08: the operator was still placing the arm). Only
    that row, and only at t = 0 on both. joints: per PD joint its position
    column, its PD columns' suffix ("" for one joint's), its flag column
    and its words ("" for one joint's; an arm-pd log's ARM_TITLES)."""
    held_row = (len(rows) > 1 and float(rows[0]["t"]) == 0.0
                and float(rows[1]["t"]) == 0.0)
    for k in range(min(len(rows), law_from + 1)):
        r = rows[k]
        for _, sfx, flag, title in joints:
            assert float(r[f"pd_tau{sfx}"]) == 0.0 and r[flag] == "0" \
                and float(r[f"pd_dq_ref{sfx}"]) == 0.0, (
                    f"row {k} (t={r['t']}): PD feedback before it engaged "
                    + (f"on {title} " if title else "")
                    + f"(pd_tau{sfx} {r[f'pd_tau{sfx}']}, {flag} {r[flag]}, "
                    f"pd_dq_ref{sfx} {r[f'pd_dq_ref{sfx}']})")
        if k == 1 and held_row:
            for _, sfx, _, title in joints:
                assert r[f"pd_q_ref{sfx}"] == rows[0][f"pd_q_ref{sfx}"], (
                    f"row 1 (t={r['t']}, the repeated initial control "
                    "time): the reference "
                    + (f"of {title} " if title else "")
                    + f"{r[f'pd_q_ref{sfx}']} is not row 0's "
                    f"{rows[0][f'pd_q_ref{sfx}']} (held)")
            for i in range(DOF):
                assert r[f"tau_request{i}"] == \
                    rows[0][f"tau_request{i}"], (
                        f"row 1 (t={r['t']}, the repeated initial "
                        f"control time): tau_request{i} "
                        f"{r[f'tau_request{i}']} is not row 0's "
                        f"{rows[0][f'tau_request{i}']} (held)")
            continue
        for q_col, sfx, _, title in joints:
            assert abs(float(r[f"pd_q_ref{sfx}"]) - float(r[q_col])) <= 1e-9, (
                f"row {k} (t={r['t']}): the reference "
                + (f"of {title} " if title else "")
                + f"{r[f'pd_q_ref{sfx}']} is "
                f"not that row's {q_col} {r[q_col]} before the PD engaged")


def check_arm_track(rows, st, k_marker, k_engage, rowless, window, fb, q,
                    qref, dqref, ddqref, vel, tau, flags):
    """x7_pd --joint all --track: the rows' states, references and watches
    and the "# track_summary:" line recomputed as JointPd and the app make
    them for every arm joint at once (check_track's for one joint, with
    the arm's differences: one state for all seven joints, the common home
    move, the arrival watch over every joint, the loss watch and the stall
    watch over every joint, the first in index order recorded, and the
    motion's references replayed against --track-motion); a phrase for the
    summary line. st, fb, q (every DOF), qref, dqref, ddqref, vel, tau and
    flags are the rows' columns (per arm joint where per joint), rowless
    whether the run's last update has no row (a refused command), window
    the evaluation window."""
    n = len(rows)
    f = track_fields
    J = range(ARM_JOINTS)
    engage_t = pd_fields["engage_t"]

    def where(k):
        return f"row {k} (t={rows[k]['t']}, pd_track_state {st[k]})"

    # Through the engaging row (every row without one): no track (it is set
    # after the engaging update).
    quiet_to = n - 1 if k_engage is None else k_engage
    early = next((k for k in range(quiet_to + 1) if st[k] != T_NONE), None)
    assert early is None, (
        f"{where(early)}: a track state "
        + ("up to and including the engaging row (the track is set after "
           "its update)" if k_engage is not None
           else "(the PD never engaged on a logged row)"))
    # Each joint's first and last frame: the motion's own (the replay's
    # doubles, JointPd's motion.sample(0) and sample(duration)), or without
    # the replay the "# pd_joint:" line's %.9g figures.
    if arm_replay:
        m_dur = arm_motion.duration()
        first = arm_motion.sample(0.0)[0][:ARM_JOINTS]
        last = arm_motion.sample(m_dur)[0][:ARM_JOINTS]
        unc_first = unc_last = [0.0] * ARM_JOINTS
    else:
        first = [arm[j]["first_rad"] for j in J]
        last = [arm[j]["last_rad"] for j in J]
        unc_first = [TRACK_G9_REL * abs(v) for v in first]
        unc_last = [TRACK_G9_REL * abs(v) for v in last]
    tol_first = [TRACK_F6_TOL + unc_first[j] + TRACK_EPS for j in J]
    tol_last = [TRACK_F6_TOL + unc_last[j] + TRACK_EPS for j in J]

    def rt(k):
        return engage_t + fb[k] - fb[k_engage]

    def since_marker(k):
        return fb[k] - fb[k_marker]

    def near(value, k):
        return abs(value - rt(k)) <= TRACK_SUMMARY_T_TOL

    set_, refused = f["set"], f["refused"]
    dur = track["duration_s"]
    dur_tol = TRACK_G9_REL * dur
    if k_engage is None:
        assert not set_ and not refused, (
            f"track_summary set={set_} refused={refused}, but the PD never "
            "engaged on a logged row (the track is decided in the engaging "
            "cycle)")
        anchor = None
    else:
        # The decision in the engaging cycle (decideCommonTrackStart): the
        # common home move, the longest of the joints' own from the
        # anchors just taken; refused 2 when the track does not fit in the
        # window with it. Refused 1 (a joint's anchor outside its soft
        # limits) cannot be recomputed: the limits are not logged.
        anchor = [q[j][k_engage] for j in J]
        d = [first[j] - anchor[j] for j in J]
        dd = [TRACK_F6_TOL + unc_first[j] for j in J]
        home_lo = max(track_home_duration(max(0.0, abs(d[j]) - dd[j]))
                      for j in J)
        home_hi = max(track_home_duration(abs(d[j]) + dd[j]) for j in J)
        need_lo = track_needed_window(home_lo, dur - dur_tol) - TRACK_EPS
        need_hi = track_needed_window(home_hi, dur + dur_tol) + TRACK_EPS
        farthest = max(J, key=lambda j: abs(d[j]))
        if refused == 2:
            assert need_hi > window, (
                "track_summary refused=2 (the track does not fit in the "
                "window), but from the anchors (the engaging row's readings)"
                f" the common home move takes at most {home_hi:.6f} s and "
                f"the track needs at most {need_hi:.6f} s, within the "
                f"{window:g} s window")
        elif refused == 0:
            assert need_lo <= window, (
                "track_summary refused=0, but from the anchors (the engaging "
                f"row's readings) the common home move takes at least "
                f"{home_lo:.6f} s and the track needs at least "
                f"{need_lo:.6f} s, more than the {window:g} s window (the "
                "app refuses it there: refused=2)")

    if not set_:
        # No track: state 0 on every row, every reference its anchor at rest
        # (a hold), and every summary key at its default.
        moved = next((k for k in range(n) if st[k] != T_NONE), None)
        assert moved is None, (
            f"{where(moved)}: a track state, but track_summary says set=0")
        for k in range(quiet_to + 1, n):
            for j in J:
                assert abs(qref[j][k] - anchor[j]) <= 1e-9 \
                    and dqref[j][k] == 0.0 and ddqref[j][k] == 0.0, (
                    f"{where(k)}: {ARM_TITLES[j]}'s reference "
                    f"{rows[k][f'pd_q_ref{j}']} (rate "
                    f"{rows[k][f'pd_dq_ref{j}']}) is not its anchor "
                    f"{rows[k_engage][f'q{j}']} at rest (no track)")
        for key, value in (("state", T_NONE), ("t_start", -1.0),
                           ("home_T", -1.0), ("motion_t0", -1.0),
                           ("arrival_joint", -1), ("arrival_by_speed", 0),
                           ("arrival_value", 0.0), ("arrival_t", -1.0),
                           ("loss_joint", -1), ("loss_error", 0.0),
                           ("loss_since", -1.0), ("loss_t", -1.0),
                           ("stall_joint", -1), ("stall_progress", 0.0),
                           ("stall_error", 0.0), ("stall_since", -1.0),
                           ("stall_t", -1.0), ("bad_sample", 0)):
            assert f[key] == value, (
                f"track_summary {key}={f[key]}, but the track was never set "
                f"({value:g} expected)")
        if k_engage is None:
            return "track never set (no engaging row)"
        if refused == 1:
            return ("track refused at the engaging row (an anchor outside "
                    "its soft limits: not recomputed, the limits are not "
                    "logged), every arm joint held at its anchor")
        if refused == 2:
            return (f"track refused at the engaging row (from the anchors "
                    f"the track needs {need_lo:.3f}..{need_hi:.3f} s, more "
                    f"than the {window:g} s window), every arm joint held "
                    "at its anchor")
        return ("track NOT set (the controller refused it), every arm joint "
                "held at its anchor")

    # The track is set: pending from the row after the engaging one.
    assert k_engage is not None
    if k_engage + 1 < n:
        assert st[k_engage + 1] == T_PENDING, (
            f"{where(k_engage + 1)}: the row after the engaging one, with "
            "the track set, is not pending (1)")
    T = f["home_T"]
    assert home_lo - TRACK_F6_TOL <= T <= home_hi + TRACK_F6_TOL, (
        f"track_summary home_T={T:.6f}, JointPd's formula gives "
        f"{home_lo:.6f}..{home_hi:.6f} s: the longest of the arm joints' "
        "home moves from their anchors (the engaging row's readings) to "
        f"the motion's first frame ({ARM_TITLES[farthest]} the farthest, "
        f"{math.degrees(abs(d[farthest])):.2f} degrees)")
    marker_rt = engage_t - (fb[k_engage] - fb[k_marker])
    delay = TRACK_SETTINGS["start_delay_s"]
    assert abs(f["t_start"] - delay - marker_rt) <= TRACK_SUMMARY_T_TOL, (
        f"track_summary t_start={f['t_start']:.6f}, not the marker's run "
        f"time {marker_rt:.6f} + {delay:g} s")
    home = [TrackHome(anchor[j], first[j], T) for j in J]
    rest = TRACK_SETTINGS["home_rest_s"]
    home_end = delay + T  # after the marker
    decide = home_end + rest
    watch_from = decide - TRACK_SETTINGS["arrival_dwell_s"]
    tol_T = TRACK_RUN_T_TOL + TRACK_F6_TOL + TRACK_EPS  # home_T's %.6f
    tol_D = TRACK_RUN_T_TOL + TRACK_EPS
    tol_M = TRACK_RUN_T_TOL + dur_tol + TRACK_EPS  # the duration's %.9g
    # The motion's references without the replay: check_track's bounds per
    # joint (its column's range and peak speed, which the app took on a
    # 1 ms grid, and what the spline may pass between two grid points).
    spacing = track["frame_dt_s"] / track["speed"]
    bounds = []
    for j in J:
        a = arm[j]
        if spacing > 2.0 * TRACK_GRID_S:
            a_max = a["peak_accel_rad_s2"] / (1.0 - TRACK_GRID_S / spacing)
            half = 0.5 * TRACK_GRID_S
            over_q = a_max * half * half / 2.0
            over_v = 2.0 * a_max / spacing * half * half / 2.0
        else:
            over_q = over_v = math.inf  # (no bound from the grid)
        bounds.append({
            "peak_v": a["peak_speed_rad_s"] * (1.0 + TRACK_G9_REL) + over_v,
            "lo_q": a["min_rad"] - TRACK_G9_REL * abs(a["min_rad"]) - over_q
            - TRACK_F6_TOL - TRACK_EPS,
            "hi_q": a["max_rad"] + TRACK_G9_REL * abs(a["max_rad"]) + over_q
            + TRACK_F6_TOL + TRACK_EPS})
    # The replay (--track-motion): a tracking row's motion time is its
    # stamp less the motion's first row's, within ARM_REPLAY_T_TOL of the
    # app's (its own t - trk_t0_); the tolerances the module's constants
    # explain, per joint from its spline's largest acceleration and jerk,
    # and the step sample() makes to 0 just outside the motion.
    dT = ARM_REPLAY_T_TOL
    if arm_replay:
        accel_max = [arm_motion.accel_bound(j) for j in J]
        jerk_max = [arm_motion.jerk_bound(j) for j in J]
        edge = [arm_motion.edge_accel(j) for j in J]

    def replayed(k):
        """The recorded motion at row k's motion time: (time, q, dq, ddq)
        of every column, the time clamped into the motion."""
        s_m = fb[k] - fb[k_track]
        return (s_m,) + tuple(arm_motion.sample(min(max(s_m, 0.0), m_dur)))

    def replay_tol(j, s_m, dq, ddq):
        """The tolerances of joint j's reference, rate and acceleration at
        motion time s_m, given the motion's rate dq and acceleration ddq
        there."""
        step = edge[j] if s_m < dT or s_m > m_dur - dT else 0.0
        return ((abs(dq) + accel_max[j] * dT) * dT + TRACK_F6_TOL
                + TRACK_EPS,
                (abs(ddq) + jerk_max[j] * dT) * dT + TRACK_F6_TOL
                + TRACK_EPS,
                jerk_max[j] * dT + step + TRACK_F9_TOL + TRACK_EPS)

    def at_rest(k, j, value, tol, what):
        assert abs(qref[j][k] - value) <= tol and dqref[j][k] == 0.0 \
            and ddqref[j][k] == 0.0, (
            f"{where(k)}: {ARM_TITLES[j]}'s reference "
            f"{rows[k][f'pd_q_ref{j}']} (rate {rows[k][f'pd_dq_ref{j}']}, "
            f"acceleration {rows[k][f'pd_ddq_ref{j}']}) is not {what} "
            f"{value:.9g} at rest")

    def in_motion_range(k, j, value, extra=0.0):
        b = bounds[j]
        assert b["lo_q"] - extra <= value <= b["hi_q"] + extra, (
            f"{where(k)}: {ARM_TITLES[j]}'s motion reference {value:.6f} "
            f"outside its column's range [{arm[j]['min_rad']:.9g}, "
            f"{arm[j]['max_rad']:.9g}]")

    def motion_step_ok(k, j, k_prev, value, extra=0.0):
        step = abs(value - qref[j][k_prev])
        bound = bounds[j]["peak_v"] * (fb[k] - fb[k_prev] + TRACK_RUN_T_TOL) \
            + 2 * TRACK_F6_TOL + TRACK_EPS + extra
        assert step <= bound, (
            f"{where(k)}: {ARM_TITLES[j]}'s motion reference moved "
            f"{step:.6f} rad since {where(k_prev)}, more than its peak "
            f"speed allows ({bound:.6f})")

    # The watches that end the track in a hold (JointPd's trackUpdate,
    # after the timed changes, while the state is the home move or the
    # motion): the loss watch over every joint, then the stall watch over
    # every joint, each recording the first joint in index order. Their
    # comparisons are replayed with the rows' print: where one is within
    # it of its bound both ways are kept (the loss watch's possible start
    # rows, check_track's; the stall watch's (push, start row) pairs).
    loss_limit = TRACK_SETTINGS["loss_error_rad"]
    loss_time = TRACK_SETTINGS["loss_time_s"]
    stall_time = ARM_STALL_SETTINGS["stall_time_s"]
    stall_progress = ARM_STALL_SETTINGS["stall_progress_rad"]
    # the progress: two readings' %.6f
    prog_tol = 2 * TRACK_F6_TOL + TRACK_EPS
    losses = [{None} for _ in J]
    stalls = [{(0, None)} for _ in J]

    def moving_ref(k, c0, j):
        """The reference joint j had in row k's update before a hold ended
        it (the row shows the hold) in state c0, the home move or the
        motion: (value, tolerance)."""
        if c0 == T_HOME:
            return home[j].at(since_marker(k) - delay)[0], home[j].tol_q
        if arm_replay:
            s_m, mq, mdq, mddq = replayed(k)
            return mq[j], replay_tol(j, s_m, mdq[j], mddq[j])[0]
        # without the replay: next to the row before's, within the joint's
        # peak speed
        return qref[j][k - 1], bounds[j]["peak_v"] * (
            fb[k] - fb[k - 1] + TRACK_RUN_T_TOL) + 2 * TRACK_F6_TOL \
            + TRACK_EPS

    def loss_options(k, j, err, err_tol):
        """Joint j's loss watch in row k's update with the error err
        (within err_tol): its possible start rows after the update without
        firing, and those with which it fires."""
        within = abs(err) <= loss_limit - err_tol
        over = abs(err) > loss_limit + err_tol
        after = set()
        for h in losses[j]:
            if not over:
                after.add(None)
            if not within:
                after.add(k if h is None else h)
        quiet = {h for h in after
                 if h is None or fb[k] - fb[h] - loss_time < TRACK_RUN_T_TOL}
        fires = {h for h in after if h is not None
                 and fb[k] - fb[h] - loss_time > -TRACK_RUN_T_TOL}
        return quiet, fires

    def stall_options(k, j):
        """Joint j's stall watch in row k's update: the push (the cap's
        flag and the capped feedback's sign of the update before, its row),
        its possible (push, start row) pairs after the update without
        firing, and the start rows with which it fires (with the progress
        then)."""
        push = (0 if not flags[j][k - 1] & ARM_FLAG_CAP
                else 1 if tau[j][k - 1] > 0.0 else -1)
        quiet, fires = set(), {}
        for sp, h in stalls[j]:
            if push == 0:
                quiet.add((0, None))
            elif push != sp:
                quiet.add((push, k))
            else:
                progress = push * (q[j][k] - q[j][h])
                if progress + prog_tol >= stall_progress:
                    quiet.add((push, k))  # closer: the watch starts again
                if progress - prog_tol < stall_progress:
                    dt = fb[k] - fb[h]
                    if dt - stall_time < TRACK_RUN_T_TOL:
                        quiet.add((sp, h))
                    if dt - stall_time > -TRACK_RUN_T_TOL:
                        fires[h] = progress
        return push, quiet, fires

    def watches(k, c0, from_row):
        """Row k's watches in state c0: per joint the loss watch's
        (quiet, fires) and the stall watch's (push, quiet, fires); the
        errors against the row's own references (from_row: the row stays
        in c0) or against the moving ones (moving_ref)."""
        loss = []
        for j in J:
            if from_row:
                err, err_tol = q[j][k] - qref[j][k], 2 * TRACK_F6_TOL \
                    + TRACK_EPS
            else:
                ref, ref_tol = moving_ref(k, c0, j)
                err, err_tol = q[j][k] - ref, TRACK_F6_TOL + ref_tol \
                    + TRACK_EPS
            loss.append(loss_options(k, j, err, err_tol))
        return loss, [stall_options(k, j) for j in J]

    def loss_said(k, j, fires):
        return (f"{where(k)}: {ARM_TITLES[j]} has been more than "
                f"{loss_limit:.6f} rad off its reference since "
                f"{where(min(fires))}, for {loss_time:g} s: JointPd's loss "
                "watch holds the track here (7)")

    def stall_said(k, j, push, fires):
        h = min(fires)
        return (f"{where(k)}: {ARM_TITLES[j]}'s feedback has been at its cap "
                f"({'positive' if push > 0 else 'negative'}; pd_flags{j} "
                f"bit 0 in the update before) since {where(h)} without moving "
                f"{stall_progress:.6f} rad the way it is pushed (progress "
                f"{fires[h]:+.6f} rad), for {stall_time:g} s: JointPd's stall "
                "watch holds the track here (7)")

    def must_hold(k, loss, stall):
        """A watch that fires whatever the print's rounding: its words."""
        for j in J:
            if not loss[j][0]:
                return loss_said(k, j, loss[j][1])
        for j in J:
            if not stall[j][1]:
                return stall_said(k, j, stall[j][0], stall[j][2])
        return None

    # The states row by row: only JointPd's changes, each at its time (a
    # boundary within the stamps' rounding may fall either way), the
    # watches before the logged state is taken (a watch that fires in an
    # update that stays in the home move or the motion holds the track
    # there), and the references each state gives; the arrival watch
    # alongside.
    k_track = k_decide = k_done = k_hold = None
    hold_watch = None  # the held row's watches, before its update
    hold_stalls = None  # ... and the stall watch's pairs before it
    watched = []  # (row, surely watched, per joint (position, speed) fails)
    tol_a = TRACK_SETTINGS["arrival_tol_rad"]
    spd_a = TRACK_SETTINGS["arrival_speed_rad_s"]
    for k in range(k_engage + 1, n):
        p, c = (st[k - 1] if k > k_engage + 1 else T_PENDING), st[k]
        s = since_marker(k)
        if c != p:
            assert c in TRACK_NEXT[p], (
                f"{where(k)}: pd_track_state {p} -> {c} "
                f"({TRACK_STATES[p]} -> {TRACK_STATES[c]}), not a change "
                "JointPd makes")
        if p in (T_HOME, T_TRACKING) and c not in (p, T_HELD):
            # The update left the home move or the motion by its time: when
            # it could not (its time not yet come), it stayed, and a watch
            # that fires there held the track.
            timely = (s - home_end > -tol_T if p == T_HOME
                      else f["bad_sample"]
                      or fb[k] - fb[k_track] - dur > -tol_M)
            if not timely:
                said = must_hold(k, *watches(k, p, False))
                assert said is None, said
        if p == T_PENDING:
            if c == p:
                assert s - delay <= tol_D, (
                    f"{where(k)}: still pending {s - delay:.6f} s after "
                    "t_start")
            else:
                assert s - delay > -tol_D, (
                    f"{where(k)}: the home move started "
                    f"{delay - s:.6f} s before t_start")
        elif p == T_HOME:
            if c == T_REST:
                assert s - home_end > -tol_T, (
                    f"{where(k)}: at rest {home_end - s:.6f} s before the "
                    "home move's end")
            else:  # still in the home move (staying, or held there)
                assert s - home_end < tol_T, (
                    f"{where(k)}: still in the home move "
                    f"{s - home_end:.6f} s after its end")
        elif p == T_REST:
            if c == p:
                assert s - decide < tol_T, (
                    f"{where(k)}: still at rest {s - decide:.6f} s after the "
                    "deciding time")
            else:
                assert s - decide > -tol_T, (
                    f"{where(k)}: decided {decide - s:.6f} s before the "
                    "deciding time")
        elif p == T_TRACKING:
            elapsed = fb[k] - fb[k_track]
            if c == T_DONE and not f["bad_sample"]:
                assert elapsed - dur > -tol_M, (
                    f"{where(k)}: the motion over {dur - elapsed:.6f} s "
                    "before its duration")
            elif c != T_DONE:
                assert elapsed - dur < tol_M, (
                    f"{where(k)}: still following the motion "
                    f"{elapsed - dur:.6f} s after its duration")
        if c != p:
            if c in (T_TRACKING, T_NOT_ARRIVED):
                k_decide = k
            if c == T_TRACKING:
                k_track = k
            elif c == T_DONE:
                k_done = k
            elif c in (T_NOT_ARRIVED, T_HELD):
                k_hold = k
        # The arrival watch: the rest's rows from its start (dwell before
        # the deciding time) and the deciding row; every joint, its
        # position before its speed.
        if c == T_REST or k == k_decide:
            sure = k == k_decide or s - watch_from >= tol_T
            if sure or s - watch_from > -tol_T:
                per = []
                for j in J:
                    off = abs(q[j][k] - first[j])
                    v = abs(vel[j][k])
                    per.append(((off > tol_a + tol_first[j],
                                 off > tol_a - tol_first[j]),
                                (v > spd_a + TRACK_F6_TOL + TRACK_EPS,
                                 v > spd_a - TRACK_F6_TOL - TRACK_EPS)))
                watched.append((k, sure, per))
        # The loss and the stall watch: in an update that stays in the home
        # move or the motion (the row's references are the moving ones),
        # neither fires; in the held row's, one did (checked with the
        # summary below); in every other state the stall watch rests.
        if c in (T_HOME, T_TRACKING):
            loss, stall = watches(k, c, True)
            said = must_hold(k, loss, stall)
            assert said is None, said
            losses = [entry[0] for entry in loss]
            stalls = [entry[1] for entry in stall]
            assert all(len(x) <= ARM_MAX_HYPOTHESES for x in losses) \
                and all(len(x) <= ARM_MAX_HYPOTHESES for x in stalls), (
                f"{where(k)}: more than {ARM_MAX_HYPOTHESES} ways the "
                "watches' comparisons within the print may have gone (not "
                "replayed)")
        elif c == T_HELD and k == k_hold:
            hold_stalls = [set(x) for x in stalls]
            hold_watch = watches(k, p, False)
            stalls = [{(0, None)} for _ in J]
        else:
            stalls = [{(0, None)} for _ in J]
        # The reference each state gives, every joint.
        if c in (T_NONE, T_PENDING):
            for j in J:
                at_rest(k, j, anchor[j], 1e-9, "its anchor")
        elif c == T_HOME:
            for j in J:
                ref, dref, ddref = home[j].at(s - delay)
                assert abs(qref[j][k] - ref) <= home[j].tol_q \
                    and abs(dqref[j][k] - dref) <= home[j].tol_dq \
                    and abs(ddqref[j][k] - ddref) <= home[j].tol_ddq, (
                    f"{where(k)}: {ARM_TITLES[j]}'s reference "
                    f"{rows[k][f'pd_q_ref{j}']} (rate "
                    f"{rows[k][f'pd_dq_ref{j}']}, acceleration "
                    f"{rows[k][f'pd_ddq_ref{j}']}) is not the home move's "
                    f"{ref:.6f} ({dref:.6f}, {ddref:.9f}) "
                    f"{s - delay:.6f} s after t_start")
                assert abs(dqref[j][k]) \
                    <= TRACK_SETTINGS["home_peak_speed_rad_s"] \
                    + TRACK_F6_TOL + TRACK_EPS \
                    and abs(ddqref[j][k]) \
                    <= TRACK_SETTINGS["home_peak_accel_rad_s2"] \
                    + TRACK_F9_TOL + TRACK_EPS, (
                    f"{where(k)}: {ARM_TITLES[j]}'s home move rate "
                    f"{rows[k][f'pd_dq_ref{j}']} or acceleration "
                    f"{rows[k][f'pd_ddq_ref{j}']} past its peaks")
        elif c == T_REST:
            for j in J:
                at_rest(k, j, first[j], tol_first[j], "its first frame")
        elif c == T_TRACKING:
            if arm_replay:
                # every joint's reference, rate and acceleration against
                # the recorded motion at the row's motion time
                s_m, mq, mdq, mddq = replayed(k)
                off = []
                for j in J:
                    t_q, t_dq, t_ddq = replay_tol(j, s_m, mdq[j], mddq[j])
                    if not (abs(qref[j][k] - mq[j]) <= t_q
                            and abs(dqref[j][k] - mdq[j]) <= t_dq
                            and abs(ddqref[j][k] - mddq[j]) <= t_ddq):
                        off.append(
                            f"{ARM_TITLES[j]}'s pd_q_ref{j} "
                            f"{rows[k][f'pd_q_ref{j}']} (pd_dq_ref{j} "
                            f"{rows[k][f'pd_dq_ref{j}']}, pd_ddq_ref{j} "
                            f"{rows[k][f'pd_ddq_ref{j}']}) is not the "
                            f"motion's {mq[j]:.6f} ({mdq[j]:.6f}, "
                            f"{mddq[j]:.9f}; within {t_q:.1e}, {t_dq:.1e}, "
                            f"{t_ddq:.1e})")
                assert not off, (
                    f"{where(k)}: the recorded motion (--track-motion) "
                    f"replayed {s_m:.6f} s after its start: "
                    + "; ".join(off))
            for j in J:
                if k == k_track:
                    # the motion's time 0: its first frame, at rest
                    assert abs(qref[j][k] - first[j]) <= tol_first[j] \
                        and abs(dqref[j][k]) <= TRACK_F6_TOL + TRACK_EPS, (
                        f"{where(k)}: {ARM_TITLES[j]}'s first motion "
                        f"reference {rows[k][f'pd_q_ref{j}']} (rate "
                        f"{rows[k][f'pd_dq_ref{j}']}) is not its first frame "
                        f"{first[j]:.9g} at rest")
                else:
                    motion_step_ok(k, j, k - 1, qref[j][k])
                in_motion_range(k, j, qref[j][k])
                assert abs(dqref[j][k]) <= bounds[j]["peak_v"] \
                    + TRACK_F6_TOL + TRACK_EPS, (
                    f"{where(k)}: {ARM_TITLES[j]}'s motion rate "
                    f"{rows[k][f'pd_dq_ref{j}']} above its peak "
                    f"{arm[j]['peak_speed_rad_s']:.9g}")
        elif c == T_DONE:
            for j in J:
                if f["bad_sample"]:
                    # the reference of the update before, at rest
                    at_rest(k, j, qref[j][k_done - 1] if k == k_done
                            else qref[j][k_done], 1e-9,
                            "the last tracking row's reference")
                else:
                    at_rest(k, j, last[j], tol_last[j], "its last frame")
        else:  # not arrived, or held: each joint's reading, at rest
            for j in J:
                at_rest(k, j, q[j][k_hold], 1e-9,
                        "its reading in the row that held it")

    # The arrival watch's outcome: the motion started (4) when no watched
    # reading left its joint's first frame's band or read a velocity
    # estimate past the arrival speed, not arrived (6) otherwise, with the
    # first such reading recorded (in a row, the joints in index order,
    # each its position before its speed).
    def sure_break(entry):
        """The first (joint, by speed) that surely broke the watch in the
        entry's row, or None."""
        _, sure, per = entry
        if sure:
            for j in J:
                for by_speed in (False, True):
                    if per[j][by_speed][0]:
                        return j, by_speed
        return None

    def broke_words(k, j):
        return (f"{ARM_TITLES[j]} read {rows[k][f'q{j}']} "
                f"({q[j][k] - first[j]:+.6f} rad off its first frame), "
                f"velocity estimate {rows[k][f'pd_v{j}']}")

    last_state = T_PENDING if k_engage == n - 1 else st[-1]
    last_rowless = rowless and f["state"] != last_state
    A = f["arrival_joint"]
    if A < 0:
        assert f["arrival_by_speed"] == 0 and f["arrival_value"] == 0.0 \
            and f["arrival_t"] == -1.0, (
            "track_summary: no arrival joint, but an arrival kind, value or "
            "time")
        bad = next((e for e in watched if sure_break(e) is not None), None)
        if bad is not None:
            raise AssertionError(
                f"{where(bad[0])}: {broke_words(bad[0], sure_break(bad)[0])},"
                " in the arrival watch, but track_summary records no "
                "arrival reading")
        assert k_decide is None or st[k_decide] == T_TRACKING, (
            f"{where(k_decide)}: not arrived, but track_summary records no "
            "arrival reading")
        arrival = ""
    else:
        k_a = next((e[0] for e in watched if near(f["arrival_t"], e[0])),
                   None)
        if k_a is None:
            assert last_rowless and f["arrival_t"] > rt(n - 1) \
                - TRACK_SUMMARY_T_TOL, (
                f"track_summary arrival_t={f['arrival_t']:.6f}, no row of "
                "the arrival watch has that run time")
        else:
            bad = next((e for e in watched
                        if e[0] < k_a and sure_break(e) is not None), None)
            assert bad is None, (
                f"{where(bad[0])}: a reading that broke the arrival watch "
                f"({broke_words(bad[0], sure_break(bad)[0])}) before the "
                f"one track_summary records ({where(k_a)})")
            per = next(e[2] for e in watched if e[0] == k_a)
            by_speed = bool(f["arrival_by_speed"])
            # every check before the recorded one in JointPd's order holds
            # (within the print)
            for j in J:
                for kind in (False, True):
                    if (j, kind) == (A, by_speed):
                        break
                    assert not per[j][kind][0], (
                        f"track_summary arrival_joint={A} arrival_by_speed="
                        f"{f['arrival_by_speed']}, but in {where(k_a)} "
                        f"{broke_words(k_a, j)} broke the watch first (the "
                        "joints in index order, each its position before "
                        "its speed)")
                else:
                    continue
                break
            if by_speed:
                ok = per[A][1][1] and abs(f["arrival_value"] - vel[A][k_a]) \
                    <= 2 * TRACK_F6_TOL + TRACK_EPS
            else:
                ok = per[A][0][1] and abs(
                    f["arrival_value"] - (q[A][k_a] - first[A])) \
                    <= tol_first[A] + TRACK_F6_TOL
            assert ok, (
                f"track_summary arrival_joint={A} arrival_by_speed="
                f"{f['arrival_by_speed']} arrival_value="
                f"{f['arrival_value']:.6f}: in {where(k_a)} "
                f"{broke_words(k_a, A)}")
            assert k_decide is None or st[k_decide] == T_NOT_ARRIVED, (
                f"{where(k_decide)}: the motion started although "
                f"track_summary records an arrival reading ({where(k_a)})")
        arrival = (f"{ARM_TITLES[A]}'s " + ("velocity estimate"
                                            if f["arrival_by_speed"]
                                            else "position")
                   + f" {f['arrival_value']:+.6f} at t={f['arrival_t']:.3f} s")

    # The hold: the loss watch's or the stall watch's (never both: the
    # stall watch does not run once the loss watch held the track), its
    # joint the first in index order that fired, its record against the
    # held row: the start of its stretch, the moving reference the error
    # was taken against (the row shows the hold), the progress.
    L, S = f["loss_joint"], f["stall_joint"]
    if L < 0:
        assert f["loss_error"] == 0.0 and f["loss_since"] == -1.0 \
            and f["loss_t"] == -1.0, (
            "track_summary: no loss joint, but a loss error or time")
    if S < 0:
        assert f["stall_progress"] == 0.0 and f["stall_error"] == 0.0 \
            and f["stall_since"] == -1.0 and f["stall_t"] == -1.0, (
            "track_summary: no stall joint, but a stall's progress, error "
            "or time")
    assert L < 0 or S < 0, (
        f"track_summary loss_joint={L} and stall_joint={S}: the stall watch "
        "does not run once the loss watch held the track")
    held = k_hold is not None and st[k_hold] == T_HELD
    lost = ""
    if not held:
        assert (L < 0 and S < 0) or (
            last_rowless and f["state"] == T_HELD
            and f["loss_t" if L >= 0 else "stall_t"]
            > rt(n - 1) - TRACK_SUMMARY_T_TOL), (
            f"track_summary records a {'loss' if L >= 0 else 'stall'} "
            f"({ARM_TITLES[max(L, S)]}), but no row is held by it (7)")
        if L >= 0 or S >= 0:
            lost = (f"; TRACK {'LOST' if L >= 0 else 'STALLED'} at t="
                    f"{f['loss_t' if L >= 0 else 'stall_t']:.3f} s (no row)")
    else:
        k = k_hold
        p = st[k - 1]
        loss, stall = hold_watch
        ref_err_tol = 2 * TRACK_F6_TOL + TRACK_EPS
        if L >= 0:
            for j in range(L):
                assert loss[j][0], (
                    f"{loss_said(k, j, loss[j][1])}, before {ARM_TITLES[L]}, "
                    f"which track_summary records (loss_joint={L})")
            assert loss[L][1], (
                f"{where(k)}: the track held (7) as lost on {ARM_TITLES[L]} "
                f"(track_summary loss_joint={L}), but it had not been more "
                f"than {loss_limit:.6f} rad off its reference for "
                f"{loss_time:g} s")
            assert any(near(f["loss_since"], h) for h in loss[L][1]), (
                f"track_summary loss_since={f['loss_since']:.6f}, the run of "
                f"{ARM_TITLES[L]}'s errors over the limit may have started "
                "at " + ", ".join(f"{rt(h):.6f}" for h in sorted(loss[L][1])))
            assert near(f["loss_t"], k), (
                f"track_summary loss_t={f['loss_t']:.6f}, the held row's run "
                f"time is {rt(k):.6f}")
            ref, ref_tol = moving_ref(k, p, L)
            assert abs(f["loss_error"] - (q[L][k] - ref)) \
                <= ref_tol + ref_err_tol, (
                f"track_summary loss_error={f['loss_error']:.6f}: "
                f"{ARM_TITLES[L]} read {rows[k][f'q{L}']} in {where(k)}, its "
                f"moving reference there is {ref:.6f}")
            assert abs(f["loss_error"]) \
                > loss_limit - TRACK_F6_TOL - TRACK_EPS, (
                f"track_summary loss_error={f['loss_error']:.6f}, within the "
                f"{loss_limit:.6f} rad limit")
            lost = (f"; TRACK LOST at t={f['loss_t']:.3f} s during the "
                    + ("home move" if p == T_HOME else "motion")
                    + f" ({ARM_TITLES[L]} {f['loss_error']:+.4f} rad off "
                    f"since t={f['loss_since']:.3f} s)")
        elif S >= 0:
            for j in J:
                assert loss[j][0], (
                    f"{loss_said(k, j, loss[j][1])} (the loss watch runs "
                    "before the stall watch: the track was lost, but "
                    f"track_summary records a stall, stall_joint={S})")
            for j in range(S):
                assert stall[j][1], (
                    f"{stall_said(k, j, stall[j][0], stall[j][2])}, before "
                    f"{ARM_TITLES[S]}, which track_summary records "
                    f"(stall_joint={S})")
            push, _, fires = stall[S]
            if not fires:
                if push == 0:
                    why = (f"its cap did not act in the update before "
                           f"({where(k - 1)}: pd_flags{S} "
                           f"{rows[k - 1][f'pd_flags{S}']})")
                else:
                    starts = sorted(h for sp, h in hold_stalls[S]
                                    if sp == push)
                    why = ("its feedback at its cap "
                           + (" or ".join(
                               f"since {where(h)} ({fb[k] - fb[h]:.6f} s)"
                               for h in starts) if starts
                              else "only from the update before")
                           + f", without moving {stall_progress:.6f} rad "
                           f"the way it is pushed, less than {stall_time:g} "
                           "s (or it moved that far)")
                raise AssertionError(
                    f"{where(k)}: the track held (7) as stalled on "
                    f"{ARM_TITLES[S]} (track_summary stall_joint={S}), but "
                    f"JointPd's stall watch does not fire on it here: {why}")
            h_s = next((h for h in sorted(fires)
                        if near(f["stall_since"], h)), None)
            assert h_s is not None, (
                f"track_summary stall_since={f['stall_since']:.6f}, the "
                f"stall watch that fires on {ARM_TITLES[S]} in {where(k)} "
                "started at "
                + ", ".join(f"{rt(h):.6f}" for h in sorted(fires)))
            assert abs(f["stall_progress"] - fires[h_s]) \
                <= prog_tol + TRACK_F6_TOL, (
                f"track_summary stall_progress={f['stall_progress']:.6f}, "
                f"{ARM_TITLES[S]}'s progress since {where(h_s)} is "
                f"{fires[h_s]:+.6f} rad")
            assert near(f["stall_t"], k), (
                f"track_summary stall_t={f['stall_t']:.6f}, the held row's "
                f"run time is {rt(k):.6f}")
            ref, ref_tol = moving_ref(k, p, S)
            assert abs(f["stall_error"] - (q[S][k] - ref)) \
                <= ref_tol + ref_err_tol, (
                f"track_summary stall_error={f['stall_error']:.6f}: "
                f"{ARM_TITLES[S]} read {rows[k][f'q{S}']} in {where(k)}, its "
                f"moving reference there is {ref:.6f}")
            lost = (f"; TRACK STALLED at t={f['stall_t']:.3f} s during the "
                    + ("home move" if p == T_HOME else "motion")
                    + f" ({ARM_TITLES[S]} at its cap since "
                    f"t={f['stall_since']:.3f} s, {f['stall_error']:+.4f} rad "
                    "off)")
        else:
            said = must_hold(k, loss, stall)
            raise AssertionError(
                f"{where(k)}: the track held (7), but track_summary records "
                "neither a loss nor a stall"
                + (f" ({said})" if said else
                   " (and neither watch fires here)"))
    # The summary's state and times.
    assert f["state"] == last_state or (
        rowless and f["state"] in TRACK_NEXT[last_state]), (
        f"track_summary state={f['state']}, the last row's is {last_state}")
    if k_track is not None:
        assert near(f["motion_t0"], k_track), (
            f"track_summary motion_t0={f['motion_t0']:.6f}, the motion's "
            f"first row's run time is {rt(k_track):.6f}")
    else:
        assert f["motion_t0"] == -1.0 or (
            last_rowless and f["motion_t0"] > rt(n - 1)
            - TRACK_SUMMARY_T_TOL), (
            f"track_summary motion_t0={f['motion_t0']:.6f}, but no row "
            "follows the motion (4)")
    if f["bad_sample"]:
        assert f["state"] == T_DONE, (
            f"track_summary bad_sample=1 with state={f['state']} (a bad "
            "sample ends the track as done, 5)")
        if arm_replay:
            # JointPd ends a track on a bad sample only when the motion
            # gives a value that is not finite for an enabled joint, while
            # it is followed or as its last frame. The recorded motion is
            # replayed here: when every value it gives the arm joints is
            # finite at the motion time the track ended at (and a stamp's
            # tolerance either side) and at its end, the report is false.
            # (bad_sample=1 relaxes the check of the motion's length above,
            # so without this a track cut short could pass as done; the
            # reviewer's finding on the implementation, 2026-12-10.)
            times = [m_dur]
            if k_done is not None and k_track is not None:
                ended = fb[k_done] - fb[k_track]
                times += [ended - ARM_REPLAY_T_TOL, ended,
                          ended + ARM_REPLAY_T_TOL]

            def finite_at(s_m):
                parts = arm_motion.sample(min(max(s_m, 0.0), m_dur))
                return all(math.isfinite(v) for part in parts
                           for v in part[:ARM_JOINTS])
            assert not all(finite_at(s_m) for s_m in times), (
                "track_summary bad_sample=1, but the recorded motion "
                "(--track-motion) gives every arm joint finite values "
                + (f"{fb[k_done] - fb[k_track]:.6f} s after its start, "
                   f"where {where(k_done)} ended it, and "
                   if k_done is not None and k_track is not None else "")
                + f"at its end ({m_dur:.9g} s): JointPd ends a track on a "
                "bad sample only on a value that is not finite")
    track_phrase = (f"track set (t_start={f['t_start']:.3f} s, one home "
                    f"move of every arm joint over {T:.3f} s, the farthest "
                    f"{ARM_TITLES[farthest]}, "
                    f"{math.degrees(abs(d[farthest])):.1f} degrees)")
    final = f["state"]
    if final == T_PENDING:
        outcome = "; the run ended before its home move"
    elif final in (T_HOME, T_REST):
        outcome = "; the run ended before the motion" + (
            f" (an arrival reading recorded: {arrival})" if arrival else "")
    elif final == T_TRACKING:
        outcome = (f"; motion from t={f['motion_t0']:.3f} s, the run ended "
                   "during it")
    elif final == T_DONE:
        outcome = (f"; motion followed from t={f['motion_t0']:.3f} s to its "
                   + ("end on a bad sample (held there)" if f["bad_sample"]
                      else "end, its last posture held"))
    elif final == T_NOT_ARRIVED:
        outcome = f"; NOT ARRIVED ({arrival}), held at the deciding readings"
    else:
        outcome = lost + ", held there"
    tracking_rows = sum(1 for k in range(n) if st[k] == T_TRACKING)
    if not arm_replay:
        replay = "references NOT replayed"
    elif tracking_rows:
        replay = (f"every joint's references on the {tracking_rows} motion "
                  "rows replayed against --track-motion")
    else:
        replay = ("no motion row to replay (the first frames and the "
                  "columns' figures from --track-motion)")
    return (f"{track_phrase}{outcome}; {replay}, {len(watched)} arrival-"
            "watch rows")


def check_arm(rows):
    """x7_pd --joint all (run_mode arm-pd): every arm joint's PD columns on
    every row and the summaries, as JointPd and the app make them: the
    engagement, a hold's references or a track's (check_arm_track), each
    joint's law and cap, with a track its feedforward (the rotor's and the
    friction's terms recomputed from its reference: the log has no column
    for them) and its effort limit, its flags and its summary's counts;
    each joint's request the gravity term plus what the PD added, the
    gripper's the gravity term alone, one value per posture; the motion
    stop. The references come first: a row's law is checked against them
    after. Returns the verdict's phrase."""
    n = len(rows)
    rowless = reply and fields["end"] == "command_rejected"
    J = range(ARM_JOINTS)
    for j in J:
        assert float(rows[0][f"pd_v{j}"]) == 0.0, (
            f"row 0: a velocity estimate of {ARM_TITLES[j]} (pd_v{j} "
            f"{rows[0][f'pd_v{j}']}) in the first update")
    k_marker, k_engage, engagement = pd_release_engagement(rows)
    law_from = n if k_engage is None else k_engage
    check_unengaged_rows(rows, law_from, [
        (f"q{j}", str(j), f"pd_flags{j}", ARM_TITLES[j]) for j in J])

    def column(name, j):
        return [float(r[f"{name}{j}"]) for r in rows]

    fb = [float(r["feedback_time"]) for r in rows]
    q = [column("q", i) for i in range(DOF)]
    qref = [column("pd_q_ref", j) for j in J]
    dqref = [column("pd_dq_ref", j) for j in J]
    vel = [column("pd_v", j) for j in J]
    tau = [column("pd_tau", j) for j in J]
    flags = [[int(r[f"pd_flags{j}"]) for r in rows] for j in J]
    st = [int(r["pd_track_state"]) for r in rows] if pd_track else None

    def where(k):
        return (f"row {k} (t={rows[k]['t']}"
                + (f", pd_track_state {st[k]})" if pd_track else ")"))

    for j in J:
        for k in range(n):
            fl = flags[j][k]
            assert 0 <= fl <= 7, (
                f"{where(k)}: pd_flags{j} {rows[k][f'pd_flags{j}']} of "
                f"{ARM_TITLES[j]} is not 0..7 (bit 0 its cap, bit 1 its "
                "feedforward's bound, bit 2 its effort limit)")
            assert pd_track or not fl & (ARM_FLAG_FF | ARM_FLAG_EFFORT), (
                f"{where(k)}: pd_flags{j} {fl} says {ARM_TITLES[j]}'s "
                "feedforward bound or effort limit acted in a hold (bits 1 "
                "and 2: a track's only)")
    if pd_track:
        for k in range(n):
            assert 0 <= st[k] < len(TRACK_STATES), (
                f"row {k}: pd_track_state {st[k]}, not "
                f"0..{len(TRACK_STATES) - 1}")
        ddqref = [column("pd_ddq_ref", j) for j in J]
        model = [column("pd_ff_model", j) for j in J]
        tau_ff = [column("pd_tau_ff", j) for j in J]
        applied = [column("pd_tau_applied", j) for j in J]
        # The references, the states and the watches (the summary line).
        motion = check_arm_track(rows, st, k_marker, k_engage, rowless,
                                 evaluation_window_s, fb, q, qref, dqref,
                                 ddqref, vel, tau, flags)
    else:
        # A hold: from the engaging row on, every joint's reference its
        # anchor (that row's reading), at rest.
        for k in range(law_from, n):
            for j in J:
                assert abs(qref[j][k] - q[j][k_engage]) <= 1e-9 \
                    and dqref[j][k] == 0.0, (
                    f"{where(k)}: {ARM_TITLES[j]}'s reference "
                    f"{rows[k][f'pd_q_ref{j}']} (speed "
                    f"{rows[k][f'pd_dq_ref{j}']}) is not its anchor "
                    f"{rows[k_engage][f'q{j}']} (the engaging row's reading)")
        motion = "hold"

    # Ramps by the feedback stamps (1 us; the t column has 0.1 ms): the
    # gains ramp in over ramp_s from the engaging update.
    ramp_s = ELBOW_PD_RAMP_S

    def ramp_range(k):
        since = fb[k] - fb[k_engage]
        return (min(1.0, max(0.0, (since - TRACK_RUN_T_TOL) / ramp_s)),
                min(1.0, max(0.0, (since + TRACK_RUN_T_TOL) / ramp_s)))

    blend = TRACK_SETTINGS["ff_blend_rad_s"]
    # pd_tau's print: %.9f in a track, %.4f in a hold
    tau_tol = TRACK_F9_TOL if pd_track else PD_TAU_TOL
    counts = []
    for j in J:
        a = arm[j]
        title = a["title"]
        kp, kd, cap = a["kp"], a["kd"], a["cap"]
        # the figures as printed (%.9g): exact for the table's and for any
        # --gains of nine significant digits or fewer, within half a unit
        # of the ninth otherwise
        cap_unc = TRACK_G9_REL * cap + TRACK_EPS
        cap_tol = tau_tol + cap_unc
        cap_rows = ff_rows = effort_rows = 0
        top = 0.0
        for k in range(n):
            r = rows[k]
            fl = flags[j][k]
            t_k = tau[j][k]
            top = max(top, abs(t_k))
            # The cap bounds the feedback torque, and a capped update sits
            # at it.
            assert abs(t_k) <= cap + cap_tol, (
                f"{where(k)}: pd_tau{j} {r[f'pd_tau{j}']} above "
                f"{title}'s {cap:g} Nm cap")
            if fl & ARM_FLAG_CAP:
                cap_rows += 1
                assert abs(abs(t_k) - cap) <= cap_tol, (
                    f"{where(k)}: pd_flags{j} {fl} says {title}'s cap acted "
                    f"(bit 0), with pd_tau{j} {r[f'pd_tau{j}']}, not at the "
                    f"{cap:g} Nm cap")
            ff_rows += bool(fl & ARM_FLAG_FF)
            effort_rows += bool(fl & ARM_FLAG_EFFORT)
            if pd_track and k <= law_from:
                # through the engaging row: every track column 0
                assert ddqref[j][k] == 0.0 and model[j][k] == 0.0 \
                    and tau_ff[j][k] == 0.0 and applied[j][k] == 0.0, (
                    f"{where(k)}: a track column of {title} is not 0 up to "
                    "and including the engaging row")
            if k < law_from:
                continue
            # The law, from the row's own values (nine decimals with a
            # track, four in a hold; the positions' and the speeds' %.6f
            # times the gains), the ramp from the stamps; the cap bounds
            # the result, and bit 0 says when it acted.
            r_lo, r_hi = ramp_range(k)
            e_q = qref[j][k] - q[j][k]
            e_v = dqref[j][k] - vel[j][k]
            unramped = kp * e_q + kd * e_v
            law_tol = 2 * TRACK_F6_TOL * (kp + kd) + TRACK_G9_REL * (
                kp * abs(e_q) + kd * abs(e_v)) + TRACK_EPS
            raw_lo = min(r_lo * unramped, r_hi * unramped) - r_hi * law_tol
            raw_hi = max(r_lo * unramped, r_hi * unramped) + r_hi * law_tol
            lo, hi = track_clamp(raw_lo, cap), track_clamp(raw_hi, cap)
            assert lo - cap_tol <= t_k <= hi + cap_tol, (
                f"{where(k)}: pd_tau{j} {r[f'pd_tau{j}']} of {title} is not "
                f"the law's {lo:.9f}..{hi:.9f}")
            if raw_lo > cap + cap_unc or raw_hi < -cap - cap_unc:
                assert fl & ARM_FLAG_CAP, (
                    f"{where(k)}: {title}'s cap acted, pd_flags{j} {fl} says "
                    "not (bit 0)")
            elif -cap + cap_unc < raw_lo and raw_hi < cap - cap_unc:
                assert not fl & ARM_FLAG_CAP, (
                    f"{where(k)}: pd_flags{j} {fl} says {title}'s cap acted "
                    "(bit 0), but the law is within it")
            if not pd_track or k == k_engage:
                continue
            # The feedforward (a track's, from the home move on): the
            # model's term (logged) plus the rotor's and the friction's,
            # recomputed from the reference's acceleration and rate
            # (rotor x pd_ddq_ref, the friction level x tanh(pd_dq_ref /
            # blend): no load shares with --joint all), bounded at the
            # joint's ff_limit_nm and ramped; bit 1 says when the bound
            # acted. At rest the model's term is 0 too.
            c = st[k]
            rotor, friction = a["rotor"], a["friction"]
            limit, effort = a["ff_limit"], a["effort"]
            if c in (T_NONE, T_PENDING):
                assert ddqref[j][k] == 0.0 and model[j][k] == 0.0 \
                    and tau_ff[j][k] == 0.0 and not fl & ARM_FLAG_FF, (
                    f"{where(k)}: a feedforward or a reference acceleration "
                    f"of {title} before the home move")
            else:
                if c in (T_REST, T_DONE, T_NOT_ARRIVED, T_HELD):
                    assert abs(model[j][k]) <= TRACK_F9_TOL, (
                        f"{where(k)}: {title}'s model term at rest "
                        f"(pd_ff_model{j} {r[f'pd_ff_model{j}']})")
                f_unc = TRACK_G9_REL * friction
                total_lo = (model[j][k] - TRACK_F9_TOL
                            + rotor * (ddqref[j][k] - TRACK_F9_TOL)
                            + (friction - f_unc) * math.tanh(
                                (dqref[j][k] - TRACK_F6_TOL) / blend)
                            - f_unc - TRACK_EPS)
                total_hi = (model[j][k] + TRACK_F9_TOL
                            + rotor * (ddqref[j][k] + TRACK_F9_TOL)
                            + (friction + f_unc) * math.tanh(
                                (dqref[j][k] + TRACK_F6_TOL) / blend)
                            + f_unc + TRACK_EPS)
                b_lo = track_clamp(total_lo, limit)
                b_hi = track_clamp(total_hi, limit)
                ff_lo = min(r_lo * b_lo, r_hi * b_lo)
                ff_hi = max(r_lo * b_hi, r_hi * b_hi)
                assert ff_lo - TRACK_F9_TOL - TRACK_EPS <= tau_ff[j][k] \
                    <= ff_hi + TRACK_F9_TOL + TRACK_EPS, (
                    f"{where(k)}: pd_tau_ff{j} {r[f'pd_tau_ff{j}']} of {title}"
                    f" is not its feedforward (pd_ff_model{j} "
                    f"{r[f'pd_ff_model{j}']} + {rotor:g} x pd_ddq_ref{j} "
                    f"{r[f'pd_ddq_ref{j}']} + {friction:g} x tanh("
                    f"pd_dq_ref{j} {r[f'pd_dq_ref{j}']} / {blend:g})) bounded "
                    f"at {limit:g} Nm and ramped ({ff_lo:.9f}..{ff_hi:.9f})")
                if total_lo > limit or total_hi < -limit:
                    assert fl & ARM_FLAG_FF, (
                        f"{where(k)}: {title}'s feedforward sums to "
                        f"{total_lo:.9f}..{total_hi:.9f}, past its "
                        f"{limit:g} Nm bound, and pd_flags{j} {fl} says not "
                        "(bit 1)")
                elif -limit < total_lo and total_hi < limit:
                    assert not fl & ARM_FLAG_FF, (
                        f"{where(k)}: pd_flags{j} {fl} says {title}'s "
                        "feedforward bound acted (bit 1), but it sums to "
                        f"{total_lo:.9f}..{total_hi:.9f}, within the bound")
            # The torque added to gravity: pd_tau + pd_tau_ff, bounded at
            # the effort limit while a track exists (never in state 0);
            # bit 2 says when the limit acted.
            total = t_k + tau_ff[j][k]
            sum_tol = 2 * TRACK_F9_TOL + TRACK_G9_REL * effort + TRACK_EPS
            if c == T_NONE:
                assert not fl & ARM_FLAG_EFFORT, (
                    f"{where(k)}: pd_flags{j} {fl} says {title}'s effort "
                    "limit acted (bit 2) with no track")
                expected = total
            else:
                expected = track_clamp(total, effort)
                if abs(total) > effort + sum_tol:
                    assert fl & ARM_FLAG_EFFORT, (
                        f"{where(k)}: pd_tau{j} + pd_tau_ff{j} = "
                        f"{total:.9f}, past {title}'s {effort:g} Nm effort "
                        f"limit, and pd_flags{j} {fl} says not (bit 2)")
                elif abs(total) < effort - sum_tol:
                    assert not fl & ARM_FLAG_EFFORT, (
                        f"{where(k)}: pd_flags{j} {fl} says {title}'s effort "
                        f"limit acted (bit 2), but pd_tau{j} + pd_tau_ff{j} "
                        f"= {total:.9f} is within it")
            assert abs(applied[j][k] - expected) <= sum_tol + TRACK_F9_TOL, (
                f"{where(k)}: pd_tau_applied{j} {r[f'pd_tau_applied{j}']} of "
                f"{title} is not pd_tau{j} + pd_tau_ff{j} = {total:.9f} "
                f"bounded at {effort:g} Nm ({expected:.9f})")
        # The joint's summary: its flags' counts (every update has its row,
        # but a last one whose command the arm refused), the limiter's rows
        # on it.
        for key, flagged, bit in (("clamped_updates", cap_rows, 0),
                                  ("ff_clamped_updates", ff_rows, 1),
                                  ("effort_clamped_updates", effort_rows, 2)):
            assert flagged <= a[key] <= flagged + (1 if rowless else 0), (
                f"pd_joint_summary of {title}: {key}={a[key]}, "
                f"{flagged} rows with pd_flags{j} bit {bit}")
        for key, col in (("limiter_clamped_rows", "clamped"),
                         ("limiter_gated_rows", "gated")):
            flagged = sum(r[f"{col}{j}"] == "1" for r in rows)
            assert a[key] == flagged, (
                f"pd_joint_summary of {title}: {key}={a[key]}, "
                f"{flagged} rows with {col}{j}=1")
        counts.append((cap_rows, ff_rows, effort_rows, top))
    # Each arm joint's request is the gravity term at the row's posture plus
    # what its PD added (pd_tau_applied with a track, pd_tau in a hold), the
    # gripper's (joint 7, no PD) the gravity term alone: on rows with the
    # same posture each must be one value. Within two prints of each
    # (tau_request %.4f; pd_tau_applied %.9f, pd_tau in a hold %.4f).
    keys = posture_keys(rows)
    added = "pd_tau_applied" if pd_track else "pd_tau"
    spread = (TRACK_GRAVITY_SPREAD_TOL if pd_track
              else 4 * PD_TAU_TOL + TRACK_EPS)
    postures = 0
    for j in J:
        part = applied[j] if pd_track else tau[j]
        postures = gravity_per_posture(
            rows, keys,
            [float(rows[k][f"tau_request{j}"]) - part[k] for k in range(n)],
            spread, where, f"tau_request{j} - {added}{j}",
            f"{ARM_TITLES[j]}'s request is not the gravity term + "
            f"{added}{j}")
    gravity_per_posture(
        rows, keys, [float(r[f"tau_request{DOF - 1}"]) for r in rows],
        2 * PD_TAU_TOL + TRACK_EPS, where, f"tau_request{DOF - 1}",
        f"the gripper's request (joint {DOF - 1}, no PD) is not its gravity "
        "term alone")
    limiter = "; limiter: " + ", ".join(
        f"{PD_JOINT_NAMES[j]} {arm[j]['limiter_clamped_rows']}/"
        f"{arm[j]['limiter_gated_rows']}" for j in J) + \
        " clamped/gated rows"
    motion_stop = "; " + check_motion_stop(rows, k_engage, pd_stop)
    flags_words = (
        "cap/feedforward bound/effort limit rows: " + ", ".join(
            f"{PD_JOINT_NAMES[j]} {c[0]}/{c[1]}/{c[2]}"
            for j, c in enumerate(counts))
        if pd_track else
        "cap rows: " + ", ".join(f"{PD_JOINT_NAMES[j]} {c[0]}"
                                 for j, c in enumerate(counts)))
    return (f", arm PD {pd_setting} verified ({engagement}; {motion}; "
            f"velocity estimate "
            f"{'with hysteresis' if pd_hysteresis else 'default'}; "
            f"max |pd_tau| {max(c[3] for c in counts):.4f} Nm; {flags_words}; "
            f"gravity term one value per posture over {postures} postures on "
            f"every arm joint and the gripper{limiter}{motion_stop}); NEVER "
            "acceptance evidence")


pd_summary = ""
if pd and pd_arm:
    pd_summary = check_arm(rows)
elif pd:
    cap = pd_cap  # the run's: candidate A's own, or the ladder's
    q_col = f"q{pd_joint}"
    k_engage = None  # the engaging row (anchor at release)
    move_started = pd_fields["move_started"] == 1
    move_t0 = pd_fields["move_t0"]
    # x7_pd --step: dropped when its time came, not at rest on the anchor
    # (move_refused=2) or, with --lift-only, as not a lift then
    # (move_refused=3), and set at the engagement (taken, dropped, or not
    # yet decided when the run ended: move_t0 and move_amplitude recorded).
    step_dropped = False
    step_not_lift = False
    step_set = False
    # x7_pd --lift-only: the verdict's words (empty without the key)
    lift_words = ""
    if not pd_anchor_release:
        # Anchor at start: the first update anchors the reference at that
        # sample and adds no torque (JointPd).
        first = rows[0]
        assert float(first["pd_tau"]) == 0.0 \
            and first["pd_clamped"] == "0", (
                "row 0: the PD's first torque is not 0")
        anchor = float(first["pd_q_ref"])
        assert abs(anchor - float(first[q_col])) <= 1e-9, (
            f"row 0: the reference {anchor} is not that row's {q_col} "
            f"{first[q_col]} (the anchor)")
        assert float(first["pd_dq_ref"]) == 0.0 \
            and float(first["pd_v"]) == 0.0, (
                "row 0: a reference speed or a velocity estimate at the "
                "anchor")
        # The motion: started at the marker of a move run, kMoveDelayS
        # later, and never otherwise.
        if pd_motion == "move" and t_marker is not None:
            assert move_started, "a move run with a marker whose motion " \
                "never started"
            assert abs(move_t0 - (t_marker + WRIST_PD_MOVE_DELAY_S)) \
                <= PD_TIME_TOL, (
                f"the motion starts at {move_t0} s, not "
                f"{WRIST_PD_MOVE_DELAY_S:g} s after the marker at "
                f"{t_marker} s")
        else:
            assert not move_started and move_t0 == -1.0, (
                f"pd_summary reports a motion (move_started="
                f"{pd_fields['move_started']}, move_t0={move_t0}) in a "
                f"{pd_motion} run "
                f"{'without a marker' if t_marker is None else ''}")
        amplitude = pd_amplitude  # signed, from the header
        law_from = 0  # the law holds from the first row
        engagement = "anchor at start"
    else:
        # Anchor at release: the marker row's observer asks the PD to
        # engage, and the next sample (the engaging row) anchors it
        # (pd_release_engagement).
        engage_t = pd_fields["engage_t"]
        move_refused = pd_fields["move_refused"] == 1
        amplitude = pd_fields["move_amplitude"]  # signed, as started
        assert float(rows[0]["pd_v"]) == 0.0, (
            "row 0: a velocity estimate in the first update")
        k_marker, k_engage, engagement = pd_release_engagement(rows)
        # The motion: decided once, by the engaging row's observer, from
        # the anchor: started kMoveDelayS after the marker, or refused. The
        # step (x7_pd --step) is set or refused the same way, its delay
        # after the marker, and recorded in the same keys; once set, its
        # time and signed step are recorded, and JointPd's rest check
        # decides it when its time comes: taken (move_started=1) or dropped
        # as not at rest (move_refused=2) or, with --lift-only, as not a lift
        # then (move_refused=3), neither when the run ended before it
        # (recomputed from the rows below).
        what = "step" if pd_motion == "step" else "motion"
        step_dropped = pd_fields["move_refused"] == PD_STEP_NOT_AT_REST
        step_not_lift = pd_fields["move_refused"] == PD_STEP_NOT_A_LIFT
        assert not (move_started and move_refused), (
            f"pd_summary: the {what} both started (move_started=1) and was "
            "refused (move_refused=1)")
        step_set = pd_motion == "step" and not move_refused and (
            move_started or step_dropped or step_not_lift
            or move_t0 != -1.0)
        if pd_motion in ("hold", "track"):
            # (a track's own keys are the "# track_summary:" line's: the
            # move's stay at their no-motion values)
            assert not move_started and not move_refused, (
                f"pd_summary: a {pd_motion} run reports a motion "
                f"(move_started={pd_fields['move_started']}, move_refused="
                f"{pd_fields['move_refused']})")
        elif k_engage is not None:
            if pd_motion == "step":
                assert step_set or move_refused, (
                    "a step run whose PD engaged on a logged row neither set "
                    "nor refused its step (move_t0=-1, move_refused=0)")
            else:
                assert move_started or move_refused, (
                    f"a {pd_motion} run whose PD engaged on a logged row "
                    f"neither started nor refused its {what}")
        else:
            assert not move_started and not move_refused \
                and not step_set, (
                    "pd_summary: a motion decided (move_started="
                    f"{pd_fields['move_started']}, move_refused="
                    f"{pd_fields['move_refused']}, move_t0={move_t0}) "
                    "without an engaging row")
        if move_started or step_set:
            if pd_motion == "step":
                # Candidate A's step, signed: the joint's size either way.
                assert abs(abs(amplitude) - step_rad) <= PD_STEP_PRINT_TOL, (
                    f"pd_summary move_amplitude={amplitude}, candidate A's "
                    f"step is +-{step_rad:.9g} rad "
                    f"({math.degrees(step_rad):g} degrees)")
            assert abs(abs(amplitude) - pd_amplitude) <= 1e-12, (
                f"pd_summary move_amplitude={amplitude}, the header's "
                f"amplitude_rad is {pd_amplitude:g}")
            assert abs(move_t0 - (t_marker + pd_move_delay)) \
                <= PD_TIME_TOL, (
                f"the {what} starts at {move_t0} s, not "
                f"{pd_move_delay:g} s after the marker at {t_marker} s")
        elif pd_motion == "step" and move_refused:
            assert move_t0 == -1.0 and amplitude == 0.0, (
                "pd_summary: the step was refused at the engagement "
                f"(move_refused=1), but move_t0={move_t0} and "
                f"move_amplitude={amplitude} record a step set")
        else:
            assert move_t0 == -1.0 and amplitude == 0.0, (
                f"pd_summary: no motion started, but move_t0={move_t0} and "
                f"move_amplitude={amplitude}")
        if pd_lift_only:
            # x7_pd --lift-only: the "# pd_lift:" line (well formed, each
            # result lift_holds on its own values: above) against the
            # summary and the rows. Its sign is the step's (the summary's
            # move_amplitude's once set). At the engagement the lift is
            # evaluated in the engaging cycle, after the room (checked=0
            # when the room refused first or the PD never engaged on a row),
            # on the anchor's reading and that update's gravity term: the
            # engaging row's q1 and tau_request1 - pd_tau, within the rows'
            # print (PD_LIFT_Q_TOL, PD_LIFT_TAU_TOL: the logged doubles
            # decide, the rows only bound them). Not a lift there is the
            # refusal (move_refused=1), and a step set was a lift there. The
            # step's time is checked with the rest check below.
            lift_sign = pd_lift["sign"]
            lift_way = "positive" if lift_sign > 0 else "negative"
            if move_started or step_set:
                assert lift_sign == (1 if amplitude > 0.0 else -1), (
                    f"--pd: pd_lift sign={lift_sign:+d}, but the step set is "
                    f"move_amplitude={amplitude:+.9g}")
            if pd_lift["engage_checked"]:
                assert k_engage is not None, (
                    "--pd: pd_lift engage_checked=1, but the PD engaged on no "
                    "logged row (x7_pd evaluates the lift in the engaging "
                    "row's cycle)")
                r = rows[k_engage]
                row_q = float(r[q_col])
                row_g = (float(r[f"tau_request{pd_joint}"])
                         - float(r["pd_tau"]))
                assert abs(pd_lift["engage_q_rad"] - row_q) \
                    <= PD_LIFT_Q_TOL + PD_LIFT_EPS, (
                    f"--pd: pd_lift engage_q_rad={pd_lift_text['engage_q_rad']} "
                    f"is not the engaging row {k_engage}'s (t={r['t']}) "
                    f"{q_col} {r[q_col]} within its print ("
                    f"{PD_LIFT_Q_TOL:g} rad)")
                assert abs(pd_lift["engage_tau_g_nm"] - row_g) \
                    <= PD_LIFT_TAU_TOL + PD_LIFT_EPS, (
                    "--pd: pd_lift engage_tau_g_nm="
                    f"{pd_lift_text['engage_tau_g_nm']} is not the engaging row "
                    f"{k_engage}'s (t={r['t']}) gravity term "
                    f"tau_request{pd_joint} - pd_tau = "
                    f"{r[f'tau_request{pd_joint}']} - {r['pd_tau']} within "
                    f"their print ({PD_LIFT_TAU_TOL:g} Nm)")
                assert not (pd_lift["engage_lift"] and move_refused), (
                    "--pd: pd_lift engage_lift=1 (a lift at the engagement), "
                    "but the step was refused there (move_refused=1): x7_pd "
                    "evaluates the lift after the room, and a lift is not "
                    "refused")
                assert pd_lift["engage_lift"] or move_refused, (
                    "--pd: pd_lift engage_lift=0 (at the engagement "
                    f"engage_q_rad={pd_lift_text['engage_q_rad']} with "
                    f"engage_tau_g_nm={pd_lift_text['engage_tau_g_nm']} is not "
                    f"a lift for a {lift_way} step), but the step was not "
                    "refused there (move_refused="
                    f"{pd_fields['move_refused']}): x7_pd refuses it "
                    "(move_refused=1)")
            assert not step_set or (pd_lift["engage_checked"]
                                    and pd_lift["engage_lift"]), (
                f"--pd: {PD_LIFT_KEY}=1 and the step was set, but pd_lift "
                "says it was not a lift at the engagement (engage_checked="
                f"{int(pd_lift['engage_checked'])} engage_lift="
                f"{int(pd_lift['engage_lift'])}): x7_pd sets a step only "
                "after its lift there")
            # Not evaluated at the step's time: refused at the engagement,
            # or (below) dropped as not at rest or still pending at the end.
            if move_refused:
                assert not pd_lift["step_checked"], (
                    "--pd: pd_lift step_checked=1, but the step was refused "
                    "at the engagement (move_refused=1): it never had a "
                    "step's time")

            def lift_said(which, where, unevaluated):
                """The verdict's words on one decision, with the values it
                was made on (the logged ones)."""
                if not pd_lift[f"{which}_checked"]:
                    return f"not evaluated {unevaluated}"
                result = "a lift" if pd_lift[f"{which}_lift"] else "NOT a lift"
                return (f"{result} {where} (q{pd_joint} "
                        f"{math.degrees(pd_lift[f'{which}_q_rad']):+.1f} "
                        "degrees, gravity term "
                        f"{pd_lift[f'{which}_tau_g_nm']:+.4f} Nm)")
            step_time = "at the step's time"
            engage_said = lift_said("engage", "at the engaging row",
                                    "at the engagement")
            lift_words = (f"lift only: {engage_said}, "
                          f"{lift_said('step', step_time, step_time)}; ")
        # Every row up to and including the engaging one (every row, when
        # the PD never engaged on a logged row): no feedback, and the
        # reference is the row's own position. One row is held instead, the
        # runner's duplicate initial control time (arm/runner.hpp): the
        # very first read and the first fresh sample are both controlled at
        # t = 0, JointPd takes the second for a repeated sample and holds
        # its state and its output, so row 1 carries row 0's reference and
        # repeats row 0's request on every joint, whatever its own position
        # (the sitting of 2026-12-01, b7-pos-08: the operator was still
        # placing the arm). Only that row, and only at t = 0 on both.
        law_from = len(rows) if k_engage is None else k_engage
        check_unengaged_rows(rows, law_from, [(q_col, "", "pd_clamped", "")])
        anchor = (float(rows[k_engage][q_col]) if k_engage is not None
                  else None)
        if step_set:
            # x7_pd --step: JointPd's rest check, recomputed from the rows
            # (step_rest_candidates), against the outcome the summary
            # records. A taken step's deciding row is its first stepped row
            # when that row may be the deciding one (otherwise the
            # reference's timing is refused row by row below); a dropped
            # step's is one of the rows that may be it.
            rest_counts, rest_s = pd_table["candidate_a_step"][2:4]
            deciding = step_rest_candidates(
                rows, q_col, k_marker, k_engage, anchor, pd_move_delay,
                rest_counts, rest_s)

            def where(k):
                return f"row {k} (t={rows[k]['t']})"

            def counts_from_anchor(k):
                return round(abs(float(rows[k][q_col]) - anchor)
                             / ENCODER_COUNT_RAD)

            band_words = (f"within {rest_counts} "
                          f"count{'' if rest_counts == 1 else 's'} of the "
                          f"anchor's {rows[k_engage][q_col]}")

            def lift_off_row(k):
                """x7_pd --lift-only: why the "# pd_lift:" step values are
                not row k's reading and gravity term (q1, and tau_request1 -
                pd_tau: the deciding update's, JointPd's record) within the
                rows' print, or None when they are."""
                row_q = float(rows[k][q_col])
                row_g = (float(rows[k][f"tau_request{pd_joint}"])
                         - float(rows[k]["pd_tau"]))
                if abs(pd_lift["step_q_rad"] - row_q) \
                        > PD_LIFT_Q_TOL + PD_LIFT_EPS:
                    return (f"step_q_rad={pd_lift_text['step_q_rad']} is not "
                            f"{where(k)}'s {q_col} {rows[k][q_col]} within "
                            f"its print ({PD_LIFT_Q_TOL:g} rad)")
                if abs(pd_lift["step_tau_g_nm"] - row_g) \
                        > PD_LIFT_TAU_TOL + PD_LIFT_EPS:
                    return (f"step_tau_g_nm={pd_lift_text['step_tau_g_nm']} is "
                            f"not {where(k)}'s gravity term "
                            f"tau_request{pd_joint} - pd_tau = "
                            f"{rows[k][f'tau_request{pd_joint}']} - "
                            f"{rows[k]['pd_tau']} within their print "
                            f"({PD_LIFT_TAU_TOL:g} Nm)")
                return None

            if move_started:
                assert deciding, (
                    "pd_summary: the step taken (move_started=1), but no row "
                    f"is after its time (marker at {t_marker} s + "
                    f"{pd_move_delay:g} s)")
                k_step = next((k for k in range(k_engage + 1, len(rows))
                               if abs(float(rows[k]["pd_q_ref"]) - anchor)
                               > 1e-9), None)
                assert k_step is not None, (
                    "pd_summary: the step taken (move_started=1), but the "
                    f"reference stays at the anchor {anchor} on every row")
                for k_d, _, at_rest, culprit in deciding:
                    if k_d != k_step:
                        continue
                    assert culprit != -1 or at_rest is not False, (
                        "the step was taken (move_started=1) although the "
                        f"{rest_s:g} s before it reach back to the engaging "
                        f"{where(k_engage)}, whose reading is not watched "
                        f"(the step in force from {where(k_d)})")
                    assert at_rest is not False, (
                        "the step was taken (move_started=1) with a reading "
                        f"outside the rest band in the {rest_s:g} s before "
                        f"it: {where(culprit)} {q_col} "
                        f"{rows[culprit][q_col]} is "
                        f"{counts_from_anchor(culprit)} counts from the "
                        f"anchor's {rows[k_engage][q_col]} (the band: within "
                        f"{rest_counts} "
                        f"count{'' if rest_counts == 1 else 's'}; the step "
                        f"in force from {where(k_d)})")
                if pd_lift_only:
                    # taken: JointPd evaluated the lift in the deciding
                    # update (its first stepped row) and it held
                    assert pd_lift["step_checked"] and pd_lift["step_lift"], (
                        "--pd: the step was taken (move_started=1) with "
                        f"{PD_LIFT_KEY}=1, but pd_lift says step_checked="
                        f"{int(pd_lift['step_checked'])} step_lift="
                        f"{int(pd_lift['step_lift'])}: JointPd takes such a "
                        "step only when it lifts at the step's time")
                    off = lift_off_row(k_step)
                    assert off is None, (
                        f"--pd: pd_lift {off} (the deciding row: the step in "
                        "force from it)")
            elif step_dropped:
                assert deciding, (
                    "pd_summary: the step dropped as not at rest "
                    "(move_refused=2), but no row is after its time (marker "
                    f"at {t_marker} s + {pd_move_delay:g} s)")
                not_at_rest = [c for c in deciding if c[2] is not True]
                k_d = deciding[-1][0]
                assert not_at_rest, (
                    "the step was not taken (move_refused=2) although every "
                    f"reading of {q_col} in the {rest_s:g} s before the step "
                    f"time lay {band_words} (the deciding {where(k_d)})")
                # The deciding row, for the verdict (the console's "N counts
                # away at the step's time"): the first that may have dropped
                # it.
                k_decided = not_at_rest[0][0]
                dropped_counts = counts_from_anchor(k_decided)
                if pd_lift_only:
                    assert not pd_lift["step_checked"], (
                        "--pd: pd_lift step_checked=1, but the step was "
                        "dropped as not at rest (move_refused=2): JointPd "
                        "evaluates no lift then")
            elif step_not_lift:
                # x7_pd --lift-only, dropped as not a lift: JointPd's rest
                # check passed in the deciding update (replayed: it may
                # pass on a row that may be the deciding one, None counting
                # as within the stamps' or the print's rounding), the lift
                # was evaluated there on that row's reading and gravity
                # term and did not hold; the reference stays at the anchor
                # (the rows, below).
                assert deciding, (
                    "pd_summary: the step dropped as not a lift "
                    "(move_refused=3), but no row is after its time (marker "
                    f"at {t_marker} s + {pd_move_delay:g} s)")
                assert pd_lift["step_checked"] \
                    and not pd_lift["step_lift"], (
                        "--pd: the step was dropped as not a lift "
                        "(move_refused=3), but pd_lift says step_checked="
                        f"{int(pd_lift['step_checked'])} step_lift="
                        f"{int(pd_lift['step_lift'])}: such a step was "
                        "evaluated at its time and was not a lift")
                resting = [c for c in deciding if c[2] is not False]
                k_d, _, _, culprit = deciding[-1]
                assert resting, (
                    "the step was dropped as not a lift (move_refused=3), "
                    "but JointPd's rest check, replayed, fails on every row "
                    f"that may decide it (the last, {where(k_d)}: "
                    + (f"the {rest_s:g} s before it reach back to the "
                       "engaging row" if culprit == -1
                       else f"{where(culprit)} {q_col} "
                       f"{rows[culprit][q_col]} is "
                       f"{counts_from_anchor(culprit)} counts from the "
                       f"anchor's {rows[k_engage][q_col]}")
                    + "): a step not at rest is dropped as such "
                    "(move_refused=2), its lift not evaluated")
                offs = [(c[0], lift_off_row(c[0])) for c in resting]
                k_decided = next((k for k, off in offs if off is None), None)
                assert k_decided is not None, (
                    "--pd: pd_lift " + "; ".join(off for _, off in offs)
                    + " (the rows that may decide the step, at rest)")
            else:
                # set, and not yet decided when the run ended
                k_after = next((k for k, definite, _, _ in deciding
                                if definite), None)
                assert k_after is None, (
                    f"pd_summary: the step set for t={move_t0} s was neither "
                    "taken nor dropped (move_started=0, move_refused=0), "
                    f"but {where(k_after)} is after its time (the update "
                    "that decides it)")
                if pd_lift_only:
                    assert not pd_lift["step_checked"], (
                        "--pd: pd_lift step_checked=1, but the step was not "
                        "yet decided when the run ended (move_started=0, "
                        "move_refused=0)")
    # (a joint without --move declares no peak speed: its leg is never used,
    # a move being refused on it above)
    leg = (max(WRIST_PD_MIN_LEG_S,
               (15.0 / 8.0) * abs(amplitude) / pd_table["peak_speed"])
           if pd_table["peak_speed"] > 0.0 else WRIST_PD_MIN_LEG_S)
    move_end = move_t0 + 2.0 * leg

    def reference(t):
        """JointPd's reference at run time t: the anchor, or the
        minimum-jerk motion out and back."""
        if not move_started or t <= move_t0 or t >= move_end:
            return anchor, 0.0
        s = t - move_t0
        u = (s if s < leg else s - leg) / leg
        blend = u * u * u * (10.0 + u * (-15.0 + 6.0 * u))
        rate = 30.0 * u * u * (1.0 - u) * (1.0 - u) / leg
        if s < leg:
            return anchor + amplitude * blend, amplitude * rate
        return anchor + amplitude * (1.0 - blend), -amplitude * rate

    if anchor is not None:
        span_lo, span_hi = sorted((anchor, anchor + amplitude))
    # x7_pd --step: JointPd takes the step at the first update whose run
    # time is after the marker's plus the delay (JointPd::startStep, the
    # observer's marker_->t_released + delay), so the reference is the
    # anchor through that time and anchor + the summary's signed step from
    # the first row after it on, never back. Run times are differences of
    # feedback stamps (arm/runner.hpp), which the log prints to the
    # microsecond (the t column only to 0.1 ms): the row's time after the
    # marker's is its stamp less the marker row's. A row within the stamps'
    # rounding of the step time may be either, never a step back.
    step_row = None  # the first row the step is in force on
    if pd_motion == "step" and move_started:
        ft_marker = float(rows[k_marker]["feedback_time"])
        step_target = anchor + amplitude
        if pd_grid > 0.0:
            # --rest-on-grid: the stepped reference is at rest, so it is
            # the anchor plus a whole number of counts (JointPd rounds the
            # distance from the anchor, a reading, to the grid)
            step_target = anchor + pd_grid * round(amplitude / pd_grid)
    clamped_rows = 0
    max_tau = 0.0
    excursion = 0.0
    for k, r in enumerate(rows):
        t = float(r["t"])
        q = float(r[q_col])
        q_ref = float(r["pd_q_ref"])
        dq_ref = float(r["pd_dq_ref"])
        v = float(r["pd_v"])
        tau = float(r["pd_tau"])
        clamped = r["pd_clamped"] == "1"
        clamped_rows += clamped
        max_tau = max(max_tau, abs(tau))
        # The cap bounds the feedback torque, and a clamped update sits at
        # it.
        assert abs(tau) <= cap + PD_TAU_TOL, (
            f"row {k}: pd_tau {tau} above the {cap:g} Nm cap")
        if clamped:
            assert abs(abs(tau) - cap) <= PD_TAU_TOL, (
                f"row {k}: pd_clamped with pd_tau {tau}, not at the cap")
        if k < law_from:
            continue  # anchor at release: not engaged yet (checked above)
        excursion = max(excursion, abs(q_ref - anchor))
        # The reference: the anchor outside the motion, the declared
        # motion within it; with a step, the anchor before the step and
        # the stepped reference after it (its rate 0 throughout); a track's
        # by check_track below.
        if pd_motion == "track":
            pass
        elif pd_motion == "step":
            assert dq_ref == 0.0, (
                f"row {k} (t={t}): a reference speed {dq_ref} in a step run "
                "(the step's rate is 0)")
            at_anchor = abs(q_ref - anchor) <= 1e-9
            if not move_started:
                assert at_anchor, (
                    f"row {k} (t={t}): the reference {q_ref} is not the "
                    f"anchor {anchor} (the step was "
                    + ("refused" if move_refused
                       else "not taken: not at rest" if step_dropped
                       else "not taken: not a lift" if step_not_lift
                       else "not yet decided" if step_set
                       else "never set") + ")")
            else:
                stepped = abs(q_ref - step_target) <= PD_Q_TOL
                after = (float(r["feedback_time"]) - ft_marker
                         - pd_move_delay)
                if at_anchor and step_row is not None:
                    raise AssertionError(
                        f"row {k} (t={t}): the reference stepped back to "
                        f"the anchor {anchor} after the step (in force "
                        f"from row {step_row}, t={rows[step_row]['t']})")
                if after < -STAMP_TOL:
                    assert not stepped, (
                        f"row {k} (t={t}): the reference stepped to "
                        f"{q_ref} before the step time (marker at "
                        f"{t_marker} s + {pd_move_delay:g} s; this row is "
                        f"{-after:.6f} s before it)")
                    assert at_anchor, (
                        f"row {k} (t={t}): the reference {q_ref} is not "
                        f"the anchor {anchor} before the step")
                elif after > STAMP_TOL:
                    assert not (at_anchor and step_row is None), (
                        f"row {k} (t={t}): the reference did not step on "
                        f"the first row after the step time (marker at "
                        f"{t_marker} s + {pd_move_delay:g} s; this row is "
                        f"{after:.6f} s after it): still the anchor "
                        f"{anchor}")
                    assert stepped, (
                        f"row {k} (t={t}): the reference {q_ref} is not "
                        f"the anchor + the summary's step "
                        f"{amplitude:+.9g}"
                        f"{' on the encoder grid' if pd_grid > 0.0 else ''}"
                        f" = {step_target:.6f} after the step")
                else:
                    assert at_anchor or stepped, (
                        f"row {k} (t={t}): the reference {q_ref} is "
                        f"neither the anchor {anchor} nor the stepped "
                        f"{step_target:.6f} at the step time")
                if stepped and step_row is None:
                    step_row = k
        elif not move_started or t < move_t0 - PD_TIME_TOL \
                or t > move_end + PD_TIME_TOL:
            assert abs(q_ref - anchor) <= 1e-9 and dq_ref == 0.0, (
                f"row {k} (t={t}): the reference {q_ref} (speed {dq_ref}) "
                f"is not the anchor {anchor}")
        else:
            assert span_lo - PD_Q_TOL <= q_ref <= span_hi + PD_Q_TOL, (
                f"row {k}: the reference {q_ref} leaves "
                f"[{span_lo}, {span_hi}]")
            assert abs(dq_ref) <= pd_table["peak_speed"] + PD_Q_TOL, (
                f"row {k}: the reference speed {dq_ref} exceeds the peak")
            ref, dref = reference(t)
            assert abs(q_ref - ref) <= PD_PROFILE_TOL \
                and abs(dq_ref - dref) <= PD_PROFILE_TOL, (
                f"row {k} (t={t}): the reference {q_ref} (speed {dq_ref}) "
                f"is not the declared motion's {ref:.6f} ({dref:.6f})")
        # The law, from the row's own values: the gains ramp in over
        # ramp_s from the first update (t = 0; anchor at release: from the
        # engaging sample, engage_t), and the cap bounds the result;
        # pd_clamped says when it acted.
        if pd_anchor_release:
            ramp = min(1.0, max(0.0, (t - engage_t) / pd_table["ramp"]))
        else:
            ramp = min(1.0, t / pd_table["ramp"])
        raw = ramp * (level_kp * (q_ref - q) + level_kd * (dq_ref - v))
        expected_tau = min(cap, max(-cap, raw))
        assert abs(tau - expected_tau) <= PD_LAW_TOL, (
            f"row {k}: pd_tau {tau} is not the declared law's "
            f"{expected_tau:.4f}")
        if abs(raw) > cap + PD_LAW_TOL:
            assert clamped, f"row {k}: the cap acted, pd_clamped says not"
        elif abs(raw) < cap - PD_LAW_TOL:
            assert not clamped, (
                f"row {k}: pd_clamped, but the law is within the cap")
    if pd_motion == "move" and move_started \
            and float(rows[-1]["t"]) >= move_t0 + leg + PD_TIME_TOL:
        # The run passed the motion's far end: the reference got there.
        assert excursion >= abs(amplitude) - 1e-3, (
            f"the reference moved {excursion} rad, the motion is "
            f"{abs(amplitude):g} rad")
    # The summary against the rows: every update has its row, but one whose
    # command the arm refused (the run ends there, before the observer).
    updates = pd_fields["clamped_updates"]
    if reply and fields["end"] == "command_rejected":
        assert clamped_rows <= updates <= clamped_rows + 1, (
            f"pd_summary clamped_updates={updates}, {clamped_rows} clamped "
            "rows")
    else:
        assert updates == clamped_rows, (
            f"pd_summary clamped_updates={updates}, {clamped_rows} clamped "
            "rows")
    limiter = ""
    if pd_anchor_release:
        # The limiter on the PD joint (not the PD cap): its clamp and gate
        # flags, counted over the logged rows.
        for key, column in (("limiter_clamped_rows", "clamped"),
                            ("limiter_gated_rows", "gated")):
            flagged = sum(r[f"{column}{pd_joint}"] == "1" for r in rows)
            assert pd_fields[key] == flagged, (
                f"pd_summary {key}={pd_fields[key]}, {flagged} rows with "
                f"{column}{pd_joint}=1")
        limiter = (f"; limiter on joint {pd_joint}: "
                   f"{pd_fields['limiter_clamped_rows']} clamped rows, "
                   f"{pd_fields['limiter_gated_rows']} gated rows")
    if pd_motion == "step":
        # x7_pd --step, in the move's words.
        if move_started:
            # taken: in force from a row (the rest check above)
            assert step_row is not None, (
                "the step taken (move_started=1) is in force on no row")
            motion = (f"step of {amplitude:+g} rad at t={move_t0:g} s, in "
                      f"force from the row at t={rows[step_row]['t']} s")
        elif step_dropped:
            # dropped as not at rest: the deciding row's distance from the
            # anchor, as the console's line gives it
            motion = (f"step not taken (not at rest: {dropped_counts} "
                      f"count{'' if dropped_counts == 1 else 's'} away), "
                      f"decided at the row t={rows[k_decided]['t']} s, the "
                      f"step of {amplitude:+g} rad set for t={move_t0:g} s")
        elif step_not_lift:
            # dropped as not a lift (--lift-only): the values it was decided
            # on are lift_words'
            motion = (f"step not taken (not a lift at its time), decided at "
                      f"the row t={rows[k_decided]['t']} s, the step of "
                      f"{amplitude:+g} rad set for t={move_t0:g} s")
        elif step_set:
            motion = (f"step of {amplitude:+g} rad at t={move_t0:g} s, the "
                      "run ended before it")
        elif move_refused:
            # As for a move: why is not in the log.
            motion = "step refused"
        else:
            motion = "step never started"
    elif pd_motion == "track":
        # x7_pd --track: its rows and summary line recomputed.
        motion = check_track(
            rows, pd_joint, k_marker, k_engage, pd_fields["engage_t"],
            (level_kp, level_kd, cap, pd_table["ramp"]),
            reply and fields["end"] == "command_rejected",
            evaluation_window_s)
    elif move_started:
        motion = (f"move of {amplitude:+g} rad from t={move_t0:g} s, "
                  f"reference reached {excursion:.4f} rad")
    elif pd_motion == "hold":
        motion = "hold"
    elif pd_anchor_release and move_refused:
        # Why is not in the log (the limits are not logged): too little
        # room either way, or the anchor outside the soft limits.
        motion = "move refused"
    else:
        motion = "move never started"
    # The motion stop (the newest generation), against the rows: armed at
    # the engaging row.
    motion_stop = ""
    if pd_stop is not None:
        motion_stop = "; " + check_motion_stop(rows, k_engage, pd_stop)
    if pd_probe:
        # x7_pd --breakaway: zero gains, and the probe recomputed (both
        # legs of a two-direction run).
        probe = (check_probe_sequence if probe_legs == 2 else check_probe)(
            rows, k_engage, pd_motion_stopped)
        pd_summary = (
            f", {pd_table['name']} breakaway probe verified ({engagement}; "
            f"{probe}; zero gains: pd_tau 0 on every row"
            f"{limiter}{motion_stop}); NEVER acceptance evidence")
    else:
        pd_summary = (
            f", {pd_table['name']} PD {pd_setting} verified "
            f"({engagement}; "
            f"{motion}; velocity estimate "
            f"{'with hysteresis' if pd_hysteresis else 'default'}; "
            f"{'references at rest on the encoder grid; ' if pd_grid > 0.0 else ''}"
            f"{lift_words}"
            f"max |pd_tau| "
            f"{max_tau:.4f} Nm, cap {cap:g} Nm acted on {clamped_rows} rows"
            f"{limiter}{motion_stop}); NEVER acceptance evidence")

event_summary = f", {event_rows} operator events" if v2 else ""
mode_summary = (
    ", vendor-scale verified"
    if vendor
    else (
        ", demonstration verified"
        if demo
        else (", feel-check mode" if feel else "")
    )
)
if operator_end:
    mode_summary = (
        ", operator-ended run verified (ended "
        f"{float(rows[-1]['t']) - t_marker:.2f} s after the marker; NEVER "
        "acceptance evidence)")
if test_skip_replay:
    # (a test's switch: every check passed but the replay, which did not
    # run; no verdict, and an exit status no verdict has)
    print(f"arm-PD log checked WITHOUT the replay of its references "
          f"(--test-skip-replay): every other check passed; NOT a verdict"
          f"{pd_summary}")
    sys.exit(3)
print(
    f"{PD_LABELS[pd_run_mode] if pd else 'float'} log ok: {len(rows)} rows, "
    f"{len(expected)} columns, "
    f"{valid_seen} applied-valid{event_summary}{mode_summary}"
    f"{reply_summary}{pd_summary}"
)
