#pragma once

#include <cmath>

#include "rtctrl/model/joint_map.hpp"

// The CRANE-X7's shipped computed-torque tuning — ONE source of truth
// consumed by the hardware app, the sim twin, and the tests (tests link
// only the library; a copy in apps/ is how the shipped configuration
// once went untested). Every value was set by a logged hardware
// finding; see docs/theory/computed-torque.md ("what the hardware
// taught us") before changing any of them.
namespace rtctrl::arm::tuning {

// PD stiffness/damping [Nm/rad, Nms/rad]. Bounded above by the 50 ms
// PD low-pass: the loop crossover sqrt(Kp/J) must stay below the
// filter pole (Kp ~ 6 at the shoulder's J ~ 0.1 kg m^2 — NOT the 20 an
// ideal rigid sim tolerates).
inline constexpr double kKp = 6.0;
inline constexpr double kKd = 1.0;

// Slow integrator absorbing the ~1 Nm unmodeled friction the modest Kp
// cannot hide; the clamp bounds windup against the torque limits.
inline constexpr double kKi = 6.0;              // [Nm/(rad s)]
inline constexpr double kIntegralClampNm = 1.5;  // [Nm]

// PD-correction low-pass (removes loop gain at the ~13 Hz gear-train
// resonance; the smooth feedforward passes unfiltered).
inline constexpr double kPdFilterTau = 0.05;  // [s]

// Nominal control period — PracticalComputedTorque::setNominalDt (bounds the
// filter/integrator dt at 3x nominal). Matches
// hw::CraneX7::Options::control_cycle_s.
inline constexpr double kNominalDt = 0.01;  // [s]

// Damping gain of the pre-tracking settle phase (gravity comp + light
// filtered damping until quiescence).
inline constexpr double kSettleKd = 0.8;  // [Nms/rad]

// Per-joint PD scale: proximal joints take the full gains; distal
// joints, whose link-side inertia is a small fraction of the
// shoulder's, take a fraction to stay clear of backlash limit cycles.
// The forearm TWIST gets the smallest scale of all: the hand's mass
// sits nearly on its axis (J ~ 1e-3 kg m^2), and at 0.35 it rang at
// ~5 Hz (track5.csv log).
inline constexpr double kGainScale[model::kCanonicalDof] = {
    1.0, 1.0, 0.7, 0.7, 0.1, 0.3, 0.2, 0.2};


// One step of a joint's gain ladder for arm::JointPd: stiffness [Nm/rad]
// and damping [Nm s/rad], always chosen as a pair.
struct PdLevel {
  double kp;
  double kd;
};

// The wrist PD of the reply-paced 1 kHz loop (arm::JointPd on the wrist
// rotation joint; docs/records/near-1khz.md). One source for the app, the
// sim acceptance and the tests. The three levels ran on the arm on
// 2026-11-30; the velocity hysteresis was added after that sitting and ran
// on the wrist at all three levels the same day.
namespace wrist_pd {
// Canonical joint 6 (wrist rotation, DXL id 8): the bring-up rule's first
// motion.
inline constexpr int kJoint = 6;
// The gain ladder, softest first: stiffness [Nm/rad] and damping
// [Nm s/rad]. Level 1 is the stiffness the 100 Hz loop used on this joint
// (kKp * kGainScale[6]); level 3 is what K_P = 1000 s^-2, K_V = 50 s^-1
// (Oaki et al. 2026, the same servos at 1 kHz) give on a 5e-3 kg m^2 axis.
using Level = PdLevel;
inline constexpr Level kLevels[] = {{1.2, 0.10}, {2.5, 0.15}, {5.0, 0.25}};
inline constexpr int kLevelCount = 3;
// Bound on the feedback torque [Nm] (the gravity term is not capped).
inline constexpr double kTorqueCapNm = 0.5;
// Low-pass on the host velocity estimate [s].
inline constexpr double kVelocityFilterTau = 0.003;
// The optional velocity estimate (x7_pd --velocity-hysteresis; not the
// default, see below). A hysteresis in front of the velocity difference
// [rad], just over one encoder count (2 pi / 4096): the wrist encoder
// flickers by one count at
// rest, and at 1 kHz the damping term turned that into torque ripple of up
// to 0.19 Nm peak to peak at level 3 (wrist sitting of 2026-11-30). The
// main path of the estimate (3 ms) is blind inside that band, so the part
// the hysteresis holds back is differentiated behind its own, longer
// low-pass [s] and added: motion inside the band stays damped, and a
// flicker is smoothed about eight times more than by the main filter.
// Without that second path the simulated wrist settles its last count
// late or, with the heavy inertia and no friction, never. With it the
// ripple drops to about a fifth, but the simulated margin corner (twice
// the top gain with 5 ms of extra dead time, light inertia) no longer
// settles, which is why the default estimate stays as it ran on the arm
// (joint_pd_1khz_sim_test, docs/records/near-1khz.md).
inline constexpr double kVelocityHysteresis = 1.01 * 2.0 * M_PI / 4096.0;
inline constexpr double kVelocityResidualTau = 0.030;
// Gain ramp after the first sample [s].
inline constexpr double kRampS = 0.5;
// The reference motion: out and back [rad], peak reference speed [rad/s]
// (docs/hardware/bringup.md, first motion: about 0.3 rad at <= 0.5 rad/s).
inline constexpr double kMoveAmplitude = 0.3;
inline constexpr double kMovePeakSpeed = 0.5;
}  // namespace wrist_pd

// The elbow PD of the reply-paced 1 kHz loop (arm::JointPd on the elbow,
// every other joint floating; docs/records/near-1khz.md). Chosen in
// simulation after the gate-2 review; its gain ladder first ran on the arm
// on 2026-12-01.
namespace elbow_pd {
// Canonical joint 3 (the elbow, DXL id 5): the first gravity-loaded joint
// under the PD. Its link-side inertia is 0.028 to 0.031 kg m^2 over the
// posture range (the model's mass-matrix diagonal), its gravity torque up
// to 1.3 Nm.
inline constexpr int kJoint = 3;
// The gain ladder, softest first, as pairs. The 100 Hz loop's elbow gains
// (kKp, kKd times kGainScale[3]: 4.2 and 0.7) are NOT carried over:
//  * at 1 kHz the default velocity estimate turns one encoder count into a
//    pulse of 0.38 rad/s, so Kd = 0.7 gives 0.27 Nm per count against a
//    0.5 Nm cap. The budget here is 0.10 Nm per count, what the wrist ran
//    cleanly at its level 3: Kd <= 0.25.
//  * on the two-mass joint of apps/common/two_mass_arm.hpp, measured on
//    the link side, the damping gain that leaves a transmission mode
//    decaying is bounded by about 2 zeta omega (J_m + J_l); at the elbow's
//    inertia the 13 Hz gear mode (zeta 0.05) allows 0.29 to 0.66 and
//    Kd = 0.7 grows (joint_pd_elbow_sim_test).
//  * Kp is paired so that the rigid joint keeps a damping ratio of 0.34 to
//    0.54 without any friction over a reflected rotor inertia of 0.005 to
//    0.05 kg m^2 (Kd / (2 sqrt(Kp J))); lowering Kd alone would leave it
//    ringing.
// The price is a soft hold: 0.6 to 1.5 Nm/rad, so the steady error from
// friction and gravity-model error is larger than at the wrist.
inline constexpr PdLevel kLevels[] = {{0.6, 0.15}, {1.0, 0.20}, {1.5, 0.25}};
inline constexpr int kLevelCount = 3;
// Bound on the feedback torque [Nm] (the gravity term is not capped).
inline constexpr double kTorqueCapNm = 0.5;
// Candidate A: one stiffer setting OUTSIDE the ladder, with its own bound
// on the feedback torque, selected by name and never by a ladder index
// (owner's choice after the dry-friction screen, reviewer 2026-12-03;
// docs/records/near-1khz.md). The ladder cannot start a return against the
// elbow's friction: at 10 degrees its top level asks for 0.26 Nm, and the
// arm showed breakaway levels of 0.4 Nm and more. A asks for 1.4 Nm there
// and its cap passes 1.0 Nm. The price, accepted by the owner:
//  * a fast return (up to 1.6 rad/s on the screen's friction assumptions,
//    about 2 rad/s with easier sliding), against the motion stop's 2 rad/s
//    over 50 ms;
//  * no return at all where breakaway friction plus an opposing load reach
//    the cap;
//  * without friction the rigid joint is lightly damped (ratio 0.16 to
//    0.23 over the rotor inertia range, against the ladder's 0.34 to 0.54);
//  * the damping gain is the ladder's largest, so the ripple and
//    flexible-mode bounds above are unchanged, but a one-count toggle of
//    the encoder is answered with about 0.11 Nm.
// First run on the arm in sitting 9 (2026-12-03, the hands-off hold).
inline constexpr PdLevel kCandidateA = {8.0, 0.25};
inline constexpr double kCandidateATorqueCapNm = 1.0;
// Candidate A's reference step (JointPd::startStep; x7_pd --level A
// --step): the trial of its return without a hand in the measurement
// (owner's choice 2026-12-03; the reviewer asked that the let-go time and
// the angle of a release be observable, and a step has both in the log).
// 10 degrees is the displacement of the owner's acceptance figures; at it
// A asks for 1.4 Nm and the cap passes 1.0 Nm. The step comes
// kCandidateAStepDelayS after the release marker: after the hands-off
// hold's scored window (gain ramp 0.5 s, 0.5 s more, 6 s) with 1 s to
// spare. It needs the step's size plus kCandidateAStepClearanceRad of room
// to the joint's soft limit on its side: the return overshot by up to 5.6
// degrees in simulation. First run on the arm in sitting 10 (2026-12-04).
inline constexpr double kCandidateAStepRad = 0.174532925199432958;  // 10 deg
inline constexpr double kCandidateAStepDelayS = 8.0;
inline constexpr double kCandidateAStepClearanceRad = 0.174532925199432958;
// The step is taken only from rest on the anchor (JointPd::startStep's
// rest check; reviewer, 2026-12-03): every reading of the
// kCandidateAStepRestS seconds before it within kCandidateAStepRestCounts
// encoder counts of the anchor's, the band the hands-off hold is scored
// with. Otherwise it is dropped and the run stays a hold. The band in rad
// is (kCandidateAStepRestCounts + 0.5) encoder counts: readings differ
// from the anchor by whole counts.
inline constexpr int kCandidateAStepRestCounts = 1;
inline constexpr double kCandidateAStepRestS = 0.5;
// Candidate A following a recorded motion (JointPd::startTrack; x7_pd
// --level A --track): a home move in current mode from the release
// posture to the motion's first frame, an arrival check, then the motion,
// with a feedforward outside the feedback cap (the owner's decisions and
// the reviewer's reading of 2026-12-04). First run on the arm in sitting
// 11 (2026-12-04, the elbow alone).
//  * The home move starts kTrackStartDelayS after the release marker (the
//    gain ramp and time to take the hands off) and keeps both a peak speed
//    (x7_follow's) and a peak acceleration; then kTrackHomeRestS at rest.
//  * The motion starts only if, in every update of the rest's last
//    kTrackArrivalDwellS, the elbow reads within kTrackArrivalTolRad of
//    the first frame and its velocity estimate stays under
//    kTrackArrivalSpeed. The estimate is a 3 ms low-pass of the encoder's
//    differences: one count of flicker alone reads 0.38 rad/s, so this
//    bound tells a joint in transit from one at rest and no more; the
//    position kept over the whole dwell is what shows rest.
//  * A joint more than kTrackLossErrorRad off its moving reference for
//    kTrackLossTimeS ends the track in a powered hold where the arm is
//    (the owner's choice: gross loss only).
//  * The feedforward: the chain model's dynamic term, a rotor inertia on
//    the reference's acceleration and a friction level on its direction,
//    bounded by kTrackFfLimitNm; and feedback, bias and feedforward
//    together by kTrackEffortLimitNm. The friction level is the SLIDING
//    friction: the term acts while the reference moves. It was 0.5 Nm in
//    sitting 11's run (from breakaway figures: 0.48 Nm in the arm's
//    position-mode log, 0.4 to 0.9 Nm in the probe); that run read about
//    0.18 Nm of sliding friction, with the elbow some 2 degrees ahead of
//    its reference and thrown about 8 degrees to and fro where the
//    reference nearly pauses and the term reverses with its speed. Hence
//    0.2 Nm (the owner's decision of 2026-12-04, after that run). With the largest
//    gravity torque on this joint (1.32 Nm along the taught motion) that
//    leaves 1.2 Nm to the 4.0 Nm effort limit.
inline constexpr double kTrackStartDelayS = 3.0;
inline constexpr double kTrackHomePeakSpeed = 0.25;  // [rad/s]
inline constexpr double kTrackHomePeakAccel = 1.0;   // [rad/s^2]
inline constexpr double kTrackHomeRestS = 1.0;
inline constexpr double kTrackArrivalDwellS = 0.5;
inline constexpr double kTrackArrivalTolRad = 0.0872664625997164788;  // 5 deg
inline constexpr double kTrackArrivalSpeed = 0.5;  // [rad/s]
inline constexpr double kTrackLossErrorRad = 0.349065850398865915;  // 20 deg
inline constexpr double kTrackLossTimeS = 0.5;
// The stall watch, with every arm joint under the PD (x7_pd --joint all)
// only: on the way to the first posture and during the motion (a dwell
// on one frame included), a joint whose feedback stays at its cap for
// kTrackStallTimeS without its reading travelling kTrackStallProgressRad in
// the direction the capped feedback pushes ends the track in the same
// powered hold. (That travel is not the error shrinking: a reference that
// moves faster can leave the joint farther off while it travels.) It is
// for the joint the loss watch cannot see: the tilt's column of the taught
// motion spans 19 degrees, so a tilt that stands never gets 20 degrees
// off, and in simulation the motion ended DONE with the tilt's feedback at
// its cap for 4.4 s (the reviewer's finding on the all-joint design,
// 2026-12-09). The figures are initial settings, between that and what
// the arm has shown: in the twelve track logs of sittings 11 to 18 the cap acted in one run
// only, for 0.64 s (the tilt at the table's gains, sitting 14), and never
// with the gains of sitting 18; in the healthy all-joint simulations it
// never acts. A single joint's track runs without this watch, as it was
// qualified.
inline constexpr double kTrackStallTimeS = 1.0;
inline constexpr double kTrackStallProgressRad = 0.00872664625997164788;  // 0.5 deg
inline constexpr double kTrackFfFrictionNm = 0.2;
inline constexpr double kTrackFfRotor = 0.02;  // [kg m^2]
inline constexpr double kTrackFfLimitNm = 1.0;
inline constexpr double kTrackEffortLimitNm = 1.5;
// The run around the track (x7_pd --track). A track run has no stop on
// position (the owner's decision of 2026-12-04: the error cannot be known
// before a run, and going on with an error is safer than a sudden stop);
// its motion stop is on speed alone, the 50 ms mean of any arm joint,
// kTrackSpeedStopRadS unless --speed-stop sets another one within
// [kTrackSpeedStopMinRadS, kTrackSpeedStopMaxRadS]. The upper bound was
// the default itself until 2026-12-10 (the owner's decision after the
// pushed runs of sitting 21, where a joint let go at its feedback cap came
// back at 2 rad/s: a stop above the default, for a run that is pushed by
// hand). The motion is refused before any bus contact
// when the elbow's column comes within kTrackClearanceRad of a soft limit
// or its reference speed exceeds half the speed stop, and at the release
// marker when the home move, the rest, the motion and kTrackTailS do not
// fit in the evaluation window.
inline constexpr double kTrackSpeedStopRadS = 4.0;
inline constexpr double kTrackSpeedStopMinRadS = 0.5;
inline constexpr double kTrackSpeedStopMaxRadS = 6.0;
inline constexpr double kTrackClearanceRad = 0.174532925199432958;  // 10 deg
inline constexpr double kTrackTailS = 1.0;
// Low-pass on the host velocity estimate [s]: the default estimate, as on
// the wrist. The velocity hysteresis is not offered at this joint's ladder
// levels; with candidate A it is offered on every joint
// (arm_pd::kVelocityHysteresis).
inline constexpr double kVelocityFilterTau = 0.003;
// Gain ramp after the engaging sample [s].
inline constexpr double kRampS = 0.5;
// The reference motion: out and back [rad], peak reference speed [rad/s].
// Smaller and slower than the wrist's: the forearm and hand move with it.
inline constexpr double kMoveAmplitude = 0.2;
inline constexpr double kMovePeakSpeed = 0.3;
}  // namespace elbow_pd

// Candidate A and the track on EVERY arm joint (x7_pd --joint NAME --level A,
// with a hold, --step or --track; arm::JointPd on one joint, the others
// floating): one row per canonical arm joint 0..6, indexed by it (the
// gripper, 7, is not offered). The elbow's row is elbow_pd's own figures,
// referenced. Every other row is a FIRST figure borrowed from the elbow or
// the wrist, screened in the rigid tracking simulation
// (tests/integration/joint_track_sim_test.cpp). Every row has since run on
// the arm (sittings 13 to 21, 2026-12-07 to 2026-12-10), and the rows are
// kept as they were: the recorded commands give their own figures as --gains
// on top of them. The figures those sittings arrived at for the all-joint
// track are kAllJointTrack, below.
// Everything else of candidate A and of the track is SHARED by every joint
// and stays in elbow_pd, where it was chosen: the step's delay, clearance and
// rest check (kCandidateAStepDelayS, kCandidateAStepClearanceRad,
// kCandidateAStepRest*; its SIZE is the row's, step_rad), the velocity
// filter (kVelocityFilterTau), the gain ramp (kRampS) and every
// procedure setting of the track (kTrackStartDelayS, kTrackHome*,
// kTrackArrival*, kTrackLoss*, kTrackSpeedStop*, kTrackClearanceRad,
// kTrackTailS).
namespace arm_pd {
// The optional velocity estimate with candidate A, on every arm joint
// (x7_pd --level A --velocity-hysteresis): the wrist ladder's hysteresis
// and residual path, unchanged (wrist_pd explains both; every arm joint's
// encoder has the same count). Not the default. Offered since 2026-12-07:
// in the shoulder pan's first hold under candidate A the reading moved
// over three counts, with feedback kicks of 0.1 Nm from one-count flips
// (docs/records/near-1khz.md).
inline constexpr double kVelocityHysteresis = wrist_pd::kVelocityHysteresis;
inline constexpr double kVelocityResidualTau = wrist_pd::kVelocityResidualTau;

// x7_pd --level A --rest-on-grid: the encoder's resolution [rad], one
// count of 2 pi / 4096, as the grid for references at rest
// (JointPd::setReferenceGrid). Offered since 2026-12-08, after the
// shoulder pan's two steps of sitting 14: with the hysteresis the pan held
// quietly while its reference was the release reading, and swung over
// three counts at 6 Hz after each 5 degree step, whose reference lies
// between two readings (5 degrees are 56.889 counts).
inline constexpr double kReferenceGrid = 2.0 * M_PI / 4096.0;
struct Joint {
  int joint;  // canonical arm joint, 0..6: the row's own index
  // Candidate A: stiffness [Nm/rad] and damping [Nm s/rad], and its bound on
  // the feedback torque [Nm] (the gravity term is not capped).
  PdLevel candidate_a;
  double candidate_a_cap_nm;
  // The track's feedforward: its friction level [Nm] on the reference's
  // direction, its rotor inertia [kg m^2] on the reference's acceleration and
  // its bound [Nm]; and the bound on feedback, bias and feedforward together
  // [Nm] (elbow_pd's kTrack* comment explains each).
  double track_ff_friction_nm;
  double track_ff_rotor;
  double track_ff_limit_nm;
  double track_effort_limit_nm;
  // Candidate A's reference step [rad] (x7_pd --step). The elbow's 10
  // degrees on the elbow and the shoulder tilt. 5 degrees on the three
  // small joints: with their inertia (a rotor of 0.005 kg m^2 and next to
  // no link) and little friction, the simulated 10 degree step reaches 2.0
  // to 2.2 rad/s averaged over 50 ms, above the motion stop's 2 rad/s; the
  // 5 degree step stays at 1.1 rad/s or below (joint_track_sim_test.cpp,
  // [joint_step], 2026-12-04). 5 degrees on the shoulder pan and the
  // upper-arm twist too (2026-12-07): their axes are close to parallel on
  // the taught posture, and with the floating one of the two as loose as
  // the arm's small joints read in sitting 13, the 10 degree step of the
  // twist reaches 2.0 to 2.5 rad/s (the pan recoils), and the pan's 1.4
  // to 1.9 rad/s with the floating twist thrown 9 degrees at up to 1.7
  // rad/s; with 5 degrees both stay at 1.2 rad/s or below.
  double step_rad;
};
// 5 degrees [rad]: the reference step of every joint but the shoulder tilt
// and the elbow.
inline constexpr double kSmallStepRad = 0.0872664625997164788;
inline constexpr int kJointCount = 7;
inline constexpr Joint kJoints[kJointCount] = {
    // 0: shoulder pan (DXL id 2)
    {0, {8.0, 0.25}, 1.0, 0.1, 0.02, 1.0, 1.5, kSmallStepRad},
    // 1: shoulder tilt (DXL id 3). The friction level is the elbow's: at
    // 0.4 Nm the simulated joint with little friction is pushed up to 7.6
    // degrees off, its feedback at the cap.
    {1, {8.0, 0.25}, 1.0, 0.2, 0.02, 1.0, 1.5, elbow_pd::kCandidateAStepRad},
    // 2: upper-arm twist (DXL id 4)
    {2, {8.0, 0.25}, 1.0, 0.1, 0.02, 1.0, 1.5, kSmallStepRad},
    // 3: the elbow (DXL id 5): elbow_pd's
    {elbow_pd::kJoint, elbow_pd::kCandidateA, elbow_pd::kCandidateATorqueCapNm,
     elbow_pd::kTrackFfFrictionNm, elbow_pd::kTrackFfRotor,
     elbow_pd::kTrackFfLimitNm, elbow_pd::kTrackEffortLimitNm,
     elbow_pd::kCandidateAStepRad},
    // 4: forearm twist (DXL id 6)
    {4, {5.0, 0.25}, 0.5, 0.05, 0.01, 0.5, 1.0, kSmallStepRad},
    // 5: wrist flex (DXL id 7)
    {5, {5.0, 0.25}, 0.5, 0.05, 0.01, 0.5, 1.0, kSmallStepRad},
    // 6: wrist rotation (DXL id 8)
    {6, {5.0, 0.25}, 0.5, 0.05, 0.01, 0.5, 1.0, kSmallStepRad},
};

// The all-joint track as last run on the arm (x7_pd --joint all --level A
// --track, run B4 of sitting 20 and its three repeats in sittings 20 and 21,
// 2026-12-10; docs/hardware/near-1khz.md has the command and the results):
// kJoints with those runs' --gains applied, one row per canonical arm joint.
// The rotor inertia, the feedforward bound and the step are kJoints' (the
// option does not offer the first two, and the all-joint mode takes no
// step). The friction levels belong to that arm and that motion.
// A RECORD for callers of the library: x7_pd does not read these rows (its
// --level A is kJoints, and a run's own figures are its --gains), so no run
// changes with them. tests/unit/pd_gains_option_test.cpp keeps them equal to
// the recorded command.
inline constexpr Joint kAllJointTrack[kJointCount] = {
    // 0: shoulder pan: kd=0.375, ff_friction=0.03
    {0, {8.0, 0.375}, 1.0, 0.03, 0.02, 1.0, 1.5, kSmallStepRad},
    // 1: shoulder tilt: kp=12, kd=0.5, cap=2, effort=2.5, ff_friction=0.45
    {1, {12.0, 0.5}, 2.0, 0.45, 0.02, 1.0, 2.5, elbow_pd::kCandidateAStepRad},
    // 2: upper-arm twist: kd=0.3125, ff_friction=0.03
    {2, {8.0, 0.3125}, 1.0, 0.03, 0.02, 1.0, 1.5, kSmallStepRad},
    // 3: elbow: ff_friction=0.3
    {3, {8.0, 0.25}, 1.0, 0.3, 0.02, 1.0, 1.5, elbow_pd::kCandidateAStepRad},
    // 4: forearm twist: ff_friction=0.02
    {4, {5.0, 0.25}, 0.5, 0.02, 0.01, 0.5, 1.0, kSmallStepRad},
    // 5: wrist flex: ff_friction=0.08
    {5, {5.0, 0.25}, 0.5, 0.08, 0.01, 0.5, 1.0, kSmallStepRad},
    // 6: wrist rotation: ff_friction=0.02
    {6, {5.0, 0.25}, 0.5, 0.02, 0.01, 0.5, 1.0, kSmallStepRad},
};
// Those runs' other two settings: the velocity estimate with the hysteresis
// (--velocity-hysteresis: kVelocityHysteresis, kVelocityResidualTau) and the
// motion stop's speed limit [rad/s] (--speed-stop 2).
inline constexpr bool kAllJointTrackVelocityHysteresis = true;
inline constexpr double kAllJointTrackSpeedStopRadS = 2.0;

// x7_pd --level A --gains KEY=VALUE[,KEY=VALUE...]: candidate A's figures set
// for one run (the joint then runs with its own gains). These are the BOUNDS
// OF THE OPTION, per arm joint: a safety gate on what may be typed for a run,
// NOT recommendations and NOT a tuning (candidate A's figures are kJoints').
// A value outside its bounds is refused before any bus contact. Every bound
// is inclusive. Offered since 2026-12-08, after sitting 14: in the shoulder
// pan's swing at rest the damping term supplied the larger part of the
// feedback, and the shoulder tilt stood still through its taught motion
// with 8 Nm/rad and 1 Nm in a loaded posture (docs/records/near-1khz.md).
//  * kp [Nm/rad] and kd [Nm s/rad]: candidate A's stiffness and damping;
//  * cap [Nm]: the bound on the PD's feedback torque;
//  * ff_friction [Nm]: the track feedforward's friction level (--track only);
//  * effort [Nm]: the track's bound on feedback and feedforward together
//    (track_effort_limit_nm, --track only), at most effort_max_nm and never
//    below the cap in force;
//  * ff_lift and ff_lower [-]: the friction level's share of the joint's
//    gravity term while the reference lifts and while it lowers
//    (JointPd::TrackFeedforward's load_lift and load_lower; --track only),
//    0 to ff_load_max where ff_load_offered, the four large joints, and not
//    offered on the three small ones. Offered since 2026-12-09 for the
//    shoulder tilt, whose resistance grows with the load it carries
//    (docs/records/near-1khz.md). kJoints has no such share: without the
//    keys both are 0 and the level is the row's.
// The track's rotor inertia and feedforward bound, the step's size and every
// shared setting are not offered.
struct GainLimits {
  double kp_min, kp_max;
  double kd_min, kd_max;
  double cap_min_nm, cap_max_nm;
  double ff_friction_min_nm, ff_friction_max_nm;
  double effort_max_nm;
  bool ff_load_offered;  // ff_lift and ff_lower offered on the joint
  double ff_load_max;    // their largest value [-] (the smallest is 0)
};
// The four large joints (shoulder pan, shoulder tilt, upper-arm twist, the
// elbow) and the three small ones (forearm twist, wrist flex, wrist
// rotation).
inline constexpr GainLimits kLargeJointGainLimits = {
    1.0, 40.0, 0.05, 1.0, 0.1, 3.0, 0.0, 1.0, 4.0, true, 0.6};
inline constexpr GainLimits kSmallJointGainLimits = {
    1.0, 20.0, 0.05, 0.5, 0.1, 1.0, 0.0, 0.2, 1.5, false, 0.0};
// Indexed by the canonical arm joint, as kJoints.
inline constexpr GainLimits kGainLimits[kJointCount] = {
    kLargeJointGainLimits, kLargeJointGainLimits, kLargeJointGainLimits,
    kLargeJointGainLimits, kSmallJointGainLimits, kSmallJointGainLimits,
    kSmallJointGainLimits};
}  // namespace arm_pd

}  // namespace rtctrl::arm::tuning
