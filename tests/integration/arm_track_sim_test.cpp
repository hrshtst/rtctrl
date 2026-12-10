// All seven arm joints (canonical 0..6) follow one motion together on
// JointPd's track (startTrack) at 1 kHz in the simulator, each with its own
// gains, cap, feedforward and effort limit; the gripper (7) is never
// enabled and keeps gravity compensation alone. Evidence for an all-joint
// track mode, with the real JointPd set up as x7_pd sets up a one-joint
// track (float_app.cpp: configurePd, trackOptions): deferred engagement at
// the release marker, elbow_pd's velocity filter and gain ramp, candidate
// A's velocity hysteresis with its residual path (arm_pd), the chain
// model's feedforward, and elbow_pd::kTrack* for the start delay, the home
// move, the rest, the arrival and the loss. The motion goes through
// SplineTrajectory, the reference interface the app uses.
//
// The simulated arm is joint_track_sim_test's (its harness copied here, as
// each of these files carries its own): dry friction with sticking, one
// cycle of dead time, whole encoder counts and feedback gaps. Here every
// arm joint is controlled, so none borrows the simulator's numeric damping
// (the gripper keeps it), and each arm joint has its own breakaway and
// sliding friction and its own rotor inertia; the shoulder tilt can carry
// friction that follows its gravity load (joint_track_sim_test's
// tiltPlant).
//
// The cases tagged [arm_track] use a motion made here and run under ctest.
// The hidden case ([.][arm_track_taught]) takes the operator's taught
// motion, private data, from RTCTRL_TRACK_REFERENCE (a .zvs) and returns
// without it. It prints one block per run, every line beginning
// "arm track |", and asserts only that every figure stayed finite and that
// every joint stayed within its feedforward bound and its effort limit.
//
//   RTCTRL_ARM_TRACK_RUN=key   one run of the hidden case (one per
//                              process): a-nominal, a-x0.5, a-x1.5, a-free,
//                              a-rotor0.005, a-rotor0.05, b, c, d-i, d-ii,
//                              d-iii, d-iv; unset runs them all in turn
//
// Three study knobs of the hidden case; with any of them set the run is a
// study (the expectations are not checked) and an "arm rate |" block
// follows each run's "arm track |" block:
//
//   RTCTRL_ARM_TRACK_PERIOD_MS=ms     the control period (default 1): see
//                                     ArmScenario::period_s for what
//                                     follows it and what does not
//   RTCTRL_ARM_TRACK_GAPS=none        no feedback gaps (default: the
//                                     seeded gaps, per cycle)
//   RTCTRL_ARM_TRACK_GAIN_SCALE=KP,KD every arm joint's kp and kd times
//                                     these (the caps unchanged)
//
// The hidden case [.][arm_track_push] runs one of the taught runs
// (RTCTRL_ARM_TRACK_RUN, default f-0.3) twice in one process: as it is,
// then with one push at the hand (a force at crane_x7_tcp_link's origin
// in a fixed world direction, LinkForceSpec's raised-cosine profile), and
// prints the pushed run against the unpushed one, every line beginning
// "arm push |" (PushArm says how the force is applied):
//
//   RTCTRL_ARM_PUSH=WHEN,DIRECTION,NEWTONS,RISE_S,HOLD_S,FALL_S
//     WHEN       m1 (the hold centred on the pan's fastest reference
//                speed in the motion), m2 (... on the elbow's fastest
//                while the pan's is under a quarter of its peak), r (the
//                onset 1 s after the motion's end, the track done), h
//                (the hold centred on the home move's middle), or tSECONDS
//                (the onset at that run time)
//     DIRECTION  side (horizontal, perpendicular to the reach from the pan
//                axis to the hand at the onset, toward a positive pan),
//                down, up, in (horizontal, along the reach toward the pan
//                axis); -side and the like: the opposite way
//     WHEN also  eSECONDS (after the release marker, run time 0.5 s) and
//                xSECONDS (into the motion, from the unpushed run's start)
//   RTCTRL_ARM_PUSH2=WHEN,DIRECTION,NEWTONS,RISE_S,HOLD_S,FALL_S
//     a second push in the same run, after the first's force has ended;
//     WHEN as above or aSECONDS (after the first push's force ends); each
//     push gets its own lines, over its onset up to the next push's
//   RTCTRL_ARM_HOLD=1  no track: the planned hold (x7_pd --joint all
//                      --level A --velocity-hysteresis, holdSet()) in the
//                      upright release posture on the run's plant, with
//                      the hold's motion stop (30 degrees, 2 rad/s); the
//                      run ends 5 s after the last push's force (WHEN e, t
//                      or a only)
//   RTCTRL_ARM_PUSH_DUMP=path  both runs' updates as CSV (for a check of
//                              the reversals against tools/pd_osc.py)
// Unset, it prints the unpushed run, the chosen times and the hand's
// stiffness from kp and the Jacobian, and pushes nothing. Each push adds a
// "more" line (printPushMore): the hand's travel as an operator sees it and
// the motion's own, and each of the hold's two stops taken apart.

#include <catch2/catch_test_macros.hpp>

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <deque>
#include <limits>
#include <memory>
#include <string>
#include <utility>
#include <vector>

#include "common/gap_arm.hpp"
#include "common/lagged_arm.hpp"
#include "gravity/motion_envelope.hpp"
#include "rtctrl/arm/crane_x7_tuning.hpp"
#include "rtctrl/arm/gravity_comp.hpp"
#include "rtctrl/arm/joint_pd.hpp"
#include "rtctrl/arm/runner.hpp"
#include "rtctrl/arm/sim_arm.hpp"
#include "rtctrl/model/chain_model.hpp"
#include "rtctrl/model/joint_map.hpp"
#include "rtctrl/model/link_force.hpp"
#include "rtctrl/model/spline_trajectory.hpp"
#include "rtctrl/model/zvs_trajectory.hpp"

using rtctrl::arm::CommandReceipt;
using rtctrl::arm::CommandSnapshot;
using rtctrl::arm::ControlMode;
using rtctrl::arm::CycleObserver;
using rtctrl::arm::GravityComp;
using rtctrl::arm::JointCommand;
using rtctrl::arm::JointPd;
using rtctrl::arm::JointState;
using rtctrl::arm::RunEnd;
using rtctrl::arm::RunReport;
using rtctrl::arm::SimArm;
using rtctrl::model::ChainModel;
using rtctrl::model::JointMap;
using rtctrl::model::kCanonicalDof;
using rtctrl::model::SplineTrajectory;
using rtctrl::model::ZVector;
using x7::gravity::MotionEnvelope;
namespace elbow = rtctrl::arm::tuning::elbow_pd;
namespace arm_pd = rtctrl::arm::tuning::arm_pd;
using State = JointPd::TrackState;

namespace {

constexpr double kRadToDeg = 180.0 / M_PI;
constexpr double kDegToRad = M_PI / 180.0;
constexpr double kCount = 2.0 * M_PI / 4096.0;  // one encoder count [rad]
constexpr const char* kModelPath = "models/crane_x7/crane_x7.ztk";
constexpr const char* kHandLink = "crane_x7_gripper_base_link";
constexpr int kArmJoints = 7;  // canonical 0..6
constexpr int kGripper = 7;
constexpr int kPan = 0;
constexpr int kTilt = 1;
constexpr int kElbow = 3;
constexpr double kVelTau = 0.12;  // LaggedArm's servo-style dq lag [s]
constexpr double kEngageS = 0.5;  // the "release marker"
// The gripper's rotor inertia in the plant [kg m^2]: joint_track_sim_test's
// value for every joint it does not track.
constexpr double kGripperRotor = 0.05;
constexpr double kMotionStop = 2.0;  // [rad/s] over 50 ms (the app's)
constexpr double kTailS = 2.0;  // watched after the track's last change of
                                // state
const char* const kJointNames[kArmJoints] = {
    "pan", "tilt", "twist", "elbow", "fa-twist", "w-flex", "w-rot"};
// The push's link (the hidden case [arm_track_push]): its origin is where
// the force acts and the hand's displacement is measured.
constexpr const char* kPushLink = "crane_x7_tcp_link";
// The plant's effort limits on the arm joints (SimArm::Options' defaults)
// [Nm]: a push run raises them (ArmScenario::effort_headroom) and counts
// the commands above them (ArmResult::cmd_over_plant).
constexpr double kPlantEffort[kArmJoints] = {10.0, 10.0, 4.0, 4.0,
                                             4.0,  4.0,  4.0};
// The longest lever from an arm joint's axis to the push's point the
// headroom allows for [m] (the arm reaches about 0.6 m).
constexpr double kPushLeverM = 1.0;
// pd_osc.py's reversal: the error (reading less reference) turns back by
// this many encoder counts; its rings flag while a track moves: this many
// in a sampled second.
constexpr double kReversalCounts = 3.0;
constexpr int kTrackRingReversals = 12;

using Arm7 = std::array<double, kArmJoints>;
using Posture = std::array<double, kCanonicalDof>;  // canonical 8 [rad]

MotionEnvelope::Limits unlimited() {
  MotionEnvelope::Limits l;
  l.displacement_rad = 1e9;
  l.speed_rad_s = 1e9;
  return l;
}

// ------------------------------------------------------------ controller

// One arm joint's controller figures: gains [Nm/rad, Nm s/rad], the cap on
// the feedback [Nm], the feedforward's friction level [Nm], rotor inertia
// [kg m^2] and bound [Nm], and the limit on feedback plus feedforward [Nm].
// The friction level's load shares are 0 on every joint.
struct JointSet {
  double kp = 0.0, kd = 0.0, cap = 0.0;
  double ff_friction = 0.0;
  double ff_rotor = 0.0;
  double ff_limit = 0.0;
  double effort_limit = 0.0;
};

struct ArmSet {
  std::string name;
  std::array<JointSet, kArmJoints> joint{};
};

// The proposed set: the gains, caps, friction levels and effort limits
// below, the rotor inertia and the feedforward's bound from arm_pd::kJoints.
ArmSet proposedSet() {
  struct Row {
    double kp, kd, cap, friction, effort;
  };
  const Row rows[kArmJoints] = {
      {8.0, 0.375, 1.0, 0.1, 1.5},    // 0 pan
      {12.0, 0.5, 2.0, 0.2, 2.5},     // 1 tilt
      {8.0, 0.3125, 1.0, 0.1, 1.5},   // 2 upper-arm twist
      {8.0, 0.25, 1.0, 0.2, 1.5},     // 3 elbow
      {5.0, 0.25, 0.5, 0.02, 1.0},    // 4 forearm twist
      {5.0, 0.25, 0.5, 0.08, 1.0},    // 5 wrist flex
      {5.0, 0.25, 0.5, 0.05, 1.0}};   // 6 wrist rotation
  ArmSet s;
  s.name = "proposed";
  for (int j = 0; j < kArmJoints; ++j) {
    JointSet& o = s.joint[static_cast<std::size_t>(j)];
    o.kp = rows[j].kp;
    o.kd = rows[j].kd;
    o.cap = rows[j].cap;
    o.ff_friction = rows[j].friction;
    o.ff_rotor = arm_pd::kJoints[j].track_ff_rotor;
    o.ff_limit = arm_pd::kJoints[j].track_ff_limit_nm;
    o.effort_limit = rows[j].effort;
  }
  return s;
}

// The proposed set with friction levels inferred from sitting 19's two runs
// of the taught motion (what each joint's feedback and feedforward gave
// together while its reference moved, by direction: model error is in those
// figures, and the slow home move shows less on the pan and the twist):
// gains, caps and limits as proposedSet(). The elbow's level is the
// argument, for a comparison with the other joints' levels held.
ArmSet sitting19LevelsSet(double elbow = 0.40) {
  ArmSet s = proposedSet();
  s.name = elbow == 0.40 ? "sitting 19 levels"
                         : "sitting 19 levels, elbow " + std::to_string(elbow);
  const Arm7 friction{0.03, 0.45, 0.03, elbow, 0.02, 0.08, 0.02};
  for (std::size_t j = 0; j < kArmJoints; ++j) {
    s.joint[j].ff_friction = friction[j];
  }
  return s;
}

// The table as it is: arm_pd::kJoints on every joint.
ArmSet tableSet() {
  ArmSet s;
  s.name = "table";
  for (int j = 0; j < kArmJoints; ++j) {
    const arm_pd::Joint& f = arm_pd::kJoints[j];
    JointSet& o = s.joint[static_cast<std::size_t>(j)];
    o.kp = f.candidate_a.kp;
    o.kd = f.candidate_a.kd;
    o.cap = f.candidate_a_cap_nm;
    o.ff_friction = f.track_ff_friction_nm;
    o.ff_rotor = f.track_ff_rotor;
    o.ff_limit = f.track_ff_limit_nm;
    o.effort_limit = f.track_effort_limit_nm;
  }
  return s;
}

// The planned hold (x7_pd --joint all --level A --velocity-hysteresis,
// no --track): candidate A on every joint (arm_pd::kJoints) with --gains
// pan:kd=0.375, tilt:kp=12,kd=0.5,cap=2 and twist:kd=0.3125. A hold has
// no feedforward and no effort limit: the cap bounds what is added to
// gravity, and stands here as the effort limit checkBounds holds it to.
ArmSet holdSet() {
  ArmSet s;
  s.name = "hold: candidate A, pan kd 0.375, tilt kp 12 kd 0.5 cap 2, twist "
           "kd 0.3125";
  for (int j = 0; j < kArmJoints; ++j) {
    const arm_pd::Joint& f = arm_pd::kJoints[j];
    JointSet& o = s.joint[static_cast<std::size_t>(j)];
    o.kp = f.candidate_a.kp;
    o.kd = f.candidate_a.kd;
    o.cap = f.candidate_a_cap_nm;
  }
  s.joint[kPan].kd = 0.375;
  s.joint[kTilt].kp = 12.0;
  s.joint[kTilt].kd = 0.5;
  s.joint[kTilt].cap = 2.0;
  s.joint[2].kd = 0.3125;
  for (JointSet& o : s.joint) o.effort_limit = o.cap;
  return s;
}

// ----------------------------------------------------------------- plant

// A joint whose friction follows the load (SimArm's kinetic_load_lift8 and
// the rest; |g| the joint's gravity holding torque): static at rest fs +
// fs_up |g| pushing up, fs + fs_down |g| pushing down; sliding fk_lift +
// k_lift |g| lifting, fk_lower + k_lower |g| lowering. joint_track_sim_test's.
struct LoadPlant {
  double fs = 0.0, fs_up = 0.0, fs_down = 0.0;  // [Nm, -, -]
  double fk_lift = 0.0, k_lift = 0.0;           // [Nm, -]
  double fk_lower = 0.0, k_lower = 0.0;         // [Nm, -]
};

// joint_track_sim_test's shoulder tilt plant, every figure times `scale`.
LoadPlant tiltPlant(double scale) {
  LoadPlant p;
  p.fs = 0.10 * scale;
  p.fs_up = 0.61 * scale;
  p.fs_down = 0.45 * scale;
  p.fk_lift = 0.06 * scale;
  p.k_lift = 0.40 * scale;
  p.fk_lower = 0.05 * scale;
  p.k_lower = 0.265 * scale;
  return p;
}

// The simulated arm joints: breakaway and sliding friction [Nm] and rotor
// inertia [kg m^2] each; with tilt_load the tilt's friction is `tilt` (its
// fs and fk entries unused). The gripper has no friction and
// kGripperRotor.
struct ArmPlant {
  std::string name;
  Arm7 fs{}, fk{};
  bool tilt_load = false;
  double tilt_scale = 0.0;  // for the printout
  LoadPlant tilt;
  Arm7 rotor{};
};

// The nominal plant with every friction figure times `scale`.
ArmPlant scaledPlant(double scale, const std::string& name) {
  ArmPlant p;
  p.name = name;
  const Arm7 fs{0.12, 0.0, 0.12, 0.48, 0.03, 0.10, 0.06};
  const Arm7 fk{0.08, 0.0, 0.08, 0.25, 0.02, 0.08, 0.05};
  for (std::size_t j = 0; j < kArmJoints; ++j) {
    p.fs[j] = scale * fs[j];
    p.fk[j] = scale * fk[j];
  }
  p.tilt_load = true;
  p.tilt_scale = scale;
  p.tilt = tiltPlant(scale);
  p.rotor.fill(0.02);
  return p;
}

ArmPlant nominalPlant() { return scaledPlant(1.0, "nominal"); }

// Next to no friction: 0.02 Nm on every joint but the tilt, the tilt's load
// plant at a tenth.
ArmPlant nearFreePlant() {
  ArmPlant p = nominalPlant();
  p.name = "near free";
  for (std::size_t j = 0; j < kArmJoints; ++j) {
    p.fs[j] = 0.02;
    p.fk[j] = 0.02;
  }
  p.fs[kTilt] = 0.0;
  p.fk[kTilt] = 0.0;
  p.tilt_scale = 0.1;
  p.tilt = tiltPlant(0.1);
  return p;
}

// What sitting 19's logs show (docs/hardware/near-1khz.md), every figure
// times `scale`: sliding friction from the taught motion (pan 0.03, twist
// 0.05, elbow 0.41 to 0.44, wrist rotation about 0.02 Nm; the forearm twist
// and the wrist flex as the nominal plant has them), the elbow's breakaway
// from its slow home move (0.7 to 0.83 Nm applied before it slips). The
// breakaway of the pan, the twist and the wrist rotation was not measured:
// set a little over the sliding figure. The tilt keeps the load plant, whose
// simulated run the arm's tilt repeats.
ArmPlant sitting19Plant(double scale, const std::string& name) {
  ArmPlant p = scaledPlant(scale, name);
  const Arm7 fs{0.05, 0.0, 0.07, 0.80, 0.03, 0.10, 0.03};
  const Arm7 fk{0.03, 0.0, 0.05, 0.43, 0.02, 0.08, 0.02};
  for (std::size_t j = 0; j < kArmJoints; ++j) {
    p.fs[j] = scale * fs[j];
    p.fk[j] = scale * fk[j];
  }
  return p;
}

// --------------------------------------------------------------- the run

// One update of a run as the probe saw it (ArmScenario::trace): run time,
// the track's state, per arm joint the true position, the reading, the
// reference, the feedback after its cap [rad, Nm] and whether the cap
// acted, and the push's point (kPushLink's origin) in the world [m].
struct TraceRow {
  double t = 0.0;
  State st = State::kNone;
  std::array<double, kArmJoints> q{}, read{}, ref{}, pd{};
  std::array<bool, kArmJoints> capped{};
  std::array<double, 3> tcp{};
};
using Trace = std::vector<TraceRow>;

struct ArmScenario {
  std::string key;
  const SplineTrajectory* motion = nullptr;
  ArmSet set;
  ArmPlant plant;
  std::string release_name;
  Posture release{};  // the arm's posture at the start [rad]
  double tail_s = kTailS;
  // the stall watch, as x7_pd --joint all sets it (trackOptionsAll); a time
  // of 0 runs without it
  double stall_time_s = elbow::kTrackStallTimeS;
  double stall_progress = elbow::kTrackStallProgressRad;
  // The control period [s] (RTCTRL_ARM_TRACK_PERIOD_MS). What follows it,
  // as the app would run at that period: the plant's step and with it the
  // dead time (one cycle) and every feedback gap (whole cycles: the same
  // chance per read, 1 to 3 reads missed); the stale-feedback policy's
  // limits, at 10 and 5 periods (replyPaced1kHzPolicy's 10 ms and 5 ms at
  // 1 ms, that policy itself there); and the probe's figures taken per
  // update (the hand every 10 ms, the end's mean over 0.2 s). What stays
  // in seconds: the controller's every time (the velocity estimate's
  // low-pass and its residual path, the gain ramp, the track's home move,
  // rest, arrival, loss and stall watches: JointPd takes the measured
  // time), the servo's velocity lag, the run's times and the motion stop's
  // 50 ms window.
  double period_s = 0.001;
  bool gaps = true;  // the seeded feedback gaps (RTCTRL_ARM_TRACK_GAPS)
  // [Nm] added to the plant's effort limit on every arm joint: a push's
  // joint torque enters the plant before its effort clamp (PushArm)
  double effort_headroom = 0.0;
  // the pushes (PushArm), none when empty; their profiles' clock is run
  // time
  std::vector<rtctrl::model::LinkForceSpec> pushes;
  // A hold (RTCTRL_ARM_HOLD): x7_pd --joint all --level A without --track.
  // Every joint holds where the engaging sample reads it (no track, no
  // feedforward, no effort limit), the motion stop is the hold's (30
  // degrees from the release posture, 2 rad/s over 50 ms) and the run ends
  // at run time hold_s.
  bool hold = false;
  double hold_s = 0.0;
  // every update from the engagement on, when not null
  Trace* trace = nullptr;
};

struct JointResult {
  // the home move and the rest: the largest error, true position less
  // reference [deg]
  double home_err_deg = 0.0;
  // at the deciding update (kTracking or kNotArrived), true position less
  // the first frame [deg]
  double arrive_true_deg = 0.0;
  // in the motion (kTracking), every update: the largest and the rms error,
  // true position less reference [deg]
  double track_err_deg = 0.0, track_rms_deg = 0.0;
  // ... and the rms over the updates whose reference moves (a dq_ref that
  // a log's six decimals do not print as 0) only, as the sittings' score
  // takes it from a log
  double track_rms_moving_deg = 0.0;
  // the mean error over the last 0.2 s observed [deg]
  double end_err_deg = 0.0;
  // the largest 50 ms mean speed of the reading from the engagement on
  // [rad/s]
  double speed = 0.0;
  double peak_pd = 0.0, peak_ff = 0.0, peak_applied = 0.0;  // [Nm]
  int over_limit = 0;  // updates with |tau_applied| > the effort limit
  std::uint64_t pd_clamped = 0, ff_clamped = 0, effort_clamped = 0;
  // in the motion: the time [s] of the updates whose reference moves faster
  // than 0.05 rad/s while the joint's reading has stayed within one encoder
  // count over the 0.2 s before
  double stalled_s = 0.0;
  // after a hold (kHeld or kNotArrived): the travel from where the joint was
  // in the hold's first update [deg], its largest 50 ms mean speed [rad/s]
  // and the largest feedback [Nm]
  double held_travel_deg = 0.0, held_speed = 0.0, held_pd = 0.0;
};

struct ArmResult {
  bool done = false;
  State state = State::kNone;
  double home_T = 0.0;
  double t_motion = -1.0;  // the motion's time 0 (trackMotionStart)
  double t_end = 0.0;      // run time of the last update observed
  double wall_s = 0.0;     // wall-clock time of the run
  JointPd::TrackArrival arrival;
  JointPd::TrackLoss loss;
  JointPd::TrackStall stall;
  // every true position, reading, command and telemetry torque finite
  bool finite = true;
  // the deciding update came (kTracking or kNotArrived): the arrival
  // figures exist
  bool decided = false;
  std::uint64_t motion_updates = 0;  // updates in kTracking
  // in the motion, every tenth update: the gripper base's distance from
  // where the reference posture puts it [mm], and how many
  double hand_max_mm = 0.0, hand_rms_mm = 0.0;
  std::uint64_t hand_samples = 0;
  // updates in which the gripper's command was not gravity alone, and
  // whether its telemetry ever said enabled
  int gripper_off_gravity = 0;
  bool gripper_enabled = false;
  std::array<JointResult, kArmJoints> joint{};
  // The app's motion stop of the track run (x7_pd --speed-stop 2: no
  // displacement limit, kMotionStop over 50 ms on the reading, from the
  // engagement on), watched only: the run goes on past it, where on the
  // arm it would end with the arm limp.
  MotionEnvelope::Stop motion_stop;
  RunEnd run_end = RunEnd::kCycleCap;  // why rtctrl::arm::run returned
  double max_interval = 0.0;           // [s] the longest feedback interval
  std::uint64_t long_intervals = 0;    // ... above the policy's long one
  // per arm joint: updates whose command was above the plant's effort
  // limit (kPlantEffort), and the push's largest joint torque [Nm]
  std::array<std::uint64_t, kArmJoints> cmd_over_plant{};
  Arm7 push_torque{};
  double push_gripper_torque = 0.0;  // the gripper's share [Nm] (0)
  // the engagement's time and the release posture the motion stop takes
  // there (the engaging sample's readings) [rad]
  double t_engage = -1.0;
  Arm7 release_read{};
};

// ------------------------------------------------------------- the push

// A prescribed force on one link (a LinkForceSpec, World direction) for
// the plant with joint friction, which SimArm::setLinkForce refuses: before
// each step() of the plant, the force's joint torque J^T f (ChainModel::
// forceJointTorque) at the step's starting posture, with the profile's
// value at the step's midpoint, becomes SimArm's per-joint disturbance
// (setDisturbance), constant over the step (one control period; the
// profile's ramps last 10 periods or more at 1 ms). SimArm adds that
// disturbance before its effort clamp: a push run raises the plant's
// limits (ArmScenario::effort_headroom) so that the clamp never cuts the
// push, and counts the commands that would have been clamped without it.
// The profile's clock is the run's time: the probe sets the offset from
// the plant's time (setClock) in its first update after t = 0, long before
// any onset used here. Several forces (RTCTRL_ARM_PUSH2) add their joint
// torques; with one, the disturbance is that force's alone, to the bit.
class PushArm : public rtctrl::arm::Arm {
 public:
  PushArm(SimArm& sim, const std::vector<rtctrl::model::LinkForceSpec>& specs)
      : sim_(sim) {
    REQUIRE(!specs.empty());
    for (const rtctrl::model::LinkForceSpec& spec : specs) {
      rtctrl::model::validateLinkForce(spec);
      Force f{spec, model_.linkIndex(spec.link), {}};
      REQUIRE(f.link >= 0);
      REQUIRE(spec.direction == rtctrl::model::ForceDirection::World);
      double n = 0.0;
      for (double d : spec.direction_world) n += d * d;
      n = std::sqrt(n);
      for (int k = 0; k < 3; ++k) f.unit[k] = spec.direction_world[k] / n;
      forces_.push_back(f);
    }
  }

  int dof() const override { return sim_.dof(); }
  double dt() const override { return sim_.dt(); }
  bool activate() override { return sim_.activate(); }
  bool deactivate() override { return sim_.deactivate(); }
  bool setMode(ControlMode mode) override { return sim_.setMode(mode); }
  bool readState(JointState& state, CommandSnapshot* cmds = nullptr) override {
    return sim_.readState(state, cmds);
  }
  bool writeCommand(const JointCommand& cmd,
                    CommandReceipt* receipt = nullptr) override {
    return sim_.writeCommand(cmd, receipt);
  }
  bool step() override {
    bool any = false;
    for (Force& f : forces_) {
      f.a = 0.0;
      if (clock_set_) {
        f.a = f.spec.profile.scale(sim_.time() + 0.5 * sim_.dt() - offset_);
      }
      if (f.a > 0.0) any = true;
    }
    if (any || applied_) {
      // (once more after the last nonzero step: the disturbance back to 0)
      if (!sim_.readState(truth_)) return false;
      for (int i = 0; i < kCanonicalDof; ++i) q8_[i] = truth_.q[i];
      std::array<double, kCanonicalDof> total{};
      for (const Force& force : forces_) {
        std::array<double, 3> f{};
        for (int k = 0; k < 3; ++k) {
          f[k] = force.spec.magnitude_n * force.a * force.unit[k];
        }
        model_.forceJointTorque(map_, q8_.get(), force.link,
                                force.spec.point_link_m, f, tau8_.get());
        for (int i = 0; i < kCanonicalDof; ++i) {
          total[static_cast<std::size_t>(i)] += tau8_[i];
        }
      }
      for (int j = 0; j < kArmJoints; ++j) {
        const std::size_t k = static_cast<std::size_t>(j);
        sim_.setDisturbance(j, total[k]);
        torque_[k] = std::max(torque_[k], std::fabs(total[k]));
      }
      gripper_ = std::max(gripper_, std::fabs(total[kGripper]));
      applied_ = any;
    }
    return sim_.step();
  }

  // The run's time is the plant's less `offset` (the first call counts).
  void setClock(double offset) {
    if (clock_set_) return;
    offset_ = offset;
    clock_set_ = true;
  }
  const Arm7& torque() const { return torque_; }  // largest |J^T f| [Nm]
  double gripperTorque() const { return gripper_; }

 private:
  struct Force {
    rtctrl::model::LinkForceSpec spec;
    int link = -1;
    std::array<double, 3> unit{};
    double a = 0.0;  // the profile's value in this step
  };
  SimArm& sim_;
  ChainModel model_{kModelPath};
  JointMap map_{model_};
  std::vector<Force> forces_;
  bool clock_set_ = false;
  double offset_ = 0.0;
  bool applied_ = false;
  JointState truth_;
  ZVector q8_{kCanonicalDof};
  ZVector tau8_{kCanonicalDof};
  Arm7 torque_{};
  double gripper_ = 0.0;
};

// The app's motion stop of a track run with --speed-stop 2.
MotionEnvelope::Limits trackStopLimits() {
  MotionEnvelope::Limits l;
  l.displacement_rad = std::numeric_limits<double>::infinity();
  l.speed_rad_s = kMotionStop;
  l.speed_window_s = x7::gravity::kStopSpeedWindowS;
  return l;
}

struct ArmProbe : CycleObserver {
  ArmProbe(SimArm& sim, JointPd& pd, const SplineTrajectory& motion,
           const Posture& first, const ArmScenario& c, ArmResult& r)
      : sim_(sim), pd_(pd), motion_(motion), first_(first), c_(c), r_(r),
        // a hold's motion stop is the app's default: 30 degrees and 2 rad/s
        stop_(c.hold ? MotionEnvelope::Limits{} : trackStopLimits()) {
    REQUIRE(hand_ >= 0);
    REQUIRE(tcp_ >= 0);
    // the figures taken per update, by the control period: the hand every
    // 10 ms, the end's mean over 0.2 s (10 and 200 updates at 1 ms)
    hand_every_ = static_cast<std::uint64_t>(
        std::max(1LL, std::llround(0.01 / c.period_s)));
    end_rows_ = static_cast<std::uint64_t>(std::clamp(
        std::llround(0.2 / c.period_s), 1LL,
        static_cast<long long>(kEndRows)));
  }

  void attachPush(PushArm* push) { push_ = push; }

  // The push's point (kPushLink's origin) in the world [m] at the true
  // posture.
  std::array<double, 3> tcpPosition(const JointState& truth) {
    for (int i = 0; i < kCanonicalDof; ++i) q8_[i] = truth.q[i];
    fk_map_.expand(q8_.get(), q9_.get());
    fk_.fk(q9_.get());
    const zVec3D p = fk_.linkWorldPos(tcp_);
    return {p.e[0], p.e[1], p.e[2]};
  }

  // The gripper base's distance [mm] between the true posture and the
  // reference posture (the arm joints at their references, the gripper
  // where it is): arm_track_explore_sim_test's.
  double handError(const JointState& truth, const Arm7& q_ref) {
    for (int i = 0; i < kCanonicalDof; ++i) q8_[i] = truth.q[i];
    fk_map_.expand(q8_.get(), q9_.get());
    fk_.fk(q9_.get());
    const zVec3D a = fk_.linkWorldPos(hand_);
    for (int j = 0; j < kArmJoints; ++j) {
      q8_[j] = q_ref[static_cast<std::size_t>(j)];
    }
    fk_map_.expand(q8_.get(), q9_.get());
    fk_.fk(q9_.get());
    const zVec3D b = fk_.linkWorldPos(hand_);
    double sq = 0.0;
    for (int k = 0; k < 3; ++k) {
      const double d = a.e[k] - b.e[k];
      sq += d * d;
    }
    return 1000.0 * std::sqrt(sq);
  }

  bool observe(double t, const JointState& state, const CommandSnapshot&,
               const JointCommand& cmd, const CommandReceipt&) override {
    JointState truth;
    if (!sim_.readState(truth)) return false;

    // the gripper: gravity compensation alone, to the bit. On a duplicate
    // controller time (the runner's second startup sample, at t = 0 again)
    // JointPd emits its previous command again, whatever the new reading
    // is, so there the command is compared with the one before it.
    const bool duplicate = seen_ && !(t > t_seen_);
    for (int i = 0; i < kCanonicalDof; ++i) {
      if (!std::isfinite(truth.q[i]) || !std::isfinite(state.q[i]) ||
          !std::isfinite(cmd.tau[i])) {
        r_.finite = false;
      }
    }
    if (!duplicate) gravity_.update(state, gravity_cmd_, t);
    const double want = duplicate ? tau_seen_ : gravity_cmd_.tau[kGripper];
    if (cmd.tau[kGripper] != want) ++r_.gripper_off_gravity;
    if (pd_.telemetry(kGripper).enabled) r_.gripper_enabled = true;
    tau_seen_ = cmd.tau[kGripper];
    seen_ = true;
    t_seen_ = t;
    if (push_ != nullptr && !duplicate && t > 0.0) push_->setClock(state.t - t);
    for (int j = 0; j < kArmJoints; ++j) {
      if (std::fabs(cmd.tau[j]) > kPlantEffort[j]) {
        ++r_.cmd_over_plant[static_cast<std::size_t>(j)];
      }
    }

    if (!engage_asked_ && t >= kEngageS) engage_asked_ = pd_.engage();
    if (!pd_.engaged()) return true;
    if (!c_.hold && !track_asked_) {
      // x7_pd's trackOptions() and its start time
      JointPd::TrackOptions o;
      o.home_peak_speed = elbow::kTrackHomePeakSpeed;
      o.home_peak_accel = elbow::kTrackHomePeakAccel;
      o.home_rest_s = elbow::kTrackHomeRestS;
      o.arrival_tol = elbow::kTrackArrivalTolRad;
      o.arrival_dwell_s = elbow::kTrackArrivalDwellS;
      o.arrival_speed = elbow::kTrackArrivalSpeed;
      o.loss_error = elbow::kTrackLossErrorRad;
      o.loss_time_s = elbow::kTrackLossTimeS;
      o.stall_time_s = c_.stall_time_s;
      o.stall_progress = c_.stall_progress;
      const double t_home = pd_.engageTime() + elbow::kTrackStartDelayS;
      track_asked_ = pd_.startTrack(motion_, t_home, o);
      REQUIRE(track_asked_);
      r_.home_T = pd_.trackHomeDuration();
    }
    double measured[kCanonicalDof];
    for (int i = 0; i < kCanonicalDof; ++i) measured[i] = state.q[i];
    if (!wide_.armed()) {
      wide_.arm(t, measured);
      stop_.arm(t, measured);
      for (int j = 0; j < kArmJoints; ++j) {
        r_.release_read[static_cast<std::size_t>(j)] = measured[j];
      }
    } else {
      (void)wide_.update(t, measured);
      (void)stop_.update(t, measured);
    }

    const State st = pd_.trackState();
    // each joint's readings back to the last one at least 0.2 s old (the
    // stall figure), this update's last
    if (!duplicate) {
      for (int j = 0; j < kArmJoints; ++j) {
        std::deque<Reading>& rd = readings_[static_cast<std::size_t>(j)];
        rd.push_back({t, state.q[j]});
        while (rd.size() > 1 && rd[1].t <= t - 0.2) rd.pop_front();
      }
    }
    if (st != last_state_) {
      t_state_ = t;
      if (st == State::kTracking || st == State::kNotArrived) {
        r_.decided = true;
        for (int j = 0; j < kArmJoints; ++j) {
          r_.joint[static_cast<std::size_t>(j)].arrive_true_deg =
              kRadToDeg * (truth.q[j] - first_[static_cast<std::size_t>(j)]);
        }
      }
      if (st == State::kHeld || st == State::kNotArrived) {
        for (int j = 0; j < kArmJoints; ++j) {
          q_held_[static_cast<std::size_t>(j)] = truth.q[j];
        }
        held_.arm(t, measured);
      }
    }
    last_state_ = st;
    const bool after_hold =
        (st == State::kHeld || st == State::kNotArrived) && t > t_state_;
    if (after_hold) (void)held_.update(t, measured);

    Arm7 q_ref{};
    for (int j = 0; j < kArmJoints; ++j) {
      const std::size_t k = static_cast<std::size_t>(j);
      const JointPd::Telemetry& tel = pd_.telemetry(j);
      JointResult& o = r_.joint[k];
      if (!std::isfinite(tel.tau_applied) || !std::isfinite(tel.tau_ff) ||
          !std::isfinite(tel.tau_pd) || !std::isfinite(tel.q_ref)) {
        r_.finite = false;
      }
      const double q = truth.q[j];
      const double err = q - tel.q_ref;
      q_ref[k] = tel.q_ref;
      o.peak_applied = std::max(o.peak_applied, std::fabs(tel.tau_applied));
      o.peak_pd = std::max(o.peak_pd, std::fabs(tel.tau_pd));
      o.peak_ff = std::max(o.peak_ff, std::fabs(tel.tau_ff));
      const double limit = c_.set.joint[k].effort_limit;
      if (limit > 0.0 && std::fabs(tel.tau_applied) > limit) ++o.over_limit;
      if (st == State::kHome || st == State::kHomeRest) {
        o.home_err_deg = std::max(o.home_err_deg, kRadToDeg * std::fabs(err));
      }
      if (st == State::kTracking) {
        o.track_err_deg =
            std::max(o.track_err_deg, kRadToDeg * std::fabs(err));
        sum_sq_[k] += err * err;
        // (as a log shows it: pd_dq_ref has six decimals)
        if (std::fabs(tel.dq_ref) >= 0.5e-6) {
          sum_sq_moving_[k] += err * err;
          ++n_moving_[k];
        }
        const std::deque<Reading>& rd = readings_[k];
        if (std::fabs(tel.dq_ref) > 0.05 && !duplicate &&
            rd.front().t <= t - 0.2) {
          // the readings before this one over (at least) 0.2 s
          double lo = rd.front().q, hi = lo;
          for (std::size_t n = 0; n + 1 < rd.size(); ++n) {
            lo = std::min(lo, rd[n].q);
            hi = std::max(hi, rd[n].q);
          }
          if (hi - lo <= kCount * (1.0 + 1e-9)) stalled_s_[k] += t - t_prev_;
        }
      }
      if (!duplicate) end_errs_[k][end_k_ % end_rows_] = err;
      if (after_hold) {
        o.held_travel_deg =
            std::max(o.held_travel_deg, kRadToDeg * std::fabs(q - q_held_[k]));
        o.held_speed = held_.maxSpeed(j);
        o.held_pd = std::max(o.held_pd, std::fabs(tel.tau_pd));
      }
    }
    if (c_.trace != nullptr && !duplicate) {
      TraceRow row;
      row.t = t;
      row.st = st;
      for (int j = 0; j < kArmJoints; ++j) {
        const std::size_t k = static_cast<std::size_t>(j);
        const JointPd::Telemetry& tel = pd_.telemetry(j);
        row.q[k] = truth.q[j];
        row.read[k] = state.q[j];
        row.ref[k] = tel.q_ref;
        row.pd[k] = tel.tau_pd;
        row.capped[k] = tel.clamped;
      }
      row.tcp = tcpPosition(truth);
      c_.trace->push_back(row);
    }
    if (st == State::kTracking) {
      ++n_;
      if (!duplicate && n_ % hand_every_ == 0) {
        const double h = handError(truth, q_ref);
        if (!std::isfinite(h)) r_.finite = false;
        r_.hand_max_mm = std::max(r_.hand_max_mm, h);
        hand_sq_ += h * h;
        ++hand_n_;
      }
    }
    if (!duplicate) {
      ++end_k_;
      t_prev_ = t;
    }

    if (c_.hold) {
      if (t < c_.hold_s) return true;
    } else {
      const bool settled = st == State::kDone || st == State::kNotArrived ||
                           st == State::kHeld;
      if (!settled || t < t_state_ + c_.tail_s) return true;
    }
    r_.t_engage = pd_.engageTime();
    r_.state = st;
    r_.arrival = pd_.trackArrival();
    r_.loss = pd_.trackLoss();
    r_.stall = pd_.trackStall();
    r_.t_motion = pd_.trackMotionStart();
    r_.t_end = t;
    r_.motion_stop = stop_.stop();
    const double n = static_cast<double>(std::max<std::uint64_t>(1, n_));
    const std::uint64_t m = std::min<std::uint64_t>(end_k_, end_rows_);
    for (int j = 0; j < kArmJoints; ++j) {
      const std::size_t k = static_cast<std::size_t>(j);
      JointResult& o = r_.joint[k];
      o.track_rms_deg = kRadToDeg * std::sqrt(sum_sq_[k] / n);
      o.track_rms_moving_deg =
          n_moving_[k] == 0
              ? 0.0
              : kRadToDeg * std::sqrt(sum_sq_moving_[k] /
                                      static_cast<double>(n_moving_[k]));
      o.speed = wide_.maxSpeed(j);
      o.stalled_s = stalled_s_[k];
      double sum = 0.0;
      for (std::uint64_t e = 0; e < m; ++e) sum += end_errs_[k][e];
      o.end_err_deg = kRadToDeg * sum /
                      static_cast<double>(std::max<std::uint64_t>(1, m));
      o.pd_clamped = pd_.clampedUpdates(j);
      o.ff_clamped = pd_.ffClampedUpdates(j);
      o.effort_clamped = pd_.effortClampedUpdates(j);
    }
    r_.hand_rms_mm = std::sqrt(
        hand_sq_ / static_cast<double>(std::max<std::uint64_t>(1, hand_n_)));
    r_.hand_samples = hand_n_;
    r_.motion_updates = n_;
    r_.done = true;
    return false;
  }

  static constexpr std::uint64_t kEndRows = 200;  // 0.2 s at 1 ms
  struct Reading {
    double t, q;
  };

  PushArm* push_ = nullptr;
  std::uint64_t hand_every_ = 10;  // updates between the hand's samples
  std::uint64_t end_rows_ = kEndRows;  // updates in the end's mean
  SimArm& sim_;
  JointPd& pd_;
  const SplineTrajectory& motion_;
  const Posture first_;
  const ArmScenario& c_;
  ArmResult& r_;
  ChainModel gravity_model_{kModelPath};
  JointMap gravity_map_{gravity_model_};
  GravityComp gravity_{gravity_model_, gravity_map_};
  JointCommand gravity_cmd_;
  ChainModel fk_{kModelPath};
  JointMap fk_map_{fk_};
  const int hand_ = fk_.linkIndex(kHandLink);
  const int tcp_ = fk_.linkIndex(kPushLink);
  ZVector q8_{kCanonicalDof};
  ZVector q9_{rtctrl::model::kModelDof};
  bool seen_ = false;      // an update was observed
  double t_seen_ = 0.0;    // its controller time
  double tau_seen_ = 0.0;  // and its gripper command
  MotionEnvelope wide_{unlimited()}, held_{unlimited()};
  MotionEnvelope stop_{trackStopLimits()};
  bool engage_asked_ = false, track_asked_ = false;
  State last_state_ = State::kNone;
  double t_state_ = 0.0;
  Arm7 q_held_{};
  Arm7 sum_sq_{};
  Arm7 sum_sq_moving_{};
  std::array<std::uint64_t, kArmJoints> n_moving_{};
  std::uint64_t n_ = 0;  // updates in the motion
  std::array<std::deque<Reading>, kArmJoints> readings_;
  Arm7 stalled_s_{};
  double t_prev_ = 0.0;
  std::array<std::array<double, kEndRows>, kArmJoints> end_errs_{};
  std::uint64_t end_k_ = 0;
  double hand_sq_ = 0.0;
  std::uint64_t hand_n_ = 0;
};

ArmResult runArmTrack(const ArmScenario& c) {
  const auto wall0 = std::chrono::steady_clock::now();
  const SplineTrajectory& motion = *c.motion;
  ZVector first_v(kCanonicalDof);
  motion.sample(0.0, first_v.get());
  Posture first{};
  for (int i = 0; i < kCanonicalDof; ++i) {
    first[static_cast<std::size_t>(i)] = first_v[i];
  }

  SimArm::Options opt;
  opt.model_path = kModelPath;
  opt.initial_q8.assign(c.release.begin(), c.release.end());
  opt.control_dt = c.period_s;
  opt.reflected_inertia8.assign(kCanonicalDof, kGripperRotor);
  // every arm joint is controlled: none borrows the simulator's numeric
  // damping; the gripper keeps it
  opt.numeric_damping_ratio8.assign(kCanonicalDof, 0.0);
  opt.numeric_damping_ratio8[kGripper] = opt.numeric_damping_ratio;
  opt.static_friction8.assign(kCanonicalDof, 0.0);
  opt.kinetic_friction8.assign(kCanonicalDof, 0.0);
  for (std::size_t j = 0; j < kArmJoints; ++j) {
    opt.reflected_inertia8[j] = c.plant.rotor[j];
    opt.static_friction8[j] = c.plant.fs[j];
    opt.kinetic_friction8[j] = c.plant.fk[j];
  }
  if (c.plant.tilt_load) {
    const LoadPlant& l = c.plant.tilt;
    opt.static_friction8[kTilt] = l.fs;
    opt.kinetic_friction8[kTilt] = l.fk_lift;
    opt.kinetic_lower_friction8 = opt.kinetic_friction8;
    opt.kinetic_lower_friction8[kTilt] = l.fk_lower;
    opt.kinetic_load_lift8.assign(kCanonicalDof, 0.0);
    opt.kinetic_load_lower8.assign(kCanonicalDof, 0.0);
    opt.static_load_lift8.assign(kCanonicalDof, 0.0);
    opt.static_load_lower8.assign(kCanonicalDof, 0.0);
    opt.kinetic_load_lift8[kTilt] = l.k_lift;
    opt.kinetic_load_lower8[kTilt] = l.k_lower;
    opt.static_load_lift8[kTilt] = l.fs_up;
    opt.static_load_lower8[kTilt] = l.fs_down;
  }
  if (c.effort_headroom > 0.0) {
    for (std::size_t j = 0; j < kArmJoints; ++j) {
      REQUIRE(opt.effort_limit8[j] == kPlantEffort[j]);
      opt.effort_limit8[j] += c.effort_headroom;
    }
  }
  SimArm sim{opt};
  // the push, when there is one, between the plant and the lag
  std::unique_ptr<PushArm> push;
  if (!c.pushes.empty()) push = std::make_unique<PushArm>(sim, c.pushes);
  rtctrl::arm::Arm& plant =
      push ? static_cast<rtctrl::arm::Arm&>(*push) : sim;
  x7::LaggedArmOptions lag;
  lag.delay_cycles = 1;
  lag.first_passthrough = false;
  x7::LaggedArm lagged{plant, kVelTau, lag};

  // the controller as x7_pd's configurePd sets it up for a track, on every
  // arm joint
  ChainModel model{opt.model_path};
  JointMap map{model};
  JointPd pd{model, map};
  pd.setDeferredEngage(true);
  for (int j = 0; j < kArmJoints; ++j) {
    const JointSet& s = c.set.joint[static_cast<std::size_t>(j)];
    pd.setJoint(j, s.kp, s.kd, s.cap);
  }
  pd.setVelocityFilterTau(elbow::kVelocityFilterTau);
  pd.setVelocityHysteresis(arm_pd::kVelocityHysteresis);
  pd.setVelocityResidualTau(arm_pd::kVelocityResidualTau);
  pd.setRampTime(elbow::kRampS);
  // (a hold: configurePdAll without --track sets none of the track's
  // figures)
  for (int j = 0; j < kArmJoints && !c.hold; ++j) {
    const JointSet& s = c.set.joint[static_cast<std::size_t>(j)];
    JointPd::TrackFeedforward ff;  // the blend speed stays the default
    ff.rotor = s.ff_rotor;
    ff.friction = s.ff_friction;
    ff.limit = s.ff_limit;
    ff.load_lift = 0.0;
    ff.load_lower = 0.0;
    pd.setTrackFeedforward(j, ff);
    pd.setTrackEffortLimit(j, s.effort_limit);
  }
  if (!c.hold) pd.setTrackModelFeedforward(true);

  ArmResult r;
  REQUIRE(sim.setMode(ControlMode::Current));
  REQUIRE(sim.activate());
  ArmProbe probe{sim, pd, motion, first, c, r};
  probe.attachPush(push.get());
  RunReport report;
  const x7::RandomGaps frequent{20261130, 100.0, 1, 3};
  std::unique_ptr<x7::GapArm> robot =
      c.gaps ? std::make_unique<x7::GapArm>(lagged, frequent)
             : std::make_unique<x7::GapArm>(
                   lagged, std::vector<x7::ScheduledGap>{});
  // the 1 kHz regime's policy; at another period its limits in periods
  rtctrl::arm::SamplePolicy policy = rtctrl::arm::replyPaced1kHzPolicy();
  if (c.period_s != 0.001) {
    policy.max_sample_interval = 10.0 * c.period_s;
    policy.long_sample_interval = 5.0 * c.period_s;
  }
  (void)rtctrl::arm::run(*robot, pd, motion.duration() + 90.0, &probe,
                         &report, policy);
  r.run_end = report.end;
  r.max_interval = report.max_interval;
  r.long_intervals = report.long_intervals;
  if (push) {
    r.push_torque = push->torque();
    r.push_gripper_torque = push->gripperTorque();
  }
  r.wall_s = std::chrono::duration<double>(std::chrono::steady_clock::now() -
                                           wall0)
                 .count();
  return r;
}

// ------------------------------------------------------------- printouts

const char* stateName(State s) {
  switch (s) {
    case State::kDone: return "done";
    case State::kNotArrived: return "NOT ARRIVED";
    case State::kHeld: return "HELD";
    case State::kTracking: return "tracking";
    case State::kHome: return "home";
    case State::kHomeRest: return "home rest";
    case State::kPending: return "pending";
    default: return "?";
  }
}

// One block per run, every line beginning "arm track | <key> |": a header,
// one line per arm joint, and the set's and the plant's figures.
void printRun(const ArmScenario& c, const ArmResult& r) {
  const char* key = c.key.c_str();
  char arrival[128] = "none";
  if (r.arrival.joint >= 0) {
    std::snprintf(arrival, sizeof arrival, "j%d by %s %+.3f %s at t=%.2f",
                  r.arrival.joint, r.arrival.by_speed ? "speed" : "position",
                  r.arrival.value, r.arrival.by_speed ? "rad/s" : "rad",
                  r.arrival.t);
  }
  char loss[128] = "none";
  if (r.loss.joint >= 0) {
    std::snprintf(loss, sizeof loss,
                  "j%d %+.1f deg off since t=%.2f, held at t=%.2f",
                  r.loss.joint, kRadToDeg * r.loss.error, r.loss.since,
                  r.loss.t);
  }
  char stall[160] = "none";
  if (r.stall.joint >= 0) {
    std::snprintf(stall, sizeof stall,
                  "j%d at its cap since t=%.2f with %+.2f deg of progress, "
                  "%+.1f deg off, held at t=%.2f",
                  r.stall.joint, r.stall.since,
                  kRadToDeg * r.stall.progress, kRadToDeg * r.stall.error,
                  r.stall.t);
  }
  // "-" where a figure has nothing to stand on: no motion, no deciding
  // update
  char motion_from[32] = "never";
  if (r.t_motion >= 0.0) {
    std::snprintf(motion_from, sizeof motion_from, "t=%.2f", r.t_motion);
  }
  char hand[64] = "hand max - rms - mm";
  if (r.hand_samples > 0) {
    std::snprintf(hand, sizeof hand, "hand max %.1f rms %.1f mm",
                  r.hand_max_mm, r.hand_rms_mm);
  }
  std::printf(
      "arm track | %-12s | set %s | plant %s | release %s | %s%s | home "
      "%.2f s | motion from %s | arrival %s | loss %s | stall %s (watch "
      "%g s, %g deg) | %s | finite %s | "
      "gripper off-gravity %d enabled %s | %.2f s simulated, %.1f s wall\n",
      key, c.set.name.c_str(), c.plant.name.c_str(), c.release_name.c_str(),
      c.hold ? "hold" : stateName(r.state), r.done ? "" : " NOT DONE",
      r.home_T, motion_from,
      arrival, loss, stall, c.stall_time_s, kRadToDeg * c.stall_progress,
      hand, r.finite ? "yes" : "NO", r.gripper_off_gravity,
      r.gripper_enabled ? "YES" : "no", r.t_end, r.wall_s);
  const bool hold =
      r.state == State::kHeld || r.state == State::kNotArrived;
  const bool moved = r.motion_updates > 0;
  for (int j = 0; j < kArmJoints; ++j) {
    const JointResult& o = r.joint[static_cast<std::size_t>(j)];
    char arrive[16] = "      -";
    if (r.decided) {
      std::snprintf(arrive, sizeof arrive, "%+7.2f", o.arrive_true_deg);
    }
    char motion[64] = "     - rms      - moving      -";
    char stalled[16] = "     -";
    if (moved) {
      std::snprintf(motion, sizeof motion, "%6.2f rms %6.2f moving %6.2f",
                    o.track_err_deg, o.track_rms_deg,
                    o.track_rms_moving_deg);
      std::snprintf(stalled, sizeof stalled, "%6.2f", o.stalled_s);
    }
    std::printf(
        "arm track | %-12s | j%d %-8s | home err %6.2f | arrive %s | "
        "motion max %s | end %+6.2f | fastest %5.2f | pd %4.2f ff %4.2f "
        "applied %4.2f | capped %6llu/%6llu/%6llu | stalled %s",
        key, j, kJointNames[j], o.home_err_deg, arrive, motion,
        o.end_err_deg, o.speed, o.peak_pd, o.peak_ff, o.peak_applied,
        static_cast<unsigned long long>(o.pd_clamped),
        static_cast<unsigned long long>(o.ff_clamped),
        static_cast<unsigned long long>(o.effort_clamped), stalled);
    if (hold) {
      std::printf(" | hold travel %6.2f fastest %5.2f pd %4.2f",
                  o.held_travel_deg, o.held_speed, o.held_pd);
    }
    std::printf("\n");
  }
  std::printf("arm track | %-12s | units: errors deg (true less reference; "
              "arrive: true less first frame at the deciding update; "
              "motion: largest, rms over every update of the motion, rms "
              "over those whose reference moves; end: "
              "mean of the last 0.2 s), fastest rad/s (50 ms mean), torques "
              "Nm (peaks of |feedback|, |feedforward|, |added to gravity|), "
              "capped: updates at the cap / ff bound / effort limit, "
              "stalled s; - where the motion or the deciding update never "
              "came\n",
              key);
  std::printf("arm track | %-12s | set %s kp/kd/cap/ff friction/ff rotor/ff "
              "bound/effort:",
              key, c.set.name.c_str());
  for (int j = 0; j < kArmJoints; ++j) {
    const JointSet& s = c.set.joint[static_cast<std::size_t>(j)];
    std::printf(" j%d %g/%g/%g/%g/%g/%g/%g", j, s.kp, s.kd, s.cap,
                s.ff_friction, s.ff_rotor, s.ff_limit, s.effort_limit);
  }
  std::printf("\n");
  std::printf("arm track | %-12s | plant %s breakaway/sliding/rotor:", key,
              c.plant.name.c_str());
  for (int j = 0; j < kArmJoints; ++j) {
    const std::size_t k = static_cast<std::size_t>(j);
    if (j == kTilt && c.plant.tilt_load) {
      std::printf(" j%d load plant x%g/%g", j, c.plant.tilt_scale,
                  c.plant.rotor[k]);
    } else {
      std::printf(" j%d %g/%g/%g", j, c.plant.fs[k], c.plant.fk[k],
                  c.plant.rotor[k]);
    }
  }
  std::printf("\n");
  std::fflush(stdout);
}

// Every joint within its feedforward bound and its effort limit, every
// figure finite.
void checkBounds(const ArmScenario& c, const ArmResult& r) {
  CHECK(r.finite);
  for (int j = 0; j < kArmJoints; ++j) {
    const std::size_t k = static_cast<std::size_t>(j);
    const JointResult& o = r.joint[k];
    const JointSet& s = c.set.joint[k];
    INFO("run " << c.key << ", joint " << j);
    CHECK(o.peak_ff <= s.ff_limit);
    CHECK(o.peak_applied <= s.effort_limit);
    CHECK(o.over_limit == 0);
  }
}

// ... and, on the cases ctest runs: the run settled, and the gripper had
// gravity alone throughout and was never enabled.
void checkAlways(const ArmScenario& c, const ArmResult& r) {
  CHECK(r.done);
  checkBounds(c, r);
  CHECK(r.gripper_off_gravity == 0);
  CHECK_FALSE(r.gripper_enabled);
}

// ------------------------------------------------------ the trace's figures

// tools/pd_osc.py's reversals(e, h) over e[a, b): the number of times e
// turns back by h or more.
int reversals(const std::vector<double>& e, std::size_t a, std::size_t b,
              double h) {
  if (b <= a) return 0;
  int n = 0;
  double lo = e[a], hi = e[a], ext = e[a];
  int d = 0;
  for (std::size_t i = a + 1; i < b; ++i) {
    const double v = e[i];
    if (d == 0) {
      lo = std::min(lo, v);
      hi = std::max(hi, v);
      if (v - lo >= h) {
        d = 1;
        ext = v;
      } else if (hi - v >= h) {
        d = -1;
        ext = v;
      }
    } else if (d == 1) {
      if (v > ext) {
        ext = v;
      } else if (ext - v >= h) {
        ++n;
        d = -1;
        ext = v;
      }
    } else {
      if (v < ext) {
        ext = v;
      } else if (v - ext >= h) {
        ++n;
        d = 1;
        ext = v;
      }
    }
  }
  return n;
}

// The first row at or after time x (pd_osc.py's row_at).
std::size_t rowAt(const std::vector<double>& t, double x) {
  return static_cast<std::size_t>(
      std::lower_bound(t.begin(), t.end(), x - 1e-6) - t.begin());
}

struct Worst {
  int count = 0;
  double t = std::numeric_limits<double>::quiet_NaN();  // its window's start
};

// pd_osc.py's judge() for the reversals of e (in counts) over rows [a, b):
// the most in one of its sampled windows of one second (one every 0.1 s
// from row a, the last flush with the end; the rows themselves when they
// span less than a second), and the time that window starts.
Worst worstReversals(const std::vector<double>& t, const std::vector<double>& e,
                     std::size_t a, std::size_t b) {
  Worst w;
  b = std::min(b, t.size());
  if (b <= a) return w;
  w.t = t[a];
  std::vector<std::pair<std::size_t, std::size_t>> windows;
  if (t[b - 1] - t[a] < 1.0 - 0.002) {
    windows.emplace_back(a, b);
  } else {
    const std::size_t last = std::max(
        a, static_cast<std::size_t>(
               std::upper_bound(t.begin() + static_cast<long>(a),
                                t.begin() + static_cast<long>(b),
                                t[b - 1] - 1.0 + 1e-6) -
               t.begin()));
    double start = t[a];
    while (true) {
      const std::size_t i = rowAt(t, start);
      if (i >= last) break;
      windows.emplace_back(i, std::min(b, rowAt(t, start + 1.0)));
      start += 0.1;
    }
    windows.emplace_back(last, b);
  }
  for (const auto& [i, j] : windows) {
    const int n = reversals(e, i, j, kReversalCounts);
    if (n > w.count) {
      w.count = n;
      w.t = t[i];
    }
  }
  return w;
}

std::vector<double> traceTimes(const Trace& tr) {
  std::vector<double> t(tr.size());
  for (std::size_t i = 0; i < tr.size(); ++i) t[i] = tr[i].t;
  return t;
}

// Joint j's error as pd_osc.py takes it from a log: the reading less the
// reference, in encoder counts.
std::vector<double> traceError(const Trace& tr, int j) {
  const std::size_t k = static_cast<std::size_t>(j);
  std::vector<double> e(tr.size());
  for (std::size_t i = 0; i < tr.size(); ++i) {
    e[i] = (tr[i].read[k] - tr[i].ref[k]) / kCount;
  }
  return e;
}

// Joint j's speed of the reading at every row as the motion stop takes it
// [rad/s]: over the newest earlier row at least 50 ms back (0 where none
// is).
std::vector<double> traceSpeed(const Trace& tr, int j) {
  const std::size_t k = static_cast<std::size_t>(j);
  const double window = x7::gravity::kStopSpeedWindowS;
  std::vector<double> v(tr.size(), 0.0);
  std::size_t back = 0;
  for (std::size_t i = 0; i < tr.size(); ++i) {
    const double t = tr[i].t;
    while (back + 1 < i && tr[back + 1].t <= t - window) ++back;
    if (tr[back].t <= t - window) {
      v[i] = (tr[i].read[k] - tr[back].read[k]) / (t - tr[back].t);
    }
  }
  return v;
}

// pd_osc.py's moving stretch of a track, rows [a, b): from the home move's
// first row through the rest and the motion to the end of the first second
// after the motion (where the track got DONE), else to the last row of
// the three. {0, 0} when there is none.
std::pair<std::size_t, std::size_t> movingStretch(const Trace& tr) {
  const std::vector<double> t = traceTimes(tr);
  std::size_t a = tr.size(), b = 0;
  std::size_t after_a = tr.size(), after_b = 0;
  for (std::size_t i = 0; i < tr.size(); ++i) {
    const State s = tr[i].st;
    if (s == State::kHome || s == State::kHomeRest || s == State::kTracking) {
      a = std::min(a, i);
      b = std::max(b, i + 1);
    }
    if (s == State::kDone) {
      after_a = std::min(after_a, i);
      after_b = std::max(after_b, i + 1);
    }
  }
  if (b == 0) return {0, 0};
  if (after_b > 0) b = std::min(rowAt(t, t[after_a] + 1.0), after_b);
  return {a, b};
}

const char* stopText(const MotionEnvelope::Stop& s, char* buf, std::size_t n) {
  if (s.kind == MotionEnvelope::Kind::kNone) {
    std::snprintf(buf, n, "none");
  } else {
    std::snprintf(buf, n, "j%d %s %+.2f rad/s at t=%.3f", s.joint,
                  kJointNames[s.joint], s.value, s.t);
  }
  return buf;
}

// The rate study's block (RTCTRL_ARM_TRACK_PERIOD_MS and the other knobs),
// every line beginning "arm rate | <key> |": the run's period, gaps and
// gains, how it ended and whether the motion stop fired; per arm joint the
// motion's largest and rms error, the reversals in the worst sampled
// second of the moving stretch (rings at kTrackRingReversals), the updates
// at the cap and the largest 50 ms speed.
void printRate(const ArmScenario& c, const ArmResult& r, const Trace& tr,
               double kp_scale, double kd_scale) {
  const char* key = c.key.c_str();
  char stop[96];
  const auto [a, b] = movingStretch(tr);
  const std::vector<double> t = traceTimes(tr);
  int rings = 0;
  std::array<Worst, kArmJoints> worst{};
  for (int j = 0; j < kArmJoints; ++j) {
    worst[static_cast<std::size_t>(j)] =
        worstReversals(t, traceError(tr, j), a, b);
    if (worst[static_cast<std::size_t>(j)].count >= kTrackRingReversals) {
      ++rings;
    }
  }
  std::printf(
      "arm rate | %-12s | period %g ms | gaps %s | gains kp x%g kd x%g | "
      "end %s%s | run end: %s | motion stop %s | rings %d joint(s) | "
      "longest interval %.1f ms, %llu above %g ms | moving stretch "
      "t=%.2f to %.2f\n",
      key, 1e3 * c.period_s, c.gaps ? "per cycle" : "none", kp_scale,
      kd_scale, stateName(r.state), r.done ? "" : " NOT DONE",
      rtctrl::arm::describe(r.run_end),
      stopText(r.motion_stop, stop, sizeof stop), rings,
      1e3 * r.max_interval, static_cast<unsigned long long>(r.long_intervals),
      c.period_s == 0.001 ? 5.0 : 5e3 * c.period_s,
      b > a ? t[a] : 0.0, b > a ? t[b - 1] : 0.0);
  for (int j = 0; j < kArmJoints; ++j) {
    const std::size_t k = static_cast<std::size_t>(j);
    const JointResult& o = r.joint[k];
    std::printf(
        "arm rate | %-12s | j%d %-8s | motion max %6.2f rms %6.2f deg | "
        "reversals %3d in the worst second (from t=%.2f)%s | capped %6llu | "
        "fastest %5.2f rad/s\n",
        key, j, kJointNames[j], o.track_err_deg, o.track_rms_deg,
        worst[k].count, worst[k].t,
        worst[k].count >= kTrackRingReversals ? " RINGS" : "",
        static_cast<unsigned long long>(o.pd_clamped), o.speed);
  }
  std::fflush(stdout);
}

// ------------------------------------------------------------- the motions

// A motion made here, 100 frames a second in whole encoder counts as
// x7_teach writes them: every arm joint at once, from its first frame out
// by its own amplitude (over 2.5 s), a short pause, back past the first
// frame by a quarter of it (2.5 s) and home (1 s), at rest at both ends;
// the gripper still. The legs are minimum-jerk, so the way back peaks at
// 1.875 x 1.25 / 2.5 = 0.9375 amplitudes per second: about 0.6, 0.2, 0.5,
// 0.5, 0.5, 0.8 and 0.1 rad/s on joints 0 to 6. 7.6 s of frames, 8.0 s
// with SplineTrajectory's rests. The pan's column spans 0.8 rad (46
// degrees).
std::vector<std::vector<double>> madeFrames() {
  const Posture pose{0.2, -0.6, 0.1, -1.2, 0.1, -0.4, 0.2, 0.0};
  const Arm7 amp{0.64, 0.213, -0.533, -0.533, 0.533, 0.853, -0.107};
  struct Leg {
    double to, over;  // a share of the amplitude, [s]
  };
  const Leg legs[] = {{0.0, 0.5},   {1.0, 2.5}, {1.0, 0.3},
                      {-0.25, 2.5}, {0.0, 1.0}, {0.0, 0.8}};
  std::vector<std::vector<double>> frames;
  const auto row = [&](double share) {
    std::vector<double> q(pose.begin(), pose.end());
    for (std::size_t j = 0; j < kArmJoints; ++j) {
      q[j] = std::round((pose[j] + amp[j] * share) / kCount) * kCount;
    }
    return q;
  };
  double from = 0.0;
  for (const Leg& leg : legs) {
    const int n = static_cast<int>(std::lround(leg.over / 0.01));
    for (int k = 0; k < n; ++k) {
      const double u = static_cast<double>(k) / n;
      const double s = u * u * u * (10.0 - 15.0 * u + 6.0 * u * u);
      frames.push_back(row(from + (leg.to - from) * s));
    }
    from = leg.to;
  }
  frames.push_back(row(from));
  return frames;
}

const SplineTrajectory& made() {
  static const SplineTrajectory motion(madeFrames(), 0.01,
                                       SplineTrajectory::Options{});
  return motion;
}

std::unique_ptr<SplineTrajectory> taught() {
  const char* path = std::getenv("RTCTRL_TRACK_REFERENCE");
  if (path == nullptr || *path == '\0') {
    std::printf("RTCTRL_TRACK_REFERENCE is not set: skipped\n");
    return nullptr;
  }
  ChainModel model{kModelPath};
  JointMap map{model};
  const rtctrl::model::ZvsTrajectory zvs(path, map);
  return std::make_unique<SplineTrajectory>(
      SplineTrajectory::fromZvs(zvs, SplineTrajectory::Options{}));
}

Posture firstFrame(const SplineTrajectory& motion) {
  ZVector q(kCanonicalDof);
  motion.sample(0.0, q.get());
  Posture p{};
  for (int i = 0; i < kCanonicalDof; ++i) p[static_cast<std::size_t>(i)] = q[i];
  return p;
}

// The posture an operator sets by hand: upright, the elbow bent 90 degrees,
// the gripper on the motion's first frame.
Posture uprightRelease(const Posture& first) {
  Posture p{};
  p[kElbow] = -90.0 * kDegToRad;
  p[kGripper] = first[kGripper];
  return p;
}

// Every posture of `motion` (at 1 ms) and `postures` within the model's
// joint limits, printed with the motion's columns.
bool withinLimits(const SplineTrajectory& motion,
                  const std::vector<Posture>& postures, bool print) {
  ChainModel model{kModelPath};
  JointMap map{model};
  Arm7 lo{}, hi{}, col_lo{}, col_hi{}, peak{};
  col_lo.fill(1e9);
  col_hi.fill(-1e9);
  for (int j = 0; j < kArmJoints; ++j) {
    const std::size_t k = static_cast<std::size_t>(j);
    lo[k] = model.jointMin(map.linkId(j));
    hi[k] = model.jointMax(map.linkId(j));
  }
  ZVector q(kCanonicalDof), dq(kCanonicalDof), ddq(kCanonicalDof);
  for (double t = 0.0; t <= motion.duration(); t += 0.001) {
    motion.sample(t, q.get(), dq.get(), ddq.get());
    for (int j = 0; j < kArmJoints; ++j) {
      const std::size_t k = static_cast<std::size_t>(j);
      col_lo[k] = std::min(col_lo[k], q[j]);
      col_hi[k] = std::max(col_hi[k], q[j]);
      peak[k] = std::max(peak[k], std::fabs(dq[j]));
    }
  }
  bool ok = true;
  for (std::size_t k = 0; k < kArmJoints; ++k) {
    if (!(col_lo[k] >= lo[k] && col_hi[k] <= hi[k])) ok = false;
    for (const Posture& p : postures) {
      if (!(p[k] >= lo[k] && p[k] <= hi[k])) ok = false;
    }
  }
  if (print) {
    const Posture first = firstFrame(motion);
    std::printf("arm track | motion: %zu frames, %.2f s\n", motion.frames(),
                motion.duration());
    for (int j = 0; j < kArmJoints; ++j) {
      const std::size_t k = static_cast<std::size_t>(j);
      std::printf("arm track | motion | j%d %-8s | first %+7.1f deg | column "
                  "%+7.1f to %+7.1f deg | peak %.2f rad/s | limits %+6.1f to "
                  "%+6.1f deg\n",
                  j, kJointNames[j], kRadToDeg * first[k],
                  kRadToDeg * col_lo[k], kRadToDeg * col_hi[k], peak[k],
                  kRadToDeg * lo[k], kRadToDeg * hi[k]);
    }
    std::fflush(stdout);
  }
  return ok;
}

// The made motion's case: the proposed set on the nominal plant, released
// 3 degrees off the first frame on every arm joint (alternating in sign),
// the gripper on it.
ArmScenario madeCase(const char* key) {
  ArmScenario c;
  c.key = key;
  c.motion = &made();
  c.set = proposedSet();
  c.plant = nominalPlant();
  c.release_name = "first frame +-3 deg";
  c.release = firstFrame(made());
  for (std::size_t j = 0; j < kArmJoints; ++j) {
    c.release[j] += (j % 2 == 0 ? 3.0 : -3.0) * kDegToRad;
  }
  return c;
}

// The taught motion's runs (the hidden cases [arm_track_taught] and
// [arm_track_push]), each with what [arm_track_taught] expects of it.
// finish: the healthy runs end DONE with no watch broken; leave: a joint
// that cannot follow must end the track (a hold or NOT ARRIVED), never
// DONE; by_stall: ... and it is the tilt's stall watch that ends it (the
// loss watch cannot see a standing tilt: its column spans 19 degrees)
enum class Expect { kFinish, kLeave, kLeaveByTiltStall };
struct TaughtRun {
  const char* key;
  ArmSet set;
  ArmPlant plant;
  bool upright;
  Expect expect;
};

std::vector<TaughtRun> taughtRuns() {
  const ArmSet proposed = proposedSet();
  ArmPlant rotor_lo = nominalPlant();
  rotor_lo.name = "nominal, rotor 0.005";
  rotor_lo.rotor.fill(0.005);
  ArmPlant rotor_hi = nominalPlant();
  rotor_hi.name = "nominal, rotor 0.05";
  rotor_hi.rotor.fill(0.05);
  ArmPlant pan5 = nominalPlant();
  pan5.name = "nominal, pan 5/5 Nm";
  pan5.fs[kPan] = 5.0;
  pan5.fk[kPan] = 5.0;
  ArmPlant tilt5 = nominalPlant();
  tilt5.name = "nominal, tilt plain 5/5 Nm";
  tilt5.tilt_load = false;
  tilt5.fs[kTilt] = 5.0;
  tilt5.fk[kTilt] = 5.0;
  ArmPlant elbow16 = nominalPlant();
  elbow16.name = "nominal, elbow 1.6/1.6 Nm";
  elbow16.fs[kElbow] = 1.6;
  elbow16.fk[kElbow] = 1.6;
  ArmPlant s19_rotor_lo = sitting19Plant(1.0, "sitting 19, rotor 0.005");
  s19_rotor_lo.rotor.fill(0.005);
  return {
      {"a-nominal", proposed, nominalPlant(), true, Expect::kFinish},
      {"a-x0.5", proposed, scaledPlant(0.5, "x0.5"), true, Expect::kFinish},
      {"a-x1.5", proposed, scaledPlant(1.5, "x1.5"), true, Expect::kFinish},
      {"a-free", proposed, nearFreePlant(), true, Expect::kFinish},
      {"a-rotor0.005", proposed, rotor_lo, true, Expect::kFinish},
      {"a-rotor0.05", proposed, rotor_hi, true, Expect::kFinish},
      {"b", proposed, nominalPlant(), false, Expect::kFinish},
      {"c", tableSet(), nominalPlant(), true, Expect::kFinish},
      {"d-i", proposed, pan5, true, Expect::kLeave},
      {"d-ii", proposed, pan5, false, Expect::kLeave},
      {"d-iii", proposed, tilt5, false, Expect::kLeaveByTiltStall},
      {"d-iv", proposed, elbow16, true, Expect::kLeave},
      // sitting 19's plant: the set that ran there, then its levels. At
      // one and a half times that friction the elbow's breakaway (1.2 Nm)
      // is over what the slow home move brings up, with either set: the
      // elbow stays behind and the motion does not start (the stall watch
      // with the set that ran, NOT ARRIVED with the levels).
      {"e-ran", proposed, sitting19Plant(1.0, "sitting 19"), true,
       Expect::kFinish},
      {"e-ran-x0.5", proposed, sitting19Plant(0.5, "sitting 19 x0.5"), true,
       Expect::kFinish},
      {"e-ran-x1.5", proposed, sitting19Plant(1.5, "sitting 19 x1.5"), true,
       Expect::kLeave},
      {"e-levels", sitting19LevelsSet(), sitting19Plant(1.0, "sitting 19"),
       true, Expect::kFinish},
      {"e-levels-x0.5", sitting19LevelsSet(),
       sitting19Plant(0.5, "sitting 19 x0.5"), true, Expect::kFinish},
      {"e-levels-x1.5", sitting19LevelsSet(),
       sitting19Plant(1.5, "sitting 19 x1.5"), true, Expect::kLeave},
      {"e-levels-free", sitting19LevelsSet(), nearFreePlant(), true,
       Expect::kFinish},
      {"e-levels-nominal", sitting19LevelsSet(), nominalPlant(), true,
       Expect::kFinish},
      {"e-levels-first", sitting19LevelsSet(),
       sitting19Plant(1.0, "sitting 19"), false, Expect::kFinish},
      // the elbow's level alone (0.4 Nm above), the other joints' levels
      // held
      {"f-0.2", sitting19LevelsSet(0.2), sitting19Plant(1.0, "sitting 19"),
       true, Expect::kFinish},
      {"f-0.3", sitting19LevelsSet(0.3), sitting19Plant(1.0, "sitting 19"),
       true, Expect::kFinish},
      {"f-0.2-x0.5", sitting19LevelsSet(0.2),
       sitting19Plant(0.5, "sitting 19 x0.5"), true, Expect::kFinish},
      {"f-0.3-x0.5", sitting19LevelsSet(0.3),
       sitting19Plant(0.5, "sitting 19 x0.5"), true, Expect::kFinish},
      {"f-0.2-x1.5", sitting19LevelsSet(0.2),
       sitting19Plant(1.5, "sitting 19 x1.5"), true, Expect::kLeave},
      {"f-0.3-x1.5", sitting19LevelsSet(0.3),
       sitting19Plant(1.5, "sitting 19 x1.5"), true, Expect::kLeave},
      {"f-0.2-free", sitting19LevelsSet(0.2), nearFreePlant(), true,
       Expect::kFinish},
      {"f-0.3-free", sitting19LevelsSet(0.3), nearFreePlant(), true,
       Expect::kFinish},
      {"f-0.2-first", sitting19LevelsSet(0.2),
       sitting19Plant(1.0, "sitting 19"), false, Expect::kFinish},
      {"f-0.3-first", sitting19LevelsSet(0.3),
       sitting19Plant(1.0, "sitting 19"), false, Expect::kFinish},
      // the arm's final settings on sitting 19's friction with the lightest
      // rotor inertia published for these servos (0.005 kg m^2; the plants
      // above carry 0.02): the rate study's sensitivity run
      {"f-0.3-rotor0.005", sitting19LevelsSet(0.3), s19_rotor_lo, true,
       Expect::kFinish},
  };
}

// ------------------------------------------------------------- the knobs

// The rate study's knobs (the header comment's three).
struct RateKnobs {
  bool set = false;  // any of the three given
  double period_s = 0.001;
  bool gaps = true;
  double kp_scale = 1.0, kd_scale = 1.0;
};

RateKnobs rateKnobs() {
  RateKnobs k;
  const char* period = std::getenv("RTCTRL_ARM_TRACK_PERIOD_MS");
  if (period != nullptr && *period != '\0') {
    double ms = 0.0;
    REQUIRE(std::sscanf(period, "%lf", &ms) == 1);
    REQUIRE(ms >= 1.0);
    REQUIRE(ms <= 20.0);
    k.period_s = ms * 1e-3;
    k.set = true;
  }
  const char* gaps = std::getenv("RTCTRL_ARM_TRACK_GAPS");
  if (gaps != nullptr && *gaps != '\0') {
    REQUIRE(std::string(gaps) == "none");
    k.gaps = false;
    k.set = true;
  }
  const char* gain = std::getenv("RTCTRL_ARM_TRACK_GAIN_SCALE");
  if (gain != nullptr && *gain != '\0') {
    REQUIRE(std::sscanf(gain, "%lf,%lf", &k.kp_scale, &k.kd_scale) == 2);
    REQUIRE(k.kp_scale > 0.0);
    REQUIRE(k.kd_scale > 0.0);
    k.set = true;
  }
  return k;
}

void applyRateKnobs(const RateKnobs& k, ArmScenario& c) {
  c.period_s = k.period_s;
  c.gaps = k.gaps;
  if (k.kp_scale != 1.0 || k.kd_scale != 1.0) {
    for (JointSet& s : c.set.joint) {
      s.kp *= k.kp_scale;
      s.kd *= k.kd_scale;
    }
    char name[64];
    std::snprintf(name, sizeof name, ", kp x%g kd x%g", k.kp_scale,
                  k.kd_scale);
    c.set.name += name;
  }
}

// --------------------------------------------------------- the push study

constexpr double kPushTailS = 8.0;    // both runs watched this long after
                                      // the track's last change of state
constexpr double kPushBackDeg = 0.5;  // "back": within this of the
                                      // unpushed run
constexpr double kPushAfterS = 3.0;   // the stretch after the push judged

struct PushRequest {
  std::string when, direction;
  double newtons = 0.0, rise_s = 0.0, hold_s = 0.0, fall_s = 0.0;
};

bool parsePush(const char* text, PushRequest* p) {
  char when[32] = "", direction[32] = "";
  if (std::sscanf(text, "%31[^,],%31[^,],%lf,%lf,%lf,%lf", when, direction,
                  &p->newtons, &p->rise_s, &p->hold_s, &p->fall_s) != 6) {
    return false;
  }
  p->when = when;
  p->direction = direction;
  return true;
}

// The named moments, from the motion and the unpushed run: the motion's
// times [s since its start] of the pan's fastest reference and of the
// elbow's fastest while the pan's is under a quarter of its peak, with
// those speeds [rad/s]; the run's times of the motion's start, the track's
// DONE and the home move.
struct PushTimes {
  double t_motion = -1.0, t_done = -1.0, home_from = -1.0, home_to = -1.0;
  double pan_peak_t = -1.0, pan_peak = 0.0;
  double elbow_t = -1.0, elbow_speed = 0.0;
};

PushTimes pushTimes(const SplineTrajectory& motion, const ArmResult& r,
                    const Trace& tr) {
  PushTimes w;
  w.t_motion = r.t_motion;
  for (const TraceRow& row : tr) {
    if (row.st == State::kDone && w.t_done < 0.0) w.t_done = row.t;
    if (row.st == State::kHome && w.home_from < 0.0) w.home_from = row.t;
    if (row.st == State::kHomeRest && w.home_to < 0.0) w.home_to = row.t;
  }
  ZVector q(kCanonicalDof), dq(kCanonicalDof), ddq(kCanonicalDof);
  std::vector<double> ts, pan, elbow_v;
  for (double t = 0.0; t <= motion.duration(); t += 0.001) {
    motion.sample(t, q.get(), dq.get(), ddq.get());
    ts.push_back(t);
    pan.push_back(std::fabs(dq[kPan]));
    elbow_v.push_back(std::fabs(dq[kElbow]));
  }
  for (std::size_t i = 0; i < ts.size(); ++i) {
    if (pan[i] > w.pan_peak) {
      w.pan_peak = pan[i];
      w.pan_peak_t = ts[i];
    }
  }
  for (std::size_t i = 0; i < ts.size(); ++i) {
    if (pan[i] < 0.25 * w.pan_peak && elbow_v[i] > w.elbow_speed) {
      w.elbow_speed = elbow_v[i];
      w.elbow_t = ts[i];
    }
  }
  return w;
}

// The onset [run time] of a push named `when` with the given rise and hold.
double pushOnset(const std::string& when, const PushTimes& w, double rise_s,
                 double hold_s) {
  const double centre = rise_s + 0.5 * hold_s;  // onset to the hold's middle
  if (when == "m1") return w.t_motion + w.pan_peak_t - centre;
  if (when == "m2") return w.t_motion + w.elbow_t - centre;
  if (when == "r") return w.t_done + 1.0;
  if (when == "h") return 0.5 * (w.home_from + w.home_to) - centre;
  if (when.size() > 1 && when[0] == 't') return std::atof(when.c_str() + 1);
  FAIL("RTCTRL_ARM_PUSH: unknown time " << when);
  return 0.0;
}

// ... and the forms beyond the named moments: eSECONDS (after the release
// marker, run time kEngageS), xSECONDS (into the motion, from the unpushed
// run's start) and, for the second push only, aSECONDS (after the first
// push's force ends, prev_end). Without a track (w null) only e, t and a.
double onsetOf(const std::string& when, const PushTimes* w, double rise_s,
               double hold_s, double prev_end) {
  if (when.size() > 1 && when[0] == 'e') {
    return kEngageS + std::atof(when.c_str() + 1);
  }
  if (when.size() > 1 && when[0] == 'a') {
    REQUIRE(prev_end > 0.0);
    return prev_end + std::atof(when.c_str() + 1);
  }
  if (when.size() > 1 && when[0] == 'x') {
    REQUIRE(w != nullptr);
    return w->t_motion + std::atof(when.c_str() + 1);
  }
  if (w == nullptr) {
    REQUIRE(when.size() > 1);
    REQUIRE(when[0] == 't');
    return std::atof(when.c_str() + 1);
  }
  return pushOnset(when, *w, rise_s, hold_s);
}

// A hold run goes on this long after the last push's force ends [s].
constexpr double kHoldTailS = 5.0;

// A world direction named `name` at the true posture q: side (horizontal,
// perpendicular to the reach from the pan axis to the push's point, the
// way that turns the hand about +z), down, up, in (horizontal, along the
// reach toward the pan axis); a leading '-' turns any of them around.
std::array<double, 3> pushDirection(const std::string& name,
                                    const Arm7& q) {
  if (!name.empty() && name[0] == '-') {
    std::array<double, 3> u = pushDirection(name.substr(1), q);
    for (double& x : u) x = -x;
    return u;
  }
  ChainModel model{kModelPath};
  JointMap map{model};
  ZVector q8(kCanonicalDof), q9(rtctrl::model::kModelDof);
  for (int j = 0; j < kArmJoints; ++j) q8[j] = q[static_cast<std::size_t>(j)];
  map.expand(q8.get(), q9.get());
  model.fk(q9.get());
  const zVec3D p = model.linkWorldPos(model.linkIndex(kPushLink));
  const zVec3D a = model.linkWorldPos(map.linkId(kPan));
  const double rx = p.e[0] - a.e[0], ry = p.e[1] - a.e[1];
  const double n = std::hypot(rx, ry);
  REQUIRE(n > 0.05);
  if (name == "side") return {-ry / n, rx / n, 0.0};
  if (name == "in") return {-rx / n, -ry / n, 0.0};
  if (name == "up") return {0.0, 0.0, 1.0};
  if (name == "down") return {0.0, 0.0, -1.0};
  FAIL("RTCTRL_ARM_PUSH: unknown direction " << name);
  return {};
}

// The hand's stiffness from kp and the Jacobian at the true posture q, for
// a force along u, without friction, caps or limits: each joint's torque
// per newton (J^T u)_j, the deflection along u per newton sum_j
// (J^T u)_j^2 / kp_j, and the smallest force at which a joint's feedback
// (F |J^T u|_j at rest on its reference) reaches its cap, with the joint.
struct HandCalc {
  Arm7 lever{};           // [Nm/N]
  double mm_per_n = 0.0;  // [mm/N]
  int cap_joint = -1;
  double cap_n = 0.0;  // [N]
};

HandCalc handCalc(const Arm7& q, const std::array<double, 3>& u,
                  const ArmSet& set) {
  ChainModel model{kModelPath};
  JointMap map{model};
  ZVector q8(kCanonicalDof), tau8(kCanonicalDof);
  for (int j = 0; j < kArmJoints; ++j) q8[j] = q[static_cast<std::size_t>(j)];
  model.forceJointTorque(map, q8.get(), model.linkIndex(kPushLink),
                         {0.0, 0.0, 0.0}, u, tau8.get());
  HandCalc h;
  h.cap_n = std::numeric_limits<double>::infinity();
  for (int j = 0; j < kArmJoints; ++j) {
    const std::size_t k = static_cast<std::size_t>(j);
    h.lever[k] = tau8[j];
    h.mm_per_n += 1e3 * tau8[j] * tau8[j] / set.joint[k].kp;
    if (std::fabs(tau8[j]) > 1e-9) {
      const double f = set.joint[k].cap / std::fabs(tau8[j]);
      if (f < h.cap_n) {
        h.cap_n = f;
        h.cap_joint = j;
      }
    }
  }
  return h;
}

void printHandCalc(const char* key, const char* what, double t,
                   const Arm7& q, const ArmSet& set) {
  for (const char* name : {"side", "down", "up", "in"}) {
    const std::array<double, 3> u = pushDirection(name, q);
    const HandCalc h = handCalc(q, u, set);
    std::printf("arm push | %s | hand calc %s t=%.3f %-4s u=%+.3f,%+.3f,%+.3f "
                "| J^T u Nm/N:",
                key, what, t, name, u[0], u[1], u[2]);
    for (int j = 0; j < kArmJoints; ++j) {
      std::printf(" j%d %+.4f", j, h.lever[static_cast<std::size_t>(j)]);
    }
    std::printf(" | %.3f mm/N, %.3f N/mm | first cap j%d at %.2f N\n",
                h.mm_per_n, 1.0 / h.mm_per_n, h.cap_joint, h.cap_n);
  }
}

// "j1@20.310": a joint and a time, or "none".
std::string jointAt(int joint, double t) {
  if (joint < 0) return "none";
  char buf[48];
  std::snprintf(buf, sizeof buf, "j%d@%.3f", joint, t);
  return buf;
}

std::string stopToken(const MotionEnvelope::Stop& s) {
  if (s.kind == MotionEnvelope::Kind::kNone) return "none";
  char buf[64];
  std::snprintf(buf, sizeof buf, "j%d:%+.3f@%.3f", s.joint, s.value, s.t);
  return buf;
}

// The pushed run against the unpushed one, every line beginning "arm push
// | <key> |": a summary line of key=value tokens, one such line per arm
// joint, and a line for the motion stop when it fired. The two runs are
// compared row for row while their times agree (the same gaps, the same
// steps), from the push's onset up to t_until (a second push's onset;
// the run's end for the last push).
void printPush(const char* key, const std::string& run_key,
               const PushRequest& p, double onset,
               const std::array<double, 3>& u, const ArmResult& rb,
               const Trace& tb, const ArmResult& rp, const Trace& tp,
               double headroom,
               double t_until = std::numeric_limits<double>::infinity()) {
  std::size_t n = std::min(tb.size(), tp.size());
  for (std::size_t i = 0; i < n; ++i) {
    if (tb[i].t != tp[i].t) {
      n = i;
      break;
    }
  }
  const std::vector<double> t = traceTimes(tp);
  const std::vector<double> tbt = traceTimes(tb);
  n = std::min(n, rowAt(t, t_until));
  const double t_release = onset + p.rise_s + p.hold_s;  // the fall begins
  const double t_end = t_release + p.fall_s;             // the force is 0
  const std::size_t i0 = std::min(n, rowAt(t, onset));
  const std::size_t ir = std::min(n, rowAt(t, t_release));
  const std::size_t ie = std::min(n, rowAt(t, t_end));
  const std::size_t i_after = std::min(n, rowAt(t, t_end + kPushAfterS));
  const std::size_t r_after = std::min(n, rowAt(t, t_release + kPushAfterS));
  const double nan = std::numeric_limits<double>::quiet_NaN();

  // the hand (the push's point)
  double hand_max = 0.0, hand_max_t = nan, hand_u_max = 0.0;
  double hold_sum = 0.0;
  int hold_n = 0;
  const std::size_t hold_from = std::min(n, rowAt(t, t_release - 0.2));
  for (std::size_t i = i0; i < n; ++i) {
    double sq = 0.0, along = 0.0;
    for (int k = 0; k < 3; ++k) {
      const double d = tp[i].tcp[k] - tb[i].tcp[k];
      sq += d * d;
      along += d * u[k];
    }
    const double mm = 1e3 * std::sqrt(sq);
    if (mm > hand_max) {
      hand_max = mm;
      hand_max_t = t[i];
    }
    hand_u_max = std::max(hand_u_max, 1e3 * along);
    if (i >= hold_from && i < ir) {
      hold_sum += 1e3 * along;
      ++hold_n;
    }
  }
  const double hand_u_hold = hold_n > 0 ? hold_sum / hold_n : nan;
  // The hand at the release and at the first protective event (the motion
  // stop, or the watch that ended the track): after a hold the largest
  // displacement above keeps growing as the unpushed run moves on, and
  // after a motion stop the arm would be limp.
  const auto handAt = [&](double x) {
    const std::size_t i = rowAt(t, x);
    if (std::isnan(x) || i >= n) return nan;
    double sq = 0.0;
    for (int k = 0; k < 3; ++k) {
      const double d = tp[i].tcp[k] - tb[i].tcp[k];
      sq += d * d;
    }
    return 1e3 * std::sqrt(sq);
  };
  const char* event = "none";
  double event_t = nan;
  if (rp.motion_stop.kind != MotionEnvelope::Kind::kNone) {
    event = "stop";
    event_t = rp.motion_stop.t;
  }
  if (rp.loss.joint >= 0 && !(rp.loss.t >= event_t)) {
    event = "loss";
    event_t = rp.loss.t;
  }
  if (rp.stall.joint >= 0 && !(rp.stall.t >= event_t)) {
    event = "stall";
    event_t = rp.stall.t;
  }
  const double hand_event = handAt(event_t);
  const double hand_release = handAt(t_release);

  // per joint
  struct J {
    double dev = 0.0, dev_t = std::numeric_limits<double>::quiet_NaN();
    double err = 0.0, err_base = 0.0;
    double v_during = 0.0, v_after = 0.0, v_base = 0.0;
    std::uint64_t capped = 0, capped_base = 0;
    double cap_longest = 0.0;
    double cap_first = std::numeric_limits<double>::quiet_NaN();
    double back = 0.0;  // [s] after the force's end; < 0: never
    Worst rev, rev_base;
  };
  std::array<J, kArmJoints> o{};
  double v_max = 0.0, v_max_t = nan;
  int v_max_j = -1;
  std::string capped_joints;
  double cap_first_any = nan;
  for (int j = 0; j < kArmJoints; ++j) {
    const std::size_t k = static_cast<std::size_t>(j);
    J& x = o[k];
    const std::vector<double> vp = traceSpeed(tp, j);
    const std::vector<double> vb = traceSpeed(tb, j);
    std::size_t run_from = n;  // the first row of a stretch at the cap
    for (std::size_t i = i0; i < n; ++i) {
      const double dev = kRadToDeg * std::fabs(tp[i].q[k] - tb[i].q[k]);
      if (dev > x.dev) {
        x.dev = dev;
        x.dev_t = t[i];
      }
      x.err = std::max(x.err,
                       kRadToDeg * std::fabs(tp[i].q[k] - tp[i].ref[k]));
      x.err_base = std::max(x.err_base,
                            kRadToDeg * std::fabs(tb[i].q[k] - tb[i].ref[k]));
      const double v = std::fabs(vp[i]);
      if (i < ie) x.v_during = std::max(x.v_during, v);
      if (i >= ie && i < i_after) x.v_after = std::max(x.v_after, v);
      if (i < i_after) x.v_base = std::max(x.v_base, std::fabs(vb[i]));
      if (v > v_max) {
        v_max = v;
        v_max_t = t[i];
        v_max_j = j;
      }
      if (tb[i].capped[k]) ++x.capped_base;
      if (tp[i].capped[k]) {
        ++x.capped;
        if (std::isnan(x.cap_first)) x.cap_first = t[i];
        if (run_from == n) run_from = i;
        // the stretch's length, its last update's period included
        const double period = i > 0 ? t[i] - t[i - 1] : 0.0;
        x.cap_longest = std::max(x.cap_longest, t[i] - t[run_from] + period);
      } else {
        run_from = n;
      }
    }
    if (x.capped > 0) {
      if (!capped_joints.empty()) capped_joints += ",";
      capped_joints += std::to_string(j);
      if (std::isnan(cap_first_any) || x.cap_first < cap_first_any) {
        cap_first_any = x.cap_first;
      }
    }
    std::size_t last_out = n;  // the last row beyond kPushBackDeg
    for (std::size_t i = ie; i < n; ++i) {
      if (kRadToDeg * std::fabs(tp[i].q[k] - tb[i].q[k]) > kPushBackDeg) {
        last_out = i;
      }
    }
    if (last_out == n) {
      x.back = 0.0;
    } else if (last_out + 1 >= n) {
      x.back = -1.0;
    } else {
      x.back = t[last_out + 1] - t_end;
    }
    x.rev = worstReversals(t, traceError(tp, j), ir, r_after);
    x.rev_base = worstReversals(tbt, traceError(tb, j), ir, r_after);
  }

  std::uint64_t over = 0;
  double torque_max = 0.0;
  for (std::size_t k = 0; k < kArmJoints; ++k) {
    over += rp.cmd_over_plant[k];
    torque_max = std::max(torque_max, rp.push_torque[k]);
  }
  const char* state = rp.state == State::kHeld
                          ? (rp.loss.joint >= 0 ? "held-loss" : "held-stall")
                      : rp.state == State::kNotArrived ? "not-arrived"
                      : rp.state == State::kDone       ? "done"
                      : rp.state == State::kNone       ? "hold"
                                                       : "other";
  std::printf(
      "arm push | %s | summary run=%s when=%s dir=%s N=%g rise=%g hold=%g "
      "fall=%g onset=%.3f release=%.3f end=%.3f u=%+.3f,%+.3f,%+.3f "
      "state=%s%s loss=%s stall=%s arrival=%s stop=%s stop_base=%s "
      "run_end=%s vmax=%.3f vmax_j=%d vmax_t=%.3f hand_max_mm=%.2f "
      "hand_max_t=%.3f hand_u_hold_mm=%.3f hand_u_max_mm=%.3f "
      "hand_release_mm=%.2f event=%s event_t=%.3f hand_event_mm=%.2f "
      "k_n_per_mm=%.3f capped_joints=%s cap_first_t=%.3f "
      "cmd_over_plant=%llu push_torque_max=%.3f headroom=%.3f "
      "gripper_torque=%.2g compared_to=%.3f\n",
      key, run_key.c_str(), p.when.c_str(), p.direction.c_str(), p.newtons,
      p.rise_s, p.hold_s, p.fall_s, onset, t_release, t_end, u[0], u[1], u[2],
      state, rp.done ? "" : "-NOT-DONE",
      jointAt(rp.loss.joint, rp.loss.t).c_str(),
      jointAt(rp.stall.joint, rp.stall.t).c_str(),
      jointAt(rp.arrival.joint, rp.arrival.t).c_str(),
      stopToken(rp.motion_stop).c_str(), stopToken(rb.motion_stop).c_str(),
      rtctrl::arm::describe(rp.run_end), v_max, v_max_j, v_max_t, hand_max,
      hand_max_t, hand_u_hold, hand_u_max, hand_release, event, event_t,
      hand_event, hand_u_hold > 0.0 ? p.newtons / hand_u_hold : nan,
      capped_joints.empty() ? "none" : capped_joints.c_str(), cap_first_any,
      static_cast<unsigned long long>(over), torque_max, headroom,
      rp.push_gripper_torque, n > 0 ? t[n - 1] : nan);
  for (int j = 0; j < kArmJoints; ++j) {
    const J& x = o[static_cast<std::size_t>(j)];
    std::printf(
        "arm push | %s | joint j=%d name=%s dev_deg=%.3f dev_t=%.3f "
        "err_deg=%.3f err_base_deg=%.3f v_during=%.3f v_after=%.3f "
        "v_base=%.3f capped=%llu capped_base=%llu cap_longest_s=%.3f "
        "cap_first_t=%.3f back_s=%.3f rev=%d rev_t=%.2f rev_base=%d "
        "push_nm=%.3f\n",
        key, j, kJointNames[j], x.dev, x.dev_t, x.err, x.err_base, x.v_during,
        x.v_after, x.v_base, static_cast<unsigned long long>(x.capped),
        static_cast<unsigned long long>(x.capped_base), x.cap_longest,
        x.cap_first, x.back, x.rev.count, x.rev.t, x.rev_base.count,
        rp.push_torque[static_cast<std::size_t>(j)]);
  }
  if (rp.motion_stop.kind != MotionEnvelope::Kind::kNone) {
    char stop[96];
    std::printf("arm push | %s | MOTION STOP: %s (%.1f rad/s over 50 ms): "
                "on the arm the run ends there with the arm limp; the "
                "figures above go on past it\n",
                key, stopText(rp.motion_stop, stop, sizeof stop),
                kMotionStop);
  }
  std::printf(
      "arm push | %s | units: dev = true position less the unpushed run's, "
      "err = true position less the reference, both deg, largest from the "
      "onset on; v = 50 ms mean speed of the reading, rad/s, during the push "
      "(onset to the force's end) and the %g s after it, v_base the unpushed "
      "run's over both; capped = updates at the feedback's cap from the "
      "onset on, cap_longest_s the longest unbroken stretch; back_s = from "
      "the force's end until the joint stays within %g deg of the unpushed "
      "run (-1: not by the end); rev = reversals (pd_osc.py, %g counts) in "
      "the worst sampled second from the release (the fall's start) over "
      "%g s; hand = the push's point, mm, against the unpushed run "
      "(u_hold: along the force, mean of the hold's last 0.2 s)\n",
      key, kPushAfterS, kPushBackDeg, kReversalCounts, kPushAfterS);
  std::fflush(stdout);
}

// The push's point (kPushLink's origin) in the world [m] for arm joints q,
// the gripper at `gripper`.
struct TcpFk {
  ChainModel model{kModelPath};
  JointMap map{model};
  const int link = model.linkIndex(kPushLink);
  ZVector q8{kCanonicalDof};
  ZVector q9{rtctrl::model::kModelDof};
  std::array<double, 3> at(const Arm7& q, double gripper) {
    for (int j = 0; j < kArmJoints; ++j) q8[j] = q[static_cast<std::size_t>(j)];
    q8[kGripper] = gripper;
    map.expand(q8.get(), q9.get());
    model.fk(q9.get());
    const zVec3D p = model.linkWorldPos(link);
    return {p.e[0], p.e[1], p.e[2]};
  }
};

double distMm(const std::array<double, 3>& a, const std::array<double, 3>& b) {
  double sq = 0.0;
  for (int k = 0; k < 3; ++k) sq += (a[k] - b[k]) * (a[k] - b[k]);
  return 1e3 * std::sqrt(sq);
}

// Per push, after printPush's lines: one "arm push | <key> | more ..." line
// of key=value tokens over the push's window (its onset up to t_until):
//  * the hand (the push's point) [mm]: hand_onset_mm, its distance from the
//    unpushed run's at the onset (what an earlier push left);
//    hand_push_mm, the largest change of that difference from the onset to
//    the force's end (what this push adds); hand_seen_mm, the pushed run's
//    own largest travel from where it was at the onset, over the same
//    stretch (what an operator sees); hand_cmd_mm and hand_ref_mm, the
//    unpushed run's travel over it (its true hand, and its reference
//    posture's: the motion's own travel);
//  * per arm joint, rel_deg: the reading's largest distance from the
//    release posture over the window [deg] (the hold's 30 degree stop),
//    and dev_onset_deg: the true position's distance from the unpushed
//    run's at the onset [deg];
//  * the first sample in the window over each of the hold's two stops,
//    taken apart: speed2 (2 rad/s over 50 ms on the reading) and disp30 (30
//    degrees from the release posture); and app_stop, the run's own motion
//    stop as the app takes it (the hold's both, the track's speed alone;
//    latched: on the arm the first one ends the run with the arm limp).
void printPushMore(const char* key, const PushRequest& p, double onset,
                   double t_until, const Trace& tb, const ArmResult& rp,
                   const Trace& tp, double gripper) {
  std::size_t n = std::min(tb.size(), tp.size());
  for (std::size_t i = 0; i < n; ++i) {
    if (tb[i].t != tp[i].t) {
      n = i;
      break;
    }
  }
  const std::vector<double> t = traceTimes(tp);
  n = std::min(n, rowAt(t, t_until));
  const double nan = std::numeric_limits<double>::quiet_NaN();
  const double t_end = onset + p.rise_s + p.hold_s + p.fall_s;
  const std::size_t i0 = std::min(n, rowAt(t, onset));
  const std::size_t ie = std::min(n, rowAt(t, t_end) + 1);  // the end's row in
  double hand_onset = nan, hand_push = nan, hand_seen = nan, hand_cmd = nan;
  double hand_ref = nan;
  Arm7 dev_onset{};
  dev_onset.fill(nan);
  if (i0 < n) {
    TcpFk fk;
    std::array<double, 3> d0{};
    for (int k = 0; k < 3; ++k) d0[k] = tp[i0].tcp[k] - tb[i0].tcp[k];
    hand_onset = 1e3 * std::sqrt(d0[0] * d0[0] + d0[1] * d0[1] + d0[2] * d0[2]);
    const std::array<double, 3> ref0 = fk.at(tb[i0].ref, gripper);
    hand_push = hand_seen = hand_cmd = hand_ref = 0.0;
    for (std::size_t i = i0; i < ie; ++i) {
      std::array<double, 3> d{};
      for (int k = 0; k < 3; ++k) d[k] = tp[i].tcp[k] - tb[i].tcp[k];
      hand_push = std::max(hand_push, distMm(d, d0));
      hand_seen = std::max(hand_seen, distMm(tp[i].tcp, tp[i0].tcp));
      hand_cmd = std::max(hand_cmd, distMm(tb[i].tcp, tb[i0].tcp));
      hand_ref = std::max(hand_ref, distMm(fk.at(tb[i].ref, gripper), ref0));
    }
    for (std::size_t k = 0; k < kArmJoints; ++k) {
      dev_onset[k] = kRadToDeg * std::fabs(tp[i0].q[k] - tb[i0].q[k]);
    }
  }
  // the stops, each on its own, over the window
  Arm7 rel{};
  int sp_j = -1, ds_j = -1;
  double sp_v = 0.0, sp_t = nan, ds_v = 0.0, ds_t = nan;
  for (int j = 0; j < kArmJoints; ++j) {
    const std::size_t k = static_cast<std::size_t>(j);
    const std::vector<double> v = traceSpeed(tp, j);
    for (std::size_t i = i0; i < n; ++i) {
      const double d = tp[i].read[k] - rp.release_read[k];
      rel[k] = std::max(rel[k], kRadToDeg * std::fabs(d));
      if (std::fabs(v[i]) > kMotionStop && !(t[i] >= sp_t)) {
        sp_j = j;
        sp_v = v[i];
        sp_t = t[i];
      }
      if (std::fabs(d) > x7::gravity::kStopDisplacementRad && !(t[i] >= ds_t)) {
        ds_j = j;
        ds_v = d;
        ds_t = t[i];
      }
    }
  }
  const auto list = [](const Arm7& a) {
    std::string s;
    char buf[24];
    for (std::size_t k = 0; k < kArmJoints; ++k) {
      std::snprintf(buf, sizeof buf, "%s%.2f", k ? "," : "", a[k]);
      s += buf;
    }
    return s;
  };
  char speed2[64] = "none", disp30[64] = "none", app[80] = "none";
  if (sp_j >= 0) {
    std::snprintf(speed2, sizeof speed2, "j%d:%+.3f@%.3f", sp_j, sp_v, sp_t);
  }
  if (ds_j >= 0) {
    std::snprintf(disp30, sizeof disp30, "j%d:%+.2fdeg@%.3f", ds_j,
                  kRadToDeg * ds_v, ds_t);
  }
  const MotionEnvelope::Stop& s = rp.motion_stop;
  if (s.kind != MotionEnvelope::Kind::kNone) {
    std::snprintf(app, sizeof app, "%s:j%d:%+.3f@%.3f",
                  x7::gravity::motionStopKindName(s.kind), s.joint, s.value,
                  s.t);
  }
  std::printf(
      "arm push | %s | more onset=%.3f end=%.3f until=%.3f hand_onset_mm=%.2f "
      "hand_push_mm=%.2f hand_seen_mm=%.2f hand_cmd_mm=%.2f hand_ref_mm=%.2f "
      "speed2=%s disp30=%s app_stop=%s rel_deg=%s dev_onset_deg=%s\n",
      key, onset, t_end, i0 < n && n > 0 ? t[n - 1] : nan, hand_onset,
      hand_push, hand_seen, hand_cmd, hand_ref, speed2, disp30, app,
      list(rel).c_str(), list(dev_onset).c_str());
  std::fflush(stdout);
}

// Both runs' updates as CSV (RTCTRL_ARM_PUSH_DUMP).
void dumpTraces(const char* path, const Trace& tb, const Trace& tp) {
  std::FILE* f = std::fopen(path, "w");
  REQUIRE(f != nullptr);
  std::fprintf(f, "run,t,state");
  for (const char* col : {"read", "ref", "q", "capped"}) {
    for (int j = 0; j < kArmJoints; ++j) std::fprintf(f, ",%s%d", col, j);
  }
  std::fprintf(f, ",tcp_x,tcp_y,tcp_z\n");
  const Trace* traces[2] = {&tb, &tp};
  for (int r = 0; r < 2; ++r) {
    for (const TraceRow& row : *traces[r]) {
      std::fprintf(f, "%s,%.6f,%d", r == 0 ? "base" : "push", row.t,
                   static_cast<int>(row.st));
      for (double v : row.read) std::fprintf(f, ",%.9f", v);
      for (double v : row.ref) std::fprintf(f, ",%.9f", v);
      for (double v : row.q) std::fprintf(f, ",%.9f", v);
      for (bool v : row.capped) std::fprintf(f, ",%d", v ? 1 : 0);
      std::fprintf(f, ",%.6f,%.6f,%.6f\n", row.tcp[0], row.tcp[1],
                   row.tcp[2]);
    }
  }
  REQUIRE(std::fclose(f) == 0);
}

}  // namespace

TEST_CASE("arm track: seven joints follow a made motion with JointPd",
          "[arm_track]") {
  ArmScenario c = madeCase("made");
  REQUIRE(withinLimits(made(), {c.release}, true));
  const ArmResult r = runArmTrack(c);
  printRun(c, r);
  checkAlways(c, r);
  CHECK(r.state == State::kDone);
  CHECK(r.arrival.joint == -1);
  CHECK(r.loss.joint == -1);
  CHECK(r.stall.joint == -1);
  for (int j = 0; j < kArmJoints; ++j) {
    const JointResult& o = r.joint[static_cast<std::size_t>(j)];
    INFO("joint " << j);
    CHECK(o.speed < kMotionStop);
    // a sanity bound, not a performance claim
    CHECK(o.track_err_deg < 15.0);
  }
}

TEST_CASE("arm track: a pan held by friction beyond its effort limit loses "
          "the track and every joint holds",
          "[arm_track]") {
  // 5 Nm on the pan against its 1.5 Nm effort limit: it stays where it was
  // released (3 degrees off the first frame, inside the arrival's
  // tolerance) while its reference goes out 37 degrees
  ArmScenario c = madeCase("made-pan5");
  c.plant.name = "nominal, pan 5/5 Nm";
  c.plant.fs[kPan] = 5.0;
  c.plant.fk[kPan] = 5.0;
  // The loss watch alone ends it (as one joint's track runs): the pan gets
  // 20 degrees off for 0.5 s.
  c.stall_time_s = 0.0;
  const ArmResult r = runArmTrack(c);
  printRun(c, r);
  checkAlways(c, r);
  CHECK(r.state == State::kHeld);
  CHECK(r.loss.joint == kPan);
  CHECK(r.stall.joint == -1);
  // With the stall watch, as x7_pd --joint all runs, the track ends too,
  // and sooner: the pan's reference runs away at 0.6 rad/s, so its feedback
  // has been at the cap for 1 s before the loss watch's 0.5 s are over.
  ArmScenario both = madeCase("made-pan5-s");
  both.plant = c.plant;
  const ArmResult rs = runArmTrack(both);
  printRun(both, rs);
  checkAlways(both, rs);
  CHECK(rs.state == State::kHeld);
  CHECK(rs.loss.joint == -1);
  CHECK(rs.stall.joint == kPan);
  CHECK(rs.t_end < r.t_end);
  for (int j = 0; j < kArmJoints; ++j) {
    const JointResult& o = r.joint[static_cast<std::size_t>(j)];
    std::printf("arm track | made-pan5    | after the hold j%d: travel %.2f "
                "deg, fastest %.2f rad/s\n",
                j, o.held_travel_deg, o.held_speed);
    INFO("joint " << j);
    CHECK(o.held_travel_deg < 10.0);
    CHECK(o.held_speed < kMotionStop);
  }
  std::fflush(stdout);
}

TEST_CASE("arm track: a tilt that stands at its cap inside the loss watch's "
          "20 degrees ends the track by the stall watch",
          "[arm_track]") {
  // 5 Nm of plain friction on the tilt against its 2.5 Nm effort limit: it
  // stays where it was released (3 degrees off the first frame, inside the
  // arrival's tolerance) while its reference goes out and comes back less
  // than 20 degrees away. Without the stall watch the motion ends DONE
  // with the tilt standing; with it the track ends in a hold.
  ArmScenario c = madeCase("made-tilt5");
  c.plant.name = "nominal, tilt plain 5/5 Nm";
  c.plant.tilt_load = false;
  c.plant.fs[kTilt] = 5.0;
  c.plant.fk[kTilt] = 5.0;
  ArmScenario without = c;
  without.key = "made-tilt5-0";
  without.stall_time_s = 0.0;
  const ArmResult r0 = runArmTrack(without);
  printRun(without, r0);
  checkAlways(without, r0);
  // the case is the one the watch is for: no loss, and the motion "done"
  CHECK(r0.state == State::kDone);
  CHECK(r0.loss.joint == -1);
  CHECK(r0.stall.joint == -1);
  CHECK(r0.joint[kTilt].pd_clamped > 1000);

  const ArmResult r = runArmTrack(c);
  printRun(c, r);
  checkAlways(c, r);
  CHECK(r.state == State::kHeld);
  CHECK(r.loss.joint == -1);
  CHECK(r.stall.joint == kTilt);
  CHECK(r.stall.t - r.stall.since >= elbow::kTrackStallTimeS);
  CHECK(r.stall.progress < elbow::kTrackStallProgressRad);
  for (int j = 0; j < kArmJoints; ++j) {
    const JointResult& o = r.joint[static_cast<std::size_t>(j)];
    INFO("joint " << j);
    CHECK(o.held_travel_deg < 10.0);
    CHECK(o.held_speed < kMotionStop);
  }
}

TEST_CASE("arm track taught: seven joints follow the taught motion with "
          "JointPd",
          "[.][arm_track_taught]") {
  const std::unique_ptr<SplineTrajectory> motion = taught();
  if (!motion) return;
  const Posture first = firstFrame(*motion);
  const Posture upright = uprightRelease(first);
  const bool inside = withinLimits(*motion, {upright, first}, true);
  if (!inside) {
    std::printf("arm track | the motion or a release posture is outside the "
                "model's joint limits\n");
  }

  const std::vector<TaughtRun> runs = taughtRuns();
  const RateKnobs knobs = rateKnobs();

  const char* only = std::getenv("RTCTRL_ARM_TRACK_RUN");
  const bool one = only != nullptr && *only != '\0';
  int ran = 0;
  for (const TaughtRun& run : runs) {
    if (one && run.key != std::string(only)) continue;
    ArmScenario c;
    c.key = run.key;
    c.motion = motion.get();
    c.set = run.set;
    c.plant = run.plant;
    c.release_name = run.upright ? "upright" : "first frame";
    c.release = run.upright ? upright : first;
    // the rate study's knobs, with their block after the run's
    applyRateKnobs(knobs, c);
    Trace trace;
    if (knobs.set) c.trace = &trace;
    // RTCTRL_ARM_TRACK_STALL="SECONDS,DEGREES": another stall watch, for a
    // study of its figures (0 seconds: none); the expectations below are
    // the tuning header's figures' and are not checked then
    const char* stall = std::getenv("RTCTRL_ARM_TRACK_STALL");
    const bool study = stall != nullptr && *stall != '\0';
    if (study) {
      double seconds = 0.0, degrees = 0.0;
      REQUIRE(std::sscanf(stall, "%lf,%lf", &seconds, &degrees) == 2);
      c.stall_time_s = seconds;
      c.stall_progress = degrees * kDegToRad;
    }
    const ArmResult r = runArmTrack(c);
    printRun(c, r);
    if (knobs.set) printRate(c, r, trace, knobs.kp_scale, knobs.kd_scale);
    checkBounds(c, r);
    INFO("run " << c.key);
    CHECK(r.done);
    if (!study && !knobs.set) {
      switch (run.expect) {
        case Expect::kFinish:
          CHECK(r.state == State::kDone);
          CHECK(r.arrival.joint == -1);
          CHECK(r.loss.joint == -1);
          CHECK(r.stall.joint == -1);
          break;
        case Expect::kLeave:
          CHECK(r.state != State::kDone);
          break;
        case Expect::kLeaveByTiltStall:
          CHECK(r.state == State::kHeld);
          CHECK(r.stall.joint == kTilt);
          break;
      }
    }
    ++ran;
  }
  if (one && ran == 0) {
    FAIL("RTCTRL_ARM_TRACK_RUN=" << only << " names no run");
  }
}

TEST_CASE("arm track push: one push at the hand while the arm follows the "
          "taught motion",
          "[.][arm_track_push]") {
  const std::unique_ptr<SplineTrajectory> motion = taught();
  if (!motion) return;
  const Posture first = firstFrame(*motion);
  const Posture upright = uprightRelease(first);
  const char* only = std::getenv("RTCTRL_ARM_TRACK_RUN");
  const std::string want = only != nullptr && *only != '\0' ? only : "f-0.3";
  const std::vector<TaughtRun> runs = taughtRuns();
  const TaughtRun* run = nullptr;
  for (const TaughtRun& x : runs) {
    if (want == x.key) run = &x;
  }
  if (run == nullptr) FAIL("RTCTRL_ARM_TRACK_RUN=" << want << " names no run");
  PushRequest p, p2;
  const char* text = std::getenv("RTCTRL_ARM_PUSH");
  const bool pushing = text != nullptr && *text != '\0';
  if (pushing) REQUIRE(parsePush(text, &p));
  const char* text2 = std::getenv("RTCTRL_ARM_PUSH2");
  const bool pushing2 = text2 != nullptr && *text2 != '\0';
  if (pushing2) {
    REQUIRE(pushing);
    REQUIRE(parsePush(text2, &p2));
  }
  const char* hold_text = std::getenv("RTCTRL_ARM_HOLD");
  const bool holding = hold_text != nullptr && *hold_text != '\0';
  if (holding) REQUIRE(std::string(hold_text) == "1");

  // the unpushed run, with the pushed run's plant limits and tail
  ArmScenario c;
  c.key = "base";
  c.motion = motion.get();
  c.set = run->set;
  c.plant = run->plant;
  c.release_name = run->upright ? "upright" : "first frame";
  c.release = run->upright ? upright : first;
  c.tail_s = kPushTailS;
  c.effort_headroom = pushing ? p.newtons * kPushLeverM : 0.0;
  if (pushing2) c.effort_headroom += p2.newtons * kPushLeverM;
  // a hold: the planned hold's set in the upright release posture on the
  // run's plant, as long as the pushes need (their onsets do not depend on
  // the run)
  double hold_onset = 0.0, hold_onset2 = 0.0;
  if (holding) {
    c.hold = true;
    c.set = holdSet();
    c.release_name = "upright";
    c.release = upright;
    c.hold_s = kEngageS + 10.0;
    if (pushing) {
      hold_onset = onsetOf(p.when, nullptr, p.rise_s, p.hold_s, 0.0);
      const double end = hold_onset + p.rise_s + p.hold_s + p.fall_s;
      c.hold_s = end + kHoldTailS;
      if (pushing2) {
        hold_onset2 = onsetOf(p2.when, nullptr, p2.rise_s, p2.hold_s, end);
        c.hold_s =
            hold_onset2 + p2.rise_s + p2.hold_s + p2.fall_s + kHoldTailS;
      }
    }
  }
  Trace tb;
  c.trace = &tb;
  const ArmResult rb = runArmTrack(c);
  printRun(c, rb);
  checkBounds(c, rb);
  REQUIRE(rb.done);
  if (!holding) REQUIRE(rb.t_motion >= 0.0);
  REQUIRE(!tb.empty());

  const auto postureAt = [&](double t) {
    const std::vector<double> ts = traceTimes(tb);
    const std::size_t i = std::min(tb.size() - 1, rowAt(ts, t));
    return std::make_pair(tb[i].t, tb[i].q);
  };
  PushTimes w;
  if (holding) {
    std::printf("arm push | times | hold %s | release marker t=%.3f, engaged "
                "t=%.3f, run ends t=%.3f\n",
                run->key, kEngageS, rb.t_engage, c.hold_s);
    if (!pushing) {
      const auto [t, posture] = postureAt(kEngageS + 1.0);
      printHandCalc("base", "hold", t, posture, c.set);
      std::fflush(stdout);
      return;
    }
  } else {
    // the named moments, for the standard profile (rise 0.2 s, hold 1 s)
    // unless a push gives its own
    w = pushTimes(*motion, rb, tb);
    const double rise = pushing ? p.rise_s : 0.2;
    const double hold = pushing ? p.hold_s : 1.0;
    ZVector q(kCanonicalDof), dq(kCanonicalDof), ddq(kCanonicalDof);
    const auto speedsAt = [&](double motion_t) {
      motion->sample(motion_t, q.get(), dq.get(), ddq.get());
      std::string s;
      char buf[32];
      for (int j = 0; j < kArmJoints; ++j) {
        std::snprintf(buf, sizeof buf, " j%d %+.2f", j, dq[j]);
        s += buf;
      }
      return s;
    };
    std::printf("arm push | times | run %s | motion from t=%.3f, DONE at "
                "t=%.3f, home move t=%.3f to %.3f | profile rise %g s hold %g "
                "s\n",
                run->key, w.t_motion, w.t_done, w.home_from, w.home_to, rise,
                hold);
    std::printf("arm push | times | m1: the pan's fastest reference %.3f "
                "rad/s at motion t=%.3f (run t=%.3f), onset t=%.3f | "
                "reference speeds there rad/s:%s\n",
                w.pan_peak, w.pan_peak_t, w.t_motion + w.pan_peak_t,
                pushOnset("m1", w, rise, hold),
                speedsAt(w.pan_peak_t).c_str());
    std::printf("arm push | times | m2: the elbow's fastest with the pan "
                "under a quarter of its peak %.3f rad/s at motion t=%.3f (run "
                "t=%.3f), onset t=%.3f | reference speeds there rad/s:%s\n",
                w.elbow_speed, w.elbow_t, w.t_motion + w.elbow_t,
                pushOnset("m2", w, rise, hold), speedsAt(w.elbow_t).c_str());
    std::printf("arm push | times | r: onset t=%.3f (1 s after DONE) | h: the "
                "home move's middle t=%.3f, onset t=%.3f\n",
                pushOnset("r", w, rise, hold), 0.5 * (w.home_from + w.home_to),
                pushOnset("h", w, rise, hold));
    std::fflush(stdout);
    if (!pushing) {
      for (const char* when : {"m1", "m2", "r", "h"}) {
        const auto [t, posture] = postureAt(pushOnset(when, w, rise, hold));
        printHandCalc("base", when, t, posture, c.set);
      }
      std::fflush(stdout);
      return;
    }
  }

  // each push: its onset, its direction at the onset's posture (the
  // unpushed run's, the same as the pushed run's up to the first onset),
  // the hand calculation there
  struct One {
    PushRequest p;
    double onset = 0.0;
    std::array<double, 3> u{};
    std::string key;
  };
  std::vector<One> ones;
  const auto addPush = [&](const PushRequest& r, double onset) {
    REQUIRE(onset > kEngageS);
    const auto [t_onset, posture] = postureAt(onset);
    One o;
    o.p = r;
    o.onset = onset;
    o.u = pushDirection(r.direction, posture);
    char key[96];
    std::snprintf(key, sizeof key, "%s-%s-%g-f%g", r.when.c_str(),
                  r.direction.c_str(), r.newtons, r.fall_s);
    o.key = key;
    printHandCalc(key, "at the onset", t_onset, posture, c.set);
    ones.push_back(o);
  };
  const PushTimes* wp = holding ? nullptr : &w;
  addPush(p, holding ? hold_onset : onsetOf(p.when, wp, p.rise_s, p.hold_s,
                                            0.0));
  const double end1 = ones[0].onset + p.rise_s + p.hold_s + p.fall_s;
  if (pushing2) {
    addPush(p2, holding ? hold_onset2
                        : onsetOf(p2.when, wp, p2.rise_s, p2.hold_s, end1));
    // one after the other
    REQUIRE(ones[1].onset >= end1);
  }
  ArmScenario cp = c;
  cp.key = ones.size() == 1 ? ones[0].key : ones[0].key + "+" + ones[1].key;
  for (const One& o : ones) {
    rtctrl::model::LinkForceSpec spec;
    spec.link = kPushLink;
    spec.point_link_m = {0.0, 0.0, 0.0};
    spec.direction = rtctrl::model::ForceDirection::World;
    spec.direction_world = o.u;
    spec.magnitude_n = o.p.newtons;
    spec.profile.onset_s = o.onset;
    spec.profile.rise_s = o.p.rise_s;
    spec.profile.hold_s = o.p.hold_s;
    spec.profile.fall_s = o.p.fall_s;
    cp.pushes.push_back(spec);
  }
  Trace tp;
  cp.trace = &tp;
  const ArmResult rp = runArmTrack(cp);
  printRun(cp, rp);
  for (std::size_t k = 0; k < ones.size(); ++k) {
    const One& o = ones[k];
    const double until = k + 1 < ones.size()
                             ? ones[k + 1].onset
                             : std::numeric_limits<double>::infinity();
    printPush(o.key.c_str(), run->key, o.p, o.onset, o.u, rb, tb, rp, tp,
              c.effort_headroom, until);
    printPushMore(o.key.c_str(), o.p, o.onset, until, tb, rp, tp,
                  upright[kGripper]);
  }
  const char* dump = std::getenv("RTCTRL_ARM_PUSH_DUMP");
  if (dump != nullptr && *dump != '\0') dumpTraces(dump, tb, tp);
  checkBounds(cp, rp);
  // the baseline: its commands within the plant's own limits (so the
  // headroom changed nothing there) and no motion stop
  for (std::size_t k = 0; k < kArmJoints; ++k) {
    CHECK(rb.cmd_over_plant[k] == 0);
  }
  CHECK(rb.motion_stop.kind == MotionEnvelope::Kind::kNone);
}
