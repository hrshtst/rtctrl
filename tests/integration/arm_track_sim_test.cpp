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

#include <catch2/catch_test_macros.hpp>

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <deque>
#include <memory>
#include <string>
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
};

struct ArmProbe : CycleObserver {
  ArmProbe(SimArm& sim, JointPd& pd, const SplineTrajectory& motion,
           const Posture& first, const ArmScenario& c, ArmResult& r)
      : sim_(sim), pd_(pd), motion_(motion), first_(first), c_(c), r_(r) {
    REQUIRE(hand_ >= 0);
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

    if (!engage_asked_ && t >= kEngageS) engage_asked_ = pd_.engage();
    if (!pd_.engaged()) return true;
    if (!track_asked_) {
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
    } else {
      (void)wide_.update(t, measured);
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
      if (!duplicate) end_errs_[k][end_k_ % kEndRows] = err;
      if (after_hold) {
        o.held_travel_deg =
            std::max(o.held_travel_deg, kRadToDeg * std::fabs(q - q_held_[k]));
        o.held_speed = held_.maxSpeed(j);
        o.held_pd = std::max(o.held_pd, std::fabs(tel.tau_pd));
      }
    }
    if (st == State::kTracking) {
      ++n_;
      if (!duplicate && n_ % 10 == 0) {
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

    const bool settled = st == State::kDone || st == State::kNotArrived ||
                         st == State::kHeld;
    if (!settled || t < t_state_ + c_.tail_s) return true;
    r_.state = st;
    r_.arrival = pd_.trackArrival();
    r_.loss = pd_.trackLoss();
    r_.stall = pd_.trackStall();
    r_.t_motion = pd_.trackMotionStart();
    r_.t_end = t;
    const double n = static_cast<double>(std::max<std::uint64_t>(1, n_));
    const std::uint64_t m = std::min<std::uint64_t>(end_k_, kEndRows);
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

  static constexpr std::uint64_t kEndRows = 200;  // 0.2 s
  struct Reading {
    double t, q;
  };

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
  ZVector q8_{kCanonicalDof};
  ZVector q9_{rtctrl::model::kModelDof};
  bool seen_ = false;      // an update was observed
  double t_seen_ = 0.0;    // its controller time
  double tau_seen_ = 0.0;  // and its gripper command
  MotionEnvelope wide_{unlimited()}, held_{unlimited()};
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
  opt.control_dt = 0.001;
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
  SimArm sim{opt};
  x7::LaggedArmOptions lag;
  lag.delay_cycles = 1;
  lag.first_passthrough = false;
  x7::LaggedArm lagged{sim, kVelTau, lag};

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
  for (int j = 0; j < kArmJoints; ++j) {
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
  pd.setTrackModelFeedforward(true);

  ArmResult r;
  REQUIRE(sim.setMode(ControlMode::Current));
  REQUIRE(sim.activate());
  ArmProbe probe{sim, pd, motion, first, c, r};
  RunReport report;
  const x7::RandomGaps frequent{20261130, 100.0, 1, 3};
  x7::GapArm robot(lagged, frequent);
  (void)rtctrl::arm::run(robot, pd, motion.duration() + 90.0, &probe,
                         &report, rtctrl::arm::replyPaced1kHzPolicy());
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
      stateName(r.state), r.done ? "" : " NOT DONE", r.home_T, motion_from,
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

  // finish: the healthy runs end DONE with no watch broken; leave: a joint
  // that cannot follow must end the track (a hold or NOT ARRIVED), never
  // DONE; by_stall: ... and it is the tilt's stall watch that ends it (the
  // loss watch cannot see a standing tilt: its column spans 19 degrees)
  enum class Expect { kFinish, kLeave, kLeaveByTiltStall };
  struct Run {
    const char* key;
    ArmSet set;
    ArmPlant plant;
    bool upright;
    Expect expect;
  };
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
  const std::vector<Run> runs = {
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
  };

  const char* only = std::getenv("RTCTRL_ARM_TRACK_RUN");
  const bool one = only != nullptr && *only != '\0';
  int ran = 0;
  for (const Run& run : runs) {
    if (one && run.key != std::string(only)) continue;
    ArmScenario c;
    c.key = run.key;
    c.motion = motion.get();
    c.set = run.set;
    c.plant = run.plant;
    c.release_name = run.upright ? "upright" : "first frame";
    c.release = run.upright ? upright : first;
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
    checkBounds(c, r);
    INFO("run " << c.key);
    CHECK(r.done);
    if (!study) {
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
