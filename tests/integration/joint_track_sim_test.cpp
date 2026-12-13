// Any one arm joint (canonical 0..6) follows its own column of the
// operator's taught motion on JointPd's track (startTrack) at 1 kHz in the
// simulator, the other arm joints floating on gravity compensation and
// their own friction: elbow_track_sim_test's exploration for every joint.
// The joint, its controller figures and its simulated plants come from the
// environment, one setting per process; the rest of the track (start delay,
// home move, rest, arrival, loss, velocity filter, gain ramp) is the
// elbow's (elbow_pd::kTrack*). The motion goes through SplineTrajectory,
// the reference interface the app uses.
//
// The simulated arm, as in elbow_track_sim_test: dry friction with
// sticking, one cycle of dead time, encoder quantization and feedback gaps.
//
// Every case is hidden ("[.]"): the motion is private data, taken from
// RTCTRL_TRACK_REFERENCE (a .zvs), and the case skips without it.
//
//   RTCTRL_TRACK_JOINT=j      the tracked joint, 0..6 (required)
//   RTCTRL_TRACK_SET="kp,kd,cap,ff_friction,ff_rotor,ff_limit,effort_limit"
//                             its gains [Nm/rad, Nm s/rad], feedback cap
//                             [Nm], feedforward friction level [Nm], rotor
//                             inertia [kg m^2] and bound [Nm], and the
//                             limit on feedback plus feedforward [Nm]
//                             (required)
//   RTCTRL_TRACK_PLANTS="fs:ratio:rotor;..."  the simulated joint's
//                             breakaway friction [Nm], sliding friction as
//                             a share of it and rotor inertia [kg m^2]
//                             (default: a grid of 24)
//   RTCTRL_TRACK_RELEASES="a,b,..."  release postures [deg] from the first
//                             frame (default 5,-20,20)
//   RTCTRL_REF_GRID=1         every case of this file runs the PD with
//                             references at rest on the encoder grid
//                             (JointPd::setReferenceGrid)
//   RTCTRL_VEL_HYST=1         every case of this file runs the PD with
//                             candidate A's optional velocity estimate
//                             (arm_pd::kVelocityHysteresis and
//                             kVelocityResidualTau; default: off)
//   RTCTRL_FLICKER=p          each encoder reading is one count high with
//                             probability p (LaggedArm's pos_flicker;
//                             default 0)
//   RTCTRL_STEP_FS="a,b,..."  the step screen's breakaway frictions [Nm]
//                             (default 0.02,0.07,0.2,0.5)
//   RTCTRL_STEP_ONE=1         the step screen runs RTCTRL_STEP_JOINTS's
//                             joint only (default: from it to joint 6)
//
// The tilt's load-following friction comparison ("[.][tilt_load_ff]", at
// the end) takes only RTCTRL_TRACK_REFERENCE; its settings are its own.
// RTCTRL_TILT_LOAD_SCALES="a,b,..." adds printed rows on plants with the
// friction scaled by each, released RTCTRL_TILT_LOAD_RELEASE degrees from
// the first frame (default 0).

#include <catch2/catch_test_macros.hpp>

#include <algorithm>
#include <array>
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
#include "common/two_mass_arm.hpp"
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
using State = JointPd::TrackState;

namespace {

constexpr double kRadToDeg = 180.0 / M_PI;
constexpr const char* kModelPath = "models/crane_x7/crane_x7.ztk";
constexpr int kArmJoints = 7;     // canonical 0..6; 7 is the gripper
constexpr double kVelTau = 0.12;  // LaggedArm's servo-style dq lag [s]
constexpr double kEngageS = 0.5;  // the "release marker"
// Friction on the joints that float [Nm]: joint_pd_elbow_sim_test's, and on
// the elbow (0 in elbow_track_sim_test, where it is tracked) a breakaway
// of 0.48 Nm with 0.19 Nm sliding. The tracked joint's come from its plant.
const std::vector<double> kOtherStatic{1.5, 1.5, 0.6, 0.48,
                                       0.05, 0.2, 0.2, 0.0};
const std::vector<double> kOtherKinetic{1.2, 1.2, 0.5, 0.19,
                                        0.04, 0.15, 0.15, 0.0};
constexpr double kOtherRotor = 0.05;  // [kg m^2]

double envNumber(const char* name, double fallback) {
  const char* e = std::getenv(name);
  return e != nullptr && *e != '\0' ? std::atof(e) : fallback;
}

// RTCTRL_VEL_HYST: candidate A's optional velocity estimate.
void applyEstimator(JointPd& pd) {
  if (envNumber("RTCTRL_VEL_HYST", 0.0) > 0.5) {
    pd.setVelocityHysteresis(
        rtctrl::arm::tuning::arm_pd::kVelocityHysteresis);
    pd.setVelocityResidualTau(
        rtctrl::arm::tuning::arm_pd::kVelocityResidualTau);
  }
  // RTCTRL_REF_GRID=1: references at rest on the encoder grid
  if (envNumber("RTCTRL_REF_GRID", 0.0) > 0.5) {
    pd.setReferenceGrid(rtctrl::arm::tuning::arm_pd::kReferenceGrid);
  }
}

MotionEnvelope::Limits unlimited() {
  MotionEnvelope::Limits l;
  l.displacement_rad = 1e9;
  l.speed_rad_s = 1e9;
  return l;
}

// The tracked joint's controller figures (RTCTRL_TRACK_SET).
struct Setting {
  double kp = 0.0, kd = 0.0, cap = 0.0;  // [Nm/rad, Nm s/rad, Nm]
  double ff_friction = 0.0;              // [Nm]
  double ff_rotor = 0.0;                 // [kg m^2]
  double ff_limit = 0.0;                 // [Nm]
  double effort_limit = 0.0;             // [Nm]
  // the friction level's shares of the gravity term (TrackFeedforward's
  // load_lift and load_lower; 0 in the explorations)
  double ff_load_lift = 0.0, ff_load_lower = 0.0;
};

// The simulated tracked joint: breakaway friction [Nm], sliding friction as
// a share of it, rotor inertia [kg m^2].
struct Plant {
  double fs = 0.0, ratio = 0.0, rotor = 0.0;
};

// A tracked joint whose friction follows the load (SimArm's
// kinetic_load_lift8 and the rest; |g| the joint's gravity holding torque):
// static at rest fs + fs_up |g| pushing up, fs + fs_down |g| pushing down;
// sliding fk_lift + k_lift |g| lifting, fk_lower + k_lower |g| lowering.
struct LoadPlant {
  double fs = 0.0, fs_up = 0.0, fs_down = 0.0;            // [Nm, -, -]
  double fk_lift = 0.0, k_lift = 0.0;                      // [Nm, -]
  double fk_lower = 0.0, k_lower = 0.0;                    // [Nm, -]
};

struct Scenario {
  const SplineTrajectory* motion = nullptr;
  int joint = -1;
  Setting set;
  Plant plant;
  double release_deg = 0.0;  // the joint's release posture from the first
                             // frame
  double tail_s = 2.0;       // watched after the track's last change of state
  // the tracked joint's friction following the load (plant.fs and
  // plant.ratio then unused; plant.rotor still its rotor inertia)
  bool load_plant = false;
  LoadPlant load;
  // candidate A's velocity estimate whatever RTCTRL_VEL_HYST says
  bool hysteresis = false;
};

struct Result {
  bool done = false;
  State state = State::kNone;
  double home_T = 0.0;
  JointPd::TrackArrival arrival;
  JointPd::TrackLoss loss;
  double arrive_true_deg = 0.0;   // at the deciding update, from the first
                                  // frame
  double home_err_deg = 0.0;      // largest, true position against the
                                  // reference
  double track_err_deg = 0.0, track_rms_deg = 0.0;
  // in the motion, where the reference moves faster than 0.1 rad/s: the
  // mean error along the direction of travel [deg], positive ahead of it
  double lead_deg = 0.0;
  double speed = 0.0;             // largest 50 ms mean, whole run [rad/s]
  double peak_applied = 0.0, peak_pd = 0.0, peak_ff = 0.0;  // [Nm]
  int over_limit = 0;             // updates with |tau_applied| > the limit
  std::uint64_t pd_clamped = 0, ff_clamped = 0, effort_clamped = 0;
  double step_handoff = 0.0;      // |change of tau_applied| into the
                                  // motion's first update [Nm]
  double step_track = 0.0;        // largest between two updates of the
                                  // motion
  double step_home = 0.0;         // ... of the home move and the rest
  // the floating joints after the track is set: the largest travel from
  // where they were [deg] and the fastest 50 ms mean speed [rad/s], with
  // the joint each belongs to
  double others_travel_deg = 0.0, others_speed = 0.0;
  int others_travel_joint = -1, others_speed_joint = -1;
  int others_off_gravity = 0;     // updates in which another joint's
                                  // command was not gravity alone
  bool others_disabled = true;    // the telemetry says so too
  // after a hold (kHeld or kNotArrived): the joint's travel from where it
  // was [deg], its largest 50 ms mean speed [rad/s] and the largest
  // feedback [Nm]
  double held_travel_deg = 0.0, held_speed = 0.0, held_pd = 0.0;
  // in the motion (kTracking) where the reference moves (dq_ref != 0): the
  // largest and the rms error, true position less reference [deg]
  double moving_err_deg = 0.0, moving_rms_deg = 0.0;
  // the mean error over the last 0.2 s observed (the run's end, holding
  // the last posture), true position less reference [deg]
  double end_err_deg = 0.0;
  // in the motion: the time [s] of the updates whose reference moves
  // faster than 0.05 rad/s while the joint's reading has stayed within one
  // encoder count over the 0.2 s before
  double stalled_s = 0.0;
  // every true position, reading and command finite throughout
  bool finite = true;
};

struct Probe : CycleObserver {
  Probe(SimArm& sim, JointPd& pd, const SplineTrajectory& motion,
        double first, const Scenario& c, Result& r)
      : sim_(sim), pd_(pd), motion_(motion), first_(first), c_(c), r_(r),
        j_(c.joint) {}

  bool observe(double t, const JointState& state, const CommandSnapshot&,
               const JointCommand& cmd, const CommandReceipt&) override {
    JointState truth;
    if (!sim_.readState(truth)) return false;
    const double q = truth.q[j_];

    // every other joint: gravity compensation alone, to the bit. On a
    // duplicate controller time (the runner's second startup sample, at
    // t = 0 again) JointPd emits its previous command again, whatever the
    // new reading is, so there the command is compared with the one
    // before it. Without encoder flicker the two are the same.
    const bool duplicate = seen_ && !(t > t_seen_);
    for (int i = 0; i < kCanonicalDof; ++i) {
      if (!std::isfinite(truth.q[i]) || !std::isfinite(state.q[i]) ||
          !std::isfinite(cmd.tau[i])) {
        r_.finite = false;
      }
    }
    if (!duplicate) gravity_.update(state, gravity_cmd_, t);
    bool off = false;
    for (int i = 0; i < kCanonicalDof; ++i) {
      if (i != j_) {
        const double want = duplicate ? tau_seen_[i] : gravity_cmd_.tau[i];
        if (cmd.tau[i] != want) off = true;
        if (pd_.telemetry(i).enabled) r_.others_disabled = false;
      }
      tau_seen_[i] = cmd.tau[i];
    }
    seen_ = true;
    t_seen_ = t;
    if (off) ++r_.others_off_gravity;

    if (!engage_asked_ && t >= kEngageS) engage_asked_ = pd_.engage();
    if (!pd_.engaged()) return true;
    if (!track_asked_) {
      JointPd::TrackOptions o;
      o.home_peak_speed = elbow::kTrackHomePeakSpeed;
      o.home_peak_accel = elbow::kTrackHomePeakAccel;
      o.home_rest_s = elbow::kTrackHomeRestS;
      o.arrival_tol = elbow::kTrackArrivalTolRad;
      o.arrival_dwell_s = elbow::kTrackArrivalDwellS;
      o.arrival_speed = elbow::kTrackArrivalSpeed;
      o.loss_error = elbow::kTrackLossErrorRad;
      o.loss_time_s = elbow::kTrackLossTimeS;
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

    const JointPd::Telemetry& tel = pd_.telemetry(j_);
    const State st = pd_.trackState();
    if (!std::isfinite(tel.tau_applied) || !std::isfinite(tel.tau_ff)) {
      r_.finite = false;
    }
    // the readings back to the last one at least 0.2 s old (the stall
    // figure), this update's last
    if (!duplicate) {
      readings_.push_back({t, state.q[j_]});
      while (readings_.size() > 1 && readings_[1].t <= t - 0.2) {
        readings_.pop_front();
      }
    }
    if (st != last_state_) {
      t_state_ = t;
      if (st == State::kTracking) {
        r_.step_handoff = std::fabs(tel.tau_applied - applied_prev_);
      }
      if (st == State::kTracking || st == State::kNotArrived) {
        r_.arrive_true_deg = kRadToDeg * (q - first_);
      }
      if (st == State::kHeld || st == State::kNotArrived) {
        q_held_ = q;
        held_.arm(t, measured);
      }
    } else if (st == State::kTracking) {
      r_.step_track =
          std::max(r_.step_track, std::fabs(tel.tau_applied - applied_prev_));
    } else if (st == State::kHome || st == State::kHomeRest) {
      r_.step_home =
          std::max(r_.step_home, std::fabs(tel.tau_applied - applied_prev_));
    }
    last_state_ = st;
    applied_prev_ = tel.tau_applied;

    const double err = q - tel.q_ref;
    r_.peak_applied = std::max(r_.peak_applied, std::fabs(tel.tau_applied));
    r_.peak_pd = std::max(r_.peak_pd, std::fabs(tel.tau_pd));
    r_.peak_ff = std::max(r_.peak_ff, std::fabs(tel.tau_ff));
    if (c_.set.effort_limit > 0.0 &&
        std::fabs(tel.tau_applied) > c_.set.effort_limit) {
      ++r_.over_limit;
    }
    if (st == State::kHome || st == State::kHomeRest) {
      r_.home_err_deg = std::max(r_.home_err_deg, kRadToDeg * std::fabs(err));
    }
    if (st == State::kTracking) {
      ++n_;
      r_.track_err_deg =
          std::max(r_.track_err_deg, kRadToDeg * std::fabs(err));
      sum_sq_ += err * err;
      if (std::fabs(tel.dq_ref) > 0.1) {
        ++n_lead_;
        sum_lead_ += tel.dq_ref > 0.0 ? err : -err;
      }
      if (tel.dq_ref != 0.0) {
        ++n_moving_;
        r_.moving_err_deg =
            std::max(r_.moving_err_deg, kRadToDeg * std::fabs(err));
        sum_sq_moving_ += err * err;
      }
      if (std::fabs(tel.dq_ref) > 0.05 && !duplicate &&
          readings_.front().t <= t - 0.2) {
        // the readings before this one over (at least) 0.2 s
        double lo = readings_.front().q, hi = lo;
        for (std::size_t k = 0; k + 1 < readings_.size(); ++k) {
          lo = std::min(lo, readings_[k].q);
          hi = std::max(hi, readings_[k].q);
        }
        if (hi - lo <= kOneCount * (1.0 + 1e-9)) stalled_s_ += t - t_prev_;
      }
    }
    if (!duplicate) {
      end_errs_[end_k_ % kEndRows] = err;
      ++end_k_;
      t_prev_ = t;
    }
    if ((st == State::kHeld || st == State::kNotArrived) && t > t_state_) {
      (void)held_.update(t, measured);
      r_.held_travel_deg =
          std::max(r_.held_travel_deg, kRadToDeg * std::fabs(q - q_held_));
      r_.held_speed = held_.maxSpeed(j_);
      r_.held_pd = std::max(r_.held_pd, std::fabs(tel.tau_pd));
    }

    const bool settled = st == State::kDone || st == State::kNotArrived ||
                         st == State::kHeld;
    if (!settled || t < t_state_ + c_.tail_s) return true;
    r_.state = st;
    r_.arrival = pd_.trackArrival();
    r_.loss = pd_.trackLoss();
    r_.track_rms_deg =
        kRadToDeg * std::sqrt(sum_sq_ / static_cast<double>(
                                            std::max<std::uint64_t>(1, n_)));
    if (n_lead_ > 0) {
      r_.lead_deg = kRadToDeg * sum_lead_ / static_cast<double>(n_lead_);
    }
    r_.speed = wide_.maxSpeed(j_);
    r_.moving_rms_deg =
        kRadToDeg * std::sqrt(sum_sq_moving_ /
                              static_cast<double>(
                                  std::max<std::uint64_t>(1, n_moving_)));
    r_.stalled_s = stalled_s_;
    {
      const std::uint64_t m = std::min<std::uint64_t>(end_k_, kEndRows);
      double sum = 0.0;
      for (std::uint64_t k = 0; k < m; ++k) sum += end_errs_[k];
      r_.end_err_deg = kRadToDeg * sum / static_cast<double>(
                                             std::max<std::uint64_t>(1, m));
    }
    for (int i = 0; i < kArmJoints; ++i) {
      if (i == j_) continue;
      const double d = kRadToDeg * wide_.maxDisplacement(i);
      if (d > r_.others_travel_deg) {
        r_.others_travel_deg = d;
        r_.others_travel_joint = i;
      }
      if (wide_.maxSpeed(i) > r_.others_speed) {
        r_.others_speed = wide_.maxSpeed(i);
        r_.others_speed_joint = i;
      }
    }
    r_.pd_clamped = pd_.clampedUpdates(j_);
    r_.ff_clamped = pd_.ffClampedUpdates(j_);
    r_.effort_clamped = pd_.effortClampedUpdates(j_);
    r_.done = true;
    return false;
  }

  SimArm& sim_;
  JointPd& pd_;
  const SplineTrajectory& motion_;
  const double first_;
  const Scenario& c_;
  Result& r_;
  const int j_;
  ChainModel gravity_model_{kModelPath};
  JointMap gravity_map_{gravity_model_};
  GravityComp gravity_{gravity_model_, gravity_map_};
  JointCommand gravity_cmd_;
  bool seen_ = false;      // an update was observed
  double t_seen_ = 0.0;    // its controller time
  std::array<double, kCanonicalDof> tau_seen_{};  // and its command
  MotionEnvelope wide_{unlimited()}, held_{unlimited()};
  bool engage_asked_ = false, track_asked_ = false;
  State last_state_ = State::kNone;
  double applied_prev_ = 0.0;
  double t_state_ = 0.0;
  double q_held_ = 0.0;
  double sum_sq_ = 0.0;
  double sum_lead_ = 0.0;
  long n_lead_ = 0;
  std::uint64_t n_ = 0;
  // the load-following comparison's figures (Result::moving_err_deg ...)
  static constexpr double kOneCount = 2.0 * M_PI / 4096.0;  // [rad]
  static constexpr std::uint64_t kEndRows = 200;            // 0.2 s
  struct Reading {
    double t, q;
  };
  std::deque<Reading> readings_;  // the last 0.2 s and one, oldest first
  std::uint64_t n_moving_ = 0;
  double sum_sq_moving_ = 0.0;
  double stalled_s_ = 0.0;
  double t_prev_ = 0.0;
  std::array<double, kEndRows> end_errs_{};  // the last kEndRows errors
  std::uint64_t end_k_ = 0;
};

Result runTrack(const Scenario& c) {
  const int jt = c.joint;
  const SplineTrajectory& motion = *c.motion;
  ZVector first(kCanonicalDof);
  motion.sample(0.0, first.get());
  SimArm::Options opt;
  opt.model_path = kModelPath;
  opt.initial_q8.assign(kCanonicalDof, 0.0);
  for (int i = 0; i < kCanonicalDof; ++i) {
    opt.initial_q8[static_cast<std::size_t>(i)] = first[i];
  }
  opt.initial_q8[jt] += c.release_deg / kRadToDeg;
  opt.control_dt = 0.001;
  opt.reflected_inertia8.assign(kCanonicalDof, kOtherRotor);
  opt.reflected_inertia8[jt] = c.plant.rotor;
  opt.numeric_damping_ratio8.assign(kCanonicalDof,
                                    opt.numeric_damping_ratio);
  opt.numeric_damping_ratio8[jt] = 0.0;
  opt.static_friction8 = kOtherStatic;
  opt.kinetic_friction8 = kOtherKinetic;
  opt.static_friction8[jt] = c.plant.fs;
  opt.kinetic_friction8[jt] = c.plant.ratio * c.plant.fs;
  if (c.load_plant) {
    opt.static_friction8[jt] = c.load.fs;
    opt.kinetic_friction8[jt] = c.load.fk_lift;
    opt.kinetic_lower_friction8 = opt.kinetic_friction8;
    opt.kinetic_lower_friction8[jt] = c.load.fk_lower;
    opt.kinetic_load_lift8.assign(kCanonicalDof, 0.0);
    opt.kinetic_load_lower8.assign(kCanonicalDof, 0.0);
    opt.static_load_lift8.assign(kCanonicalDof, 0.0);
    opt.static_load_lower8.assign(kCanonicalDof, 0.0);
    opt.kinetic_load_lift8[jt] = c.load.k_lift;
    opt.kinetic_load_lower8[jt] = c.load.k_lower;
    opt.static_load_lift8[jt] = c.load.fs_up;
    opt.static_load_lower8[jt] = c.load.fs_down;
  }
  SimArm sim{opt};
  x7::LaggedArmOptions lag;
  lag.delay_cycles = 1;
  lag.first_passthrough = false;
  lag.pos_flicker = envNumber("RTCTRL_FLICKER", 0.0);
  x7::LaggedArm lagged{sim, kVelTau, lag};
  ChainModel model{opt.model_path};
  JointMap map{model};
  JointPd pd{model, map};
  pd.setJoint(jt, c.set.kp, c.set.kd, c.set.cap);
  pd.setVelocityFilterTau(elbow::kVelocityFilterTau);
  applyEstimator(pd);
  if (c.hysteresis) {
    pd.setVelocityHysteresis(
        rtctrl::arm::tuning::arm_pd::kVelocityHysteresis);
    pd.setVelocityResidualTau(
        rtctrl::arm::tuning::arm_pd::kVelocityResidualTau);
  }
  pd.setRampTime(elbow::kRampS);
  pd.setDeferredEngage(true);
  JointPd::TrackFeedforward ff;  // the blend speed stays the default
  ff.rotor = c.set.ff_rotor;
  ff.friction = c.set.ff_friction;
  ff.limit = c.set.ff_limit;
  ff.load_lift = c.set.ff_load_lift;
  ff.load_lower = c.set.ff_load_lower;
  pd.setTrackFeedforward(jt, ff);
  pd.setTrackModelFeedforward(true);
  pd.setTrackEffortLimit(jt, c.set.effort_limit);

  Result r;
  REQUIRE(sim.setMode(ControlMode::Current));
  REQUIRE(sim.activate());
  Probe probe{sim, pd, motion, first[jt], c, r};
  RunReport report;
  const x7::RandomGaps frequent{20261130, 100.0, 1, 3};
  x7::GapArm robot(lagged, frequent);
  (void)rtctrl::arm::run(robot, pd, motion.duration() + 90.0, &probe,
                         &report, rtctrl::arm::replyPaced1kHzPolicy());
  return r;
}

const char* stateName(State s) {
  switch (s) {
    case State::kDone: return "done";
    case State::kNotArrived: return "NOT ARRIVED";
    case State::kHeld: return "HELD";
    case State::kTracking: return "tracking";
    default: return "?";
  }
}

// One line per run.
void print(const Scenario& c, const Result& r) {
  std::printf(
      "  joint %d rel %+5.1f Fs %.2f r %.2f J %.3f | home %.1f s err %4.2f "
      "arrives %+5.2f | %-11s err %5.2f rms %5.2f lead %+5.2f | speed %.2f "
      "| applied %.2f pd %.2f ff %.2f, capped %llu/%llu/%llu | steps home "
      "%.3f handoff %.3f motion %.3f | others travel %.2f deg (joint %d) "
      "speed %.2f rad/s (joint %d)",
      c.joint, c.release_deg, c.plant.fs, c.plant.ratio, c.plant.rotor,
      r.home_T, r.home_err_deg, r.arrive_true_deg, stateName(r.state),
      r.track_err_deg, r.track_rms_deg, r.lead_deg, r.speed, r.peak_applied,
      r.peak_pd, r.peak_ff, static_cast<unsigned long long>(r.pd_clamped),
      static_cast<unsigned long long>(r.ff_clamped),
      static_cast<unsigned long long>(r.effort_clamped), r.step_home,
      r.step_handoff, r.step_track, r.others_travel_deg,
      r.others_travel_joint, r.others_speed, r.others_speed_joint);
  if (r.arrival.joint >= 0) {
    std::printf(" | arrival broken by joint %d (%s) %+.3f at t=%.2f",
                r.arrival.joint, r.arrival.by_speed ? "speed" : "position",
                r.arrival.value, r.arrival.t);
  }
  if (r.loss.joint >= 0) {
    std::printf(" | lost: joint %d %+.1f deg off since t=%.2f, held at "
                "t=%.2f",
                r.loss.joint, kRadToDeg * r.loss.error, r.loss.since,
                r.loss.t);
  }
  if (r.state == State::kHeld || r.state == State::kNotArrived) {
    std::printf(" | in the hold: travel %.2f deg, speed %.2f rad/s, "
                "feedback up to %.2f Nm",
                r.held_travel_deg, r.held_speed, r.held_pd);
  }
  std::printf("%s\n", r.done ? "" : "  NOT DONE");
}

// What holds in every run, whatever its end.
void checkAlways(const Scenario& c, const Result& r) {
  CHECK(r.done);
  CHECK(r.over_limit == 0);
  if (c.set.effort_limit > 0.0) CHECK(r.peak_applied <= c.set.effort_limit);
  CHECK(r.others_off_gravity == 0);
  CHECK(r.others_disabled);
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

// The numbers in `text` separated by `sep`: false when a field is empty,
// not a finite number, or has anything after its number.
bool parseNumbers(const std::string& text, char sep,
                  std::vector<double>& out) {
  out.clear();
  std::size_t from = 0;
  while (true) {
    const std::size_t to = text.find(sep, from);
    const std::string field = text.substr(
        from, to == std::string::npos ? std::string::npos : to - from);
    char* end = nullptr;
    const double v = std::strtod(field.c_str(), &end);
    if (end == field.c_str() || *end != '\0' || !std::isfinite(v)) {
      return false;
    }
    out.push_back(v);
    if (to == std::string::npos) return true;
    from = to + 1;
  }
}

}  // namespace

TEST_CASE("joint track explore: one arm joint follows its column of the "
          "taught motion",
          "[.][joint_track]") {
  const std::unique_ptr<SplineTrajectory> motion = taught();
  if (!motion) return;

  const char* joint_text = std::getenv("RTCTRL_TRACK_JOINT");
  if (joint_text == nullptr || *joint_text == '\0') {
    std::printf("RTCTRL_TRACK_JOINT is not set: skipped\n");
    return;
  }
  char* joint_end = nullptr;
  const long joint_number = std::strtol(joint_text, &joint_end, 10);
  REQUIRE(*joint_end == '\0');
  REQUIRE(joint_number >= 0);
  REQUIRE(joint_number < kArmJoints);
  const int joint = static_cast<int>(joint_number);

  std::vector<double> numbers;

  const char* set_text = std::getenv("RTCTRL_TRACK_SET");
  if (set_text == nullptr || *set_text == '\0') {
    std::printf("RTCTRL_TRACK_SET is not set: skipped\n");
    return;
  }
  REQUIRE(parseNumbers(set_text, ',', numbers));
  REQUIRE(numbers.size() == 7);
  Setting set;
  set.kp = numbers[0];
  set.kd = numbers[1];
  set.cap = numbers[2];
  set.ff_friction = numbers[3];
  set.ff_rotor = numbers[4];
  set.ff_limit = numbers[5];
  set.effort_limit = numbers[6];

  std::vector<Plant> plants;
  const char* plants_text = std::getenv("RTCTRL_TRACK_PLANTS");
  if (plants_text == nullptr || *plants_text == '\0') {
    for (double fs : {0.02, 0.2, 0.5, 1.0}) {
      for (double ratio : {0.5, 1.0}) {
        for (double rotor : {0.005, 0.02, 0.05}) {
          plants.push_back(Plant{fs, ratio, rotor});
        }
      }
    }
  } else {
    const std::string all = plants_text;
    std::size_t from = 0;
    while (true) {
      const std::size_t to = all.find(';', from);
      const std::string one = all.substr(
          from, to == std::string::npos ? std::string::npos : to - from);
      REQUIRE(parseNumbers(one, ':', numbers));
      REQUIRE(numbers.size() == 3);
      plants.push_back(Plant{numbers[0], numbers[1], numbers[2]});
      if (to == std::string::npos) break;
      from = to + 1;
    }
  }

  std::vector<double> releases{5.0, -20.0, 20.0};
  const char* releases_text = std::getenv("RTCTRL_TRACK_RELEASES");
  if (releases_text != nullptr && *releases_text != '\0') {
    REQUIRE(parseNumbers(releases_text, ',', releases));
  }

  // the joint's column and its model limits
  ChainModel model{kModelPath};
  JointMap map{model};
  const double lo = model.jointMin(map.linkId(joint));
  const double hi = model.jointMax(map.linkId(joint));
  ZVector q(kCanonicalDof), dq(kCanonicalDof), ddq(kCanonicalDof);
  motion->sample(0.0, q.get());
  const double first = q[joint];
  double col_min = first, col_max = first, peak_dq = 0.0, peak_ddq = 0.0;
  for (double t = 0.0; t <= motion->duration(); t += 0.001) {
    motion->sample(t, q.get(), dq.get(), ddq.get());
    col_min = std::min(col_min, q[joint]);
    col_max = std::max(col_max, q[joint]);
    peak_dq = std::max(peak_dq, std::fabs(dq[joint]));
    peak_ddq = std::max(peak_ddq, std::fabs(ddq[joint]));
  }
  std::printf("the taught motion: %zu frames, %.2f s; joint %d's column "
              "%+.1f to %+.1f deg (first frame %+.1f), up to %.2f rad/s and "
              "%.1f rad/s^2; model limits %+.1f to %+.1f deg\n",
              motion->frames(), motion->duration(), joint,
              kRadToDeg * col_min, kRadToDeg * col_max, kRadToDeg * first,
              peak_dq, peak_ddq, kRadToDeg * lo, kRadToDeg * hi);
  std::printf("joint %d: kp %g Nm/rad, kd %g Nm s/rad, cap %g Nm, ff "
              "friction %g Nm, rotor %g kg m^2, limit %g Nm, effort limit "
              "%g Nm; %zu plants x %zu releases\n",
              joint, set.kp, set.kd, set.cap, set.ff_friction, set.ff_rotor,
              set.ff_limit, set.effort_limit, plants.size(), releases.size());

  int runs = 0, skipped = 0, n_done = 0, n_not_arrived = 0, n_held = 0;
  int n_other = 0, n_unfinished = 0;
  Result worst;  // the largest of each figure over the finished runs
  for (const Plant& plant : plants) {
    for (double release : releases) {
      const double at = first + release / kRadToDeg;
      if (!(at >= lo && at <= hi)) {
        std::printf("  joint %d rel %+5.1f: %+.1f deg is outside the model's "
                    "limits: skipped\n",
                    joint, release, kRadToDeg * at);
        ++skipped;
        continue;
      }
      Scenario c;
      c.motion = motion.get();
      c.joint = joint;
      c.set = set;
      c.plant = plant;
      c.release_deg = release;
      const Result r = runTrack(c);
      print(c, r);
      checkAlways(c, r);
      ++runs;
      if (!r.done) {
        ++n_unfinished;
        continue;
      }
      switch (r.state) {
        case State::kDone: ++n_done; break;
        case State::kNotArrived: ++n_not_arrived; break;
        case State::kHeld: ++n_held; break;
        default: ++n_other; break;
      }
      worst.arrive_true_deg =
          std::max(worst.arrive_true_deg, std::fabs(r.arrive_true_deg));
      worst.track_err_deg = std::max(worst.track_err_deg, r.track_err_deg);
      worst.track_rms_deg = std::max(worst.track_rms_deg, r.track_rms_deg);
      worst.speed = std::max(worst.speed, r.speed);
      worst.peak_pd = std::max(worst.peak_pd, r.peak_pd);
      worst.peak_applied = std::max(worst.peak_applied, r.peak_applied);
      worst.step_home = std::max(worst.step_home, r.step_home);
      worst.step_handoff = std::max(worst.step_handoff, r.step_handoff);
      worst.step_track = std::max(worst.step_track, r.step_track);
      if (r.others_travel_deg > worst.others_travel_deg) {
        worst.others_travel_deg = r.others_travel_deg;
        worst.others_travel_joint = r.others_travel_joint;
      }
    }
  }
  std::printf(
      "SUMMARY joint %d set %g,%g,%g,%g,%g,%g,%g: runs %d (done %d, not "
      "arrived %d, held %d, other %d, unfinished %d; skipped %d); worst of "
      "the finished: arrival %.2f deg, error %.2f deg, rms %.2f deg, speed "
      "%.2f rad/s, pd %.2f Nm, applied %.2f Nm, steps home %.3f handoff "
      "%.3f motion %.3f Nm, others travel %.2f deg (joint %d)\n",
      joint, set.kp, set.kd, set.cap, set.ff_friction, set.ff_rotor,
      set.ff_limit, set.effort_limit, runs, n_done, n_not_arrived, n_held,
      n_other, n_unfinished, skipped, worst.arrive_true_deg,
      worst.track_err_deg, worst.track_rms_deg, worst.speed, worst.peak_pd,
      worst.peak_applied, worst.step_home, worst.step_handoff,
      worst.step_track, worst.others_travel_deg, worst.others_travel_joint);
}

// ------------------------------------------------- the reference step (hidden)
//
// Candidate A's reference step (JointPd::startStep, x7_pd --step) on every
// arm joint with its row of arm_pd::kJoints (its gains, cap and step size;
// RTCTRL_STEP_DEG gives every joint another size): a table for the run
// sheets and the review note, nothing asserted about the outcome. Run with
// integration_tests "[joint_step]" and RTCTRL_TRACK_REFERENCE set (the arm
// stands on the taught motion's first frame). The simulated arm is
// runTrack's, with the encoder in whole counts. The step comes 2 s after
// the engagement (the app's 8 s shortened: the gain ramp and the rest check
// fit in 1 s) and the run goes on for 4 s after it. The app's motion stop
// (2 rad/s over 50 ms, 30 degrees) is an observer only: the first sample
// at which it would have ended the run is reported, and the run goes on.

namespace {

constexpr double kStepLsb = 2.0 * M_PI / 4096.0;  // one encoder count [rad]
constexpr double kStepDelayS = 2.0;
constexpr double kStepWatchS = 4.0;

struct StepScenario {
  int joint = -1;
  Setting set;
  Plant plant;
  int sign = 1;
  double step_rad = elbow::kCandidateAStepRad;
  std::vector<double> posture;  // [rad] canonical 8
};

struct StepResult {
  bool done = false;
  bool taken = false;
  double started_counts = 0.0;  // largest move toward the new reference
                                // within 0.5 s of the step [counts]
  double peak_true_speed = 0.0; // [rad/s] the joint's own, true
  double mean50 = 0.0;          // [rad/s] largest 50 ms mean of its readings
  double overshoot_deg = 0.0;   // largest excursion past the new reference
  double settle_s = 0.0;        // last time more than 2 counts from the final
                                // reading [s after the step]
  double final_err_deg = 0.0;   // final reading less the new reference
  double peak_pd = 0.0;         // [Nm]
  double end_pd = 0.0;          // [Nm] |feedback| at the end
  MotionEnvelope::Stop stop;    // the app's stop, had it run
  double stop_after_s = 0.0;
  double others_travel_deg = 0.0;
  int others_joint = -1;
  // at rest: the second before the step, and 2 to 4 s after it (the
  // reading's span [counts], its changes per second, and the feedback
  // torque's ripple and largest magnitude [Nm])
  double pre_swing = 0.0, pre_changes = 0.0, pre_rms = 0.0, pre_max = 0.0;
  double post_swing = 0.0, post_changes = 0.0, post_rms = 0.0;
  double post_max = 0.0;
};

// A resting joint's reading [counts] and feedback torque [Nm] over a window.
struct RestMeter {
  void add(double q_counts, double tau) {
    if (n == 0) {
      lo = hi = q_counts;
    } else {
      lo = std::min(lo, q_counts);
      hi = std::max(hi, q_counts);
      if (q_counts != last) ++changes;
    }
    last = q_counts;
    sum += tau;
    sum2 += tau * tau;
    peak = std::max(peak, std::fabs(tau));
    ++n;
  }
  double swing() const { return n > 0 ? hi - lo : 0.0; }
  double perSecond(double seconds) const { return changes / seconds; }
  double rms() const {
    if (n == 0) return 0.0;
    const double mean = sum / n;
    return std::sqrt(std::max(0.0, sum2 / n - mean * mean));
  }
  int n = 0, changes = 0;
  double lo = 0.0, hi = 0.0, last = 0.0, sum = 0.0, sum2 = 0.0, peak = 0.0;
};

struct StepProbe : CycleObserver {
  StepProbe(SimArm& sim, JointPd& pd, const StepScenario& c, StepResult& r)
      : sim_(sim), pd_(pd), c_(c), r_(r), j_(c.joint) {}

  bool observe(double t, const JointState& state, const CommandSnapshot&,
               const JointCommand&, const CommandReceipt&) override {
    JointState truth;
    if (!sim_.readState(truth)) return false;
    if (!engage_asked_ && t >= kEngageS) engage_asked_ = pd_.engage();
    if (!pd_.engaged()) return true;
    if (!step_asked_) {
      step_asked_ = pd_.startStep(
          j_, pd_.engageTime() + kStepDelayS,
          c_.sign * c_.step_rad,
          (elbow::kCandidateAStepRestCounts + 0.5) * kStepLsb,
          elbow::kCandidateAStepRestS);
      REQUIRE(step_asked_);
    }
    double measured[kCanonicalDof];
    for (int i = 0; i < kCanonicalDof; ++i) measured[i] = state.q[i];
    if (!app_.armed()) {
      app_.arm(t, measured);
      wide_.arm(t, measured);
    } else {
      (void)wide_.update(t, measured);
      if (!app_.stopped() && app_.update(t, measured)) {
        r_.stop = app_.stop();
        stop_t_ = t;
      }
    }
    const JointPd::Telemetry& tel = pd_.telemetry(j_);
    const JointPd::StepState st = pd_.stepState(j_);
    const double since_engage = t - pd_.engageTime();
    if (st != JointPd::StepState::kTaken && since_engage >= 1.0 &&
        since_engage < kStepDelayS) {
      pre_.add(std::round(state.q[j_] / kStepLsb), tel.tau_pd);
    }
    if (st == JointPd::StepState::kNotAtRest) {
      r_.done = true;
      return false;
    }
    if (st != JointPd::StepState::kTaken) return true;
    if (!r_.taken) {
      r_.taken = true;
      t_step_ = t;
      q_step_ = state.q[j_];
    }
    const double since = t - t_step_;
    const double toward = c_.sign * (state.q[j_] - q_step_);
    if (since <= 0.5) {
      r_.started_counts = std::max(r_.started_counts, toward / kStepLsb);
    }
    r_.peak_true_speed =
        std::max(r_.peak_true_speed, std::fabs(truth.dq[j_]));
    r_.overshoot_deg = std::max(
        r_.overshoot_deg, kRadToDeg * c_.sign * (state.q[j_] - tel.q_ref));
    r_.peak_pd = std::max(r_.peak_pd, std::fabs(tel.tau_pd));
    history_.emplace_back(since, state.q[j_]);
    if (since >= 2.0) {
      post_.add(std::round(state.q[j_] / kStepLsb), tel.tau_pd);
    }
    if (since < kStepWatchS) return true;
    r_.pre_swing = pre_.swing();
    r_.pre_changes = pre_.perSecond(kStepDelayS - 1.0);
    r_.pre_rms = pre_.rms();
    r_.pre_max = pre_.peak;
    r_.post_swing = post_.swing();
    r_.post_changes = post_.perSecond(kStepWatchS - 2.0);
    r_.post_rms = post_.rms();
    r_.post_max = post_.peak;

    const double final_q = state.q[j_];
    for (const auto& h : history_) {
      if (std::fabs(h.second - final_q) > 2.0 * kStepLsb) {
        r_.settle_s = h.first;
      }
    }
    r_.final_err_deg = kRadToDeg * (final_q - tel.q_ref);
    r_.end_pd = std::fabs(tel.tau_pd);
    r_.mean50 = wide_.maxSpeed(j_);
    if (r_.stop.kind != MotionEnvelope::Kind::kNone) {
      r_.stop_after_s = stop_t_ - t_step_;
    }
    for (int i = 0; i < kArmJoints; ++i) {
      if (i == j_) continue;
      const double d = kRadToDeg * wide_.maxDisplacement(i);
      if (d > r_.others_travel_deg) {
        r_.others_travel_deg = d;
        r_.others_joint = i;
      }
    }
    r_.done = true;
    return false;
  }

  SimArm& sim_;
  JointPd& pd_;
  const StepScenario& c_;
  StepResult& r_;
  const int j_;
  MotionEnvelope app_;
  MotionEnvelope wide_{unlimited()};
  bool engage_asked_ = false, step_asked_ = false;
  RestMeter pre_, post_;
  double t_step_ = 0.0, q_step_ = 0.0, stop_t_ = 0.0;
  std::vector<std::pair<double, double>> history_;
};

StepResult runStep(const StepScenario& c) {
  const int jt = c.joint;
  SimArm::Options opt;
  opt.model_path = kModelPath;
  opt.initial_q8 = c.posture;
  opt.control_dt = 0.001;
  opt.reflected_inertia8.assign(kCanonicalDof, kOtherRotor);
  opt.reflected_inertia8[jt] = c.plant.rotor;
  opt.numeric_damping_ratio8.assign(kCanonicalDof,
                                    opt.numeric_damping_ratio);
  opt.numeric_damping_ratio8[jt] = 0.0;
  opt.static_friction8 = kOtherStatic;
  opt.kinetic_friction8 = kOtherKinetic;
  opt.static_friction8[jt] = c.plant.fs;
  opt.kinetic_friction8[jt] = c.plant.ratio * c.plant.fs;
  SimArm sim{opt};
  x7::LaggedArmOptions lag;
  lag.delay_cycles = 1;
  lag.first_passthrough = false;
  lag.quantize_pos = true;
  lag.pos_flicker = envNumber("RTCTRL_FLICKER", 0.0);
  x7::LaggedArm lagged{sim, kVelTau, lag};
  ChainModel model{opt.model_path};
  JointMap map{model};
  JointPd pd{model, map};
  pd.setJoint(jt, c.set.kp, c.set.kd, c.set.cap);
  pd.setVelocityFilterTau(elbow::kVelocityFilterTau);
  applyEstimator(pd);
  pd.setRampTime(elbow::kRampS);
  pd.setDeferredEngage(true);

  StepResult r;
  REQUIRE(sim.setMode(ControlMode::Current));
  REQUIRE(sim.activate());
  StepProbe probe{sim, pd, c, r};
  RunReport report;
  const x7::RandomGaps frequent{20261130, 100.0, 1, 3};
  x7::GapArm robot(lagged, frequent);
  (void)rtctrl::arm::run(robot, pd, 30.0, &probe, &report,
                         rtctrl::arm::replyPaced1kHzPolicy());
  return r;
}

}  // namespace

TEST_CASE("joint step explore: candidate A's reference step on every arm "
          "joint",
          "[.][joint_step]") {
  const std::unique_ptr<SplineTrajectory> motion = taught();
  if (!motion) return;
  ZVector first(kCanonicalDof);
  motion->sample(0.0, first.get());
  std::vector<double> posture(kCanonicalDof, 0.0);
  for (int i = 0; i < kCanonicalDof; ++i) {
    posture[static_cast<std::size_t>(i)] = first[i];
  }
  // RTCTRL_STEP_DEG: another step size [deg] for every joint (default: each
  // joint's own, arm_pd::kJoints); RTCTRL_STEP_JOINTS: only the joints from
  // this one on, or with RTCTRL_STEP_ONE=1 only this one.
  double step_rad = 0.0;
  const char* step_text = std::getenv("RTCTRL_STEP_DEG");
  if (step_text != nullptr && *step_text != '\0') {
    std::vector<double> numbers;
    REQUIRE(parseNumbers(step_text, ',', numbers));
    REQUIRE(numbers.size() == 1);
    REQUIRE(numbers[0] > 0.0);
    step_rad = numbers[0] / kRadToDeg;
  }
  int first_joint = 0;
  const char* from_text = std::getenv("RTCTRL_STEP_JOINTS");
  if (from_text != nullptr && *from_text != '\0') {
    first_joint = std::atoi(from_text);
  }
  const int last_joint =
      envNumber("RTCTRL_STEP_ONE", 0.0) > 0.5 ? first_joint : kArmJoints - 1;
  if (step_rad > 0.0) {
    std::printf("reference step of %.1f degrees, joints %d to %d\n",
                kRadToDeg * step_rad, first_joint, last_joint);
  } else {
    std::printf("reference step of each joint's own size, joints %d to %d\n",
                first_joint, last_joint);
  }
  for (const auto& figures : rtctrl::arm::tuning::arm_pd::kJoints) {
    if (figures.joint < first_joint || figures.joint > last_joint) continue;
    std::vector<double> fs_list{0.02, 0.07, 0.2, 0.5};
    if (const char* e = std::getenv("RTCTRL_STEP_FS")) {
      fs_list.clear();
      REQUIRE(parseNumbers(e, ',', fs_list));
    }
    for (double fs : fs_list) {
      for (double ratio : {0.5, 1.0}) {
        for (double rotor : {0.005, 0.02, 0.05}) {
          for (int sign : {1, -1}) {
            StepScenario c;
            c.joint = figures.joint;
            c.set.kp = figures.candidate_a.kp;
            c.set.kd = figures.candidate_a.kd;
            c.set.cap = figures.candidate_a_cap_nm;
            c.plant = Plant{fs, ratio, rotor};
            c.sign = sign;
            c.step_rad = step_rad > 0.0 ? step_rad : figures.step_rad;
            c.posture = posture;
            const StepResult r = runStep(c);
            std::printf(
                "  step j%d %+d %4.1f deg Fs %.2f r %.1f J %.3f | %s started "
                "%5.1f "
                "counts | true peak %5.2f rad/s, 50 ms mean %5.2f | overshoot "
                "%5.2f deg, settled %5.2f s, final %+5.2f deg | pd peak %.2f "
                "end %.2f Nm | others %.2f deg (joint %d)",
                c.joint, sign, kRadToDeg * c.step_rad, fs, ratio, rotor,
                r.taken ? "taken" : "NOT TAKEN", r.started_counts,
                r.peak_true_speed, r.mean50, r.overshoot_deg, r.settle_s,
                r.final_err_deg, r.peak_pd, r.end_pd, r.others_travel_deg,
                r.others_joint);
            if (r.stop.kind != MotionEnvelope::Kind::kNone) {
              std::printf(" | MOTION STOP (%s, joint %d) %.3f s after the "
                          "step",
                          x7::gravity::motionStopKindName(r.stop.kind),
                          r.stop.joint, r.stop_after_s);
            }
            std::printf(
                " | rest before: swing %.0f cnt, %.0f changes/s, pd rms "
                "%.1f max %.1f mNm | rest after: swing %.0f cnt, %.0f "
                "changes/s, pd rms %.1f max %.1f mNm",
                r.pre_swing, r.pre_changes, 1e3 * r.pre_rms, 1e3 * r.pre_max,
                r.post_swing, r.post_changes, 1e3 * r.post_rms,
                1e3 * r.post_max);
            std::printf("%s\n", r.done ? "" : "  NOT DONE");
            CHECK(r.done);
          }
        }
      }
    }
  }
}

// ------------------------------------------------- the flexible joint's track

namespace {

struct FlexTrackCase {
  int joint = -1;
  double j_l = 0.0, j_m = 0.0;  // [kg m^2]
  double f_hz = 0.0, zeta = 0.05;
  int delay_cycles = 1;
  double speed_stop = 2.0;      // [rad/s] the run's speed stop (observer)
};

struct FlexTrackResult {
  bool done = false;
  State state = State::kNone;
  double k_g = 0.0;              // [Nm/rad]
  double track_err_deg = 0.0;    // largest, true link against the reference
  double track_rms_deg = 0.0;
  double peak_speed = 0.0;       // [rad/s] largest |link speed|, whole run
  double mean_speed = 0.0;       // [rad/s] largest 50 ms mean, measured
  std::uint64_t capped_motion = 0;  // capped PD updates while tracking
  std::uint64_t capped_last = 0;    // ... in the last second watched
  double pp_last_deg = 0.0;      // the link's peak-to-peak, last second
  MotionEnvelope::Stop stop;     // the first, had the speed stop been running
};

struct FlexTrackProbe : CycleObserver {
  FlexTrackProbe(x7::TwoMassArm& plant, JointPd& pd,
                 const SplineTrajectory& motion, const FlexTrackCase& c,
                 FlexTrackResult& r)
      : plant_(plant), pd_(pd), motion_(motion), c_(c), r_(r),
        envelope_(limits(c.speed_stop)) {}

  static MotionEnvelope::Limits limits(double speed) {
    MotionEnvelope::Limits l;
    l.displacement_rad = 1e9;  // a tracking run stops on speed alone
    l.speed_rad_s = speed;
    return l;
  }

  bool observe(double t, const JointState& state, const CommandSnapshot&,
               const JointCommand&, const CommandReceipt&) override {
    const int j = c_.joint;
    if (!engage_asked_ && t >= kEngageS) engage_asked_ = pd_.engage();
    if (!pd_.engaged()) return true;
    if (!track_asked_) {
      JointPd::TrackOptions o;
      o.home_peak_speed = elbow::kTrackHomePeakSpeed;
      o.home_peak_accel = elbow::kTrackHomePeakAccel;
      o.home_rest_s = elbow::kTrackHomeRestS;
      o.arrival_tol = elbow::kTrackArrivalTolRad;
      o.arrival_dwell_s = elbow::kTrackArrivalDwellS;
      o.arrival_speed = elbow::kTrackArrivalSpeed;
      o.loss_error = elbow::kTrackLossErrorRad;
      o.loss_time_s = elbow::kTrackLossTimeS;
      track_asked_ = pd_.startTrack(
          motion_, pd_.engageTime() + elbow::kTrackStartDelayS, o);
      REQUIRE(track_asked_);
    }
    double measured[kCanonicalDof];
    for (int i = 0; i < kCanonicalDof; ++i) measured[i] = state.q[i];
    if (!envelope_.armed()) {
      envelope_.arm(t, measured);
    } else if (!envelope_.stopped() && envelope_.update(t, measured)) {
      r_.stop = envelope_.stop();
    }
    const JointPd::Telemetry& tel = pd_.telemetry(j);
    const State st = pd_.trackState();
    if (st != last_state_) t_state_ = t;
    last_state_ = st;
    const double link = plant_.linkPos(j);
    r_.peak_speed = std::max(r_.peak_speed, std::fabs(plant_.linkVel(j)));
    if (st == State::kTracking) {
      const double err = link - tel.q_ref;
      ++n_;
      sum_sq_ += err * err;
      r_.track_err_deg =
          std::max(r_.track_err_deg, kRadToDeg * std::fabs(err));
      if (tel.clamped) ++r_.capped_motion;
    }
    const bool settled = st == State::kDone || st == State::kNotArrived ||
                         st == State::kHeld;
    if (!settled) return true;
    if (t >= t_state_ + kTailS - 1.0) {
      lo_ = std::min(lo_, link);
      hi_ = std::max(hi_, link);
      if (tel.clamped) ++r_.capped_last;
    }
    if (t < t_state_ + kTailS) return true;
    r_.state = st;
    r_.track_rms_deg =
        kRadToDeg * std::sqrt(sum_sq_ / static_cast<double>(
                                            std::max<std::uint64_t>(1, n_)));
    r_.pp_last_deg = kRadToDeg * (hi_ - lo_);
    r_.mean_speed = envelope_.maxSpeed(j);
    r_.done = true;
    return false;
  }

  static constexpr double kTailS = 3.0;  // watched after the track's end
  x7::TwoMassArm& plant_;
  JointPd& pd_;
  const SplineTrajectory& motion_;
  const FlexTrackCase& c_;
  FlexTrackResult& r_;
  MotionEnvelope envelope_;
  bool engage_asked_ = false, track_asked_ = false;
  State last_state_ = State::kNone;
  double t_state_ = 0.0;
  double sum_sq_ = 0.0;
  std::uint64_t n_ = 0;
  double lo_ = 1e9, hi_ = -1e9;
};

// One joint on its column of the motion, on the two-mass joint: released on
// the motion's first posture, no gravity (the controller's model is scaled
// to nothing, as in the flexible hold and step fixtures), no dry friction,
// whole encoder counts, the app's engagement, ramp, feedforward and limits
// from the tuning table.
FlexTrackResult runFlexTrack(const SplineTrajectory& motion,
                             const FlexTrackCase& c) {
  const rtctrl::arm::tuning::arm_pd::Joint& row =
      rtctrl::arm::tuning::arm_pd::kJoints[c.joint];
  ZVector first(kCanonicalDof);
  motion.sample(0.0, first.get());
  x7::TwoMassArm::Options topt;
  topt.control_dt = 0.001;
  topt.initial_q8.assign(kCanonicalDof, 0.0);
  for (int i = 0; i < kCanonicalDof; ++i) {
    topt.initial_q8[static_cast<std::size_t>(i)] = first[i];
  }
  topt.joints[c.joint] =
      x7::TwoMassArm::plantMode(c.j_l, c.j_m, c.f_hz, c.zeta);
  topt.joints[c.joint].b_l = 0.0;
  x7::TwoMassArm plant{topt};
  x7::LaggedArmOptions lag;
  lag.delay_cycles = c.delay_cycles;
  lag.first_passthrough = false;
  lag.quantize_pos = true;
  lag.pos_flicker = envNumber("RTCTRL_FLICKER", 0.0);
  x7::LaggedArm lagged{plant, kVelTau, lag};
  ChainModel model{kModelPath};
  model.scaleMassProperties(1e-9);  // no gravity in this fixture
  JointMap map{model};
  JointPd pd{model, map};
  pd.setJoint(c.joint, row.candidate_a.kp, row.candidate_a.kd,
              row.candidate_a_cap_nm);
  pd.setVelocityFilterTau(elbow::kVelocityFilterTau);
  applyEstimator(pd);
  pd.setRampTime(elbow::kRampS);
  pd.setDeferredEngage(true);
  JointPd::TrackFeedforward ff;
  ff.rotor = row.track_ff_rotor;
  ff.friction = row.track_ff_friction_nm;
  ff.limit = row.track_ff_limit_nm;
  pd.setTrackFeedforward(c.joint, ff);
  pd.setTrackModelFeedforward(true);
  pd.setTrackEffortLimit(c.joint, row.track_effort_limit_nm);

  FlexTrackResult r;
  r.k_g = topt.joints[c.joint].k_g;
  REQUIRE(plant.setMode(ControlMode::Current));
  REQUIRE(plant.activate());
  FlexTrackProbe probe{plant, pd, motion, c, r};
  RunReport report;
  (void)rtctrl::arm::run(lagged, pd, motion.duration() + 30.0, &probe,
                         &report, rtctrl::arm::replyPaced1kHzPolicy());
  return r;
}

}  // namespace

// A table for the review note; not part of the suite. Run with
// integration_tests "[joint_flex_track]" and RTCTRL_TRACK_REFERENCE set.
// Joints: RTCTRL_FLEX_JOINTS ("3456"; default the three small joints).
TEST_CASE("joint flex track explore: one joint follows its column on the "
          "two-mass joint",
          "[.][joint_flex_track]") {
  const std::unique_ptr<SplineTrajectory> motion = taught();
  if (!motion) return;
  std::vector<int> joints = {4, 5, 6};
  if (const char* e = std::getenv("RTCTRL_FLEX_JOINTS")) {
    joints.clear();
    for (const char* c = e; *c != '\0'; ++c) {
      if (*c >= '0' && *c <= '6') joints.push_back(*c - '0');
    }
  }
  const double link[] = {0.038, 0.059, 0.018, 0.031, 0.0003, 0.0005, 0.0002};
  // the transmission: a planted mode [Hz] (> 0) or a stiffness [Nm/rad] (< 0)
  const double transmissions[] = {13.0, -3.0, -10.0, -20.0, -30.0, -81.0};
  for (int j : joints) {
    for (double j_m : {0.005, 0.01, 0.02, 0.05}) {
      for (double tr : transmissions) {
        for (int delay : {1, 3}) {
          FlexTrackCase c;
          c.joint = j;
          c.j_l = link[j];
          c.j_m = j_m;
          c.f_hz = tr > 0.0 ? tr
                            : std::sqrt(-tr * (1.0 / j_m + 1.0 / c.j_l)) /
                                  (2.0 * M_PI);
          c.delay_cycles = delay;
          const FlexTrackResult r = runFlexTrack(*motion, c);
          std::printf(
              "flextrack j%d J_m %.3f k %6.2f Nm/rad (%5.1f Hz) delay %d | "
              "%s done %d | error %5.2f deg rms %5.2f | peak link speed "
              "%6.2f rad/s, 50 ms mean %5.2f | capped in the motion %5llu | "
              "last second: link %6.2f deg p2p, capped %4llu | speed stop "
              "%s\n",
              j, j_m, r.k_g, c.f_hz, delay, stateName(r.state),
              r.done ? 1 : 0, r.track_err_deg, r.track_rms_deg, r.peak_speed,
              r.mean_speed,
              static_cast<unsigned long long>(r.capped_motion),
              r.pp_last_deg, static_cast<unsigned long long>(r.capped_last),
              r.stop.kind == MotionEnvelope::Kind::kNone
                  ? "none"
                  : x7::gravity::motionStopKindName(r.stop.kind));
          CHECK(r.done);
        }
      }
    }
  }
}

// ------------------------- the tilt's friction level following the load
// (hidden)
//
// The reviewer's comparison of 2026-12-09 (before any powered run of
// x7_pd --gains ff_lift / ff_lower): the shoulder tilt (joint 1) alone
// follows its column of the taught motion on runTrack's arm (dead time,
// whole encoder counts, feedback gaps, the other joints floating), released
// on the motion's first posture, with one set of gains on every case (Kp
// 12 Nm/rad, Kd 0.5 Nm s/rad, cap 2 Nm, the feedforward's bound 1 Nm and
// its rotor inertia the tilt's 0.02 kg m^2, the effort limit 2.5 Nm,
// candidate A's velocity estimate with hysteresis, as the tilt runs on the
// arm) and three friction levels (TrackFeedforward):
//   fixed        0.2 Nm, no load share;
//   shared       0.05 Nm + 0.33 |g| both ways;
//   directional  0.05 Nm + 0.40 |g| lifting, + 0.27 |g| lowering;
// on three plants of the tilt whose friction follows the load (SimArm's
// load-following friction; |g| the tilt's gravity holding torque):
//   nominal  static 0.10 + 0.61 |g| pushing up, 0.10 + 0.45 |g| pushing
//            down; sliding 0.06 + 0.40 |g| lifting, 0.05 + 0.265 |g|
//            lowering;
//   x0.5 and x1.3: every figure of the nominal plant times 0.5 and 1.3.
// The simulated tilt's rotor inertia is 0.02 kg m^2, the feedforward's.
// One line per case: in the motion where the reference moves, the largest
// and the rms error (true position less reference) [deg]; the mean error
// over the run's last 0.2 s, holding the last posture [deg]; the fastest
// 50 ms mean speed of the tilt's reading over the run [rad/s]; and the
// time [s] the reference moved faster than 0.05 rad/s while the reading
// had stayed within one encoder count over the 0.2 s before (stalled).
// Asserted on every case: the motion followed to its end (done) with every
// figure finite, the feedforward within its 1 Nm bound, the torque added
// to gravity within the 2.5 Nm effort limit, and every arm joint below
// the app's motion stop (2 rad/s over 50 ms); on the nominal plant the
// shared and the directional level each with a smaller rms error than the
// fixed one. Nothing is asserted across the plants (a one-joint model
// puts the halved plant's fixed level ahead of both). A last case, printed
// only: the nominal plant under the tilt's gains of sitting 14 (Kp 8, Kd
// 0.25, cap 1 Nm, the fixed 0.2 Nm level, bound 1 Nm, effort limit 1.5 Nm).
// Run with integration_tests "[tilt_load_ff]" and RTCTRL_TRACK_REFERENCE
// set; it skips without it.

namespace {

constexpr int kTilt = 1;

struct Level {
  const char* name;
  double friction, lift, lower;  // [Nm, -, -]
};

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

Scenario tiltCase(const SplineTrajectory& motion, double scale,
                  const Level& level, double kp, double kd, double cap,
                  double effort) {
  Scenario c;
  c.motion = &motion;
  c.joint = kTilt;
  c.set.kp = kp;
  c.set.kd = kd;
  c.set.cap = cap;
  c.set.ff_friction = level.friction;
  c.set.ff_load_lift = level.lift;
  c.set.ff_load_lower = level.lower;
  c.set.ff_rotor = rtctrl::arm::tuning::arm_pd::kJoints[kTilt].track_ff_rotor;
  c.set.ff_limit = 1.0;
  c.set.effort_limit = effort;
  c.plant.rotor = 0.02;
  c.load_plant = true;
  c.load = tiltPlant(scale);
  c.release_deg = 0.0;
  c.hysteresis = true;
  return c;
}

void printTilt(const char* plant, const Level& level, const Result& r) {
  std::printf(
      "tilt load ff | plant %-7s | level %-11s (%.2f Nm + %.2f/%.2f |g|) | "
      "largest %5.2f deg rms %5.2f deg | end %+5.2f deg | fastest %.2f "
      "rad/s | stalled %5.2f s | %s%s, ff up to %.2f Nm (bound %llu), "
      "applied up to %.2f Nm (limit %llu), others' fastest %.2f rad/s\n",
      plant, level.name, level.friction, level.lift, level.lower,
      r.moving_err_deg, r.moving_rms_deg, r.end_err_deg, r.speed,
      r.stalled_s, stateName(r.state), r.done ? "" : " NOT DONE",
      r.peak_ff, static_cast<unsigned long long>(r.ff_clamped),
      r.peak_applied, static_cast<unsigned long long>(r.effort_clamped),
      r.others_speed);
}

}  // namespace

TEST_CASE("tilt load-following friction level: three levels on three "
          "plants of the tilt",
          "[.][tilt_load_ff]") {
  const std::unique_ptr<SplineTrajectory> motion = taught();
  if (!motion) return;
  const Level levels[] = {{"fixed", 0.2, 0.0, 0.0},
                          {"shared", 0.05, 0.33, 0.33},
                          {"directional", 0.05, 0.40, 0.27}};
  struct PlantScale {
    const char* name;
    double scale;
  };
  const PlantScale plants[] = {{"nominal", 1.0}, {"x0.5", 0.5}, {"x1.3", 1.3}};
  constexpr double kMotionStop = 2.0;  // [rad/s] over 50 ms (the app's)
  double nominal_rms[3] = {};
  for (const PlantScale& plant : plants) {
    for (int l = 0; l < 3; ++l) {
      const Scenario c =
          tiltCase(*motion, plant.scale, levels[l], 12.0, 0.5, 2.0, 2.5);
      const Result r = runTrack(c);
      printTilt(plant.name, levels[l], r);
      std::fflush(stdout);
      INFO("plant " << plant.name << ", level " << levels[l].name);
      checkAlways(c, r);
      CHECK(r.state == State::kDone);
      CHECK(r.finite);
      CHECK(std::isfinite(r.moving_rms_deg));
      CHECK(std::isfinite(r.moving_err_deg));
      CHECK(std::isfinite(r.end_err_deg));
      CHECK(r.peak_ff <= c.set.ff_limit);
      CHECK(r.peak_applied <= c.set.effort_limit);
      CHECK(r.speed < kMotionStop);
      CHECK(r.others_speed < kMotionStop);
      if (plant.scale == 1.0) nominal_rms[l] = r.moving_rms_deg;
    }
  }
  // the nominal plant: either level that follows the load below the fixed
  // one in rms error
  CHECK(nominal_rms[1] < nominal_rms[0]);
  CHECK(nominal_rms[2] < nominal_rms[0]);

  // printed only: sitting 14's tilt gains on the nominal plant
  const Level fixed = levels[0];
  const Scenario h = tiltCase(*motion, 1.0, fixed, 8.0, 0.25, 1.0, 1.5);
  const Result r = runTrack(h);
  std::printf("historical (Kp 8, Kd 0.25, cap 1 Nm, effort limit 1.5 Nm):\n");
  printTilt("nominal", fixed, r);

  // printed only: further scales of the plant's friction
  // (RTCTRL_TILT_LOAD_SCALES="0.1,0.25"), released
  // RTCTRL_TILT_LOAD_RELEASE degrees from the first frame (default 0)
  const char* scales_text = std::getenv("RTCTRL_TILT_LOAD_SCALES");
  if (scales_text != nullptr && *scales_text != '\0') {
    std::vector<double> scales;
    REQUIRE(parseNumbers(scales_text, ',', scales));
    const double release = envNumber("RTCTRL_TILT_LOAD_RELEASE", 0.0);
    std::printf("further scales, released %+.1f deg from the first frame:\n",
                release);
    for (const double scale : scales) {
      char name[16];
      std::snprintf(name, sizeof name, "x%.2f", scale);
      for (const Level& level : levels) {
        Scenario c = tiltCase(*motion, scale, level, 12.0, 0.5, 2.0, 2.5);
        c.release_deg = release;
        const Result x = runTrack(c);
        printTilt(name, level, x);
        std::printf("    others' largest travel %.2f deg (joint %d), home "
                    "move's largest error %.2f deg\n",
                    x.others_travel_deg, x.others_travel_joint,
                    x.home_err_deg);
        std::fflush(stdout);
      }
    }
  }
}
