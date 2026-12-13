// The elbow alone follows a recorded motion on JointPd's track
// (startTrack) at 1 kHz in the simulator, the other six arm joints
// floating on gravity compensation and their own friction, as in the
// sittings so far: the home move from the release posture, the arrival
// check, the motion, and what happens when the elbow cannot follow.
// Candidate A's gains and the track's settings are the tuning header's
// (elbow_pd::kTrack*). The motion goes through SplineTrajectory, the
// reference interface the app uses.
//
// The simulated arm: dry friction with sticking, one cycle of dead time,
// encoder quantization and feedback gaps. A hand on the elbow is a stiff
// spring and damper about where the elbow is when the hand closes.
//
// The first cases use a motion made here (the same kind of column as the
// taught one: 0.5 rad/s, a few rad/s^2, reversals). The hidden cases
// ("[.]") take the operator's taught motion, private data, from
// RTCTRL_TRACK_REFERENCE and print tables; they skip without it.

#include <catch2/catch_test_macros.hpp>

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <limits>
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
using State = JointPd::TrackState;

namespace {

constexpr double kRadToDeg = 180.0 / M_PI;
constexpr double kCount = 2.0 * M_PI / 4096.0;
constexpr const char* kModelPath = "models/crane_x7/crane_x7.ztk";
constexpr double kVelTau = 0.12;  // LaggedArm's servo-style dq lag [s]
constexpr double kEngageS = 0.5;  // the "release marker"
constexpr int kE = elbow::kJoint;
// joint_pd_elbow_sim_test's friction on the other arm joints [Nm]
const std::vector<double> kOtherStatic{1.5, 1.5, 0.6, 0.0,
                                       0.05, 0.2, 0.2, 0.0};
const std::vector<double> kOtherKinetic{1.2, 1.2, 0.5, 0.0,
                                        0.04, 0.15, 0.15, 0.0};
constexpr double kOtherRotor = 0.05;  // [kg m^2]
// A hand on the elbow [Nm/rad, Nm s/rad]: gives 1.4 degrees under the
// track's whole effort limit.
constexpr double kHandK = 60.0;
constexpr double kHandD = 1.5;

MotionEnvelope::Limits unlimited() {
  MotionEnvelope::Limits l;
  l.displacement_rad = 1e9;
  l.speed_rad_s = 1e9;
  return l;
}

// A motion made here, 100 frames a second in whole encoder counts as
// x7_teach writes them: the elbow from -1.2 rad out to -1.9, back to
// -1.0, then two short quick moves, at rest at both ends; every other
// joint still.
std::vector<std::vector<double>> madeFrames() {
  const std::vector<double> pose{0.2, -0.6, 0.1, -1.2, 0.1, -0.4, 0.2, 0.0};
  struct Leg {
    double to, over;
  };
  const Leg legs[] = {{-1.2, 0.5}, {-1.9, 3.0}, {-1.9, 0.3}, {-1.0, 3.5},
                      {-1.2, 0.6}, {-1.05, 0.5}, {-1.05, 0.5}};
  std::vector<std::vector<double>> frames;
  double from = -1.2;
  for (const Leg& leg : legs) {
    const int n = static_cast<int>(std::lround(leg.over / 0.01));
    for (int k = 0; k < n; ++k) {
      const double u = static_cast<double>(k) / n;
      const double s = u * u * u * (10.0 - 15.0 * u + 6.0 * u * u);
      std::vector<double> row = pose;
      row[kE] = std::round((from + (leg.to - from) * s) / kCount) * kCount;
      frames.push_back(row);
    }
    from = leg.to;
  }
  std::vector<double> last = pose;
  last[kE] = std::round(from / kCount) * kCount;
  frames.push_back(last);
  return frames;
}

struct Scenario {
  const SplineTrajectory* motion = nullptr;
  double release_deg = 0.0;  // the elbow's release posture from the first
                             // frame
  // The simulated elbow: its breakaway friction [Nm], sliding friction
  // as a share of it, and rotor inertia. The defaults are the arm as
  // sitting 11's run reads (2026-12-04): about 0.18 Nm while sliding,
  // under a breakaway near the 0.48 Nm of the position-mode log.
  double fs = 0.48, ratio = 0.4, rotor = 0.02;
  bool feedforward = true;
  // the feedforward's friction level [Nm] and its blend speed [rad/s]
  double ff_friction = elbow::kTrackFfFrictionNm;
  double ff_blend = JointPd::TrackFeedforward{}.blend;
  bool loss_watch = true;
  // A hand closes on the elbow `hand_after_s` after the home move's start
  // (hand_in_motion false) or the motion's (true), and opens
  // `hand_for_s` later.
  bool hand = false;
  bool hand_in_motion = false;
  double hand_after_s = 0.0;
  double hand_for_s = std::numeric_limits<double>::infinity();
  double tail_s = 2.0;  // watched after the track's last change of state
                        // (and after the hand opens)
  const char* label = "";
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
  // the six floating joints after the track is set: the largest travel
  // from where they were [deg] and the fastest 50 ms mean speed [rad/s],
  // with the joint each belongs to
  double others_travel_deg = 0.0, others_speed = 0.0;
  int others_travel_joint = -1, others_speed_joint = -1;
  int others_off_gravity = 0;     // updates in which another joint's
                                  // command was not gravity alone
  bool others_disabled = true;    // the telemetry says so too
  // after a hold (kHeld or kNotArrived): the elbow's travel from where it
  // was [deg], its largest 50 ms mean speed [rad/s] and the largest
  // feedback [Nm]
  double held_travel_deg = 0.0, held_speed = 0.0, held_pd = 0.0;
  // after the hand opens: the error it left [deg, reading minus
  // reference], then the elbow's travel and largest 50 ms mean speed
  double freed_err_deg = 0.0;
  double freed_travel_deg = 0.0, freed_speed = 0.0;
};

struct Probe : CycleObserver {
  Probe(SimArm& sim, JointPd& pd, const SplineTrajectory& motion,
        double first, const Scenario& c, Result& r)
      : sim_(sim), pd_(pd), motion_(motion), first_(first), c_(c), r_(r) {}

  bool observe(double t, const JointState& state, const CommandSnapshot&,
               const JointCommand& cmd, const CommandReceipt&) override {
    JointState truth;
    if (!sim_.readState(truth)) return false;
    const double q = truth.q[kE];
    const double v = have_prev_ ? (q - q_prev_) / (t - t_prev_) : 0.0;
    q_prev_ = q;
    t_prev_ = t;
    have_prev_ = true;

    // every other joint: gravity compensation alone, to the bit
    gravity_.update(state, gravity_cmd_, t);
    bool off = false;
    for (int i = 0; i < kCanonicalDof; ++i) {
      if (i == kE) continue;
      if (cmd.tau[i] != gravity_cmd_.tau[i]) off = true;
      if (pd_.telemetry(i).enabled) r_.others_disabled = false;
    }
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
      o.loss_error = c_.loss_watch ? elbow::kTrackLossErrorRad : 1e3;
      o.loss_time_s = elbow::kTrackLossTimeS;
      t_home_ = pd_.engageTime() + elbow::kTrackStartDelayS;
      track_asked_ = pd_.startTrack(motion_, t_home_, o);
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

    const JointPd::Telemetry& tel = pd_.telemetry(kE);
    const State st = pd_.trackState();
    if (st != last_state_) {
      t_state_ = t;
      if (st == State::kTracking) {
        r_.step_handoff = std::fabs(tel.tau_applied - applied_prev_);
        t_motion_ = t;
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

    // the hand
    const double hand_from =
        c_.hand_in_motion ? t_motion_ + c_.hand_after_s
                          : t_home_ + c_.hand_after_s;
    const bool hand_on = c_.hand && t >= hand_from &&
                         t < hand_from + c_.hand_for_s &&
                         (!c_.hand_in_motion || t_motion_ >= 0.0);
    if (hand_on) {
      if (!hand_was_on_) q_hand_ = q;
      sim_.setDisturbance(kE, -kHandK * (q - q_hand_) - kHandD * v);
    } else if (hand_was_on_) {
      sim_.setDisturbance(kE, 0.0);
      t_freed_ = t;
      q_freed_ = q;
      r_.freed_err_deg = kRadToDeg * (q - pd_.telemetry(kE).q_ref);
      freed_.arm(t, measured);
    }
    hand_was_on_ = hand_on;

    const double err = q - tel.q_ref;
    r_.peak_applied = std::max(r_.peak_applied, std::fabs(tel.tau_applied));
    r_.peak_pd = std::max(r_.peak_pd, std::fabs(tel.tau_pd));
    r_.peak_ff = std::max(r_.peak_ff, std::fabs(tel.tau_ff));
    if (std::fabs(tel.tau_applied) > elbow::kTrackEffortLimitNm) {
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
    }
    if ((st == State::kHeld || st == State::kNotArrived) && t > t_state_) {
      (void)held_.update(t, measured);
      r_.held_travel_deg =
          std::max(r_.held_travel_deg, kRadToDeg * std::fabs(q - q_held_));
      r_.held_speed = held_.maxSpeed(kE);
      r_.held_pd = std::max(r_.held_pd, std::fabs(tel.tau_pd));
    }
    if (t_freed_ >= 0.0 && t > t_freed_) {
      (void)freed_.update(t, measured);
      r_.freed_travel_deg =
          std::max(r_.freed_travel_deg, kRadToDeg * std::fabs(q - q_freed_));
      r_.freed_speed = freed_.maxSpeed(kE);
    }

    const bool settled = st == State::kDone || st == State::kNotArrived ||
                         st == State::kHeld;
    const bool hand_pending =
        c_.hand && std::isfinite(c_.hand_for_s) && t_freed_ < 0.0;
    const double since = std::max(t_state_, t_freed_);
    if (!settled || hand_pending || t < since + c_.tail_s) return true;
    r_.state = st;
    r_.arrival = pd_.trackArrival();
    r_.loss = pd_.trackLoss();
    r_.track_rms_deg =
        kRadToDeg * std::sqrt(sum_sq_ / static_cast<double>(
                                            std::max<std::uint64_t>(1, n_)));
    if (n_lead_ > 0) {
      r_.lead_deg = kRadToDeg * sum_lead_ / static_cast<double>(n_lead_);
    }
    r_.speed = wide_.maxSpeed(kE);
    for (int i = 0; i < 7; ++i) {
      if (i == kE) continue;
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
    r_.pd_clamped = pd_.clampedUpdates(kE);
    r_.ff_clamped = pd_.ffClampedUpdates(kE);
    r_.effort_clamped = pd_.effortClampedUpdates(kE);
    r_.done = true;
    return false;
  }

  SimArm& sim_;
  JointPd& pd_;
  const SplineTrajectory& motion_;
  const double first_;
  const Scenario& c_;
  Result& r_;
  ChainModel gravity_model_{kModelPath};
  JointMap gravity_map_{gravity_model_};
  GravityComp gravity_{gravity_model_, gravity_map_};
  JointCommand gravity_cmd_;
  MotionEnvelope wide_{unlimited()}, held_{unlimited()}, freed_{unlimited()};
  bool engage_asked_ = false, track_asked_ = false;
  bool have_prev_ = false, hand_was_on_ = false;
  State last_state_ = State::kNone;
  double q_prev_ = 0.0, t_prev_ = 0.0, applied_prev_ = 0.0;
  double t_home_ = 0.0, t_motion_ = -1.0, t_state_ = 0.0, t_freed_ = -1.0;
  double q_hand_ = 0.0, q_held_ = 0.0, q_freed_ = 0.0;
  double sum_sq_ = 0.0;
  double sum_lead_ = 0.0;
  long n_lead_ = 0;
  std::uint64_t n_ = 0;
};

Result runTrack(const Scenario& c) {
  const SplineTrajectory& motion = *c.motion;
  ZVector first(kCanonicalDof);
  motion.sample(0.0, first.get());
  SimArm::Options opt;
  opt.model_path = kModelPath;
  opt.initial_q8.assign(kCanonicalDof, 0.0);
  for (int i = 0; i < kCanonicalDof; ++i) {
    opt.initial_q8[static_cast<std::size_t>(i)] = first[i];
  }
  opt.initial_q8[kE] += c.release_deg / kRadToDeg;
  opt.control_dt = 0.001;
  opt.reflected_inertia8.assign(kCanonicalDof, kOtherRotor);
  opt.reflected_inertia8[kE] = c.rotor;
  opt.numeric_damping_ratio8.assign(kCanonicalDof,
                                    opt.numeric_damping_ratio);
  opt.numeric_damping_ratio8[kE] = 0.0;
  opt.static_friction8 = kOtherStatic;
  opt.kinetic_friction8 = kOtherKinetic;
  opt.static_friction8[kE] = c.fs;
  opt.kinetic_friction8[kE] = c.ratio * c.fs;
  SimArm sim{opt};
  x7::LaggedArmOptions lag;
  lag.delay_cycles = 1;
  lag.first_passthrough = false;
  x7::LaggedArm lagged{sim, kVelTau, lag};
  ChainModel model{opt.model_path};
  JointMap map{model};
  JointPd pd{model, map};
  pd.setJoint(kE, elbow::kCandidateA.kp, elbow::kCandidateA.kd,
              elbow::kCandidateATorqueCapNm);
  pd.setVelocityFilterTau(elbow::kVelocityFilterTau);
  pd.setRampTime(elbow::kRampS);
  pd.setDeferredEngage(true);
  if (c.feedforward) {
    JointPd::TrackFeedforward ff;
    ff.rotor = elbow::kTrackFfRotor;
    ff.friction = c.ff_friction;
    ff.blend = c.ff_blend;
    ff.limit = elbow::kTrackFfLimitNm;
    pd.setTrackFeedforward(kE, ff);
    pd.setTrackModelFeedforward(true);
  }
  pd.setTrackEffortLimit(kE, elbow::kTrackEffortLimitNm);

  Result r;
  REQUIRE(sim.setMode(ControlMode::Current));
  REQUIRE(sim.activate());
  Probe probe{sim, pd, motion, first[kE], c, r};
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

void print(const Scenario& c, const Result& r) {
  std::printf(
      "  %-12s rel %+4.0f Fs %.2f r %.2f J %.3f | home %.1f s err %4.2f "
      "arrives %+5.2f | %-11s err %5.2f rms %5.2f | speed %.2f | applied "
      "%.2f pd %.2f ff %.2f, capped %llu/%llu/%llu | steps home %.3f handoff "
      "%.3f motion %.3f%s\n",
      c.label, c.release_deg, c.fs, c.ratio, c.rotor, r.home_T,
      r.home_err_deg, r.arrive_true_deg, stateName(r.state), r.track_err_deg,
      r.track_rms_deg, r.speed, r.peak_applied, r.peak_pd, r.peak_ff,
      static_cast<unsigned long long>(r.pd_clamped),
      static_cast<unsigned long long>(r.ff_clamped),
      static_cast<unsigned long long>(r.effort_clamped), r.step_home,
      r.step_handoff, r.step_track, r.done ? "" : "  NOT DONE");
  std::printf("      lead %+.2f deg (mean error along the travel, the "
              "reference faster than 0.1 rad/s)\n",
              r.lead_deg);
  std::printf("      floating joints: travel %.2f deg (joint %d), speed %.2f "
              "rad/s (joint %d)\n",
              r.others_travel_deg, r.others_travel_joint, r.others_speed,
              r.others_speed_joint);
  if (r.arrival.joint >= 0) {
    std::printf("      arrival broken by joint %d (%s) %+.3f at t=%.2f\n",
                r.arrival.joint, r.arrival.by_speed ? "speed" : "position",
                r.arrival.value, r.arrival.t);
  }
  if (r.loss.joint >= 0) {
    std::printf("      lost: joint %d %+.1f deg off since t=%.2f, held at "
                "t=%.2f\n",
                r.loss.joint, kRadToDeg * r.loss.error, r.loss.since,
                r.loss.t);
  }
  if (r.state == State::kHeld || r.state == State::kNotArrived) {
    std::printf("      in the hold: travel %.2f deg, speed %.2f rad/s, "
                "feedback up to %.2f Nm\n",
                r.held_travel_deg, r.held_speed, r.held_pd);
  }
  if (c.hand && std::isfinite(c.hand_for_s)) {
    std::printf("      the hand opens with the elbow %+.1f deg off its "
                "reference: then travel %.2f deg, speed %.2f rad/s\n",
                r.freed_err_deg, r.freed_travel_deg, r.freed_speed);
  }
}

// What holds in every run, whatever its end.
void checkAlways(const Result& r) {
  CHECK(r.done);
  CHECK(r.over_limit == 0);
  CHECK(r.peak_applied <= elbow::kTrackEffortLimitNm);
  CHECK(r.others_off_gravity == 0);
  CHECK(r.others_disabled);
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

}  // namespace

TEST_CASE("elbow track: home, arrival and the motion, from near and far",
          "[elbow_track]") {
  for (double release : {0.0, 8.0, -30.0, 50.0}) {
    Scenario c;
    c.motion = &made();
    c.release_deg = release;
    c.label = "follows";
    const Result r = runTrack(c);
    print(c, r);
    checkAlways(r);
    CHECK(r.state == State::kDone);
    CHECK(r.arrival.joint == -1);
    CHECK(r.loss.joint == -1);
    CHECK(std::fabs(r.arrive_true_deg) <
          kRadToDeg * elbow::kTrackArrivalTolRad);
    // followed within the arrival's own tolerance, far under the first
    // run's speed stop (2 rad/s), with neither bound acting
    CHECK(r.track_err_deg < kRadToDeg * elbow::kTrackArrivalTolRad);
    CHECK(r.speed < 1.0);
    CHECK(r.effort_clamped == 0);
    CHECK(r.ff_clamped == 0);
    // the command into the motion's first update is continuous, and no
    // update changes it by more than the answer to two encoder counts
    // (0.216 Nm at these gains) anywhere
    CHECK(r.step_handoff < 0.02);
    CHECK(r.step_home < 0.216);
    CHECK(r.step_track < 0.216);
  }
}

TEST_CASE("elbow track: more sliding friction than the feedforward's level: "
          "the motion is followed with a larger error, the feedback inside "
          "its cap",
          "[elbow_track]") {
  // 0.65 Nm sliding against the level's 0.2 Nm: the feedback carries the
  // difference (0.45 Nm is 3.2 degrees at 8 Nm/rad). Not the arm as
  // measured; what a wrong level costs.
  Scenario c;
  c.motion = &made();
  c.release_deg = 8.0;
  c.fs = 0.65;
  c.ratio = 1.0;
  c.label = "stickier";
  const Result r = runTrack(c);
  print(c, r);
  checkAlways(r);
  CHECK(r.state == State::kDone);
  CHECK(r.pd_clamped == 0);
  CHECK(r.peak_pd < elbow::kCandidateATorqueCapNm);
  // under the error at which the feedback's proportional term alone
  // reaches its cap (1.0 Nm at 8 Nm/rad: 7.2 degrees)
  CHECK(r.track_err_deg < 7.16);
  CHECK(r.speed < 1.0);
}

TEST_CASE("elbow track: a hand that keeps the elbow short of the first "
          "frame: the motion does not start and the arm keeps holding",
          "[elbow_track]") {
  Scenario c;
  c.motion = &made();
  c.release_deg = 15.0;
  c.hand = true;
  c.hand_after_s = 0.5;  // early in the home move ...
  c.hand_for_s = 5.5;    // ... until 3 s after the arrival was decided
  c.label = "kept short";
  const Result r = runTrack(c);
  print(c, r);
  checkAlways(r);
  CHECK(r.state == State::kNotArrived);
  CHECK(r.arrival.joint == kE);
  CHECK_FALSE(r.arrival.by_speed);
  CHECK(r.loss.joint == -1);
  // short by more than the tolerance and less than a loss
  CHECK(std::fabs(r.arrive_true_deg) >
        kRadToDeg * elbow::kTrackArrivalTolRad);
  CHECK(std::fabs(r.arrive_true_deg) < kRadToDeg * elbow::kTrackLossErrorRad);
  // it holds where it was, and stays there when the hand opens
  CHECK(r.held_travel_deg < 2.0);
  CHECK(r.held_speed < 0.3);
  CHECK(r.freed_travel_deg < 1.0);
  CHECK(r.freed_speed < 0.1);
}

TEST_CASE("elbow track: an elbow that cannot move loses the track and is "
          "held where it is",
          "[elbow_track]") {
  // friction beyond the whole effort limit
  SECTION("in the motion") {
    Scenario c;
    c.motion = &made();
    c.fs = 3.0;
    c.label = "stuck";
    const Result r = runTrack(c);
    print(c, r);
    checkAlways(r);
    CHECK(r.state == State::kHeld);
    CHECK(r.loss.joint == kE);
    CHECK(r.home_T == 0.2);
    // While it was stuck the feedback sat at its cap with the
    // feedforward on top, and the hold dropped the push. With the
    // friction level at 0.2 Nm the sum stays inside the effort limit
    // (at 0.5 Nm it reached it); the limit's own clamp is shown in
    // JointPd's unit tests.
    CHECK(r.pd_clamped > 0);
    CHECK(r.peak_pd == elbow::kCandidateATorqueCapNm);
    CHECK(r.peak_applied > elbow::kCandidateATorqueCapNm);
    CHECK(r.peak_applied < elbow::kTrackEffortLimitNm);
    CHECK(r.effort_clamped == 0);
    CHECK(r.held_travel_deg < 2.0);
    CHECK(r.held_pd < 0.25);
  }
  SECTION("in the home move") {
    Scenario c;
    c.motion = &made();
    c.fs = 3.0;
    c.release_deg = 45.0;
    c.label = "stuck";
    const Result r = runTrack(c);
    print(c, r);
    checkAlways(r);
    CHECK(r.state == State::kHeld);
    CHECK(r.loss.joint == kE);
    CHECK(r.step_handoff == 0.0);  // the motion never started
    CHECK(r.pd_clamped > 0);
    CHECK(r.peak_applied > elbow::kCandidateATorqueCapNm);
    CHECK(r.peak_applied < elbow::kTrackEffortLimitNm);
    CHECK(r.effort_clamped == 0);
    CHECK(r.held_travel_deg < 2.0);
    CHECK(r.held_pd < 0.25);
  }
}

TEST_CASE("elbow track: a hand stops the elbow in the motion and lets go "
          "after the hold: the elbow stays",
          "[elbow_track]") {
  Scenario c;
  c.motion = &made();
  c.hand = true;
  c.hand_in_motion = true;
  c.hand_after_s = 1.5;  // on the first long leg
  c.hand_for_s = 4.0;
  c.label = "stopped";
  const Result r = runTrack(c);
  print(c, r);
  checkAlways(r);
  CHECK(r.state == State::kHeld);
  CHECK(r.loss.joint == kE);
  CHECK(r.held_travel_deg < 2.0);
  CHECK(r.held_speed < 0.3);
  CHECK(r.freed_travel_deg < 1.0);
  CHECK(r.freed_speed < 0.1);

  // the same without the loss watch, for what the hold prevents
  Scenario open = c;
  open.loss_watch = false;
  open.label = "no watch";
  const Result w = runTrack(open);
  print(open, w);
  checkAlways(w);
  CHECK(w.state == State::kDone);
  CHECK(w.freed_travel_deg > 10.0);
}

// The feedforward's friction level and blend speed against the plants the
// arm may be: RTCTRL_TRACK_FF="level,blend" (one setting per process).
// Sitting 11's first run reads as a breakaway near 0.48 Nm with about
// 0.18 Nm of sliding friction; its release was 26 degrees closed of the
// first frame.
TEST_CASE("elbow track explore: the friction feedforward's level and blend",
          "[.][elbow_track_ff]") {
  const std::unique_ptr<SplineTrajectory> motion = taught();
  if (!motion) return;
  const char* setting = std::getenv("RTCTRL_TRACK_FF");
  if (setting == nullptr) {
    std::printf("RTCTRL_TRACK_FF is not set: skipped\n");
    return;
  }
  double level = 0.0, blend = 0.0;
  REQUIRE(std::sscanf(setting, "%lf,%lf", &level, &blend) == 2);
  std::printf("friction feedforward %.2f Nm, blend %.3f rad/s\n", level,
              blend);
  struct Plant {
    double fs, ratio;
  };
  double worst_arrive = 0.0, worst_err = 0.0, worst_rms = 0.0;
  double worst_speed = 0.0;
  int not_done = 0;
  for (const Plant& plant : {Plant{0.48, 0.4}, Plant{0.4, 0.5},
                             Plant{0.4, 1.0}, Plant{0.65, 0.5},
                             Plant{0.65, 1.0}, Plant{0.9, 0.5},
                             Plant{0.9, 1.0}}) {
    for (double release : {-26.0, 60.0}) {
      Scenario c;
      c.motion = motion.get();
      c.release_deg = release;
      c.fs = plant.fs;
      c.ratio = plant.ratio;
      c.ff_friction = level;
      c.ff_blend = blend;
      c.label = "ff";
      const Result r = runTrack(c);
      print(c, r);
      checkAlways(r);
      worst_arrive = std::max(worst_arrive, std::fabs(r.arrive_true_deg));
      worst_err = std::max(worst_err, r.track_err_deg);
      worst_rms = std::max(worst_rms, r.track_rms_deg);
      worst_speed = std::max(worst_speed, r.speed);
      if (r.state != State::kDone) ++not_done;
    }
  }
  std::printf("SUMMARY %.2f Nm %.3f rad/s: arrival %.2f deg, error %.2f "
              "deg, rms %.2f deg, speed %.2f rad/s, not done %d\n",
              level, blend, worst_arrive, worst_err, worst_rms, worst_speed,
              not_done);
}

TEST_CASE("elbow track explore: the taught motion on the elbow alone",
          "[.][elbow_track_taught]") {
  const std::unique_ptr<SplineTrajectory> motion = taught();
  if (!motion) return;
  std::printf("the taught motion: %zu frames, %.2f s\n", motion->frames(),
              motion->duration());
  for (double fs : {0.4, 0.65, 0.9}) {
    for (double ratio : {1.0, 0.5}) {
      for (double rotor : {0.005, 0.02, 0.05}) {
        for (double release : {5.0, -45.0, 60.0}) {
          Scenario c;
          c.motion = motion.get();
          c.release_deg = release;
          c.fs = fs;
          c.ratio = ratio;
          c.rotor = rotor;
          c.label = "taught";
          const Result r = runTrack(c);
          print(c, r);
          checkAlways(r);
        }
      }
    }
  }
  std::printf("without the feedforward\n");
  for (double fs : {0.4, 0.65, 0.9}) {
    Scenario c;
    c.motion = motion.get();
    c.release_deg = -45.0;
    c.fs = fs;
    c.feedforward = false;
    c.label = "no ff";
    const Result r = runTrack(c);
    print(c, r);
    checkAlways(r);
  }
  std::printf("an elbow that cannot move, and a hand\n");
  for (const bool watch : {true, false}) {
    Scenario stuck;
    stuck.motion = motion.get();
    stuck.fs = 3.0;
    stuck.loss_watch = watch;
    stuck.label = watch ? "stuck" : "stuck, open";
    print(stuck, runTrack(stuck));
    Scenario far = stuck;
    far.release_deg = 45.0;
    print(far, runTrack(far));
    for (double after : {1.0, 4.0, 8.0}) {
      Scenario hand;
      hand.motion = motion.get();
      hand.hand = true;
      hand.hand_in_motion = true;
      hand.hand_after_s = after;
      hand.hand_for_s = 4.0;
      hand.loss_watch = watch;
      hand.label = watch ? "hand" : "hand, open";
      print(hand, runTrack(hand));
    }
  }
}

TEST_CASE("elbow track explore: how fast a freed elbow catches up",
          "[.][elbow_track_catchup]") {
  // A hand stops the elbow in the motion for a while and opens, with the
  // loss watch off: the speed of the catch-up against the error the hand
  // left, over the friction range. What a loss watch at a given error
  // would leave possible.
  const std::unique_ptr<SplineTrajectory> motion = taught();
  const SplineTrajectory& m = motion ? *motion : made();
  for (double after : {1.5, 4.0}) {
    for (double fs : {0.4, 0.65, 0.9}) {
      for (double ratio : {1.0, 0.5}) {
        for (double held : {0.2, 0.4, 0.6, 0.8, 1.0, 1.4, 2.0}) {
          Scenario c;
          c.motion = &m;
          c.fs = fs;
          c.ratio = ratio;
          c.hand = true;
          c.hand_in_motion = true;
          c.hand_after_s = after;
          c.hand_for_s = held;
          c.loss_watch = false;
          const Result r = runTrack(c);
          std::printf("  hand at %.1f s for %.1f s, Fs %.2f ratio %.1f: "
                      "left %+6.1f deg -> %.2f rad/s\n",
                      after, held, fs, ratio, r.freed_err_deg, r.freed_speed);
        }
      }
    }
  }
}
