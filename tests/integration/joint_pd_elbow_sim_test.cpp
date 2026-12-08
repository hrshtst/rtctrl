// Sim acceptance of the elbow PD with gravity feedforward (arm::JointPd on
// canonical joint 3, rtctrl::arm::tuning::elbow_pd) in the reply-paced
// 1 kHz regime, written for the gate-2 review before the elbow runs on the
// arm. Every other joint floats on gravity compensation.
//
// Part 1, the rigid arm (SimArm): one cycle of command dead time, encoder
// quantization, missed feedback ticks, the app's deferred engagement, and
// the app's motion stop (gravity/motion_envelope.hpp) running alongside.
// The three knobs the review asked to separate are separate here:
//   * the reflected rotor inertia of the ELBOW alone (0.005 to 0.05 kg m^2
//     on top of the model's 0.03 kg m^2 of link inertia),
//   * the reflected inertia of the OTHER joints (the floating load the
//     elbow's motion kicks),
//   * the simulator's viscous damping on the elbow alone. At SimArm's
//     default ratio the elbow gets about 1 Nm s/rad, four to six times the
//     PD's damping gain, so the cases that judge the PD's own damping run
//     with the elbow's at ZERO.
// Not in the rigid sim: Coulomb friction, backlash, gear flexibility.
//
// Part 2, the flexible joint (x7::TwoMassArm, the project's two-mass
// fixture: motor-side torque, link-side position): the elbow's inertia with
// a planted 13 Hz gear mode and a planted 4.5 Hz mode. In this model class
// a damping gain above about 2 zeta omega (J_m + J_l) makes the planted
// mode GROW whatever the sample rate (the s^3 Routh coefficient of the
// loop is the transmission's own damping alone), so the verdict of a
// planted mode follows from its planted inertia, frequency and damping.
// None of the three is measured for this arm's elbow. The cases pin what
// the model says: the ladder decays on the 13 Hz mode, the 100 Hz loop's
// elbow gains grow on it, and NO level decays on a 4.5 Hz mode planted at
// the elbow's inertia (which would need a 3 to 15 Nm/rad transmission).
//
// Part 3, hidden and not part of the suite: an exploratory screen of a
// plain PD on the elbow against dry friction, displaced by hand and
// released at rest (tag [elbow_pd_friction]).
//
// Part 4, hidden and not part of the suite: an exploratory repeat of the
// acceptance checks of Parts 1 and 2 at the two stiffer settings chosen
// after the friction screen (tag [elbow_pd_candidate]).
//
// Part 5, regular: candidate A (elbow::kCandidateA, the setting outside
// the ladder that the owner chose) against the owner's acceptance figures:
// the release from 10 degrees with dry friction, a sustained load and its
// unloading, the motion stop, and the hands-off hold (tag [elbow_pd_a]),
// and a hidden exploratory comparison of the flexible joint's hold at
// other gains (tag [elbow_pd_a_hold]).
//
// Part 6, regular: candidate A's reference-step response (a STEP of its
// reference, JointPd::startStep, taken only from rest on the anchor), the
// arm's first trial after the hold, against the same figures, and the
// step's rest check (tag [elbow_pd_a_step]), and a hidden exploratory run
// of the step over the screen's whole grid (tag [elbow_pd_a_step_screen]);
// its section ends the file.
//
// A pass is necessary, never sufficient.
#include <catch2/catch_test_macros.hpp>
#include <catch2/matchers/catch_matchers_floating_point.hpp>

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include "common/gap_arm.hpp"
#include "common/lagged_arm.hpp"
#include "common/two_mass_arm.hpp"
#include "gravity/motion_envelope.hpp"
#include "rtctrl/arm/crane_x7_tuning.hpp"
#include "rtctrl/arm/joint_pd.hpp"
#include "rtctrl/arm/runner.hpp"
#include "rtctrl/arm/sim_arm.hpp"
#include "rtctrl/model/chain_model.hpp"
#include "rtctrl/model/joint_map.hpp"

using Catch::Matchers::WithinAbs;
using rtctrl::arm::CommandReceipt;
using rtctrl::arm::CommandSnapshot;
using rtctrl::arm::ControlMode;
using rtctrl::arm::CycleObserver;
using rtctrl::arm::JointCommand;
using rtctrl::arm::JointPd;
using rtctrl::arm::JointState;
using rtctrl::arm::RunEnd;
using rtctrl::arm::RunReport;
using rtctrl::arm::SimArm;
using rtctrl::model::ChainModel;
using rtctrl::model::JointMap;
using rtctrl::model::kCanonicalDof;
using x7::gravity::MotionEnvelope;
namespace elbow = rtctrl::arm::tuning::elbow_pd;
namespace tuning = rtctrl::arm::tuning;

namespace {

constexpr double kVelTau = 0.12;  // LaggedArm's servo-style dq lag [s]

// Candidate A's optional velocity estimate (x7_pd --level A
// --velocity-hysteresis: arm_pd::kVelocityHysteresis and
// kVelocityResidualTau) in the candidates' runners (runCandidate, runFlex,
// runFlexStep): a case's `hysteresis` field. Its default is the
// environment's RTCTRL_VEL_HYST=1, for exploration only: to repeat the
// hidden checks with the option and to read which of the regular cases'
// assertions it keeps. The suite runs without it, so every regular case
// asserts the default estimate unless it sets the field itself.
bool exploreHysteresis() {
  const char* e = std::getenv("RTCTRL_VEL_HYST");
  return e != nullptr && std::atof(e) > 0.5;
}
void applyEstimator(JointPd& pd, bool hysteresis) {
  if (!hysteresis) return;
  pd.setVelocityHysteresis(tuning::arm_pd::kVelocityHysteresis);
  pd.setVelocityResidualTau(tuning::arm_pd::kVelocityResidualTau);
}
constexpr double kPosLsb = x7::LaggedArm::kPosLsb;
constexpr const char* kModelPath = "models/crane_x7/crane_x7.ztk";
// The model's link-side inertia about the elbow axis (0.028 to 0.031
// kg m^2 over the posture range; the mass-matrix diagonal).
constexpr double kElbowLinkInertia = 0.031;
// One encoder count through the default velocity estimate: 1.53 mrad over
// (3 ms + 1 ms) [rad/s].
constexpr double kCountPulse =
    kPosLsb / (elbow::kVelocityFilterTau + 0.001);
// The ripple budget [Nm] per count: what the wrist ran cleanly at level 3.
constexpr double kRippleBudgetNm = 0.10;

constexpr double kEngageS = 0.5;  // the "release marker"
constexpr double kLoadStartS = 1.5;

// ---------------------------------------------------------------- rigid arm

struct Case {
  double kp = 0.0;
  double kd = 0.0;
  double rotor = 0.05;    // reflected inertia on the elbow alone [kg m^2]
  double others = 0.05;   // reflected inertia on every other joint
  double damping = 0.0;   // SimArm damping ratio on the elbow alone
  int posture = 0;
  int delay_cycles = 1;
  bool gaps = true;
  double flicker = 0.0;
  bool hysteresis = exploreHysteresis();  // runCandidate only
  // a constant torque on `load_joint` from kLoadStartS to load_end
  double load = 0.0;
  int load_joint = elbow::kJoint;
  double load_end = 4.5;
  double move_amplitude = 0.0;  // reference motion from kLoadStartS
  double duration = 10.5;
};

struct Result {
  bool ran = false;
  RunEnd end = RunEnd::kCycleCap;
  double max_error = 0.0;      // [rad] |q_ref - q| once engaged (true q)
  double error_loaded = 0.0;   // [rad] q_ref - q just before the load ends
  double overshoot = 0.0;      // [rad] past the reference after unloading
  double final_error = 0.0;    // [rad]
  double settle_ripple = 0.0;  // [rad] peak-to-peak of q, last 0.5 s
  double torque_ripple = 0.0;  // [Nm] peak-to-peak of tau_pd, last 0.5 s
  double torque_std = 0.0;     // [Nm]
  double max_feedback = 0.0;   // [Nm]
  double max_other_peak = 0.0; // [rad] largest displacement of a floating
                               // joint at any time
  double other_peak[kCanonicalDof] = {};  // [rad] the same, per joint
  std::uint64_t clamped = 0;
  int gaps = 0;
  MotionEnvelope::Stop stop;   // the motion stop, when it ended the run
  double env_max_displacement = 0.0;  // [rad] largest over the arm joints
  double env_max_speed = 0.0;         // [rad/s]
};

const std::vector<double>& posture(int which) {
  // 0: a gravity-loaded mid-range posture (0.86 Nm on the elbow);
  // 1: the forearm horizontal, the elbow's largest gravity torque (1.3 Nm)
  static const std::vector<double> kPostures[] = {
      {0.3, 0.6, 0.2, -1.3, 0.4, -0.4, 0.1, 0.2},
      {0.0, 0.0, 0.0, -1.57, 0.0, 0.0, 0.0, 0.0}};
  return kPostures[which];
}

struct Probe : CycleObserver {
  Probe(SimArm& sim, JointPd& pd, const Case& c, Result& r)
      : sim_(sim), pd_(pd), case_(c), result_(r) {}

  bool observe(double t, const JointState& state, const CommandSnapshot&,
               const JointCommand&, const CommandReceipt&) override {
    JointState truth;
    if (!sim_.readState(truth)) return false;
    if (!have_initial_) {
      for (int i = 0; i < kCanonicalDof; ++i) q_initial_[i] = truth.q[i];
      have_initial_ = true;
    }
    // as the app: the feedback engages at the marker, and the motion stop
    // takes the release posture from the engaging sample's MEASURED
    // positions and checks every later sample
    if (!engage_asked_ && t >= kEngageS) engage_asked_ = pd_.engage();
    double measured[kCanonicalDof];
    for (int i = 0; i < kCanonicalDof; ++i) measured[i] = state.q[i];
    if (pd_.engaged()) {
      if (!envelope_.armed()) {
        envelope_.arm(t, measured);
      } else if (envelope_.update(t, measured)) {
        result_.stop = envelope_.stop();
        return false;
      }
    }
    for (int i = 0; i < kCanonicalDof; ++i) {
      if (i == elbow::kJoint) continue;
      result_.other_peak[i] = std::max(
          result_.other_peak[i], std::fabs(truth.q[i] - q_initial_[i]));
      result_.max_other_peak =
          std::max(result_.max_other_peak, result_.other_peak[i]);
    }
    for (int j = 0; j < x7::gravity::kStopJoints; ++j) {
      result_.env_max_displacement = std::max(result_.env_max_displacement,
                                              envelope_.maxDisplacement(j));
      result_.env_max_speed =
          std::max(result_.env_max_speed, envelope_.maxSpeed(j));
    }
    if (!pd_.engaged()) return true;
    const auto& tm = pd_.telemetry(elbow::kJoint);
    const double q = truth.q[elbow::kJoint];
    const double e = tm.q_ref - q;
    result_.max_error = std::max(result_.max_error, std::fabs(e));
    result_.max_feedback =
        std::max(result_.max_feedback, std::fabs(tm.tau_pd));
    if (case_.load != 0.0) {
      if (!loaded_ && t >= kLoadStartS) {
        sim_.setDisturbance(case_.load_joint, case_.load);
        loaded_ = true;
      }
      if (loaded_ && !unloaded_ && t >= case_.load_end) {
        result_.error_loaded = e;
        sim_.setDisturbance(case_.load_joint, 0.0);
        unloaded_ = true;
      }
      if (unloaded_) {
        const double past = case_.load > 0.0 ? e : -e;
        result_.overshoot = std::max(result_.overshoot, past);
      }
    }
    if (case_.move_amplitude != 0.0 && !moved_ && t >= kLoadStartS) {
      moved_ = pd_.startMove(elbow::kJoint, t, case_.move_amplitude,
                             elbow::kMovePeakSpeed);
      if (!moved_) return false;
    }
    if (t >= case_.duration - 0.5) {
      q_lo_ = std::min(q_lo_, q);
      q_hi_ = std::max(q_hi_, q);
      tau_lo_ = std::min(tau_lo_, tm.tau_pd);
      tau_hi_ = std::max(tau_hi_, tm.tau_pd);
      result_.settle_ripple = q_hi_ - q_lo_;
      result_.torque_ripple = tau_hi_ - tau_lo_;
      ++tau_n_;
      tau_sum_ += tm.tau_pd;
      tau_sq_ += tm.tau_pd * tm.tau_pd;
      const double mean = tau_sum_ / tau_n_;
      result_.torque_std =
          std::sqrt(std::max(0.0, tau_sq_ / tau_n_ - mean * mean));
      result_.final_error = std::fabs(e);
    }
    return true;
  }

  SimArm& sim_;
  JointPd& pd_;
  const Case& case_;
  Result& result_;
  MotionEnvelope envelope_;
  bool engage_asked_ = false;
  bool loaded_ = false;
  bool unloaded_ = false;
  bool moved_ = false;
  double q_lo_ = 1e9, q_hi_ = -1e9, tau_lo_ = 1e9, tau_hi_ = -1e9;
  int tau_n_ = 0;
  double tau_sum_ = 0.0, tau_sq_ = 0.0;
  bool have_initial_ = false;
  double q_initial_[kCanonicalDof] = {};
};

Result runCase(const Case& c) {
  SimArm::Options opt;
  opt.model_path = kModelPath;
  opt.initial_q8 = posture(c.posture);
  opt.control_dt = 0.001;
  opt.reflected_inertia8.assign(kCanonicalDof, c.others);
  opt.reflected_inertia8[elbow::kJoint] = c.rotor;
  opt.numeric_damping_ratio8.assign(kCanonicalDof,
                                    opt.numeric_damping_ratio);
  opt.numeric_damping_ratio8[elbow::kJoint] = c.damping;
  SimArm sim{opt};
  x7::LaggedArmOptions lag;
  lag.delay_cycles = c.delay_cycles;
  lag.first_passthrough = false;
  lag.pos_flicker = c.flicker;
  x7::LaggedArm lagged{sim, kVelTau, lag};
  ChainModel model{opt.model_path};
  JointMap map{model};
  JointPd pd{model, map};
  pd.setJoint(elbow::kJoint, c.kp, c.kd, elbow::kTorqueCapNm);
  pd.setVelocityFilterTau(elbow::kVelocityFilterTau);
  pd.setRampTime(elbow::kRampS);
  pd.setDeferredEngage(true);

  Result r;
  REQUIRE(sim.setMode(ControlMode::Current));
  REQUIRE(sim.activate());
  Probe probe{sim, pd, c, r};
  RunReport report;
  const x7::RandomGaps frequent{20261130, 100.0, 1, 3};
  if (c.gaps) {
    x7::GapArm robot(lagged, frequent);
    r.ran = rtctrl::arm::run(robot, pd, c.duration, &probe, &report,
                             rtctrl::arm::replyPaced1kHzPolicy());
    r.gaps = static_cast<int>(robot.gaps());
  } else {
    r.ran = rtctrl::arm::run(lagged, pd, c.duration, &probe, &report,
                             rtctrl::arm::replyPaced1kHzPolicy());
  }
  r.end = report.end;
  r.clamped = pd.clampedUpdates(elbow::kJoint);
  return r;
}

void print(const char* what, const Case& c, const Result& r) {
  const double j = kElbowLinkInertia + c.rotor;
  std::printf(
      "elbow PD sim %-12s kp %.2f kd %.3f rotor %.3f others %.3f damp %.2f "
      "post %d delay %d flicker %.1f (zeta %.2f) | max err %6.1f mrad, "
      "loaded %6.1f, overshoot %5.1f, final %5.2f, ripple q %5.2f mrad tau "
      "%6.1f mNm (std %5.1f), max |tau_pd| %5.1f mNm, clamped %llu, others "
      "peak %5.1f mrad, envelope max %5.1f deg %4.2f rad/s%s\n",
      what, c.kp, c.kd, c.rotor, c.others, c.damping, c.posture,
      c.delay_cycles, c.flicker,
      c.kp > 0.0 ? c.kd / (2.0 * std::sqrt(c.kp * j)) : 0.0,
      1e3 * r.max_error, 1e3 * r.error_loaded, 1e3 * r.overshoot,
      1e3 * r.final_error, 1e3 * r.settle_ripple, 1e3 * r.torque_ripple,
      1e3 * r.torque_std, 1e3 * r.max_feedback,
      static_cast<unsigned long long>(r.clamped), 1e3 * r.max_other_peak,
      r.env_max_displacement * 180.0 / M_PI, r.env_max_speed,
      r.stop.kind != MotionEnvelope::Kind::kNone ? "  MOTION STOP" : "");
  if (r.stop.kind != MotionEnvelope::Kind::kNone) {
    std::printf("    motion stop: %s on joint %d at %.3f s, value %.3f\n",
                x7::gravity::motionStopKindName(r.stop.kind), r.stop.joint,
                r.stop.t, r.stop.value);
  }
  std::printf("    floating joints' peak [mrad]:");
  for (int i = 0; i < kCanonicalDof; ++i) {
    std::printf(" j%d %.1f", i, 1e3 * r.other_peak[i]);
  }
  std::printf("\n");
}

constexpr double kRotors[] = {0.005, 0.02, 0.05};

// Part 5's hands-off hold (H1 to H3), over the run time [t0, t0 + span):
// the encoder reading the PD sees (the sample's measured position, in
// whole counts) and the PD's feedback torque tau_pd (after the cap).
// Defined here because the flexible joint's probe feeds it too.
constexpr double kHoldRmsWindowS = 2.0;  // the first and the last 2 s

struct HoldMeter {
  double t0 = 0.0;    // [s]
  double span = 6.0;  // [s]
  long count_lo = 0;  // the lowest and the highest reading [counts]
  long count_hi = 0;
  // the readings seen (sorted) and the samples on each
  std::vector<std::pair<long, int>> readings;
  int changes = 0;       // samples whose reading differs from the last
  // the largest distance of a reading from the reference's count [counts]
  long max_off = 0;
  double max_tau = 0.0;  // [Nm] largest |tau_pd|
  double sq_first = 0.0;  // sums of tau_pd^2 [Nm^2]
  double sq_last = 0.0;
  int n = 0;
  int n_first = 0;
  int n_last = 0;

  void add(double t, double q_measured, double q_ref, double tau_pd) {
    if (t < t0 || t >= t0 + span) return;
    const long count = std::lround(q_measured / kPosLsb);
    max_off = std::max(max_off, std::labs(count - std::lround(q_ref / kPosLsb)));
    if (n == 0) {
      count_lo = count_hi = count;
    } else if (count != last_) {
      ++changes;
    }
    last_ = count;
    ++n;
    count_lo = std::min(count_lo, count);
    count_hi = std::max(count_hi, count);
    auto it = std::lower_bound(
        readings.begin(), readings.end(), count,
        [](const std::pair<long, int>& r, long c) { return r.first < c; });
    if (it == readings.end() || it->first != count) {
      it = readings.insert(it, {count, 0});
    }
    ++it->second;
    max_tau = std::max(max_tau, std::fabs(tau_pd));
    if (t < t0 + kHoldRmsWindowS) {
      sq_first += tau_pd * tau_pd;
      ++n_first;
    }
    if (t >= t0 + span - kHoldRmsWindowS) {
      sq_last += tau_pd * tau_pd;
      ++n_last;
    }
  }
  double rmsFirst() const {
    return n_first > 0 ? std::sqrt(sq_first / n_first) : 0.0;
  }
  double rmsLast() const {
    return n_last > 0 ? std::sqrt(sq_last / n_last) : 0.0;
  }

 private:
  long last_ = 0;
};

// ------------------------------------------------------------ flexible joint

struct FlexCase {
  double kp = 0.0;
  double kd = 0.0;
  double cap = elbow::kTorqueCapNm;
  int joint = elbow::kJoint;
  double j_l = kElbowLinkInertia;
  double j_m = 0.02;
  double f_hz = 13.0;
  double zeta = 0.05;
  double b_l = 0.0;       // link-side viscous damping [Nm s/rad]
  int delay_cycles = 1;
  bool quantize = true;
  bool hysteresis = exploreHysteresis();  // runFlex only
  double deflect = 0.05;  // initial gear deflection [rad]
  // the transmission mode's amplitude is compared between two windows
  double w1 = 0.3, w2 = 2.3, window = 0.5;
  double duration = 10.0;
};

struct FlexResult {
  bool ran = false;
  double rate = 0.0;        // [1/s] ln(A2 / A1) / (w2 - w1); > 0 grows
  double freq_hz = 0.0;     // of the gear deflection in the second window
  double late_link_pp = 0.0;    // [rad] link peak-to-peak, last second
  double late_link_speed = 0.0; // [rad/s] largest |link speed|, last second
  double late_torque = 0.0;     // [Nm] largest |tau_pd|, last second
  std::uint64_t clamped = 0;
  // The app's motion stop, fed the measured link position from the first
  // sample on. It only records here: the run goes on, to show what the
  // cap alone would allow.
  MotionEnvelope::Stop stop;
  double stop_excursion = 0.0;  // [rad] largest |link position| up to it
};

struct FlexProbe : CycleObserver {
  FlexProbe(x7::TwoMassArm& plant, JointPd& pd, const FlexCase& c,
            HoldMeter* hold = nullptr)
      : plant_(plant), pd_(pd), case_(c), hold_(hold) {}

  bool observe(double t, const JointState& state, const CommandSnapshot&,
               const JointCommand&, const CommandReceipt&) override {
    const int j = case_.joint;
    if (hold_ != nullptr) {
      hold_->add(t, state.q[j], pd_.telemetry(j).q_ref,
                 pd_.telemetry(j).tau_pd);
    }
    const double d = plant_.motorPos(j) - plant_.linkPos(j);
    double measured[kCanonicalDof];
    for (int i = 0; i < kCanonicalDof; ++i) measured[i] = state.q[i];
    if (!envelope_.armed()) {
      envelope_.arm(t, measured);
    } else if (!envelope_.stopped()) {
      excursion_ = std::max(excursion_, std::fabs(plant_.linkPos(j)));
      (void)envelope_.update(t, measured);
    }
    auto in = [&](double w) { return t >= w && t < w + case_.window; };
    if (in(case_.w1)) {
      lo1_ = std::min(lo1_, d);
      hi1_ = std::max(hi1_, d);
    }
    if (in(case_.w2)) {
      lo2_ = std::min(lo2_, d);
      hi2_ = std::max(hi2_, d);
      // upward zero crossings of the deflection about its window mean are
      // counted afterwards from the stored samples
      samples_.push_back(d);
    }
    if (t >= case_.duration - 1.0) {
      link_lo_ = std::min(link_lo_, plant_.linkPos(j));
      link_hi_ = std::max(link_hi_, plant_.linkPos(j));
      speed_ = std::max(speed_, std::fabs(plant_.linkVel(j)));
      torque_ = std::max(torque_, std::fabs(pd_.telemetry(j).tau_pd));
    }
    return true;
  }

  void finish(FlexResult& r) const {
    const double a1 = hi1_ - lo1_;
    const double a2 = hi2_ - lo2_;
    r.rate = std::log(a2 / a1) / (case_.w2 - case_.w1);
    double mean = 0.0;
    for (double s : samples_) mean += s;
    mean /= static_cast<double>(samples_.size());
    int first = -1, last = -1, crossings = 0;
    for (std::size_t i = 1; i < samples_.size(); ++i) {
      if (samples_[i - 1] < mean && samples_[i] >= mean) {
        if (first < 0) first = static_cast<int>(i);
        last = static_cast<int>(i);
        ++crossings;
      }
    }
    r.freq_hz = crossings > 1 ? (crossings - 1) / (0.001 * (last - first))
                              : 0.0;
    r.late_link_pp = link_hi_ - link_lo_;
    r.late_link_speed = speed_;
    r.late_torque = torque_;
    r.stop = envelope_.stop();
    r.stop_excursion = excursion_;
  }

  x7::TwoMassArm& plant_;
  JointPd& pd_;
  const FlexCase& case_;
  double lo1_ = 1e9, hi1_ = -1e9, lo2_ = 1e9, hi2_ = -1e9;
  double link_lo_ = 1e9, link_hi_ = -1e9, speed_ = 0.0, torque_ = 0.0;
  std::vector<double> samples_;
  MotionEnvelope envelope_;
  double excursion_ = 0.0;
  HoldMeter* hold_;  // Part 5's hold measures, when given
};

FlexResult runFlex(const FlexCase& c, HoldMeter* hold = nullptr) {
  x7::TwoMassArm::Options topt;
  topt.control_dt = 0.001;
  topt.joints[c.joint] =
      x7::TwoMassArm::plantMode(c.j_l, c.j_m, c.f_hz, c.zeta);
  topt.joints[c.joint].b_l = c.b_l;
  x7::TwoMassArm plant{topt};
  x7::LaggedArmOptions lag;
  lag.delay_cycles = c.delay_cycles;
  lag.first_passthrough = false;
  lag.quantize_pos = c.quantize;
  x7::LaggedArm lagged{plant, kVelTau, lag};
  // The fixture has no gravity, so the controller's gravity term must
  // vanish too: its model's masses are scaled to nothing. What is left of
  // JointPd is the feedback under test.
  ChainModel model{kModelPath};
  model.scaleMassProperties(1e-9);
  JointMap map{model};
  JointPd pd{model, map};
  pd.setJoint(c.joint, c.kp, c.kd, c.cap);
  pd.setVelocityFilterTau(elbow::kVelocityFilterTau);
  applyEstimator(pd, c.hysteresis);
  pd.setRampTime(0.0);

  FlexResult r;
  REQUIRE(plant.setMode(ControlMode::Current));
  REQUIRE(plant.activate());
  plant.deflectGear(c.joint, c.deflect);
  FlexProbe probe{plant, pd, c, hold};
  RunReport report;
  r.ran = rtctrl::arm::run(lagged, pd, c.duration, &probe, &report,
                           rtctrl::arm::replyPaced1kHzPolicy());
  probe.finish(r);
  r.clamped = pd.clampedUpdates(c.joint);
  return r;
}

// The damping gain above which the planted mode grows in this model class
// (Routh, leading terms): 2 zeta omega (J_m + J_l).
double flexKdBound(const FlexCase& c) {
  return 2.0 * c.zeta * 2.0 * M_PI * c.f_hz * (c.j_m + c.j_l);
}

void print(const char* what, const FlexCase& c, const FlexResult& r) {
  std::printf(
      "elbow PD flex %-10s kp %.2f kd %.3f | mode %4.1f Hz zeta %.2f J_l "
      "%.3f J_m %.3f (kd bound %.3f) delay %d quant %d | rate %+6.2f 1/s at "
      "%5.2f Hz; last second: link %6.2f mrad p2p, %5.3f rad/s, |tau_pd| "
      "%5.1f mNm, clamped %llu",
      what, c.kp, c.kd, c.f_hz, c.zeta, c.j_l, c.j_m, flexKdBound(c),
      c.delay_cycles, c.quantize ? 1 : 0, r.rate, r.freq_hz,
      1e3 * r.late_link_pp, r.late_link_speed, 1e3 * r.late_torque,
      static_cast<unsigned long long>(r.clamped));
  if (r.stop.kind != MotionEnvelope::Kind::kNone) {
    std::printf("; motion stop (%s) at %.2f s, link within %.1f mrad",
                x7::gravity::motionStopKindName(r.stop.kind), r.stop.t,
                1e3 * r.stop_excursion);
  }
  std::printf("\n");
}

}  // namespace

// Tables for the docs and the review note; not part of the suite. Run with
// integration_tests "[elbow_pd_explore]".
TEST_CASE("elbow PD explore rigid", "[.][elbow_pd_explore]") {
  const tuning::PdLevel candidates[] = {
      {0.6, 0.15}, {1.0, 0.20}, {1.5, 0.25}, {1.0, 0.15}, {2.5, 0.25},
      {4.2, 0.70}};
  for (const auto& g : candidates) {
    for (double rotor : kRotors) {
      for (double damping : {0.0, 0.05}) {
        Case c;
        c.kp = g.kp;
        c.kd = g.kd;
        c.rotor = rotor;
        c.damping = damping;
        c.load = 0.15;
        print("hold+load", c, runCase(c));
        Case m = c;
        m.load = 0.0;
        m.move_amplitude = elbow::kMoveAmplitude;
        print("move", m, runCase(m));
        Case f = c;
        f.load = 0.0;
        f.flicker = 0.5;
        f.duration = 4.0;
        print("flicker", f, runCase(f));
      }
    }
  }
}

TEST_CASE("elbow PD explore floating joints", "[.][elbow_pd_float]") {
  // what moves the floating joints: nothing but the float (no PD, no
  // load), the PD at rest, the PD under the load
  for (double duration : {4.0, 10.5}) {
    for (double flicker : {0.0, 0.5}) {
      Case c;
      c.rotor = 0.05;
      c.duration = duration;
      c.flicker = flicker;
      print("float only", c, runCase(c));
      c.kp = elbow::kLevels[0].kp;
      c.kd = elbow::kLevels[0].kd;
      print("PD at rest", c, runCase(c));
      c.load = 0.15;
      print("PD + load", c, runCase(c));
    }
  }
}

TEST_CASE("elbow PD explore flex", "[.][elbow_pd_explore]") {
  const tuning::PdLevel candidates[] = {
      {0.6, 0.15}, {1.0, 0.20}, {1.5, 0.25}, {4.2, 0.70}};
  struct Mode {
    double f_hz, zeta;
  };
  for (const Mode& mode : {Mode{13.0, 0.05}, Mode{4.5, 0.03}}) {
    for (double j_m : kRotors) {
      for (const auto& g : candidates) {
        for (int delay : {1, 3}) {
          FlexCase c;
          c.kp = g.kp;
          c.kd = g.kd;
          c.j_m = j_m;
          c.f_hz = mode.f_hz;
          c.zeta = mode.zeta;
          c.delay_cycles = delay;
          print("screen", c, runFlex(c));
        }
      }
    }
  }
}

// The same screen for candidate A on every arm joint (arm_pd::kJoints), a
// table for the review note; not part of the suite and nothing asserted
// about the outcome. Run with integration_tests "[arm_pd_flex]".
//
// The plant has no dry friction at all (a joint with next to none), no
// gravity, the encoder in whole counts, and one or three cycles of dead
// time. Per joint: the link inertia at the two ends of its range over the
// taught motion (one value where the rotor dominates), the three rotor
// inertias, and three transmissions: the 13 Hz gear mode and the 4.5 Hz
// structural mode of the elbow's screen, both PLANTED at this joint's
// inertia whatever stiffness that takes, and the mode that the stiffness of
// the elbow's 13 Hz case (0.031 and 0.02 kg m^2: 81 Nm/rad) gives on this
// joint. The gear starts deflected by 0.05 rad. The app's motion stop is
// an observer only, as in the elbow's screen.
TEST_CASE("arm PD explore flex: candidate A on every arm joint",
          "[.][arm_pd_flex]") {
  struct Inertias {
    double lo, hi;  // [kg m^2] the link's, over the taught motion
  };
  // model/crane_x7.ztk's joint-space inertia along the taught motion
  // (2026-12-04 survey); under 0.001 on the last three.
  const Inertias links[tuning::arm_pd::kJointCount] = {
      {0.038, 0.059}, {0.059, 0.126}, {0.018, 0.031}, {0.031, 0.031},
      {0.0003, 0.0003}, {0.0005, 0.0005}, {0.0002, 0.0002}};
  const double w_elbow = 2.0 * M_PI * 13.0;
  const double k_elbow =
      w_elbow * w_elbow * (0.02 * kElbowLinkInertia) /
      (0.02 + kElbowLinkInertia);
  for (const auto& figures : tuning::arm_pd::kJoints) {
    const Inertias& link = links[figures.joint];
    for (int end = 0; end < (link.hi > link.lo ? 2 : 1); ++end) {
      const double j_l = end == 0 ? link.lo : link.hi;
      for (double j_m : kRotors) {
        const double j_eff = j_m * j_l / (j_m + j_l);
        struct Mode {
          const char* what;
          double f_hz, zeta;
        };
        const Mode modes[] = {
            {"13 Hz", 13.0, 0.05},
            {"4.5 Hz", 4.5, 0.03},
            {"81 Nm/rad", std::sqrt(k_elbow / j_eff) / (2.0 * M_PI), 0.05}};
        for (const Mode& mode : modes) {
          for (int delay : {1, 3}) {
            FlexCase c;
            c.joint = figures.joint;
            c.kp = figures.candidate_a.kp;
            c.kd = figures.candidate_a.kd;
            c.cap = figures.candidate_a_cap_nm;
            c.j_l = j_l;
            c.j_m = j_m;
            c.f_hz = mode.f_hz;
            c.zeta = mode.zeta;
            c.delay_cycles = delay;
            const FlexResult r = runFlex(c);
            std::printf(
                "arm PD flex j%d kp %.1f kd %.2f cap %.1f | J_l %.4f J_m "
                "%.3f | %-9s %6.1f Hz zeta %.2f (kd bound %.3f) delay %d | "
                "rate %+7.2f 1/s at %6.2f Hz; last second: link %7.2f mrad "
                "p2p, %6.3f rad/s, |tau_pd| %6.1f mNm, clamped %llu",
                c.joint, c.kp, c.kd, c.cap, c.j_l, c.j_m, mode.what, c.f_hz,
                c.zeta, flexKdBound(c), c.delay_cycles, r.rate, r.freq_hz,
                1e3 * r.late_link_pp, r.late_link_speed, 1e3 * r.late_torque,
                static_cast<unsigned long long>(r.clamped));
            if (r.stop.kind != MotionEnvelope::Kind::kNone) {
              std::printf("; motion stop (%s) at %.2f s, link within %.1f "
                          "mrad",
                          x7::gravity::motionStopKindName(r.stop.kind),
                          r.stop.t, 1e3 * r.stop_excursion);
            }
            std::printf("\n");
          }
        }
      }
    }
  }
}

TEST_CASE("SimArm's per-joint inertia and damping overrides: equal entries "
          "are the uniform setting, a wrong size is refused",
          "[sim_arm][elbow]") {
  auto settle = [](const SimArm::Options& opt) {
    SimArm sim{opt};
    REQUIRE(sim.setMode(ControlMode::Current));
    REQUIRE(sim.activate());
    JointCommand cmd;
    cmd.mode = ControlMode::Current;
    for (int i = 0; i < kCanonicalDof; ++i) cmd.tau[i] = 0.0;
    for (int k = 0; k < 200; ++k) {
      REQUIRE(sim.writeCommand(cmd));
      REQUIRE(sim.step());
    }
    JointState state;
    REQUIRE(sim.readState(state));
    std::vector<double> q;
    for (int i = 0; i < kCanonicalDof; ++i) q.push_back(state.q[i]);
    return q;
  };
  SimArm::Options uniform;
  uniform.model_path = kModelPath;
  uniform.initial_q8 = posture(0);
  uniform.control_dt = 0.001;
  SimArm::Options same = uniform;
  same.reflected_inertia8.assign(kCanonicalDof, uniform.reflected_inertia);
  same.numeric_damping_ratio8.assign(kCanonicalDof,
                                     uniform.numeric_damping_ratio);
  CHECK(settle(uniform) == settle(same));  // the limp arm falls the same way
  // one joint changed: that joint falls differently
  SimArm::Options light = same;
  light.reflected_inertia8[elbow::kJoint] = 0.005;
  light.numeric_damping_ratio8[elbow::kJoint] = 0.0;
  CHECK(settle(light)[elbow::kJoint] != settle(same)[elbow::kJoint]);
  SimArm::Options bad = uniform;
  bad.reflected_inertia8 = {0.05, 0.05};
  CHECK_THROWS_AS(SimArm{bad}, std::invalid_argument);
  bad = uniform;
  bad.numeric_damping_ratio8 = {0.05};
  CHECK_THROWS_AS(SimArm{bad}, std::invalid_argument);
}

TEST_CASE("the elbow gain ladder is paired and inside the ripple budget",
          "[joint_pd][elbow][sim]") {
  REQUIRE(elbow::kLevelCount == 3);
  for (int i = 0; i < elbow::kLevelCount; ++i) {
    const auto& level = elbow::kLevels[i];
    INFO("level " << i + 1);
    // one encoder count through the default estimate, times Kd
    CHECK(level.kd * kCountPulse <= kRippleBudgetNm);
    // the rigid joint's damping ratio without any friction, over the
    // rotor-inertia range
    for (double rotor : kRotors) {
      const double zeta =
          level.kd / (2.0 * std::sqrt(level.kp * (kElbowLinkInertia + rotor)));
      CHECK(zeta >= 0.33);
      CHECK(zeta <= 1.0);
    }
    if (i > 0) {
      CHECK(level.kp > elbow::kLevels[i - 1].kp);
      CHECK(level.kd > elbow::kLevels[i - 1].kd);
    }
  }
  // the 100 Hz loop's elbow gains are outside the budget at 1 kHz
  const double old_kd = tuning::kKd * tuning::kGainScale[elbow::kJoint];
  CHECK_THAT(old_kd, WithinAbs(0.7, 1e-12));
  CHECK(old_kd * kCountPulse > 2.5 * kRippleBudgetNm);
  // the budget is the wrist's top level, which ran on the arm
  CHECK(elbow::kLevels[elbow::kLevelCount - 1].kd <=
        tuning::wrist_pd::kLevels[tuning::wrist_pd::kLevelCount - 1].kd);
}

TEST_CASE("the elbow PD holds against a load and recovers at 1 kHz with no "
          "damping of the simulator's own, every level, the elbow's and the "
          "other joints' inertia varied separately",
          "[joint_pd][elbow][sim][1khz]") {
  constexpr double kLoad = 0.15;  // [Nm], inside the cap
  for (double others : {0.05, 0.005}) {
    for (double rotor : kRotors) {
      for (const auto& level : elbow::kLevels) {
        Case c;
        c.kp = level.kp;
        c.kd = level.kd;
        c.rotor = rotor;
        c.others = others;
        c.damping = 0.0;
        c.load = kLoad;
        const Result r = runCase(c);
        print("hold+load", c, r);
        INFO("kp " << level.kp << " rotor " << rotor << " others " << others);
        REQUIRE(r.ran);
        CHECK(r.end == RunEnd::kCompleted);
        CHECK(r.stop.kind == MotionEnvelope::Kind::kNone);
        CHECK(r.gaps > 20);
        CHECK(r.clamped == 0);
        // the load deflects the elbow by tau / Kp (no integral term); three
        // seconds of load have settled it to within a tenth
        const double expected = kLoad / level.kp;
        CHECK_THAT(-r.error_loaded, WithinAbs(expected, 0.10 * expected));
        // released, it comes back decaying: less than half the deflection
        // past the reference, and after six seconds it rests within two
        // encoder counts
        CHECK(r.overshoot < 0.45 * expected);
        CHECK(r.final_error < 2.05 * kPosLsb);
        CHECK(r.settle_ripple < 2.05 * kPosLsb);
        // The floating joints: peak excursion at any time in the run.
        // Nothing holds them here but inertia (no friction in the sim), so
        // the elbow's swing moves them by inertial coupling, the shoulder
        // tilt most: 0.02 to 0.064 rad while the elbow is 0.10 to 0.32 rad
        // from its reference (a fifth to a third of the elbow's own
        // excursion, more with light floating joints), and they come back
        // with it. Bounded at 0.1 rad, a fifth of the motion stop's limit.
        // (The wrist's 0.05 rad bound does not carry over: the wrist's
        // swing moves almost no mass.)
        CHECK(r.max_other_peak < 0.1);
        // inside the motion stop the whole time
        CHECK(r.env_max_displacement < x7::gravity::kStopDisplacementRad);
        CHECK(r.env_max_speed < x7::gravity::kStopSpeedRadS);
      }
    }
  }
}

TEST_CASE("the simulator's default damping on the elbow hides the PD's own: "
          "the same hold shows no overshoot with it",
          "[joint_pd][elbow][sim][1khz]") {
  const auto& level = elbow::kLevels[0];
  Case c;
  c.kp = level.kp;
  c.kd = level.kd;
  c.rotor = 0.05;
  c.load = 0.15;
  c.damping = 0.0;
  const Result bare = runCase(c);
  print("bare", c, bare);
  c.damping = 0.05;  // SimArm's default ratio: about 1 Nm s/rad here
  const Result damped = runCase(c);
  print("sim-damped", c, damped);
  REQUIRE(bare.ran);
  REQUIRE(damped.ran);
  const double expected = c.load / level.kp;
  CHECK(bare.overshoot > 0.10 * expected);
  CHECK(damped.overshoot < 0.01 * expected);
}

TEST_CASE("the elbow PD follows the out-and-back reference at 1 kHz, every "
          "level, both postures",
          "[joint_pd][elbow][sim][1khz]") {
  for (int which : {0, 1}) {
    for (double rotor : kRotors) {
      for (const auto& level : elbow::kLevels) {
        Case c;
        c.kp = level.kp;
        c.kd = level.kd;
        c.rotor = rotor;
        c.damping = 0.0;
        c.posture = which;
        c.move_amplitude = elbow::kMoveAmplitude;
        const Result r = runCase(c);
        print("move", c, r);
        INFO("kp " << level.kp << " rotor " << rotor << " posture " << which);
        REQUIRE(r.ran);
        CHECK(r.end == RunEnd::kCompleted);
        CHECK(r.stop.kind == MotionEnvelope::Kind::kNone);
        CHECK(r.clamped == 0);
        // no inertia feedforward: the lag is about J a / Kp, at most
        // 0.081 kg m^2 * 0.74 rad/s^2 / 0.6 Nm/rad = 0.10 rad, plus the
        // ringing of a lightly damped joint
        CHECK(r.max_error < 0.75 * elbow::kMoveAmplitude);
        CHECK(r.final_error < 2.05 * kPosLsb);
        CHECK(r.max_other_peak < 0.05);
        CHECK(r.env_max_displacement < x7::gravity::kStopDisplacementRad);
        CHECK(r.env_max_speed < x7::gravity::kStopSpeedRadS);
      }
    }
  }
}

TEST_CASE("encoder flicker on the elbow ladder gives what the wrist's levels "
          "gave, under half the cap; the 100 Hz loop's gains reach the cap",
          "[joint_pd][elbow][sim][1khz]") {
  // The simulated flicker is harsher than the arm's: every reading is a
  // coin toss, so a reading can also jump by two counts when the joint
  // crosses a count meanwhile. The wrist's level 3 (Kd 0.25, which ran
  // cleanly on the arm) gives 0.20 Nm peak and 0.068 Nm standard
  // deviation in the same simulation (joint_pd_1khz_sim_test).
  auto ripple = [](double kp, double kd) {
    Case c;
    c.kp = kp;
    c.kd = kd;
    c.rotor = 0.02;
    c.flicker = 0.5;  // the upper end of what the wrist's encoder showed
    c.duration = 4.0;
    const Result r = runCase(c);
    print("flicker", c, r);
    REQUIRE(r.ran);
    CHECK(r.end == RunEnd::kCompleted);
    return r;
  };
  for (const auto& level : elbow::kLevels) {
    const Result r = ripple(level.kp, level.kd);
    INFO("kp " << level.kp);
    // at most a two-count jump through the estimate, plus the stiffness
    // on a few counts of error
    CHECK(r.max_feedback <
          2.0 * level.kd * kCountPulse + level.kp * 10.0 * kPosLsb);
    CHECK(r.max_feedback < 0.4 * elbow::kTorqueCapNm);
    // proportional to Kd, at the wrist's figure per unit of Kd
    CHECK(r.torque_std < 0.068 / 0.25 * level.kd);
    CHECK(r.clamped == 0);
    CHECK(r.settle_ripple < 2.05 * kPosLsb);
  }
  const Result old = ripple(4.2, 0.7);
  CHECK(old.clamped > 0);
  CHECK(old.max_feedback == elbow::kTorqueCapNm);
  CHECK(old.torque_std > 0.15);
}

TEST_CASE("the elbow's top level keeps decaying at twice its gains with "
          "5 ms of extra dead time",
          "[joint_pd][elbow][sim][1khz]") {
  const auto& top = elbow::kLevels[elbow::kLevelCount - 1];
  for (double rotor : kRotors) {
    Case c;
    c.kp = 2.0 * top.kp;
    c.kd = 2.0 * top.kd;
    c.rotor = rotor;
    c.damping = 0.0;
    c.delay_cycles = 6;
    c.load = 0.15;
    const Result r = runCase(c);
    print("margin", c, r);
    INFO("rotor " << rotor);
    REQUIRE(r.ran);
    CHECK(r.end == RunEnd::kCompleted);
    CHECK(r.stop.kind == MotionEnvelope::Kind::kNone);
    const double expected = c.load / c.kp;
    CHECK(r.overshoot < 0.45 * expected);
    CHECK(r.final_error < 2.05 * kPosLsb);
    CHECK(r.settle_ripple < 2.05 * kPosLsb);
  }
}

TEST_CASE("the motion stop ends a run with good communications when a load "
          "beyond the cap drives the elbow or a floating joint away",
          "[joint_pd][elbow][sim][1khz][motion_envelope]") {
  const auto& level = elbow::kLevels[1];
  SECTION("the held elbow, 2 Nm against a 0.5 Nm cap") {
    for (double sign : {1.0, -1.0}) {
      Case c;
      c.kp = level.kp;
      c.kd = level.kd;
      c.damping = 0.0;
      c.load = sign * 2.0;
      c.load_end = 1e9;
      const Result r = runCase(c);
      print("push elbow", c, r);
      REQUIRE_FALSE(r.ran);
      CHECK(r.end == RunEnd::kObserverVeto);  // no read, write or timing end
      CHECK(r.gaps > 0);
      REQUIRE(r.stop.kind != MotionEnvelope::Kind::kNone);
      CHECK(r.stop.joint == elbow::kJoint);
      CHECK(r.clamped > 0);  // the PD was at its cap on the way
      // 1.5 Nm net on at most 0.081 kg m^2: the stop comes within half a
      // second of the load, by speed or by displacement, whichever first
      CHECK(r.stop.t > kLoadStartS);
      CHECK(r.stop.t < kLoadStartS + 0.5);
      CHECK(r.max_error < x7::gravity::kStopDisplacementRad + 0.1);
    }
  }
  SECTION("a floating joint, 1 Nm on the forearm twist") {
    Case c;
    c.kp = level.kp;
    c.kd = level.kd;
    c.damping = 0.0;
    c.load = 1.0;
    c.load_joint = 4;
    c.load_end = 1e9;
    const Result r = runCase(c);
    print("push twist", c, r);
    REQUIRE_FALSE(r.ran);
    CHECK(r.end == RunEnd::kObserverVeto);
    REQUIRE(r.stop.kind != MotionEnvelope::Kind::kNone);
    CHECK(r.stop.joint == 4);
    CHECK(r.stop.t > kLoadStartS);
    CHECK(r.stop.t < kLoadStartS + 0.5);
  }
}

TEST_CASE("flexible joint: the harness reproduces the review's counterexample "
          "(the shoulder analog with Kp 6, Kd 1 grows at 4.45 Hz)",
          "[joint_pd][elbow][sim][flex]") {
  FlexCase c;
  c.joint = 1;
  c.kp = 6.0;
  c.kd = 1.0;
  c.cap = 100.0;       // small-signal: no cap, no quantization
  c.quantize = false;
  c.j_l = 0.4;
  c.j_m = 0.05;
  c.f_hz = 4.5;
  c.zeta = 0.03;
  c.b_l = 0.01;        // the fixture's joint 1 as it stands
  c.deflect = 0.01;
  c.w1 = 3.0;
  c.w2 = 8.0;
  c.window = 1.0;
  c.duration = 9.5;
  const FlexResult r = runFlex(c);
  print("review", c, r);
  REQUIRE(r.ran);
  CHECK(r.clamped == 0);
  CHECK_THAT(r.rate, WithinAbs(0.29, 0.06));
  CHECK_THAT(r.freq_hz, WithinAbs(4.45, 0.15));
  CHECK(c.kd > flexKdBound(c));  // 0.76 Nm s/rad
}

TEST_CASE("flexible joint: the damping-gain bound 2 zeta omega (J_m + J_l) "
          "separates decay from growth",
          "[joint_pd][elbow][sim][flex]") {
  for (double f_hz : {13.0, 4.5}) {
    FlexCase c;
    c.kp = 1.0;
    c.cap = 100.0;
    c.quantize = false;
    c.f_hz = f_hz;
    c.zeta = 0.05;
    c.deflect = 0.01;
    c.w1 = 1.0;
    c.w2 = 3.0;
    const double bound = flexKdBound(c);
    c.kd = 0.7 * bound;
    const FlexResult below = runFlex(c);
    print("below", c, below);
    c.kd = 1.4 * bound;
    const FlexResult above = runFlex(c);
    print("above", c, above);
    INFO("mode " << f_hz << " Hz");
    REQUIRE(below.ran);
    REQUIRE(above.ran);
    CHECK(below.rate < -0.2);
    CHECK(above.rate > 0.2);
  }
}

TEST_CASE("flexible joint: every elbow level decays on a 13 Hz gear mode at "
          "the elbow's inertia; the 100 Hz loop's gains grow on it",
          "[joint_pd][elbow][sim][flex]") {
  for (double j_m : kRotors) {
    for (int delay : {1, 3}) {
      for (int i_level = 0; i_level < elbow::kLevelCount; ++i_level) {
        const auto& level = elbow::kLevels[i_level];
        FlexCase c;
        c.kp = level.kp;
        c.kd = level.kd;
        c.j_m = j_m;
        c.delay_cycles = delay;
        const FlexResult r = runFlex(c);
        print("13 Hz", c, r);
        INFO("kd " << level.kd << " J_m " << j_m << " delay " << delay);
        REQUIRE(r.ran);
        CHECK(level.kd < flexKdBound(c));
        CHECK(r.rate < -0.3);
        CHECK(r.stop.kind == MotionEnvelope::Kind::kNone);
        CHECK(r.late_link_pp < 2.05 * kPosLsb);
        if (level.kd <= 0.75 * flexKdBound(c)) {
          // with a quarter of the bound to spare: at rest, no torque left
          CHECK(r.late_link_speed < 0.02);
          CHECK(r.late_torque < 0.01);
        } else {
          // Closer to the bound than that (the top level on the lightest
          // rotor, 0.25 against 0.29): the mode decays, but the encoder's
          // counts can keep a 13 Hz motion of under two counts alive. It
          // is recorded, not hidden: bounded by one count's pulse.
          CHECK(i_level == elbow::kLevelCount - 1);
          CHECK(j_m == 0.005);
          CHECK(r.late_link_speed < 0.2);
          CHECK(r.late_torque <= 1.1 * kRippleBudgetNm);
        }
      }
    }
  }
  for (double j_m : {0.005, 0.02}) {
    FlexCase c;
    c.kp = 4.2;
    c.kd = 0.7;
    c.j_m = j_m;
    const FlexResult r = runFlex(c);
    print("13 Hz old", c, r);
    INFO("J_m " << j_m);
    REQUIRE(r.ran);
    CHECK(c.kd > flexKdBound(c));
    // it does not come to rest: a sustained oscillation against the cap
    CHECK(r.late_link_pp > 5.0 * kPosLsb);
    CHECK(r.late_torque > 0.9 * elbow::kTorqueCapNm);
  }
}

TEST_CASE("flexible joint: NO elbow level decays on a 4.5 Hz mode planted at "
          "the elbow's inertia; the cap does not keep it small, the motion "
          "stop ends it",
          "[joint_pd][elbow][sim][flex][motion_envelope]") {
  // The counterexample of the review carried to the elbow. A 4.5 Hz mode
  // on 0.036 to 0.081 kg m^2 means a transmission of 3 to 15 Nm/rad; the
  // bound on the damping gain is then 0.06 to 0.14 Nm s/rad, below every
  // level. Pinned so that nobody reads the 13 Hz pass as covering this,
  // and so that what bounds the motion is stated: at this resonance the
  // 0.5 Nm cap alone lets the link swing by tens of degrees; the motion
  // stop's speed limit ends the run while it is within a few degrees.
  for (double j_m : {0.005, 0.02}) {
    for (const auto& level : elbow::kLevels) {
      FlexCase c;
      c.kp = level.kp;
      c.kd = level.kd;
      c.j_m = j_m;
      c.f_hz = 4.5;
      c.zeta = 0.03;
      c.duration = 20.0;
      const FlexResult r = runFlex(c);
      print("4.5 Hz", c, r);
      INFO("kd " << level.kd << " J_m " << j_m);
      REQUIRE(r.ran);
      CHECK(level.kd > flexKdBound(c));
      // without a stop: sustained against the cap, far outside the
      // motion limits
      CHECK(r.late_torque <= elbow::kTorqueCapNm + 1e-12);
      CHECK(r.late_link_pp > 0.3);
      CHECK(r.late_link_speed > 2.0 * x7::gravity::kStopSpeedRadS);
      // the motion stop sees it by speed, with the link still within six
      // degrees of where it started
      REQUIRE(r.stop.kind == MotionEnvelope::Kind::kSpeed);
      CHECK(r.stop.joint == elbow::kJoint);
      CHECK(r.stop_excursion < 0.105);
    }
  }
}

// ---------------------------------------------- dry friction screen (hidden)
//
// An EXPLORATORY screen for the elbow PD's redesign, not an acceptance: a
// plain PD on the elbow against dry friction, displaced by hand and
// released at rest. Nothing is asserted about the outcome; the checks below
// are the scenario's own preconditions (the hand let go of an arm at rest,
// within half a degree of the asked displacement, and the run lasted 4 s
// after that). Each case prints a line per run and its tables.
//
// MEMORY: with a zeda older than the one tools/milib_versions.lock pins
// (before its fix/tree-destroy commit), run ONE case per process, by its
// name, never the whole tag in one process, and cap the process (for
// example
//   systemd-run --user --scope -q -p MemoryMax=8G -p MemorySwapMax=0
//     ./build/tests/integration_tests "elbow PD friction screen: the grid at Kp 8"
// on one line
// ). With such a library every simulated run leaves about 10 MiB
// unreleased (measured 2026-12-02: the process grows by about 13 MiB/s
// and gives nothing back; the suite's other cases build a simulator a few
// dozen times and never show it). A grid case is 540 runs and reached
// about 6 GiB; the nine cases together are about 4300 runs, and on
// 2026-12-02 running them without a cap exhausted the workstation's
// 61 GiB. With the pinned library the same grid case stays below
// 30 MiB. One case per process stays the practice: each takes
// minutes.
//
//  * The posture of the raised-forearm elbow runs: shoulder tilt 0.73 rad,
//    elbow -1.55 rad, every other joint at zero.
//  * Every joint floats on exact gravity compensation (JointPd's gravity
//    term on the measured positions); only the elbow has the PD, with the
//    default velocity estimate, the 0.5 s gain ramp and the deferred
//    engagement at the marker. The other arm joints carry
//    breakaway_probe_sim_test's dry friction, which holds them. The
//    elbow's simulator viscous damping is ZERO; the other joints keep the
//    default ratio.
//  * The loop of Part 1: one cycle of command dead time, the encoder in
//    whole counts, missed feedback ticks, no flicker.
//  * The hand is a torque on the elbow joint alone (setDisturbance), set
//    once per sample: a spring and damper on the TRUE elbow position
//    (300 Nm/rad, critically damped on the elbow's link and rotor inertia)
//    plus, as a feedforward, the PD feedback torque the simulator is
//    applying, so that the spring carries only friction and inertia and
//    the elbow sticks within Fs / 300 rad (0.17 degree at most) of the
//    hand's target. A torque on the joint, not a force on the link: the
//    other joints feel the hand only through the coupled dynamics. The
//    target moves from where the elbow is to D from the reference (the
//    anchor) along a minimum-jerk profile over 1.5 s, from 0.1 s after the
//    gain ramp has completed. The hand then holds for at least 0.5 s, until
//    every arm joint has been exactly still (sticking) for 0.2 s, and lets
//    go: its torque is zero from the next sample on. The run goes on for
//    4 s.
//  * The app's motion stop runs alongside as an observer only: the first
//    sample at which it would have ended the run is reported, and the run
//    goes on.
//  * Part 6 runs the same harness in a step mode (FrictionCase::step):
//    no hand at the step; the PD's reference steps instead, and everything
//    after the step is measured as after a release. Its rest-check cases
//    have the hand carry the elbow before the step (FrictionCase::carry)
//    and let go. The peak encoder speeds of the arm's log
//    (FrictionResult::est_speed) are computed in both modes.
// Not in this sim: gear flexibility, backlash, stiction that depends on
// dwell time, load or temperature, presliding displacement.
namespace {

constexpr double kRadToDeg = 180.0 / M_PI;
const std::vector<double> kFrictionPosture{0.0, 0.73, 0.0, -1.55,
                                           0.0, 0.0,  0.0, 0.0};
// breakaway_probe_sim_test's friction on the other arm joints [Nm]; the
// elbow's entry is each case's own
const std::vector<double> kOtherStatic{1.5, 1.5, 0.6, 0.0,
                                       0.05, 0.2, 0.2, 0.0};
const std::vector<double> kOtherKinetic{1.2, 1.2, 0.5, 0.0,
                                        0.04, 0.15, 0.15, 0.0};
constexpr double kOtherRotor = 0.05;       // [kg m^2], as in Part 1
constexpr double kHandStiffness = 300.0;   // [Nm/rad]
constexpr double kHandStartS = 0.1;        // after the gain ramp [s]
constexpr double kHandMoveS = 1.5;         // the target's motion [s]
constexpr double kHandHoldMinS = 0.5;      // after the motion [s]
constexpr double kHandHoldMaxS = 3.0;      // let go anyway (flagged) [s]
constexpr double kStillBeforeReleaseS = 0.2;
constexpr double kAfterReleaseS = 4.0;
constexpr double kRestTailS = 0.5;         // "at rest at the end" [s]
constexpr long kMovedCounts = 2;           // "moved": more than this
constexpr double kStartWindowS = 0.5;      // "started": within this [s]
constexpr double kFrictionRunCapS = 20.0;  // a backstop only [s]

// The grid.
constexpr double kFrictionKd = 0.25;
constexpr double kFrictionCaps[] = {0.5, 0.8, 1.0, 1.2, 1.5};
constexpr double kBreakaways[] = {0.4, 0.65, 0.9};  // static [Nm]
constexpr double kSlidingRatios[] = {1.0, 0.75, 0.5};  // kinetic / static
constexpr double kDisplacementsDeg[] = {10.0, 20.0};
constexpr int kSigns[] = {1, -1};

struct FrictionCase {
  double kp = 0.0;
  double kd = kFrictionKd;
  double cap = 0.5;    // [Nm]
  double fs = 0.4;     // the elbow's static friction [Nm]
  double ratio = 1.0;  // its kinetic friction over the static
  double rotor = 0.05; // reflected inertia on the elbow alone [kg m^2]
  double d_deg = 10.0; // the hand's displacement from the reference
  int sign = 1;        // its direction: + the elbow angle increases
  // A constant torque on the elbow from the release on [Nm]: positive
  // toward the reference (aiding the return), negative against it. A
  // sensitivity to an error of the gravity term, not a claim about the arm.
  double load_nm = 0.0;
  // Part 6's step mode (off in Parts 3 and 5): no hand at the step. The
  // elbow rests on its reference with the PD engaged (unless the carry
  // below moves it), and step_delay_s after the engaging sample the PD's
  // reference steps by sign x step_rad (JointPd::startStep, with its rest
  // check: kStepRestBand, elbow::kCandidateAStepRestS). `sign` is then the
  // STEP's direction (+ the elbow angle increases): the elbow starts
  // step_rad from the new reference on the side -sign. load_nm (positive
  // aiding the motion toward the new reference) acts from the engaging
  // sample on. d_deg is not used.
  bool step = false;
  double step_rad = 0.0;      // [rad]
  double step_delay_s = 0.0;  // [s after the engaging sample]
  // Part 6's rest-check cases (the step mode only; empty: no hand): the
  // hand of the release (a spring and damper on the true position plus
  // the applied PD torque as feedforward), stiffer (kCarryStiffness),
  // carries the elbow before the step. Its target starts at the elbow's
  // true position carry_from_s after the engaging sample and moves along
  // the legs, each over `s` seconds (minimum jerk) to `counts` encoder
  // counts from the anchor's reading (+ the elbow angle increases), and
  // stays at the last. After the last leg the hand lets go (zero torque
  // from that sample's step on, the case's load staying) once every arm
  // joint has been still for kCarryStillS.
  struct CarryLeg {
    double s;       // [s] > 0
    double counts;  // [counts from the anchor's reading]
  };
  double carry_from_s = 0.0;  // [s after the engaging sample]
  std::vector<CarryLeg> carry;
};

// Part 6's step: the rest band about the anchor [rad] (JointPd::startStep).
// The readings differ from the anchor, itself a reading, by whole counts,
// so the band reaches half a count past kCandidateAStepRestCounts.
constexpr double kStepRestBand =
    (elbow::kCandidateAStepRestCounts + 0.5) * kPosLsb;
// The carry's spring [Nm/rad], critically damped on the elbow's link and
// rotor inertia: ten times the release's hand, so that the elbow stops
// within Fs / 3000 rad (0.2 count at 0.9 Nm) of the target, on the count
// the case chose, and comes to rest soon after the last leg's end (the
// release's hand left it 2 counts short at 0.9 Nm, and creeping 0.2 s
// after the leg's end at 0.4 Nm, measured 2026-12-03).
constexpr double kCarryStiffness = 3000.0;
// The carry's hand lets go once every arm joint has been still this long
// after its last leg [s].
constexpr double kCarryStillS = 0.1;

// The peak encoder speed of the arm's log (the scoring tool's): windows
// [s]. The 10 ms one is the speed the arm's run is scored with.
constexpr double kEstWindowsS[] = {0.010, 0.020, 0.050};
constexpr int kEstWindows = 3;

// `history`: (time [s], encoder reading [counts]) in time order, from the
// release or the step (time 0) to the run's last sample. For each sample
// within `span` [s] of time 0, the first later sample at least `window`
// on that is also within `span`: the encoder's displacement between the
// two [rad] over the time between them. The largest [rad/s]; 0 when no
// sample has a partner. Both endpoints of every pair lie in the scored
// span [0, span] (the scoring tool's rule, corrected 2026-12-03): the
// run's last sample lies after it when a missed tick straddles its end,
// and is not used then.
double encoderSpeed(const std::vector<std::pair<double, long>>& history,
                    double window, double span) {
  std::size_t n = 0;  // the samples within the span
  while (n < history.size() && history[n].first <= span + 1e-9) ++n;
  double best = 0.0;
  std::size_t j = 0;
  for (std::size_t i = 0; i < n; ++i) {
    j = std::max(j, i + 1);
    while (j < n && history[j].first < history[i].first + window - 1e-9) {
      ++j;
    }
    if (j >= n) break;
    const double d = kPosLsb * static_cast<double>(std::labs(
                                   history[j].second - history[i].second));
    best = std::max(best, d / (history[j].first - history[i].first));
  }
  return best;
}

struct FrictionResult {
  bool done = false;   // the run went on to 4 s after the release
  RunEnd end = RunEnd::kCycleCap;
  int gaps = 0;
  // at the release
  bool rest_at_release = false;  // every arm joint still for 0.2 s
  double t_release = 0.0;        // [s] run time
  double d_actual_deg = 0.0;     // sign * (q - q_ref)
  double hand_other_deg = 0.0;   // largest other-joint displacement from
                                 // the engagement to the release
  // after the release (true positions unless said otherwise)
  bool moved = false;            // encoder more than 2 counts away
  // Started returning (Part 5's C1): at a sample within kStartWindowS
  // (0.5 s) of the release, the encoder reading the PD sees was more than
  // kMovedCounts (2) counts TOWARD the reference from its reading at the
  // release. `moved` above counts either direction at any time.
  bool started = false;
  double residual_deg = 0.0;     // sign * (q - q_ref) at the end: positive
                                 // short of the reference, negative past it
  double overshoot_deg = 0.0;    // largest -sign * (q - q_ref), >= 0
  double peak_speed = 0.0;       // [rad/s] largest |dq| of the elbow
  double settle_s = 0.0;         // the last sample with the encoder more
                                 // than 2 counts from its final reading
                                 // (0 when never)
  bool rest_end = false;         // sticking over the last 0.5 s
  double other_deg = 0.0;        // largest other-joint displacement
  int other_joint = -1;
  std::uint64_t clamped = 0;     // PD updates in which the cap acted
  std::uint64_t samples = 0;     // PD updates
  MotionEnvelope::Stop stop;     // the first, had the stop been running
  // The step mode (Part 6), where "the release" above reads "the step":
  // the step's sample is the deciding one, the first update after the
  // step's time (JointPd::startStep), whose update used the new reference
  // when the step was taken (its reading is the joint's before the step's
  // torque acts). When it was not, everything after it is measured all
  // the same, against the reference the step would have set.
  bool on_reference_at_step = false;  // its reading on the anchor's count
  double step_after_engage_s = 0.0;   // [s] its time after the engaging one
  // The step's rest check, at the deciding sample:
  JointPd::StepState step_state = JointPd::StepState::kNone;  // its outcome
  long step_off_counts = 0;   // the reading minus the anchor's [counts]
  bool step_sliding = false;  // the elbow not held by its friction
  double step_speed = 0.0;    // [rad/s] its |true speed|
  bool hand_at_step = false;  // the carry's hand still on
  // [s] since the last reading more than kCandidateAStepRestCounts from
  // the anchor's, that sample's included (negative: none since the
  // engaging sample)
  double band_left_s = -1.0;
  double tau_step = 0.0;  // [Nm] the PD's answer in the deciding update
  double tau_jump = 0.0;  // [Nm] that minus its answer in the update before
  double t_carry_release = -1.0;  // [s] run time the carry's hand let go
  // [rad] the largest |reference - anchor| from the engagement to the end
  double ref_off_anchor = 0.0;
  // from the release or the deciding sample to the end: the largest
  // distance of the reading from its reading there [counts] and of the
  // true position from its own there [rad]
  long enc_moved = 0;
  double true_moved = 0.0;
  // The arm log's peak encoder speed in both modes (encoderSpeed over the
  // reading the PD sees, over the 4 s from the release or the step), per
  // window of kEstWindowsS [rad/s]. peak_speed above is the true joint
  // speed.
  double est_speed[kEstWindows] = {};
  // [rad/s] the motion stop's own largest mean speed over the arm joints
  // within its limits, from the engagement on (its margin to 2 rad/s)
  double stop_speed = 0.0;
};

struct FrictionProbe : CycleObserver {
  FrictionProbe(SimArm& sim, JointPd& pd, const FrictionCase& c,
                FrictionResult& r)
      : sim_(sim),
        pd_(pd),
        case_(c),
        result_(r),
        hand_damping_(2.0 * std::sqrt(kHandStiffness *
                                      (kElbowLinkInertia + c.rotor))),
        carry_damping_(2.0 * std::sqrt(kCarryStiffness *
                                       (kElbowLinkInertia + c.rotor))),
        push_(c.step ? -c.sign : c.sign) {
    history_.reserve(static_cast<std::size_t>(kAfterReleaseS / 0.001) + 16);
  }

  bool observe(double t, const JointState& state, const CommandSnapshot&,
               const JointCommand&, const CommandReceipt&) override {
    JointState truth;
    if (!sim_.readState(truth)) return false;
    if (!engage_asked_ && t >= kEngageS) engage_asked_ = pd_.engage();
    if (!pd_.engaged()) return true;
    const int e = elbow::kJoint;
    double measured[kCanonicalDof];
    for (int i = 0; i < kCanonicalDof; ++i) measured[i] = state.q[i];
    if (!envelope_.armed()) {
      envelope_.arm(t, measured);
      for (int i = 0; i < kCanonicalDof; ++i) q_engage_[i] = truth.q[i];
    } else if (!envelope_.stopped() && envelope_.update(t, measured)) {
      result_.stop = envelope_.stop();
    }
    // The PD torque the simulator applies until the next sample is the
    // command written one cycle ago (one cycle of dead time).
    const double applied_pd = last_tau_pd_;
    last_tau_pd_ = pd_.telemetry(e).tau_pd;
    const double q = truth.q[e];
    const double v = truth.dq[e];
    // the reference the joint returns to (the step mode: the new one)
    const double q_ref =
        case_.step ? pd_.anchor(e) + case_.sign * case_.step_rad
                   : pd_.anchor(e);
    // [rad] along the push (the step mode: against the step), so positive
    // short of the reference
    const double dev = push_ * (q - q_ref);
    const long counts = std::lround(state.q[e] / kPosLsb);
    bool still = true;
    for (int i = 0; i < x7::gravity::kStopJoints; ++i) {
      if (truth.dq[i] != 0.0) still = false;
    }

    if (case_.step && phase_ == Phase::kRamp) {
      // The engaging sample: ask for the step, relative to the anchor, and
      // put the load on (from this sample's step on). Not earlier: the
      // loop's first cycle applies the zero-current preload (LaggedArm),
      // gravity uncompensated for 1 ms, which knocks the elbow loose for
      // an instant; with sliding at a tenth of the breakaway level a load
      // there keeps it sliding (measured 2026-12-03: 2 to 4 degrees from
      // the anchor at the step). Here every arm joint is at rest.
      if (!pd_.startStep(e, pd_.engageTime() + case_.step_delay_s,
                         case_.sign * case_.step_rad, kStepRestBand,
                         elbow::kCandidateAStepRestS)) {
        return false;  // not done: the scenario's check reports it
      }
      sim_.setDisturbance(e, -push_ * case_.load_nm);
      anchor_counts_ = std::lround(pd_.anchor(e) / kPosLsb);
      phase_ = Phase::kWait;
    }
    if (case_.step) {
      result_.ref_off_anchor =
          std::max(result_.ref_off_anchor,
                   std::fabs(pd_.telemetry(e).q_ref - pd_.anchor(e)));
      if (carry_ != Carry::kDone && !case_.carry.empty()) {
        carry(t, q, v, still, applied_pd);
      }
    }
    if (phase_ == Phase::kWait) {
      for (int i = 0; i < x7::gravity::kStopJoints; ++i) {
        if (i == e) continue;
        result_.hand_other_deg =
            std::max(result_.hand_other_deg,
                     kRadToDeg * std::fabs(truth.q[i] - q_engage_[i]));
      }
      if (!still) {
        still_since_ = -1.0;
      } else if (still_since_ < 0.0) {
        still_since_ = t;
      }
      // the rest band as the controller's rest check reads it
      if (std::labs(counts - anchor_counts_) >
          elbow::kCandidateAStepRestCounts) {
        band_left_t_ = t;
      }
      result_.step_state = pd_.stepState(e);
      if (result_.step_state == JointPd::StepState::kPending) return true;
      // the step's sample: the deciding update (taken: the first with the
      // new reference)
      phase_ = Phase::kReturn;
      result_.rest_at_release = still_since_ >= 0.0 &&
                                t - still_since_ >= kStillBeforeReleaseS - 1e-9;
      result_.on_reference_at_step = counts == anchor_counts_;
      result_.step_off_counts = counts - anchor_counts_;
      result_.step_sliding = !sim_.stuck(e);
      result_.step_speed = std::fabs(v);
      result_.hand_at_step = carry_ == Carry::kOn;
      result_.band_left_s = band_left_t_ < 0.0 ? -1.0 : t - band_left_t_;
      result_.tau_step = pd_.telemetry(e).tau_pd;
      result_.tau_jump = result_.tau_step - applied_pd;
      result_.step_after_engage_s = t - pd_.engageTime();
      result_.t_release = t;
      result_.d_actual_deg = kRadToDeg * dev;
      t_release_ = t;
      counts_release_ = counts;
      clamped_release_ = pd_.clampedUpdates(e);
      for (int i = 0; i < kCanonicalDof; ++i) q_release_[i] = truth.q[i];
      history_.emplace_back(0.0, counts);
      return true;
    }
    if (!case_.step && phase_ == Phase::kRamp &&
        t >= pd_.engageTime() + elbow::kRampS + kHandStartS) {
      phase_ = Phase::kHand;
      t_hand_ = t;
      q_hand_ = q;
      goal_ = q_ref + case_.sign * case_.d_deg / kRadToDeg;
    }
    if (phase_ == Phase::kHand) {
      for (int i = 0; i < x7::gravity::kStopJoints; ++i) {
        if (i == e) continue;
        result_.hand_other_deg =
            std::max(result_.hand_other_deg,
                     kRadToDeg * std::fabs(truth.q[i] - q_engage_[i]));
      }
      if (!still) {
        still_since_ = -1.0;
      } else if (still_since_ < 0.0) {
        still_since_ = t;
      }
      const double held = t - (t_hand_ + kHandMoveS);
      const bool rest = still_since_ >= 0.0 &&
                        t - still_since_ >= kStillBeforeReleaseS - 1e-9;
      if ((held >= kHandHoldMinS && rest) || held >= kHandHoldMaxS) {
        // let go: no hand torque from this sample's step on (the case's
        // constant load, if any, stays)
        sim_.setDisturbance(e, -case_.sign * case_.load_nm);
        phase_ = Phase::kReturn;
        result_.rest_at_release = rest;
        result_.t_release = t;
        result_.d_actual_deg = kRadToDeg * dev;
        t_release_ = t;
        counts_release_ = counts;
        clamped_release_ = pd_.clampedUpdates(e);
        for (int i = 0; i < kCanonicalDof; ++i) q_release_[i] = truth.q[i];
        history_.emplace_back(0.0, counts);
        return true;
      }
      const double u = std::min(1.0, (t - t_hand_) / kHandMoveS);
      const double s = u * u * u * (10.0 + u * (-15.0 + 6.0 * u));
      const double target = q_hand_ + (goal_ - q_hand_) * s;
      sim_.setDisturbance(e, -applied_pd + kHandStiffness * (target - q) -
                                 hand_damping_ * v);
      return true;
    }
    if (phase_ != Phase::kReturn) return true;

    const double since = t - t_release_;
    ++result_.samples;
    result_.overshoot_deg =
        std::max(result_.overshoot_deg, -kRadToDeg * dev);
    result_.peak_speed = std::max(result_.peak_speed, std::fabs(v));
    if (std::labs(counts - counts_release_) > kMovedCounts) {
      result_.moved = true;
    }
    result_.enc_moved =
        std::max(result_.enc_moved, std::labs(counts - counts_release_));
    result_.true_moved =
        std::max(result_.true_moved, std::fabs(q - q_release_[e]));
    // toward the reference = against the push
    if (since <= kStartWindowS + 1e-9 &&
        -push_ * (counts - counts_release_) > kMovedCounts) {
      result_.started = true;
    }
    for (int i = 0; i < x7::gravity::kStopJoints; ++i) {
      if (i == e) continue;
      const double d = kRadToDeg * std::fabs(truth.q[i] - q_release_[i]);
      if (d > result_.other_deg) {
        result_.other_deg = d;
        result_.other_joint = i;
      }
    }
    history_.emplace_back(since, counts);
    if (since >= kAfterReleaseS - kRestTailS && !sim_.stuck(e)) {
      tail_still_ = false;
    }
    if (since < kAfterReleaseS - 1e-9) return true;
    // the end: 4 s after the release
    result_.residual_deg = kRadToDeg * dev;
    result_.rest_end = tail_still_;
    result_.clamped = pd_.clampedUpdates(e) - clamped_release_;
    for (auto it = history_.rbegin(); it != history_.rend(); ++it) {
      if (std::labs(it->second - counts) > kMovedCounts) {
        result_.settle_s = it->first;
        break;
      }
    }
    for (int w = 0; w < kEstWindows; ++w) {
      result_.est_speed[w] =
          encoderSpeed(history_, kEstWindowsS[w], kAfterReleaseS);
    }
    for (int i = 0; i < x7::gravity::kStopJoints; ++i) {
      result_.stop_speed = std::max(result_.stop_speed, envelope_.maxSpeed(i));
    }
    result_.done = true;
    return false;
  }

  // The step mode's carry (FrictionCase::carry), once per sample from the
  // engaging one until the hand has let go: the hand's torque for this
  // sample's step, or none from it on.
  void carry(double t, double q, double v, bool still, double applied_pd) {
    const int e = elbow::kJoint;
    const double s = t - (pd_.engageTime() + case_.carry_from_s);
    if (s < 0.0) return;
    if (carry_ == Carry::kIdle) {
      carry_ = Carry::kOn;
      carry_q0_ = q;
    }
    double from = carry_q0_;
    double target = from;
    double leg_t0 = 0.0;
    bool legs_over = true;
    for (const FrictionCase::CarryLeg& leg : case_.carry) {
      const double to = pd_.anchor(e) + leg.counts * kPosLsb;
      if (s < leg_t0 + leg.s) {
        const double u = (s - leg_t0) / leg.s;
        const double blend = u * u * u * (10.0 + u * (-15.0 + 6.0 * u));
        target = from + (to - from) * blend;
        legs_over = false;
        break;
      }
      from = target = to;
      leg_t0 += leg.s;
    }
    if (legs_over) {
      if (!still) {
        carry_still_since_ = -1.0;
      } else if (carry_still_since_ < 0.0) {
        carry_still_since_ = t;
      }
      if (carry_still_since_ >= 0.0 &&
          t - carry_still_since_ >= kCarryStillS - 1e-9) {
        // let go: no hand torque from this sample's step on
        sim_.setDisturbance(e, -push_ * case_.load_nm);
        carry_ = Carry::kDone;
        result_.t_carry_release = t;
        return;
      }
    }
    sim_.setDisturbance(e, -push_ * case_.load_nm - applied_pd +
                               kCarryStiffness * (target - q) -
                               carry_damping_ * v);
  }

  // kWait: the step mode's, engaged and waiting for the step (no kHand)
  enum class Phase { kRamp, kHand, kWait, kReturn };
  enum class Carry { kIdle, kOn, kDone };

  SimArm& sim_;
  JointPd& pd_;
  const FrictionCase& case_;
  FrictionResult& result_;
  const double hand_damping_;   // [Nm s/rad]
  const double carry_damping_;  // [Nm s/rad]
  // the side of the reference the joint starts on: the push (the step
  // mode: against the step)
  const int push_;
  MotionEnvelope envelope_;
  Phase phase_ = Phase::kRamp;
  bool engage_asked_ = false;
  double last_tau_pd_ = 0.0;
  double q_engage_[kCanonicalDof] = {};
  double t_hand_ = 0.0, q_hand_ = 0.0, goal_ = 0.0;
  double still_since_ = -1.0;
  double t_release_ = 0.0;
  long counts_release_ = 0;
  std::uint64_t clamped_release_ = 0;
  double q_release_[kCanonicalDof] = {};
  bool tail_still_ = true;
  std::vector<std::pair<double, long>> history_;  // (since, counts)
  // the step mode
  long anchor_counts_ = 0;     // the anchor's reading [counts]
  double band_left_t_ = -1.0;  // the last reading out of the rest band
  Carry carry_ = Carry::kIdle;
  double carry_q0_ = 0.0;      // the elbow where the carry began
  double carry_still_since_ = -1.0;
};

FrictionResult runFriction(const FrictionCase& c) {
  SimArm::Options opt;
  opt.model_path = kModelPath;
  opt.initial_q8 = kFrictionPosture;
  opt.control_dt = 0.001;
  opt.reflected_inertia8.assign(kCanonicalDof, kOtherRotor);
  opt.reflected_inertia8[elbow::kJoint] = c.rotor;
  opt.numeric_damping_ratio8.assign(kCanonicalDof,
                                    opt.numeric_damping_ratio);
  opt.numeric_damping_ratio8[elbow::kJoint] = 0.0;
  opt.static_friction8 = kOtherStatic;
  opt.kinetic_friction8 = kOtherKinetic;
  opt.static_friction8[elbow::kJoint] = c.fs;
  opt.kinetic_friction8[elbow::kJoint] = c.ratio * c.fs;
  SimArm sim{opt};
  x7::LaggedArmOptions lag;
  lag.delay_cycles = 1;
  lag.first_passthrough = false;
  x7::LaggedArm lagged{sim, kVelTau, lag};
  ChainModel model{opt.model_path};
  JointMap map{model};
  JointPd pd{model, map};
  pd.setJoint(elbow::kJoint, c.kp, c.kd, c.cap);
  pd.setVelocityFilterTau(elbow::kVelocityFilterTau);
  pd.setRampTime(elbow::kRampS);
  pd.setDeferredEngage(true);

  FrictionResult r;
  REQUIRE(sim.setMode(ControlMode::Current));
  REQUIRE(sim.activate());
  FrictionProbe probe{sim, pd, c, r};
  RunReport report;
  const x7::RandomGaps frequent{20261130, 100.0, 1, 3};
  x7::GapArm robot(lagged, frequent);
  (void)rtctrl::arm::run(robot, pd, kFrictionRunCapS, &probe, &report,
                         rtctrl::arm::replyPaced1kHzPolicy());
  r.end = report.end;
  r.gaps = static_cast<int>(robot.gaps());
  return r;
}

// The scenario's preconditions, not its outcome.
void checkScenario(const FrictionCase& c, const FrictionResult& r) {
  INFO("kp " << c.kp << " kd " << c.kd << " cap " << c.cap << " Fs " << c.fs
             << " ratio " << c.ratio << " rotor " << c.rotor << " D "
             << c.sign * c.d_deg << ": " << rtctrl::arm::describe(r.end));
  CHECK(r.done);
  CHECK(r.rest_at_release);
  CHECK(std::fabs(r.d_actual_deg - c.d_deg) < 0.5);
}

void printFrictionScenario(const char* what) {
  ChainModel model{kModelPath};
  JointMap map{model};
  rtctrl::model::ZVector q8(kCanonicalDof);
  rtctrl::model::ZVector tau8(kCanonicalDof);
  std::printf(
      "\nelbow PD friction screen, %s. Exploratory: nothing is asserted "
      "about the outcome.\n",
      what);
  std::printf(
      "  posture: shoulder tilt %.2f rad, elbow %.2f rad, every other joint "
      "0. The elbow's gravity term at the elbow angle plus",
      kFrictionPosture[1], kFrictionPosture[elbow::kJoint]);
  for (double d : {-20.0, -10.0, 0.0, 10.0, 20.0}) {
    for (int i = 0; i < kCanonicalDof; ++i) q8[i] = kFrictionPosture[i];
    q8[elbow::kJoint] += d / kRadToDeg;
    model.gravityTorque(map, q8.get(), tau8.get());
    std::printf(" %+.0f deg: %.3f Nm;", d, tau8[elbow::kJoint]);
  }
  std::printf("\n");
  std::printf(
      "  elbow: simulator viscous damping ZERO; dry friction per run; PD "
      "with Kd %.2f Nm s/rad unless stated, velocity filter %.0f ms, gain "
      "ramp %.1f s, deferred engagement at %.1f s\n",
      kFrictionKd, 1e3 * elbow::kVelocityFilterTau, elbow::kRampS, kEngageS);
  std::printf("  other arm joints: static friction");
  for (int i = 0; i < x7::gravity::kStopJoints; ++i) {
    if (i != elbow::kJoint) std::printf(" j%d %.2f", i, kOtherStatic[i]);
  }
  std::printf(" Nm, kinetic");
  for (int i = 0; i < x7::gravity::kStopJoints; ++i) {
    if (i != elbow::kJoint) std::printf(" j%d %.2f", i, kOtherKinetic[i]);
  }
  std::printf(
      " Nm; simulator damping ratio 0.05; reflected inertia %.2f kg m^2\n",
      kOtherRotor);
  std::printf(
      "  loop: reply-paced 1 kHz, one cycle of command dead time, encoder "
      "in whole counts (%.3f mrad), missed ticks (one per 100 cycles on "
      "average, 1 to 3 ticks), no flicker\n",
      1e3 * kPosLsb);
  std::printf(
      "  hand: a torque on the elbow joint, %.0f Nm/rad and critical "
      "damping on the true position plus the applied PD torque as "
      "feedforward; target from the elbow to D from the reference over "
      "%.1f s (minimum jerk), held at least %.1f s and until every arm "
      "joint has been still for %.1f s, then zero in one sample; %.0f s "
      "follow\n",
      kHandStiffness, kHandMoveS, kHandHoldMinS, kStillBeforeReleaseS,
      kAfterReleaseS);
  std::printf(
      "  read: D + the elbow angle increases; residual + short of the "
      "reference, - past it; moved: encoder more than %ld counts from its "
      "reading at the release; started: more than that TOWARD the "
      "reference within %.1f s of the release; settle: the last sample "
      "more than %ld "
      "counts from the final reading [s after the release]; at rest: the "
      "elbow sticking over the last %.1f s; others: largest displacement "
      "of another arm joint after the release; capped: PD updates in which "
      "the cap acted, of all after the release; motion stop: where the "
      "app's stop would have ended the run (it ran as an observer only)\n",
      kMovedCounts, kStartWindowS, kMovedCounts, kRestTailS);
}

void printFriction(const FrictionCase& c, const FrictionResult& r) {
  char joint[16] = "-";  // no other joint moved at all
  if (r.other_joint >= 0) {
    std::snprintf(joint, sizeof joint, "j%d", r.other_joint);
  }
  char stop[96] = "";
  if (r.stop.kind != MotionEnvelope::Kind::kNone) {
    std::snprintf(stop, sizeof stop, " | motion stop: %s j%d %+.3f s",
                  x7::gravity::motionStopKindName(r.stop.kind), r.stop.joint,
                  r.stop.t - r.t_release);
  }
  std::printf(
      "fric kp %4.1f kd %.2f cap %.1f Fs %.2f Fk %.4f rotor %.3f D %+3.0f "
      "load %+.2f | release %.3f s at %+6.2f deg still %d others %.3f deg | moved %d "
      "started %d residual %+6.2f deg overshoot %5.2f deg peak %5.2f rad/s "
      "settle %5.3f s rest %d | others %6.3f deg %s | capped %4llu of "
      "%4llu%s%s\n",
      c.kp, c.kd, c.cap, c.fs, c.ratio * c.fs, c.rotor, c.sign * c.d_deg,
      c.load_nm, r.t_release, r.d_actual_deg, r.rest_at_release ? 1 : 0,
      r.hand_other_deg, r.moved ? 1 : 0, r.started ? 1 : 0, r.residual_deg,
      r.overshoot_deg, r.peak_speed, r.settle_s, r.rest_end ? 1 : 0,
      r.other_deg, joint,
      static_cast<unsigned long long>(r.clamped),
      static_cast<unsigned long long>(r.samples), stop,
      r.done ? "" : " | INCOMPLETE");
}

FrictionResult runAndPrint(const FrictionCase& c) {
  const FrictionResult r = runFriction(c);
  printFriction(c, r);
  checkScenario(c, r);
  return r;
}

// Worst cases over a set of runs.
struct FrictionSummary {
  int runs = 0;
  int not_started = 0;
  int not_at_rest = 0;     // at the end
  int stops = 0;           // the motion stop would have ended the run
  int invalid = 0;         // a precondition failed (see checkScenario)
  double res_lo = 0.0, res_hi = 0.0;  // [deg]
  double overshoot = 0.0;  // [deg]
  double peak = 0.0;       // [rad/s]
  double settle = 0.0;     // [s]
  double other = 0.0;      // [deg]
  int other_joint = -1;
  std::uint64_t clamped = 0;  // the largest count of one run

  void add(const FrictionCase& c, const FrictionResult& r) {
    if (runs == 0) res_lo = res_hi = r.residual_deg;
    ++runs;
    if (!r.moved) ++not_started;
    if (!r.rest_end) ++not_at_rest;
    if (r.stop.kind != MotionEnvelope::Kind::kNone) ++stops;
    if (!r.done || !r.rest_at_release ||
        !(std::fabs(r.d_actual_deg - c.d_deg) < 0.5)) {
      ++invalid;
    }
    res_lo = std::min(res_lo, r.residual_deg);
    res_hi = std::max(res_hi, r.residual_deg);
    overshoot = std::max(overshoot, r.overshoot_deg);
    peak = std::max(peak, r.peak_speed);
    settle = std::max(settle, r.settle_s);
    if (r.other_deg > other) {
      other = r.other_deg;
      other_joint = r.other_joint;
    }
    clamped = std::max(clamped, r.clamped);
  }

  void print(const char* label) const {
    char started[16];
    char joint[16] = "-";  // no other joint moved at all
    std::snprintf(started, sizeof started, "%d/%d", not_started, runs);
    if (other_joint >= 0) {
      std::snprintf(joint, sizeof joint, "j%d", other_joint);
    }
    std::printf(
        "%s | %7s %+8.2f %+8.2f %9.2f %7.2f %7.3f %7.3f %5s %7d %7llu %7d%s\n",
        label, started, res_lo, res_hi, overshoot, peak, settle, other, joint,
        not_at_rest, static_cast<unsigned long long>(clamped), stops,
        invalid > 0 ? "  INVALID RUNS" : "");
  }
};

// The summary's two header lines, after the caller's own label columns.
void printSummaryColumns(const char* head1, const char* head2) {
  std::printf("%s | %7s %8s %8s %9s %7s %7s %7s %5s %7s %7s %7s\n", head1,
              "not", "residual", "residual", "overshoot", "peak", "settle",
              "others", "", "not at", "capped", "motion");
  std::printf("%s | %7s %8s %8s %9s %7s %7s %7s %5s %7s %7s %7s\n", head2,
              "started", "lowest", "highest", "[deg]", "[rad/s]", "[s]",
              "[deg]", "joint", "rest", "max", "stops");
}

void frictionGrid(double kp) {
  char what[64];
  std::snprintf(what, sizeof what, "the grid at Kp %.1f", kp);
  printFrictionScenario(what);
  struct Row {
    double d_deg, cap;
    FrictionSummary s;
  };
  std::vector<Row> rows;
  for (double d_deg : kDisplacementsDeg) {
    for (double cap : kFrictionCaps) {
      Row row{d_deg, cap, {}};
      for (double fs : kBreakaways) {
        for (double ratio : kSlidingRatios) {
          for (double rotor : kRotors) {
            for (int sign : kSigns) {
              FrictionCase c;
              c.kp = kp;
              c.cap = cap;
              c.fs = fs;
              c.ratio = ratio;
              c.rotor = rotor;
              c.d_deg = d_deg;
              c.sign = sign;
              row.s.add(c, runAndPrint(c));
            }
          }
        }
      }
      rows.push_back(row);
    }
  }
  std::printf(
      "\ntable (a), Kp %.1f, Kd %.2f: per (D, Kp, cap), worst over the "
      "elbow's static friction (0.4, 0.65, 0.9 Nm), sliding ratio (1.0, "
      "0.75, 0.5), rotor inertia (0.005, 0.02, 0.05 kg m^2) and both "
      "directions: 54 runs a row; residual, overshoot and others in "
      "degrees, settle in seconds after the release, capped in PD "
      "updates\n",
      kp, kFrictionKd);
  char head1[64];
  char head2[64];
  std::snprintf(head1, sizeof head1, "%7s %8s %5s", "D", "Kp", "cap");
  std::snprintf(head2, sizeof head2, "%7s %8s %5s", "[deg]", "[Nm/rad]",
                "[Nm]");
  printSummaryColumns(head1, head2);
  for (const Row& row : rows) {
    char label[64];
    std::snprintf(label, sizeof label, "%7.0f %8.1f %5.1f", row.d_deg, kp,
                  row.cap);
    row.s.print(label);
  }
}

}  // namespace

// Table (a): the grid, one case per Kp so that they can run in parallel
// processes.
TEST_CASE("elbow PD friction screen: the grid at Kp 1.5",
          "[.][elbow_pd_friction]") {
  frictionGrid(1.5);
}
TEST_CASE("elbow PD friction screen: the grid at Kp 3",
          "[.][elbow_pd_friction]") {
  frictionGrid(3.0);
}
TEST_CASE("elbow PD friction screen: the grid at Kp 5",
          "[.][elbow_pd_friction]") {
  frictionGrid(5.0);
}
TEST_CASE("elbow PD friction screen: the grid at Kp 8",
          "[.][elbow_pd_friction]") {
  frictionGrid(8.0);
}
TEST_CASE("elbow PD friction screen: the grid at Kp 12",
          "[.][elbow_pd_friction]") {
  frictionGrid(12.0);
}
TEST_CASE("elbow PD friction screen: the grid at Kp 17",
          "[.][elbow_pd_friction]") {
  frictionGrid(17.0);
}
TEST_CASE("elbow PD friction screen: the grid at Kp 25",
          "[.][elbow_pd_friction]") {
  frictionGrid(25.0);
}

// Table (b): the candidates at D = 10 degrees, per friction, worst over the
// rotor inertia and the direction (the same runs as in the grid).
TEST_CASE("elbow PD friction screen: the candidates at D 10",
          "[.][elbow_pd_friction]") {
  printFrictionScenario("the candidates at D 10");
  struct Gain {
    double kp, cap;
  };
  struct Row {
    Gain g;
    double fs, ratio;
    FrictionSummary s;
  };
  std::vector<Row> rows;
  for (const Gain& g : {Gain{8.0, 1.0}, Gain{12.0, 1.0}, Gain{17.0, 1.0},
                        Gain{12.0, 1.2}}) {
    for (double fs : kBreakaways) {
      for (double ratio : kSlidingRatios) {
        Row row{g, fs, ratio, {}};
        for (double rotor : kRotors) {
          for (int sign : kSigns) {
            FrictionCase c;
            c.kp = g.kp;
            c.cap = g.cap;
            c.fs = fs;
            c.ratio = ratio;
            c.rotor = rotor;
            c.d_deg = 10.0;
            c.sign = sign;
            row.s.add(c, runAndPrint(c));
          }
        }
        rows.push_back(row);
      }
    }
  }
  std::printf(
      "\ntable (b): the candidates, D 10 deg, Kd %.2f: per (static "
      "friction, sliding ratio), worst over the rotor inertia (0.005, 0.02, "
      "0.05 kg m^2) and both directions: 6 runs a row\n",
      kFrictionKd);
  char head1[64];
  char head2[64];
  std::snprintf(head1, sizeof head1, "%8s %5s %7s %7s", "Kp", "cap",
                "static", "sliding");
  std::snprintf(head2, sizeof head2, "%8s %5s %7s %7s", "[Nm/rad]", "[Nm]",
                "[Nm]", "ratio");
  printSummaryColumns(head1, head2);
  for (const Row& row : rows) {
    char label[64];
    std::snprintf(label, sizeof label, "%8.1f %5.1f %7.2f %7.2f", row.g.kp,
                  row.g.cap, row.fs, row.ratio);
    row.s.print(label);
  }
}

// Candidate A (8 Nm/rad, cap 1.0 Nm) from 10 degrees, where the screen's
// assumptions are varied (reviewer, 2026-12-03): sliding friction down to a
// tenth of the breakaway level, and a constant load of 0.12 Nm on the elbow
// from the release on, toward the reference or against it. The lightest
// rotor inertia of the screen. Exploratory; nothing is asserted about the
// outcome.
TEST_CASE("elbow PD friction screen: candidate A release sensitivity",
          "[.][elbow_pd_friction]") {
  printFrictionScenario("candidate A release sensitivity");
  for (double fs : {0.4, 0.9}) {
    for (double ratio : {0.5, 0.1}) {
      for (double load : {0.0, 0.12, -0.12}) {
        for (int sign : kSigns) {
          FrictionCase c;
          c.kp = 8.0;
          c.cap = 1.0;
          c.fs = fs;
          c.ratio = ratio;
          c.rotor = kRotors[0];
          c.d_deg = 10.0;
          c.sign = sign;
          c.load_nm = load;
          runAndPrint(c);
        }
      }
    }
  }
}

// What damping the return's speed would need: Kd beyond the ripple and
// flexible-mode limits of Part 1 and 2, at one candidate.
// (No commas in the name: a Catch2 filter splits there.)
TEST_CASE("elbow PD friction screen: the damping gain at Kp 12 and cap 1.0 "
          "for D 10",
          "[.][elbow_pd_friction]") {
  printFrictionScenario(
      "the damping gain at Kp 12, cap 1.0, D 10 (Kd above 0.25 is outside "
      "the ripple and flexible-mode limits; this shows only what damping "
      "the speed would need)");
  struct Row {
    double kd, fs, ratio;  // fs < 0: every friction
    FrictionSummary s;
  };
  std::vector<Row> rows;
  for (double kd : {0.25, 0.4, 0.6, 0.8, 1.0}) {
    Row all{kd, -1.0, -1.0, {}};
    std::vector<Row> per;
    for (double fs : kBreakaways) {
      for (double ratio : kSlidingRatios) {
        Row row{kd, fs, ratio, {}};
        for (double rotor : kRotors) {
          for (int sign : kSigns) {
            FrictionCase c;
            c.kp = 12.0;
            c.kd = kd;
            c.cap = 1.0;
            c.fs = fs;
            c.ratio = ratio;
            c.rotor = rotor;
            c.d_deg = 10.0;
            c.sign = sign;
            const FrictionResult r = runAndPrint(c);
            row.s.add(c, r);
            all.s.add(c, r);
          }
        }
        per.push_back(row);
      }
    }
    rows.push_back(all);
    rows.insert(rows.end(), per.begin(), per.end());
  }
  std::printf(
      "\nthe damping gain at Kp 12, cap 1.0, D 10 deg: worst over the "
      "static friction, sliding ratio, rotor inertia (0.005, 0.02, 0.05 kg "
      "m^2) and both directions (\"all\", 54 runs), then per friction (6 "
      "runs a row)\n");
  char head1[64];
  char head2[64];
  std::snprintf(head1, sizeof head1, "%10s %7s %7s", "Kd", "static",
                "sliding");
  std::snprintf(head2, sizeof head2, "%10s %7s %7s", "[Nm s/rad]", "[Nm]",
                "ratio");
  printSummaryColumns(head1, head2);
  for (const Row& row : rows) {
    char label[64];
    if (row.fs < 0.0) {
      std::snprintf(label, sizeof label, "%10.2f %7s %7s", row.kd, "all",
                    "all");
    } else {
      std::snprintf(label, sizeof label, "%10.2f %7.2f %7.2f", row.kd, row.fs,
                    row.ratio);
    }
    row.s.print(label);
  }
}

// --------------------------------------- stiffer candidates (hidden)
//
// Part 4: an EXPLORATORY repeat of the acceptance checks of Parts 1 and 2
// at the two stiffer settings the owner chose after the friction screen,
// with the present top level beside them for comparison:
//   top: Kp 1.5 Nm/rad, Kd 0.25 Nm s/rad, cap 0.5 Nm (the ladder's level 3)
//   A:   Kp 8,          Kd 0.25,          cap 1.0 Nm (the first choice)
//   B:   Kp 12,         Kd 0.25,          cap 1.0 Nm
// Nothing is asserted about the outcome. The checks are the scenario's own
// preconditions only: the loop ran (a rigid run ended by completing or by
// the motion stop, never by a read, write or timing failure; a flexible
// run completed) and missed feedback ticks occurred. Each case prints a
// line per run and then tables: per criterion of the regular case (its
// threshold quoted from that case), per gain set, the range of the figure
// over the runs and how many runs meet the criterion. Rows marked "info"
// have no criterion in the regular case.
//
// runCase fixes the cap at elbow::kTorqueCapNm and has no friction, so
// runCandidate is a parameterised copy of it: it takes the cap and dry
// friction on the elbow alone (set as in Part 3; the other joints float
// without friction, as in Part 1), and wraps Probe in an observer that
// also times the ringing after the release. Probe, print, runFlex,
// flexKdBound and the flexible print are reused unchanged.
//
// MEMORY: as in Part 3, run one case per process, by its name; with a
// zeda older than the pinned one also under a memory cap: systemd-run
// --user --scope -q -p MemoryMax=16G -p MemorySwapMax=0
// ./build/tests/integration_tests "<the case's name>". The largest case
// here is 108 runs, about 1.1 GiB with such a library.
namespace {

struct Gains {
  const char* name;
  double kp;   // [Nm/rad]
  double kd;   // [Nm s/rad]
  double cap;  // [Nm]
};
constexpr Gains kCandidateGains[] = {
    {"top", elbow::kLevels[elbow::kLevelCount - 1].kp,
     elbow::kLevels[elbow::kLevelCount - 1].kd, elbow::kTorqueCapNm},
    {"A", 8.0, 0.25, 1.0},
    {"B", 12.0, 0.25, 1.0}};
constexpr int kGainSets = 3;
constexpr double kHoldLoadNm = 0.15;           // the regular hold case's load
constexpr double kTwoCounts = 2.05 * kPosLsb;  // the regular rest band [rad]
constexpr double kCandidateRatios[] = {1.0, 0.5};  // kinetic over static

std::string gainLabel(const char* prefix, const Gains& g, double scale) {
  char buf[64];
  std::snprintf(buf, sizeof buf, "%s%s Kp %g Kd %g cap %g", prefix, g.name,
                scale * g.kp, scale * g.kd, g.cap);
  return buf;
}

std::vector<std::string> gainColumns(const char* prefix = "",
                                     double scale = 1.0) {
  std::vector<std::string> columns;
  for (const Gains& g : kCandidateGains) {
    columns.push_back(gainLabel(prefix, g, scale));
  }
  return columns;
}

// Dry friction on the elbow alone [Nm]; a static level of 0 = no friction
// on any joint (Part 1's arithmetic).
struct ElbowFriction {
  double fs = 0.0;
  double fk = 0.0;
};

// The elbow's static levels of Part 3, sliding at 1.0 and 0.5 times them.
std::vector<ElbowFriction> candidateFrictions() {
  std::vector<ElbowFriction> out;
  for (double fs : kBreakaways) {
    for (double ratio : kCandidateRatios) out.push_back({fs, ratio * fs});
  }
  return out;
}

// The ringing after the release of the load, on the TRUE elbow position
// against the reference, with the regular cases' band of two counts.
struct Ring {
  double t_release = -1.0;   // [s] the unloading sample; -1 = never reached
  double last_out_s = -1.0;  // [s after the release] the last sample with
                             // the error at or beyond two counts (the time
                             // to rest within two counts); -1 = none
  int swings = 0;            // times the error changed side beyond the band
  double peak_speed = 0.0;   // [rad/s] largest |dq| of the elbow after it
  // Part 5's return measures, as in Part 3 (the push is the load's
  // direction; the encoder is the reading the PD sees):
  bool started = false;      // C1, FrictionResult::started's definition
  double settle_s = 0.0;     // [s after the release] the last sample with
                             // the encoder more than kMovedCounts counts
                             // from its final reading (0 when never)
  bool rest_end = false;     // sticking over the run's last kRestTailS
  bool rest_loaded = false;  // sticking over the last kRestTailS before
                             // the release (under the load)
  double residual = 0.0;     // [rad] push x (q - q_ref) at the end: +
                             // short of the reference, - past it
};

struct CandidateProbe : CycleObserver {
  CandidateProbe(SimArm& sim, JointPd& pd, const Case& c, Result& r,
                 Ring& ring, HoldMeter* hold = nullptr)
      : inner(sim, pd, c, r), sim_(sim), pd_(pd), ring_(ring), hold_(hold) {
    history_.reserve(static_cast<std::size_t>(c.duration / 0.001) + 16);
  }

  bool observe(double t, const JointState& state, const CommandSnapshot& cmds,
               const JointCommand& cmd,
               const CommandReceipt& receipt) override {
    const int j = elbow::kJoint;
    // under the load (this sample included when it is the unloading one:
    // its state is still the loaded motion's)
    if (inner.loaded_ && !inner.unloaded_ &&
        t >= inner.case_.load_end - kRestTailS) {
      ++loaded_tail_n_;
      if (!sim_.stuck(j)) loaded_tail_still_ = false;
    }
    const bool go_on = inner.observe(t, state, cmds, cmd, receipt);
    if (hold_ != nullptr && pd_.engaged()) {
      hold_->add(t, state.q[j], pd_.telemetry(j).q_ref,
                 pd_.telemetry(j).tau_pd);
    }
    if (!inner.unloaded_) return go_on;
    JointState truth;
    if (!sim_.readState(truth)) return go_on;
    const long counts = std::lround(state.q[j] / kPosLsb);
    if (ring_.t_release < 0.0) {
      ring_.t_release = t;
      counts_release_ = counts;
    }
    const double e =
        pd_.telemetry(elbow::kJoint).q_ref - truth.q[elbow::kJoint];
    const int side = e >= kTwoCounts ? 1 : (e <= -kTwoCounts ? -1 : 0);
    if (side != 0) {
      ring_.last_out_s = t - ring_.t_release;
      if (side_ != 0 && side != side_) ++ring_.swings;
      side_ = side;
    }
    ring_.peak_speed =
        std::max(ring_.peak_speed, std::fabs(truth.dq[elbow::kJoint]));
    // Part 5's return measures
    const double since = t - ring_.t_release;
    const long push = inner.case_.load > 0.0 ? 1 : -1;
    if (since <= kStartWindowS + 1e-9 &&
        -push * (counts - counts_release_) > kMovedCounts) {
      ring_.started = true;
    }
    ring_.residual = -static_cast<double>(push) * e;
    history_.emplace_back(since, counts);
    if (t >= inner.case_.duration - kRestTailS) {
      ++tail_n_;
      if (!sim_.stuck(j)) tail_still_ = false;
    }
    return go_on;
  }

  // After the run: the settling time and the rest flags.
  void finish() {
    ring_.rest_loaded = loaded_tail_n_ > 0 && loaded_tail_still_;
    ring_.rest_end = tail_n_ > 0 && tail_still_;
    if (history_.empty()) return;
    const long final_counts = history_.back().second;
    for (auto it = history_.rbegin(); it != history_.rend(); ++it) {
      if (std::labs(it->second - final_counts) > kMovedCounts) {
        ring_.settle_s = it->first;
        break;
      }
    }
  }

  Probe inner;
  SimArm& sim_;
  JointPd& pd_;
  Ring& ring_;
  HoldMeter* hold_;  // Part 5's hold measures, when given
  int side_ = 0;
  long counts_release_ = 0;
  int loaded_tail_n_ = 0;
  bool loaded_tail_still_ = true;
  int tail_n_ = 0;
  bool tail_still_ = true;
  std::vector<std::pair<double, long>> history_;  // (since, counts)
};

// runCase with the cap and the elbow's dry friction as parameters, and the
// ringing measured; otherwise the same setup line for line. `hold`, when
// given, is fed every engaged sample (Part 5).
Result runCandidate(const Case& c, double cap, const ElbowFriction& f,
                    Ring* ring_out = nullptr, HoldMeter* hold = nullptr) {
  SimArm::Options opt;
  opt.model_path = kModelPath;
  opt.initial_q8 = posture(c.posture);
  opt.control_dt = 0.001;
  opt.reflected_inertia8.assign(kCanonicalDof, c.others);
  opt.reflected_inertia8[elbow::kJoint] = c.rotor;
  opt.numeric_damping_ratio8.assign(kCanonicalDof,
                                    opt.numeric_damping_ratio);
  opt.numeric_damping_ratio8[elbow::kJoint] = c.damping;
  if (f.fs > 0.0) {
    opt.static_friction8.assign(kCanonicalDof, 0.0);
    opt.kinetic_friction8.assign(kCanonicalDof, 0.0);
    opt.static_friction8[elbow::kJoint] = f.fs;
    opt.kinetic_friction8[elbow::kJoint] = f.fk;
  }
  SimArm sim{opt};
  x7::LaggedArmOptions lag;
  lag.delay_cycles = c.delay_cycles;
  lag.first_passthrough = false;
  lag.pos_flicker = c.flicker;
  x7::LaggedArm lagged{sim, kVelTau, lag};
  ChainModel model{opt.model_path};
  JointMap map{model};
  JointPd pd{model, map};
  pd.setJoint(elbow::kJoint, c.kp, c.kd, cap);
  pd.setVelocityFilterTau(elbow::kVelocityFilterTau);
  applyEstimator(pd, c.hysteresis);
  pd.setRampTime(elbow::kRampS);
  pd.setDeferredEngage(true);

  Result r;
  Ring ring;
  REQUIRE(sim.setMode(ControlMode::Current));
  REQUIRE(sim.activate());
  CandidateProbe probe{sim, pd, c, r, ring, hold};
  RunReport report;
  const x7::RandomGaps frequent{20261130, 100.0, 1, 3};
  if (c.gaps) {
    x7::GapArm robot(lagged, frequent);
    r.ran = rtctrl::arm::run(robot, pd, c.duration, &probe, &report,
                             rtctrl::arm::replyPaced1kHzPolicy());
    r.gaps = static_cast<int>(robot.gaps());
  } else {
    r.ran = rtctrl::arm::run(lagged, pd, c.duration, &probe, &report,
                             rtctrl::arm::replyPaced1kHzPolicy());
  }
  r.end = report.end;
  r.clamped = pd.clampedUpdates(elbow::kJoint);
  probe.finish();
  if (ring_out != nullptr) *ring_out = ring;
  return r;
}

// The scenario's preconditions, not its outcome: the loop ran (the run
// ended by completing or by the motion stop, never by a read, write or
// timing failure) and missed feedback ticks occurred.
void checkLoop(const Result& r) {
  INFO("run end: " << rtctrl::arm::describe(r.end));
  const bool by_stop = r.end == RunEnd::kObserverVeto &&
                       r.stop.kind != MotionEnvelope::Kind::kNone;
  CHECK((r.end == RunEnd::kCompleted || by_stop));
  CHECK(r.gaps > 0);
}

void printCandidateRun(const Gains& g, const ElbowFriction& f,
                       const Result& r, const Ring* ring) {
  std::printf(
      "    set %s cap %.1f Nm, elbow friction static %.2f kinetic %.3f Nm, "
      "%s, %d missed ticks",
      g.name, g.cap, f.fs, f.fk, rtctrl::arm::describe(r.end), r.gaps);
  if (ring != nullptr && ring->t_release >= 0.0) {
    std::printf(
        " | after the release at %.3f s: last beyond two counts %.3f s "
        "later, %d swings past the reference, peak speed %.3f rad/s",
        ring->t_release, ring->last_out_s, ring->swings, ring->peak_speed);
  }
  std::printf("\n");
}

void printCandidateScenario(const char* what, bool rigid) {
  std::printf(
      "\nelbow PD candidates, %s. Exploratory: nothing is asserted about "
      "the outcome; each figure stands beside the regular case's "
      "criterion.\n",
      what);
  std::printf("  gain sets:");
  for (const Gains& g : kCandidateGains) {
    std::printf(" %s Kp %g Nm/rad, Kd %g Nm s/rad, cap %g Nm;", g.name, g.kp,
                g.kd, g.cap);
  }
  std::printf("\n");
  if (rigid) {
    std::printf(
        "  as in Part 1: posture 0 unless stated, the elbow's simulator "
        "damping ZERO, the other joints' at the default ratio (0.05) and "
        "without friction, reply-paced 1 kHz, one cycle of command dead "
        "time unless stated, the encoder in whole counts, missed ticks, "
        "velocity estimate %.0f ms, gain ramp %.1f s, deferred engagement "
        "at %.1f s, the motion stop running (it ends the run)\n",
        1e3 * elbow::kVelocityFilterTau, elbow::kRampS, kEngageS);
  }
  std::printf(
      "  read: lo..hi = the range of the figure over the runs; m/n met = "
      "runs that meet the regular case's criterion; info = no criterion; "
      "two counts = 2.05 x %.4f mrad = %.3f mrad; time to rest -1 = never "
      "beyond two counts after the release\n",
      1e3 * kPosLsb, 1e3 * kTwoCounts);
}

// Per criterion of a regular case (a row) and per gain set (a column):
// the range of the figure over the runs and how many runs meet it.
class Summary {
 public:
  explicit Summary(std::vector<std::string> columns)
      : columns_(std::move(columns)) {}

  // a figure with the regular case's criterion
  void add(const char* row, int column, double value, bool meets) {
    record(row, column, true, value, true, meets);
  }
  // a figure without a criterion
  void info(const char* row, int column, double value) {
    record(row, column, true, value, false, false);
  }
  // a criterion without a figure
  void flag(const char* row, int column, bool meets) {
    record(row, column, false, 0.0, true, meets);
  }

  void print(const char* title) const {
    std::printf("\n%s\n", title);
    std::printf("  %-58s", "criterion of the regular case [unit]");
    for (const std::string& c : columns_) std::printf(" | %-27s", c.c_str());
    std::printf("\n");
    for (const Row& row : rows_) {
      std::printf("  %-58s", row.label.c_str());
      for (const Cell& cell : row.cells) {
        char figure[48] = "";
        char text[80] = "-";
        if (cell.runs > 0) {
          if (cell.has_value && cell.lo == cell.hi) {
            std::snprintf(figure, sizeof figure, "%.4g", cell.lo);
          } else if (cell.has_value) {
            std::snprintf(figure, sizeof figure, "%.4g..%.4g", cell.lo,
                          cell.hi);
          }
          if (row.criterion) {
            std::snprintf(text, sizeof text, "%s%s%d/%d met", figure,
                          figure[0] != '\0' ? "  " : "", cell.met,
                          cell.runs);
          } else {
            std::snprintf(text, sizeof text, "%s info", figure);
          }
        }
        std::printf(" | %-27s", text);
      }
      std::printf("\n");
    }
  }

 private:
  struct Cell {
    int runs = 0;
    int met = 0;
    bool has_value = false;
    double lo = 0.0;
    double hi = 0.0;
  };
  struct Row {
    std::string label;
    bool criterion = false;
    std::vector<Cell> cells;
  };

  void record(const char* label, int column, bool has_value, double value,
              bool criterion, bool meets) {
    Row* row = nullptr;
    for (Row& r : rows_) {
      if (r.label == label) row = &r;
    }
    if (row == nullptr) {
      rows_.push_back({label, criterion, std::vector<Cell>(columns_.size())});
      row = &rows_.back();
    }
    Cell& cell = row->cells.at(static_cast<std::size_t>(column));
    ++cell.runs;
    if (meets) ++cell.met;
    if (!has_value) return;
    if (!cell.has_value) {
      cell.lo = cell.hi = value;
      cell.has_value = true;
    } else {
      cell.lo = std::min(cell.lo, value);
      cell.hi = std::max(cell.hi, value);
    }
  }

  std::vector<std::string> columns_;
  std::vector<Row> rows_;
};

// The regular hold case's criteria (with `margin`, the subset the regular
// dead-time case checks), and the ringing after the release.
void addHold(Summary& s, int col, const Case& c, const Result& r,
             const Ring& ring, bool margin) {
  const double expected = c.load / c.kp;  // [rad]
  s.flag("run completed", col, r.end == RunEnd::kCompleted);
  s.flag("no motion stop", col, r.stop.kind == MotionEnvelope::Kind::kNone);
  if (!margin) {
    s.add("missed ticks > 20", col, r.gaps, r.gaps > 20);
    s.add("capped PD updates == 0", col, static_cast<double>(r.clamped),
          r.clamped == 0);
    s.add("deflection / (load / Kp) within 0.90..1.10", col,
          -r.error_loaded / expected,
          std::fabs(-r.error_loaded - expected) <= 0.10 * expected);
  }
  s.info("deflection under the load [mrad]", col, -1e3 * r.error_loaded);
  s.info("deflection under the load [counts]", col,
         -r.error_loaded / kPosLsb);
  s.add("overshoot / (load / Kp) < 0.45", col, r.overshoot / expected,
        r.overshoot < 0.45 * expected);
  s.add("final |error| [mrad] < 2.05 counts (3.145 mrad)", col,
        1e3 * r.final_error, r.final_error < kTwoCounts);
  s.add("q peak-to-peak over the last 0.5 s [mrad] < 3.145", col,
        1e3 * r.settle_ripple, r.settle_ripple < kTwoCounts);
  s.flag("rests within two counts after 6 s (both rows above)", col,
         r.final_error < kTwoCounts && r.settle_ripple < kTwoCounts);
  if (ring.t_release >= 0.0) {
    s.info("time to rest within two counts [s after release]", col,
           ring.last_out_s);
    s.info("swings past the reference beyond two counts", col,
           ring.swings);
    s.info("peak elbow speed after the release [rad/s]", col,
           ring.peak_speed);
  }
  if (!margin) {
    s.add("floating joints' peak [rad] < 0.1", col, r.max_other_peak,
          r.max_other_peak < 0.1);
    s.add("motion stop's largest displacement [deg] < 30", col,
          kRadToDeg * r.env_max_displacement,
          r.env_max_displacement < x7::gravity::kStopDisplacementRad);
    s.add("motion stop's largest speed [rad/s] < 2", col, r.env_max_speed,
          r.env_max_speed < x7::gravity::kStopSpeedRadS);
  }
}

// The rigid joint without friction, by formula: the ladder case's damping
// ratio and ripple budget, and how long the ringing should last.
void printAnalytic() {
  std::printf(
      "  analytic, the rigid joint without friction, J = %.3f kg m^2 of "
      "link inertia + the rotor's: zeta = Kd / (2 sqrt(Kp J)) (the ladder "
      "case asks 0.33 to 1.0); f_n = sqrt(Kp / J) / (2 pi); the ringing's "
      "envelope time constant 2 J / Kd, and the time it takes to shrink "
      "from the load's deflection to two counts; one count through the "
      "velocity estimate gives Kd x %.3f rad/s (the ladder case asks at "
      "most %.2f Nm)\n",
      kElbowLinkInertia, kCountPulse, kRippleBudgetNm);
  for (const Gains& g : kCandidateGains) {
    for (double rotor : kRotors) {
      const double j = kElbowLinkInertia + rotor;
      const double zeta = g.kd / (2.0 * std::sqrt(g.kp * j));
      const double wn = std::sqrt(g.kp / j);
      const double tau = 2.0 * j / g.kd;
      const double deflection = kHoldLoadNm / g.kp;
      std::printf(
          "    %-3s Kp %4.1f Kd %.2f rotor %.3f: zeta %.3f (%s 0.33..1.0), "
          "f_n %.2f Hz, damped %.2f Hz, envelope %.3f s, %.2f s from %.1f "
          "mrad (%.1f counts) to two counts; pulse per count %.3f Nm (%s "
          "%.2f)\n",
          g.name, g.kp, g.kd, rotor, zeta,
          zeta >= 0.33 && zeta <= 1.0 ? "inside" : "outside",
          wn / (2.0 * M_PI),
          wn * std::sqrt(std::max(0.0, 1.0 - zeta * zeta)) / (2.0 * M_PI),
          tau, tau * std::log(std::max(1.0, deflection / kTwoCounts)),
          1e3 * deflection, deflection / kPosLsb, g.kd * kCountPulse,
          g.kd * kCountPulse <= kRippleBudgetNm ? "within" : "beyond",
          kRippleBudgetNm);
    }
  }
}

// The regular hold case's setting at one gain set (times `scale`).
Case holdCase(const Gains& g, double scale, double rotor, double others,
              int delay) {
  Case c;
  c.kp = scale * g.kp;
  c.kd = scale * g.kd;
  c.rotor = rotor;
  c.others = others;
  c.damping = 0.0;
  c.delay_cycles = delay;
  c.load = kHoldLoadNm;
  return c;
}

// One hold-and-release run: run, print, check the preconditions, tabulate.
void runHold(Summary& s, int col, const Gains& g, const Case& c,
             const ElbowFriction& f, bool margin, const char* what) {
  Ring ring;
  const Result r = runCandidate(c, g.cap, f, &ring);
  print(what, c, r);
  printCandidateRun(g, f, r, &ring);
  checkLoop(r);
  addHold(s, col, c, r, ring, margin);
}

}  // namespace

TEST_CASE("elbow PD candidates: check 1 the rigid hold and release",
          "[.][elbow_pd_candidate]") {
  printCandidateScenario(
      "check 1: the rigid hold against 0.15 Nm for 3 s, then released, "
      "without friction (the regular hold case: every rotor inertia, the "
      "other joints' inertia 0.05 and 0.005)",
      true);
  printAnalytic();
  Summary s{gainColumns()};
  for (double others : {0.05, 0.005}) {
    for (double rotor : kRotors) {
      for (int i = 0; i < kGainSets; ++i) {
        const Gains& g = kCandidateGains[i];
        runHold(s, i, g, holdCase(g, 1.0, rotor, others, 1), {}, false,
                "hold+load");
      }
    }
  }
  s.print(
      "check 1 table: the rigid hold and release without friction, over "
      "the rotor inertia (0.005, 0.02, 0.05 kg m^2) and the other joints' "
      "(0.05, 0.005): 6 runs a column");
}

TEST_CASE("elbow PD candidates: check 2 the hold and release with dry "
          "friction",
          "[.][elbow_pd_candidate]") {
  printCandidateScenario(
      "check 2: check 1 with dry friction on the elbow alone (static 0.4, "
      "0.65, 0.9 Nm; kinetic 1.0 and 0.5 times it); the 0.15 Nm load of "
      "the regular case is kept",
      true);
  for (const ElbowFriction& f : candidateFrictions()) {
    Summary s{gainColumns()};
    for (double others : {0.05, 0.005}) {
      for (double rotor : kRotors) {
        for (int i = 0; i < kGainSets; ++i) {
          const Gains& g = kCandidateGains[i];
          runHold(s, i, g, holdCase(g, 1.0, rotor, others, 1), f, false,
                  "hold+fric");
        }
      }
    }
    char title[200];
    std::snprintf(
        title, sizeof title,
        "check 2 table: the hold and release with the elbow's static "
        "friction %.2f Nm and kinetic %.3f Nm, over the rotor inertia and "
        "the other joints' inertia: 6 runs a column",
        f.fs, f.fk);
    s.print(title);
  }
}

TEST_CASE("elbow PD candidates: check 3 encoder flicker",
          "[.][elbow_pd_candidate]") {
  printCandidateScenario(
      "check 3: a hands-off hold for 4 s with encoder flicker 0.5 (the "
      "regular flicker case: a coin toss on every reading, rotor 0.02 kg "
      "m^2), without friction and with the elbow's dry friction of check 2",
      true);
  std::printf(
      "  the regular case's reference: the wrist's level 3 (Kd 0.25, which "
      "ran cleanly on the arm) gives 0.20 Nm peak and 0.068 Nm standard "
      "deviation in the same simulation (joint_pd_1khz_sim_test, quoted "
      "from the regular case)\n");
  std::vector<ElbowFriction> frictions{ElbowFriction{}};
  for (const ElbowFriction& f : candidateFrictions()) frictions.push_back(f);
  for (const ElbowFriction& f : frictions) {
    Summary s{gainColumns()};
    for (int i = 0; i < kGainSets; ++i) {
      const Gains& g = kCandidateGains[i];
      Case c;
      c.kp = g.kp;
      c.kd = g.kd;
      c.rotor = 0.02;
      c.flicker = 0.5;
      c.duration = 4.0;
      const Result r = runCandidate(c, g.cap, f);
      print("flicker", c, r);
      printCandidateRun(g, f, r, nullptr);
      checkLoop(r);
      const double bound = 2.0 * g.kd * kCountPulse + g.kp * 10.0 * kPosLsb;
      s.flag("run completed", i, r.end == RunEnd::kCompleted);
      s.add("peak |tau_pd| [mNm] < 2 Kd x count pulse + Kp x 10 counts", i,
            1e3 * r.max_feedback, r.max_feedback < bound);
      s.info("  that bound for this gain set [mNm]", i, 1e3 * bound);
      s.add("peak |tau_pd| [mNm] < 0.4 x kTorqueCapNm (200, as written)", i,
            1e3 * r.max_feedback, r.max_feedback < 0.4 * elbow::kTorqueCapNm);
      s.add("peak |tau_pd| [mNm] < 0.4 x this set's own cap", i,
            1e3 * r.max_feedback, r.max_feedback < 0.4 * g.cap);
      s.add("tau_pd std, last 0.5 s [mNm] < 68 / 0.25 x Kd (68)", i,
            1e3 * r.torque_std, r.torque_std < 0.068 / 0.25 * g.kd);
      s.info("tau_pd peak-to-peak, last 0.5 s [mNm]", i,
             1e3 * r.torque_ripple);
      s.add("capped PD updates == 0", i, static_cast<double>(r.clamped),
            r.clamped == 0);
      s.add("q peak-to-peak over the last 0.5 s [mrad] < 3.145", i,
            1e3 * r.settle_ripple, r.settle_ripple < kTwoCounts);
      s.info("largest |error| once engaged, true position [mrad]", i,
             1e3 * r.max_error);
    }
    char title[200];
    if (f.fs > 0.0) {
      std::snprintf(title, sizeof title,
                    "check 3 table: flicker with the elbow's static friction "
                    "%.2f Nm and kinetic %.3f Nm: 1 run a column",
                    f.fs, f.fk);
    } else {
      std::snprintf(title, sizeof title,
                    "check 3 table: flicker without friction (the regular "
                    "case's setting): 1 run a column");
    }
    s.print(title);
  }
}

TEST_CASE("elbow PD candidates: check 4 dead time",
          "[.][elbow_pd_candidate]") {
  printCandidateScenario(
      "check 4: the hold and release without friction (a) at twice the "
      "gains with 5 ms of extra dead time (the regular dead-time case, "
      "6 cycles in all; the cap stays the set's own), (b) at the gains "
      "themselves with 1, 2 and 3 cycles of dead time; every rotor "
      "inertia, the other joints' 0.05",
      true);
  {
    Summary s{gainColumns("2x ", 2.0)};
    for (double rotor : kRotors) {
      for (int i = 0; i < kGainSets; ++i) {
        const Gains& g = kCandidateGains[i];
        runHold(s, i, g, holdCase(g, 2.0, rotor, 0.05, 6), {}, true,
                "margin");
      }
    }
    s.print(
        "check 4 table (a): twice the gains, 6 cycles of dead time, over "
        "the rotor inertia (0.005, 0.02, 0.05 kg m^2): 3 runs a column");
  }
  for (int delay : {1, 2, 3}) {
    Summary s{gainColumns()};
    for (double rotor : kRotors) {
      for (int i = 0; i < kGainSets; ++i) {
        const Gains& g = kCandidateGains[i];
        runHold(s, i, g, holdCase(g, 1.0, rotor, 0.05, delay), {}, true,
                "delay");
      }
    }
    char title[200];
    std::snprintf(title, sizeof title,
                  "check 4 table (b): the gains themselves, %d cycle(s) of "
                  "dead time, over the rotor inertia: 3 runs a column",
                  delay);
    s.print(title);
  }
}

TEST_CASE("elbow PD candidates: check 5 the flexible joint",
          "[.][elbow_pd_candidate]") {
  printCandidateScenario(
      "check 5: the flexible joint (x7::TwoMassArm, motor-side torque, "
      "link-side position, no gravity, the encoder in whole counts, no "
      "ramp), released from a 0.05 rad gear deflection; the regular "
      "cases' planted modes",
      false);
  std::printf(
      "  the regular 13 Hz case asks (per run): Kd < 2 zeta omega (J_m + "
      "J_l); decay rate < -0.3 1/s; no motion stop; link peak-to-peak in "
      "the last second < 2.05 counts; with Kd <= 0.75 x the bound, link "
      "speed < 0.02 rad/s and |tau_pd| < 10 mNm in the last second, "
      "otherwise (allowed only for the top level on J_m 0.005) < 0.2 rad/s "
      "and <= 110 mNm.\n"
      "  the regular 4.5 Hz case PINS GROWTH for the ladder (meeting its "
      "criteria means growing as the ladder does): Kd > the bound; "
      "|tau_pd| at most the cap, link peak-to-peak > 0.3 rad and speed > 4 "
      "rad/s in the last second; the motion stop by speed on the elbow "
      "with the link within 0.105 rad.\n");
  for (double j_m : kRotors) {
    FlexCase b;
    b.j_m = j_m;
    std::printf(
        "  13 Hz, zeta 0.05, J_l %.3f, J_m %.3f: Kd bound %.3f Nm s/rad, "
        "0.75 x bound %.3f\n",
        b.j_l, j_m, flexKdBound(b), 0.75 * flexKdBound(b));
  }
  for (double j_m : {0.005, 0.02}) {
    FlexCase b;
    b.j_m = j_m;
    b.f_hz = 4.5;
    b.zeta = 0.03;
    std::printf("  4.5 Hz, zeta 0.03, J_l %.3f, J_m %.3f: Kd bound %.3f Nm "
                "s/rad\n",
                b.j_l, j_m, flexKdBound(b));
  }
  for (double j_m : kRotors) {
    for (int delay : {1, 3}) {
      Summary s{gainColumns()};
      for (int i = 0; i < kGainSets; ++i) {
        const Gains& g = kCandidateGains[i];
        FlexCase c;
        c.kp = g.kp;
        c.kd = g.kd;
        c.cap = g.cap;
        c.j_m = j_m;
        c.delay_cycles = delay;
        const FlexResult r = runFlex(c);
        print("13 Hz", c, r);
        std::printf("    set %s cap %.1f Nm\n", g.name, g.cap);
        CHECK(r.ran);
        const double bound = flexKdBound(c);
        s.add("Kd < the bound [the bound, Nm s/rad]", i, bound, c.kd < bound);
        s.add("decay rate [1/s] < -0.3", i, r.rate, r.rate < -0.3);
        s.info("frequency in the second window [Hz]", i, r.freq_hz);
        s.flag("no motion stop", i, r.stop.kind == MotionEnvelope::Kind::kNone);
        s.add("link peak-to-peak, last second [mrad] < 3.145", i,
              1e3 * r.late_link_pp, r.late_link_pp < kTwoCounts);
        if (c.kd <= 0.75 * bound) {
          s.add("link speed, last second [rad/s] < 0.02", i,
                r.late_link_speed, r.late_link_speed < 0.02);
          s.add("|tau_pd|, last second [mNm] < 10", i, 1e3 * r.late_torque,
                r.late_torque < 0.01);
        } else {
          s.add("link speed, last second [rad/s] < 0.2 (Kd > 0.75 bound)", i,
                r.late_link_speed, r.late_link_speed < 0.2);
          s.add("|tau_pd|, last second [mNm] <= 110 (Kd > 0.75 bound)", i,
                1e3 * r.late_torque, r.late_torque <= 1.1 * kRippleBudgetNm);
        }
        s.info("capped PD updates", i, static_cast<double>(r.clamped));
      }
      char title[200];
      std::snprintf(title, sizeof title,
                    "check 5 table: the planted 13 Hz mode (zeta 0.05), J_m "
                    "%.3f kg m^2, %d cycle(s) of dead time: 1 run a column",
                    j_m, delay);
      s.print(title);
    }
  }
  for (double j_m : {0.005, 0.02}) {
    Summary s{gainColumns()};
    for (int i = 0; i < kGainSets; ++i) {
      const Gains& g = kCandidateGains[i];
      FlexCase c;
      c.kp = g.kp;
      c.kd = g.kd;
      c.cap = g.cap;
      c.j_m = j_m;
      c.f_hz = 4.5;
      c.zeta = 0.03;
      c.duration = 20.0;
      const FlexResult r = runFlex(c);
      print("4.5 Hz", c, r);
      std::printf("    set %s cap %.1f Nm\n", g.name, g.cap);
      CHECK(r.ran);
      const double bound = flexKdBound(c);
      s.add("Kd > the bound (pinned) [the bound, Nm s/rad]", i, bound,
            c.kd > bound);
      s.info("growth rate [1/s] (> 0 grows, < 0 decays)", i, r.rate);
      s.info("frequency in the second window [Hz]", i, r.freq_hz);
      s.add("|tau_pd|, last second [mNm] <= the cap (pinned)", i,
            1e3 * r.late_torque, r.late_torque <= g.cap + 1e-12);
      s.add("link peak-to-peak, last second [rad] > 0.3 (pinned)", i,
            r.late_link_pp, r.late_link_pp > 0.3);
      s.add("link speed, last second [rad/s] > 4 (pinned)", i,
            r.late_link_speed,
            r.late_link_speed > 2.0 * x7::gravity::kStopSpeedRadS);
      s.flag("motion stop by speed on the elbow (pinned)", i,
             r.stop.kind == MotionEnvelope::Kind::kSpeed &&
                 r.stop.joint == elbow::kJoint);
      if (r.stop.kind != MotionEnvelope::Kind::kNone) {
        s.info("time of the motion stop [s]", i, r.stop.t);
        s.add("link excursion up to the stop [rad] < 0.105 (pinned)", i,
              r.stop_excursion, r.stop_excursion < 0.105);
      }
      s.info("capped PD updates", i, static_cast<double>(r.clamped));
    }
    char title[200];
    std::snprintf(title, sizeof title,
                  "check 5 table: the planted 4.5 Hz mode (zeta 0.03), J_m "
                  "%.3f kg m^2, 1 cycle of dead time, 20 s: 1 run a column",
                  j_m);
    s.print(title);
  }
}

TEST_CASE("elbow PD candidates: check 6 the motion stop",
          "[.][elbow_pd_candidate]") {
  printCandidateScenario(
      "check 6: the motion stop with good communications, 2 Nm on the held "
      "elbow in both directions from 1.5 s on (the regular case, which "
      "runs level 2; level 2 is the first column)",
      true);
  const Gains level2{"level 2", elbow::kLevels[1].kp, elbow::kLevels[1].kd,
                     elbow::kTorqueCapNm};
  std::vector<std::string> columns{gainLabel("", level2, 1.0)};
  for (const std::string& c : gainColumns()) columns.push_back(c);
  Summary s{columns};
  for (int col = 0; col <= kGainSets; ++col) {
    const Gains& g = col == 0 ? level2 : kCandidateGains[col - 1];
    for (double sign : {1.0, -1.0}) {
      Case c;
      c.kp = g.kp;
      c.kd = g.kd;
      c.damping = 0.0;
      c.load = sign * 2.0;
      c.load_end = 1e9;
      const Result r = runCandidate(c, g.cap, {});
      print("push elbow", c, r);
      printCandidateRun(g, {}, r, nullptr);
      checkLoop(r);
      const bool stopped = r.stop.kind != MotionEnvelope::Kind::kNone;
      s.flag("the motion stop ends the run (observer veto)", col,
             !r.ran && r.end == RunEnd::kObserverVeto && stopped);
      s.flag("the stop is on the elbow", col,
             stopped && r.stop.joint == elbow::kJoint);
      s.add("missed ticks > 0", col, r.gaps, r.gaps > 0);
      s.add("capped PD updates > 0", col, static_cast<double>(r.clamped),
            r.clamped > 0);
      s.add("time from the load to the stop [s], 0..0.5", col,
            r.stop.t - kLoadStartS,
            stopped && r.stop.t > kLoadStartS &&
                r.stop.t < kLoadStartS + 0.5);
      s.info("stopped by speed (1) or by displacement (0)", col,
             r.stop.kind == MotionEnvelope::Kind::kSpeed ? 1.0 : 0.0);
      s.info("the stop's value [rad/s or rad]", col, r.stop.value);
      s.add("largest elbow error [rad] < 30 deg + 0.1 rad (0.624)", col,
            r.max_error, r.max_error < x7::gravity::kStopDisplacementRad + 0.1);
      s.info("largest elbow error [deg]", col, kRadToDeg * r.max_error);
      s.info("motion stop's largest displacement [deg]", col,
             kRadToDeg * r.env_max_displacement);
      s.info("floating joints' peak [rad]", col, r.max_other_peak);
    }
  }
  s.print(
      "check 6 table: 2 Nm on the held elbow, both directions: 2 runs a "
      "column");
}

TEST_CASE("elbow PD candidates: check 7 the out and back reference",
          "[.][elbow_pd_candidate]") {
  printCandidateScenario(
      "check 7: the out-and-back reference (0.2 rad at up to 0.3 rad/s "
      "from 1.5 s), both postures, every rotor inertia, without friction "
      "and with the elbow's static friction 0.65 Nm and kinetic 0.5 Nm",
      true);
  for (const ElbowFriction& f : {ElbowFriction{}, ElbowFriction{0.65, 0.5}}) {
    Summary s{gainColumns()};
    for (int which : {0, 1}) {
      for (double rotor : kRotors) {
        for (int i = 0; i < kGainSets; ++i) {
          const Gains& g = kCandidateGains[i];
          Case c;
          c.kp = g.kp;
          c.kd = g.kd;
          c.rotor = rotor;
          c.damping = 0.0;
          c.posture = which;
          c.move_amplitude = elbow::kMoveAmplitude;
          const Result r = runCandidate(c, g.cap, f);
          print("move", c, r);
          printCandidateRun(g, f, r, nullptr);
          checkLoop(r);
          s.flag("run completed", i, r.end == RunEnd::kCompleted);
          s.flag("no motion stop", i,
                 r.stop.kind == MotionEnvelope::Kind::kNone);
          s.add("capped PD updates == 0", i, static_cast<double>(r.clamped),
                r.clamped == 0);
          s.add("largest error [rad] < 0.75 x 0.2 rad (0.15)", i,
                r.max_error, r.max_error < 0.75 * elbow::kMoveAmplitude);
          s.info("largest error [deg]", i, kRadToDeg * r.max_error);
          s.add("final |error| [mrad] < 2.05 counts (3.145 mrad)", i,
                1e3 * r.final_error, r.final_error < kTwoCounts);
          s.add("floating joints' peak [rad] < 0.05", i, r.max_other_peak,
                r.max_other_peak < 0.05);
          s.add("motion stop's largest displacement [deg] < 30", i,
                kRadToDeg * r.env_max_displacement,
                r.env_max_displacement < x7::gravity::kStopDisplacementRad);
          s.add("motion stop's largest speed [rad/s] < 2", i,
                r.env_max_speed,
                r.env_max_speed < x7::gravity::kStopSpeedRadS);
        }
      }
    }
    char title[200];
    if (f.fs > 0.0) {
      std::snprintf(title, sizeof title,
                    "check 7 table: the out-and-back reference with the "
                    "elbow's static friction %.2f Nm and kinetic %.2f Nm, "
                    "over both postures and the rotor inertia: 6 runs a "
                    "column",
                    f.fs, f.fk);
    } else {
      std::snprintf(title, sizeof title,
                    "check 7 table: the out-and-back reference without "
                    "friction (the regular case), over both postures and "
                    "the rotor inertia: 6 runs a column");
    }
    s.print(title);
  }
}

// ------------------------------------------------ candidate A (regular)
//
// Part 5: regular regression cases for candidate A, the setting the owner
// chose after the friction screen (Part 3) and the candidate checks (Part
// 4): Kp 8 Nm/rad, Kd 0.25 Nm s/rad, feedback torque cap 1.0 Nm
// (elbow::kCandidateA, elbow::kCandidateATorqueCapNm). The owner's
// acceptance figures (fixed):
//
//   For a release from 10 degrees on the screen's friction assumptions
//   (breakaway 0.4 to 0.9 Nm, sliding friction 0.5 to 1.0 of it, no extra
//   load):
//     C1 started returning, scored separately from "settled" (a joint that
//        never moves must not pass as settled);
//     C2 at rest within 2 s of the release;
//     C3 peak speed at most 2.0 rad/s, and the motion stop never fires;
//     C4 overshoot at most 5 degrees;
//     C5 the residual angle is recorded (printed), no limit.
//   Beyond the screen's assumptions (sliding friction a tenth of the
//   breakaway level; a constant load of 0.12 Nm aiding or opposing the
//   return): required only that the motion stop never fires; everything
//   else is printed, not asserted. One known, accepted limit: A does not
//   start where breakaway friction plus an opposing load reach the 1.0 Nm
//   cap (0.9 + 0.12 Nm); that run is reported as "did not start".
//   A clean hands-off hold (no hand, no load, the joint at its reference;
//   the owner's wording of 2026-12-03, after the first wording of H1, "two
//   adjacent counts", turned out tighter than the ladder's own flexible
//   joint case and than the arm's level-1 hold of 2026-12-01, which sat on
//   two counts for 17.8 s except one sample on the third):
//     H1 the encoder reading stays within one count either side of the
//        reference's count;
//     H2 the PD's answer (its feedback torque tau_pd) stays within 0.12 Nm
//        in magnitude;
//     H3 the ripple does not grow over the hold: the RMS of tau_pd over the
//        last 2 s is at most 1.5 times that over the first 2 s.
//
// As coded (true positions unless said otherwise; "the encoder" is the
// reading the PD sees, in whole counts):
//   started (C1)    at a sample within 0.5 s of the release, the encoder
//                   was more than 2 counts TOWARD the reference from its
//                   reading at the release (FrictionResult::started,
//                   Ring::started; the screen's `moved` counts either
//                   direction at any time and is not used);
//   at rest (C2)    the settling time (the last sample with the encoder
//                   more than 2 counts from its final reading) is at most
//                   2 s after the release, AND the simulator holds the
//                   elbow sticking over the run's last 0.5 s (3.5 to 4 s
//                   after the release);
//   peak speed (C3) the largest |elbow velocity| after the release; the
//                   motion stop is the app's (Part 3 runs it as an observer
//                   only, Part 1 lets it end the run): it must not fire;
//   overshoot (C4)  the largest excursion past the reference after the
//                   release;
//   hold (H1 to H3) over the hold window: the largest distance of a
//                   reading from the reference's count (H1: at most 1),
//                   the largest |tau_pd| (H2), the RMS of tau_pd over the
//                   window's first and last 2 s (H3).
// Not met in this simulation (measured and printed, the assertion left
// out; the value is in the hold case): H2 on the frictionless rigid joint
// with coin-toss encoder flicker, a model harsher than the arm (owner's
// decision 2026-12-03: recorded as a miss there, the figure kept).
//
// The simulation's friction is two-level dry friction (a breakaway level
// that holds a joint at rest and a constant sliding level at or below it;
// SimArm::Options::static_friction8); what it does not model is listed in
// Part 3's header. A pass is necessary, never sufficient.
namespace {

constexpr Gains kA{"A", elbow::kCandidateA.kp, elbow::kCandidateA.kd,
                   elbow::kCandidateATorqueCapNm};
// The owner's figures.
constexpr double kAReleaseDeg = 10.0;
constexpr double kASettleS = 2.0;           // C2 [s after the release]
constexpr double kAPeakSpeed = 2.0;         // C3 [rad/s]
constexpr double kAOvershootDeg = 5.0;      // C4
constexpr double kAOffScreenRatio = 0.1;    // beyond the screen: sliding
constexpr double kAOffScreenLoadNm = 0.12;  //   and the load
constexpr long kAHoldCounts = 1;            // H1 [counts from the ref.]
constexpr double kAHoldTorqueNm = 0.12;     // H2
constexpr double kAHoldGrowth = 1.5;        // H3 [last RMS / first RMS]
// The rigid holds' window: from 0.5 s after the gain ramp has completed.
constexpr double kAHoldStartS = kLoadStartS;
constexpr double kAHoldS = 6.0;
// The flexible joint's hold: the last 6 s of a 16 s run.
constexpr double kAFlexRunS = 16.0;
constexpr double kAFlexHoldStartS = kAFlexRunS - kAHoldS;

// Part 3's release at candidate A.
FrictionCase aRelease(double fs, double ratio, double rotor, int sign,
                      double load_nm) {
  FrictionCase c;
  c.kp = kA.kp;
  c.kd = kA.kd;
  c.cap = kA.cap;
  c.fs = fs;
  c.ratio = ratio;
  c.rotor = rotor;
  c.d_deg = kAReleaseDeg;
  c.sign = sign;
  c.load_nm = load_nm;
  return c;
}

// The worst figures over a set of returns, for the case's closing line.
struct AWorst {
  int runs = 0;
  int not_started = 0;
  int not_at_rest = 0;
  int stops = 0;
  double peak = 0.0;       // [rad/s]
  double overshoot = 0.0;  // [deg]
  double settle = 0.0;     // [s]
  double res_lo = 0.0;     // [deg]
  double res_hi = 0.0;

  void add(bool started, bool rest, bool stop, double peak_speed,
           double overshoot_deg, double settle_s, double residual_deg) {
    if (runs == 0) res_lo = res_hi = residual_deg;
    ++runs;
    if (!started) ++not_started;
    if (!rest) ++not_at_rest;
    if (stop) ++stops;
    peak = std::max(peak, peak_speed);
    overshoot = std::max(overshoot, overshoot_deg);
    settle = std::max(settle, settle_s);
    res_lo = std::min(res_lo, residual_deg);
    res_hi = std::max(res_hi, residual_deg);
  }
  void add(const FrictionResult& r) {
    add(r.started, r.rest_end, r.stop.kind != MotionEnvelope::Kind::kNone,
        r.peak_speed, r.overshoot_deg, r.settle_s, r.residual_deg);
  }
  void print(const char* what) const {
    std::printf(
        "elbow PD A %s, worst of %d runs: not started %d, peak %.2f rad/s, "
        "overshoot %.2f deg, settle %.3f s, not at rest %d, residual "
        "%+.2f..%+.2f deg, motion stops %d\n",
        what, runs, not_started, peak, overshoot, settle, not_at_rest,
        res_lo, res_hi, stops);
  }
};

// C1 to C4 on one return (C5, the residual, is in the run's line).
void checkReturn(bool started, double settle_s, bool rest, double peak_speed,
                 const MotionEnvelope::Stop& stop, double overshoot_deg) {
  CHECK(started);                          // C1
  CHECK(settle_s <= kASettleS);            // C2
  CHECK(rest);
  CHECK(peak_speed <= kAPeakSpeed);        // C3
  CHECK(stop.kind == MotionEnvelope::Kind::kNone);
  CHECK(overshoot_deg <= kAOvershootDeg);  // C4
}

// `who` names the gain set (Part 5's regular cases: A).
void printHold(const char* what, const HoldMeter& h, const char* who = "A") {
  std::printf(
      "elbow PD %s hold %-26s | %.1f..%.1f s: encoder %ld..%ld, %zu distinct "
      "counts (samples on each:",
      who, what, h.t0, h.t0 + h.span, h.count_lo, h.count_hi,
      h.readings.size());
  for (const auto& r : h.readings) std::printf(" %ld x%d", r.first, r.second);
  std::printf(
      "; %d changes), at most %ld from the reference's count, max |tau_pd| "
      "%5.1f mNm, tau_pd RMS first 2 s %5.1f mNm, last 2 s %5.1f mNm (%d "
      "samples)\n",
      h.changes, h.max_off, 1e3 * h.max_tau, 1e3 * h.rmsFirst(),
      1e3 * h.rmsLast(), h.n);
}

// The hold (c) of the hands-off case at any gains: Part 4's check 5
// (x7::TwoMassArm, the planted 13 Hz mode, zeta 0.05, one cycle of dead
// time, the encoder in whole counts, no flicker, released from its 0.05
// rad gear deflection), measured over the last 6 s of 16.
HoldMeter flexHold(double kp, double kd, double cap, double j_m,
                   FlexResult* result = nullptr) {
  FlexCase c;
  c.kp = kp;
  c.kd = kd;
  c.cap = cap;
  c.j_m = j_m;
  c.duration = kAFlexRunS;
  HoldMeter h;
  h.t0 = kAFlexHoldStartS;
  h.span = kAHoldS;
  const FlexResult r = runFlex(c, &h);
  if (result != nullptr) *result = r;
  return h;
}

}  // namespace

// (No commas in Part 5's names: a Catch2 filter splits there.)
TEST_CASE("elbow PD candidate A: from 10 degrees on the screen's friction the "
          "elbow starts and rests within 2 s below 2 rad/s and at most 5 "
          "degrees past the reference",
          "[joint_pd][elbow][sim][1khz][elbow_pd_a]") {
  // Part 3's scenario (the hand, the raised-forearm posture, friction on
  // every arm joint) at the corners of the screen's friction: breakaway
  // 0.4 and 0.9 Nm, sliding 1.0 and 0.5 times it, rotor inertia 0.005 and
  // 0.05 kg m^2, both directions: 16 runs. The screen's 54 runs of A at
  // D 10 (2026-12-02; with the middle levels 0.65 Nm, 0.75 and 0.02 kg m^2
  // too) had every worst figure on these corners: peak speed 1.61 rad/s
  // (0.4 Nm, 0.5, 0.005), overshoot 3.75 degrees and settling 0.60 s (0.4
  // Nm, 0.5, 0.05), residual +5.28 degrees (0.9 Nm, 1.0, 0.005) and -2.62
  // degrees (0.4 Nm, 0.5, 0.005).
  AWorst worst;
  for (double fs : {0.4, 0.9}) {
    for (double ratio : {1.0, 0.5}) {
      for (double rotor : {kRotors[0], kRotors[2]}) {
        for (int sign : kSigns) {
          const FrictionCase c = aRelease(fs, ratio, rotor, sign, 0.0);
          const FrictionResult r = runAndPrint(c);
          worst.add(r);
          INFO("Fs " << fs << " ratio " << ratio << " rotor " << rotor
                     << " D " << sign * kAReleaseDeg);
          checkReturn(r.started, r.settle_s, r.rest_end, r.peak_speed, r.stop,
                      r.overshoot_deg);
        }
      }
    }
  }
  worst.print("release on the screen's friction");
}

TEST_CASE("elbow PD candidate A: beyond the screen's friction the motion stop "
          "never fires and the elbow stays put only where breakaway and an "
          "opposing load reach the cap",
          "[joint_pd][elbow][sim][1khz][elbow_pd_a]") {
  // Part 3's scenario, the lightest rotor inertia, both directions:
  // breakaway 0.4 and 0.9 Nm, sliding a tenth of it with no load and with
  // 0.12 Nm aiding or opposing the return, and sliding half of it with the
  // load either way: 20 runs. Required: the motion stop never fires. The
  // peak speed, overshoot, residual and settling time are printed only.
  struct Variant {
    double ratio, load;
  };
  const Variant variants[] = {{kAOffScreenRatio, 0.0},
                              {kAOffScreenRatio, kAOffScreenLoadNm},
                              {kAOffScreenRatio, -kAOffScreenLoadNm},
                              {0.5, kAOffScreenLoadNm},
                              {0.5, -kAOffScreenLoadNm}};
  // By arithmetic: at 10 degrees the PD asks Kp x 0.175 rad = 1.40 Nm and
  // is held at its 1.0 Nm cap; with the load the elbow feels 1.0 Nm + the
  // load (positive aids the return). Where that does not pass the
  // breakaway level (0.88 Nm against 0.9 Nm) the elbow stays where the
  // hand left it, the PD at its cap on every update: the accepted limit,
  // reported as "did not start". Everywhere else the margin is 0.1 Nm or
  // more and the elbow starts.
  const double pd_at_release =
      std::min(kA.kp * kAReleaseDeg / kRadToDeg, kA.cap);
  AWorst worst;  // the runs that start
  int stays = 0;
  for (double fs : {0.4, 0.9}) {
    for (const Variant& v : variants) {
      for (int sign : kSigns) {
        const FrictionCase c =
            aRelease(fs, v.ratio, kRotors[0], sign, v.load);
        const FrictionResult r = runAndPrint(c);
        INFO("Fs " << fs << " ratio " << v.ratio << " load " << v.load
                   << " D " << sign * kAReleaseDeg);
        CHECK(r.stop.kind == MotionEnvelope::Kind::kNone);
        if (pd_at_release + c.load_nm <= c.fs) {
          ++stays;
          std::printf(
              "    did not start (the accepted limit): breakaway %.2f Nm "
              "against the PD's %.1f Nm cap and a load of %+.2f Nm\n",
              c.fs, kA.cap, c.load_nm);
          CHECK_FALSE(r.started);
          CHECK(r.samples > 0);
          CHECK(r.clamped == r.samples);
        } else {
          CHECK(r.started);
          worst.add(r);
        }
      }
    }
  }
  // breakaway 0.9 Nm with the opposing load, both sliding ratios, both
  // directions
  CHECK(stays == 4);
  worst.print(
      "beyond the screen's friction, the runs that start (printed, not "
      "asserted)");
}

TEST_CASE("elbow PD candidate A: a load that breaks the elbow loose comes to "
          "rest inside the cap and unloaded the elbow returns as from a "
          "release",
          "[joint_pd][elbow][sim][1khz][elbow_pd_a]") {
  // The ladder's hold and release (Part 1: posture 0, the other joints
  // floating without friction) with dry friction on the elbow alone and a
  // load that moves it; the ladder's 0.15 Nm is below every breakaway
  // level and moves nothing. The load is chosen from the friction: it must
  // pass the breakaway level Fs, and the elbow, once loose, slides toward
  // the equilibrium (load - Fk) / Kp (Fk the sliding level), swings past it
  // and sticks; without damping the swing would end at most twice as far
  // out. The cap acts beyond cap / Kp = 0.125 rad, so the equilibrium is
  // set at half that, 0.0625 rad: load = Fk + Kp x 0.0625 rad (0.9 Nm at Fs
  // = Fk = 0.4 Nm; 0.825 Nm at Fs 0.65, Fk 0.325 Nm). Unloaded, the PD's
  // Kp x deflection must pass Fs to start the return: the equilibrium alone
  // gives 0.5 Nm, so at Fs 0.65 Nm the start rests on the swing past it.
  // Breakaway 0.9 Nm is left out: a start after unloading would need a
  // deflection beyond 0.9 / Kp = 0.1125 rad, within 0.0125 rad of the cap.
  // The load acts from 1.5 s to 4.5 s and the run goes on for 4 s after it
  // (as the screen's release); rotor inertia 0.005 and 0.05 kg m^2, both
  // directions: 8 runs. The deflection is below 10 degrees, so the
  // release's figures C1 to C4 apply after the unloading.
  struct Fric {
    double fs, fk;
  };
  constexpr double kEquilibrium = 0.0625;  // [rad]
  for (const Fric& f : {Fric{0.4, 0.4}, Fric{0.65, 0.325}}) {
    const double load = f.fk + kA.kp * kEquilibrium;
    REQUIRE(load > f.fs);  // it breaks loose
    const ElbowFriction friction{f.fs, f.fk};
    for (double rotor : {kRotors[0], kRotors[2]}) {
      for (double sign : {1.0, -1.0}) {
        Case c;
        c.kp = kA.kp;
        c.kd = kA.kd;
        c.rotor = rotor;
        c.damping = 0.0;
        c.load = sign * load;
        c.duration = c.load_end + kAfterReleaseS;
        Ring ring;
        const Result r = runCandidate(c, kA.cap, friction, &ring);
        print("A load", c, r);
        printCandidateRun(kA, friction, r, &ring);
        const double deflection = -sign * r.error_loaded;  // [rad]
        std::printf(
            "    A load %+.3f Nm: deflection under it %.4f rad (%.2f deg), "
            "at rest %d | unloaded: started %d, settle %.3f s, at rest %d, "
            "peak %.2f rad/s, overshoot %.2f deg, residual %+.2f deg\n",
            c.load, deflection, kRadToDeg * deflection,
            ring.rest_loaded ? 1 : 0, ring.started ? 1 : 0, ring.settle_s,
            ring.rest_end ? 1 : 0, ring.peak_speed, kRadToDeg * r.overshoot,
            kRadToDeg * ring.residual);
        INFO("Fs " << f.fs << " Fk " << f.fk << " rotor " << rotor
                   << " load " << c.load << ": "
                   << rtctrl::arm::describe(r.end));
        CHECK(r.end == RunEnd::kCompleted);
        CHECK(r.gaps > 0);
        // under the load: at rest (it does not run away), inside the range
        // in which the PD is not capped (the motion stop: checkReturn,
        // over the whole run)
        CHECK(ring.rest_loaded);
        CHECK(deflection > 0.0);
        CHECK(deflection < kA.cap / kA.kp);
        // unloaded: C1 to C4
        checkReturn(ring.started, ring.settle_s, ring.rest_end,
                    ring.peak_speed, r.stop, kRadToDeg * r.overshoot);
      }
    }
  }
}

TEST_CASE("elbow PD candidate A: the motion stop ends a run with good "
          "communications when a load beyond the cap drives the elbow or a "
          "floating joint away",
          "[joint_pd][elbow][sim][1khz][motion_envelope][elbow_pd_a]") {
  // The ladder's case (Part 1, which runs level 2) at A, without friction
  // as there, with the ladder's bounds.
  SECTION("the held elbow under 2 Nm against A's 1.0 Nm cap") {
    for (double sign : {1.0, -1.0}) {
      Case c;
      c.kp = kA.kp;
      c.kd = kA.kd;
      c.damping = 0.0;
      c.load = sign * 2.0;
      c.load_end = 1e9;
      const Result r = runCandidate(c, kA.cap, {});
      print("A push elbow", c, r);
      REQUIRE_FALSE(r.ran);
      CHECK(r.end == RunEnd::kObserverVeto);  // no read, write or timing end
      CHECK(r.gaps > 0);
      REQUIRE(r.stop.kind != MotionEnvelope::Kind::kNone);
      CHECK(r.stop.joint == elbow::kJoint);
      CHECK(r.clamped > 0);  // the PD was at its cap on the way
      // 1.0 Nm net or more on at most 0.081 kg m^2 once the elbow is past
      // 0.125 rad: the stop comes within the ladder's half second of the
      // load, by speed or by displacement, whichever first
      CHECK(r.stop.t > kLoadStartS);
      CHECK(r.stop.t < kLoadStartS + 0.5);
      CHECK(r.max_error < x7::gravity::kStopDisplacementRad + 0.1);
    }
  }
  SECTION("a floating joint under 1 Nm on the forearm twist") {
    Case c;
    c.kp = kA.kp;
    c.kd = kA.kd;
    c.damping = 0.0;
    c.load = 1.0;
    c.load_joint = 4;
    c.load_end = 1e9;
    const Result r = runCandidate(c, kA.cap, {});
    print("A push twist", c, r);
    REQUIRE_FALSE(r.ran);
    CHECK(r.end == RunEnd::kObserverVeto);
    REQUIRE(r.stop.kind != MotionEnvelope::Kind::kNone);
    CHECK(r.stop.joint == 4);
    CHECK(r.stop.t > kLoadStartS);
    CHECK(r.stop.t < kLoadStartS + 0.5);
  }
}

TEST_CASE("elbow PD candidate A: the hands-off hold with dry friction and "
          "with encoder flicker and on the 13 Hz flexible joint",
          "[joint_pd][elbow][sim][1khz][flex][elbow_pd_a]") {
  // No hand and no load; the measures of HoldMeter over 6 s. Where a
  // criterion is not met the measurement is printed and the assertion is
  // left out, with the measured value below (owner's rule: not loosened,
  // not dropped).
  SECTION("(a) the rigid joint with dry friction on the elbow") {
    // Part 1's setting (posture 0, the other joints floating without
    // friction) with Part 4's friction on the elbow alone: the screen's
    // least holding level (breakaway 0.4 Nm, sliding 0.2 Nm); rotor
    // inertia 0.02 kg m^2; no flicker. The window opens 0.5 s after the
    // gain ramp has completed.
    Case c;
    c.kp = kA.kp;
    c.kd = kA.kd;
    c.rotor = 0.02;
    c.damping = 0.0;
    c.duration = kAHoldStartS + kAHoldS;
    HoldMeter h;
    h.t0 = kAHoldStartS;
    h.span = kAHoldS;
    const Result r = runCandidate(c, kA.cap, {0.4, 0.2}, nullptr, &h);
    print("A hold fric", c, r);
    printHold("(a) rigid, dry friction", h);
    REQUIRE(r.end == RunEnd::kCompleted);
    REQUIRE(h.n > 0);
    CHECK(h.max_off <= kAHoldCounts);    // H1
    CHECK(h.max_tau <= kAHoldTorqueNm);  // H2
    // H3: the friction holds the elbow on one count and the PD's answer
    // is exactly zero in both windows (measured 2026-12-03).
    CHECK(h.rmsLast() <= kAHoldGrowth * h.rmsFirst());
  }
  SECTION("(b) the rigid joint without friction and with encoder flicker") {
    // The regular flicker case's setting (Part 1): every reading is one
    // count high with probability 0.5, independently per reading
    // (LaggedArmOptions::pos_flicker), rotor inertia 0.02 kg m^2.
    Case c;
    c.kp = kA.kp;
    c.kd = kA.kd;
    c.rotor = 0.02;
    c.flicker = 0.5;
    c.damping = 0.0;
    c.duration = kAHoldStartS + kAHoldS;
    HoldMeter h;
    h.t0 = kAHoldStartS;
    h.span = kAHoldS;
    const Result r = runCandidate(c, kA.cap, {}, nullptr, &h);
    print("A hold flick", c, r);
    printHold("(b) rigid, flicker 0.5", h);
    REQUIRE(r.end == RunEnd::kCompleted);
    REQUIRE(h.n > 0);
    // H1: the readings span three counts (-856, -855, -854 on 1736, 2954
    // and 1216 of 5906 samples, measured 2026-12-03): the frictionless
    // elbow's true position sits on two adjacent counts and the flicker
    // adds a count on top of the upper one.
    CHECK(h.max_off <= kAHoldCounts);
    // H2 NOT asserted: not met (measured 2026-12-03). The largest |tau_pd|
    // is 0.200 Nm: when the true count changes in the same sample as the
    // flicker, the reading jumps by two counts and the velocity estimate
    // answers 2 x Kd x 0.38 rad/s = 0.19 Nm (a one-count jump: about 0.11
    // Nm). It depends on the damping gain alone (the ladder's top level
    // has the same), and on a flicker harsher than the arm's: in the arm's
    // level-1 hold of 2026-12-01 every step was one count, and A's gains
    // answering those readings give at most 0.109 Nm. With the elbow's dry
    // friction under the same flicker, Part 4's check 3 measured 0.105 Nm.
    // Owner's decision 2026-12-03: the figure stays, this is recorded as a
    // miss in a model harsher than the arm.
    std::printf("    H2 NOT ASSERTED (not met): max |tau_pd| %.3f Nm\n",
                h.max_tau);
    // H3: measured 73.6 and 72.9 mNm.
    CHECK(h.rmsLast() <= kAHoldGrowth * h.rmsFirst());
  }
  SECTION("(c) the 13 Hz flexible joint") {
    // Part 4's check 5 (x7::TwoMassArm, the planted 13 Hz mode, zeta 0.05,
    // one cycle of dead time, no flicker, released from its 0.05 rad gear
    // deflection) at every motor inertia; the window is the last 6 s of
    // 16, long after the release's ringing has decayed.
    for (double j_m : kRotors) {
      FlexCase c;
      c.kp = kA.kp;
      c.kd = kA.kd;
      c.cap = kA.cap;
      c.j_m = j_m;
      c.duration = kAFlexRunS;
      HoldMeter h;
      h.t0 = kAFlexHoldStartS;
      h.span = kAHoldS;
      const FlexResult r = runFlex(c, &h);
      print("A 13 Hz", c, r);
      char what[48];
      std::snprintf(what, sizeof what, "(c) 13 Hz, J_m %.3f", j_m);
      printHold(what, h);
      INFO("J_m " << j_m);
      REQUIRE(r.ran);
      REQUIRE(h.n > 0);
      // H1: the link reading visits both neighbours of the reference's
      // count (-1, 0, +1), a limit cycle the encoder's counts keep alive:
      // steady at 13 Hz on J_m 0.005 (301 changes in 6 s), bursts on 0.02
      // (28) and 0.05 (14); the same at 24 to 30 s (measured 2026-12-03).
      // The ladder's top level, with the same damping gain, shows the
      // steady cycle on J_m 0.005 too (the hidden comparison below).
      CHECK(h.max_off <= kAHoldCounts);
      CHECK(h.max_tau <= kAHoldTorqueNm);  // H2: at most 0.109 Nm
      // H3: RMS first and last 2 s 37.3 and 37.5 mNm (J_m 0.005), 10.5
      // and 11.8 (0.02, the phase of a periodic burst pattern), 7.4 and
      // 7.4 (0.05).
      CHECK(h.rmsLast() <= kAHoldGrowth * h.rmsFirst());
    }
  }
}

// The same hold with candidate A's optional velocity estimate (x7_pd
// --level A --velocity-hysteresis), on the two settings where the default
// estimate leaves a ripple: the flicker and the 13 Hz flexible joint
// (sections (b) and (c) above; (a) has no feedback at all). Measured
// 2026-12-07.
TEST_CASE("elbow PD candidate A with the velocity hysteresis: the hands-off "
          "hold with encoder flicker and on the 13 Hz flexible joint",
          "[joint_pd][elbow][sim][1khz][flex][elbow_pd_a]") {
  SECTION("(b) the rigid joint without friction and with encoder flicker") {
    Case c;
    c.kp = kA.kp;
    c.kd = kA.kd;
    c.rotor = 0.02;
    c.flicker = 0.5;
    c.damping = 0.0;
    c.duration = kAHoldStartS + kAHoldS;
    c.hysteresis = true;
    HoldMeter h;
    h.t0 = kAHoldStartS;
    h.span = kAHoldS;
    const Result r = runCandidate(c, kA.cap, {}, nullptr, &h);
    print("A hold flick hyst", c, r);
    printHold("(b) rigid, flicker 0.5, hysteresis", h);
    REQUIRE(r.end == RunEnd::kCompleted);
    REQUIRE(h.n > 0);
    // H1: three counts again (-856, -855, -854).
    CHECK(h.max_off <= kAHoldCounts);
    // H2, not met with the default estimate (0.200 Nm), is met: 0.030 Nm.
    // A reading that jumps by two counts moves the differentiated
    // position by one.
    CHECK(h.max_tau <= kAHoldTorqueNm);
    // The ripple: 17.1 mNm RMS in the first and the last 2 s (73.6 and
    // 72.9 with the default estimate).
    CHECK(h.rmsLast() <= kAHoldGrowth * h.rmsFirst());
    CHECK(h.rmsLast() <= 0.025);
  }
  SECTION("(c) the 13 Hz flexible joint") {
    for (double j_m : kRotors) {
      FlexCase c;
      c.kp = kA.kp;
      c.kd = kA.kd;
      c.cap = kA.cap;
      c.j_m = j_m;
      c.duration = kAFlexRunS;
      c.hysteresis = true;
      HoldMeter h;
      h.t0 = kAFlexHoldStartS;
      h.span = kAHoldS;
      const FlexResult r = runFlex(c, &h);
      print("A 13 Hz hyst", c, r);
      char what[48];
      std::snprintf(what, sizeof what, "(c) 13 Hz, J_m %.3f, hyst", j_m);
      printHold(what, h);
      INFO("J_m " << j_m);
      REQUIRE(r.ran);
      REQUIRE(h.n > 0);
      // H1: the reading still visits both neighbours of the reference's
      // count, in rare bursts (18, 6 and 22 changes in 6 s; 301, 28 and 14
      // with the default estimate).
      CHECK(h.max_off <= kAHoldCounts);
      // H2: at most 0.025 Nm (0.109 with the default estimate).
      CHECK(h.max_tau <= kAHoldTorqueNm);
      // H3's ratio is not asserted: between bursts a 2 s window has no
      // feedback at all (RMS first and last 2 s: 3.3 and 0.0 mNm, 0.0 and
      // 4.2, 5.5 and 5.5). The last window's level is: under 10 mNm, where
      // the default estimate leaves 37.5, 11.8 and 7.4 mNm.
      CHECK(h.rmsLast() <= 0.010);
    }
  }
}

// Hidden, exploratory, not part of the suite: the flexible joint's hold of
// the case above ((c)) at other gains, to show which gain keeps its limit
// cycle alive. Measurements only: the checks are the scenario's
// preconditions (the run completed, the window was sampled). One line per
// run, in the hold's format: the ladder's three levels with the ladder's
// 0.5 Nm cap at every motor inertia (the top level has A's damping gain
// and has run on the arm); A itself (the rows of (c), for comparison); A's
// Kp with Kd 0.20 and 0.15 and A's cap on J_m 0.005. The fixture
// (x7::TwoMassArm) has no friction, so the same hold with dry friction on
// the elbow is not here.
TEST_CASE("elbow PD candidate A: the flexible joint's hold at the ladder's "
          "levels and at A's Kp with smaller damping gains",
          "[.][elbow_pd_a_hold]") {
  std::printf(
      "\nelbow PD hold on the 13 Hz flexible joint (x7::TwoMassArm, zeta "
      "0.05, one cycle of dead time, encoder in whole counts, no flicker, "
      "released from a 0.05 rad gear deflection), window %.0f..%.0f s of "
      "%.0f. Exploratory: nothing is asserted about the outcome.\n",
      kAFlexHoldStartS, kAFlexHoldStartS + kAHoldS, kAFlexRunS);
  struct Set {
    std::string name;
    double kp, kd, cap;
    std::vector<double> j_ms;
  };
  const std::vector<double> every(std::begin(kRotors), std::end(kRotors));
  std::vector<Set> sets;
  for (int i = 0; i < elbow::kLevelCount; ++i) {
    sets.push_back({"level " + std::to_string(i + 1), elbow::kLevels[i].kp,
                    elbow::kLevels[i].kd, elbow::kTorqueCapNm, every});
  }
  sets.push_back({"A", kA.kp, kA.kd, kA.cap, every});
  for (double kd : {0.20, 0.15}) {
    sets.push_back({"A's Kp", kA.kp, kd, kA.cap, {kRotors[0]}});
  }
  for (const Set& s : sets) {
    for (double j_m : s.j_ms) {
      FlexResult r;
      const HoldMeter h = flexHold(s.kp, s.kd, s.cap, j_m, &r);
      FlexCase bound;
      bound.j_m = j_m;
      char what[96];
      std::snprintf(what, sizeof what,
                    "(c) J_m %.3f Kp %.1f Kd %.2f cap %.1f (Kd bound %.3f)",
                    j_m, s.kp, s.kd, s.cap, flexKdBound(bound));
      printHold(what, h, s.name.c_str());
      INFO(s.name << " Kp " << s.kp << " Kd " << s.kd << " J_m " << j_m);
      CHECK(r.ran);
      CHECK(h.n > 0);
    }
  }
}

// --------------------------------- candidate A's reference step (regular)
//
// Part 6: regular regression cases for candidate A's REFERENCE-STEP
// RESPONSE. The first trial of A ON THE ARM after the hold is made without
// a hand (owner's decision): after a hands-off hold the program steps the
// elbow's reference by elbow::kCandidateAStepRad (10 degrees)
// elbow::kCandidateAStepDelayS after the release marker, and the forearm
// swings to the new reference. JointPd::startStep takes the step only from
// rest on the anchor (reviewer, 2026-12-03): the update that decides is
// the first after that time; when every reading of the elbow in the
// updates of the last elbow::kCandidateAStepRestS (0.5 s), up to and
// including that one, lay within elbow::kCandidateAStepRestCounts (1)
// count of the anchor's reading (kStepRestBand), the reference is the
// anchor plus the step from that update on, all at once, and stays
// (StepState::kTaken); otherwise the step is dropped for good, the
// reference stays at the anchor, the run stays a hold and the state
// records why (StepState::kNotAtRest). These cases are there so that what
// goes to the arm is what was simulated.
//
// A step is not the same experiment as a hand letting go, and what the
// arm shows is a reference-step response, not a recovery from a push.
// With the hand (Parts 3 and 5) the PD is already pushing, at its cap,
// against the hand and the gear is wound up before the release; with the
// step the joint rests at its reference with no feedback torque, and the
// torque jumps from 0 to the cap in one update (acting one cycle later,
// the loop's dead time). The owner's figures were set for the release and
// are applied to the step unchanged. The comparison of the two (the third
// case) is on the rigid model only, which has no gear to wind up:
// recovery from an external push remains a separate capability, not shown
// by the step. (The flexible joint of the fourth case is stepped from
// rest.)
//
// The owner's figures (fixed), with "the release" read as "the step":
//   For the step of 10 degrees on the screen's friction assumptions
//   (breakaway 0.4 to 0.9 Nm, sliding friction 0.5 to 1.0 of it, no extra
//   load):
//     C1 started: within 0.5 s of the step the encoder is more than 2
//        counts toward the NEW reference from its reading at the step;
//     C2 at rest within 2 s of the step (Part 5's coded definition);
//     C3 peak speed at most 2.0 rad/s, and the motion stop never fires;
//     C4 overshoot (the largest excursion past the new reference) at most
//        5 degrees;
//     C5 the residual is recorded (printed), no limit.
//   Beyond the screen's assumptions (sliding friction a tenth of the
//   breakaway level; a constant load of 0.12 Nm on the elbow aiding or
//   opposing the motion): required only that the motion stop never
//   fires; the rest is printed. The accepted limit: with 0.9 Nm of
//   breakaway and 0.12 Nm opposing, A does not start (asserted as in
//   Part 5: the PD at its cap on every update after the step).
//
// As coded: Part 3's harness in its step mode (FrictionCase::step), the
// release's setting otherwise unchanged (the raised-forearm posture, dry
// friction on every arm joint, the elbow's simulator viscous damping at
// zero, the reply-paced 1 kHz loop with one cycle of dead time, missed
// ticks, the encoder in whole counts, the default velocity estimate, the
// 0.5 s gain ramp and the deferred engagement at the marker). The step's
// sample is the deciding one (taken: the first whose update used the new
// reference); its reading is "the reading at the step", and every time
// below counts from it. C1 to C4 are Part 5's definitions (checkReturn)
// with the new reference in place of the old: the residual is + short of
// it and - past it; the run goes on for 4 s after the step. The motion
// stop runs as the screen's observer with its reference posture taken at
// the ENGAGEMENT, not at the step (on the arm it is the release posture).
// The load acts from the engaging sample on (not from the run's first:
// see FrictionProbe), positive toward the new reference; 0.12 Nm is below
// every breakaway level, and each run checks (checkStepScenario) that at
// the step the gain ramp had completed, every arm joint had been still
// for 0.2 s, the elbow's reading was on its anchor's count, 10 degrees
// from the new reference, and the step was taken.
//
// THE WAIT IS SHORTENED: the step comes kAStepWaitS (2 s) after the
// engaging sample, not elbow::kCandidateAStepDelayS (8 s). In this
// simulation every arm joint sits exactly still from the engagement on
// (exact gravity compensation, each joint held by its friction), and the
// velocity estimate and the feedback torque are exactly zero, so the 6 s
// more change nothing but the pattern of missed ticks after the step; at
// the full wait the regular runs would take about 1.5 s each instead of
// 0.8 s and the tag over 90 s. The gain ramp completes 0.5 s after the
// engagement, 1.5 s before the step, and the rest check's 0.5 s lie after
// it. The hidden screen case below repeats the 16 corners at the full 8 s
// and prints the differences (measured 2026-12-03: at most 0.001 rad/s in
// peak speed, 0.017 degree in overshoot, 0.010 s in settling, 0.021
// degree in residual and 0.056 rad/s in the peak 10 ms encoder speed; no
// run started differently).
//
// The speed the arm's run is scored with is the PEAK 10 MS ENCODER SPEED,
// not the true joint speed: for each logged sample from the step to 4 s
// after it, the first later sample at least 10 ms on and still within
// those 4 s; the encoder readings' difference in rad over the time between
// them; the largest (the scoring tool's rule, both endpoints of every pair
// inside the scored span since its correction of 2026-12-03).
// encoderSpeed computes it from the reading the PD sees, and over 20 and
// 50 ms beside it. C3 is asserted on both speeds, the true peak and the
// peak 10 ms encoder speed at most 2.0 rad/s (reviewer, 2026-12-03), on
// the screen's corners (the first case), the rest check's step and the
// hidden screen's whole grid; beyond the screen they are printed. The
// encoder speed does not bound the true peak from above: minus the true
// peak it was +0.013 to +0.136 rad/s on the 16 corners, but -0.013 to
// +0.138 rad/s over the screen's 54 runs (below the true peak at
// breakaway 0.9 Nm, sliding 0.75 times it, rotor 0.02 kg m^2) and -0.016
// to +0.130 rad/s beyond the screen (the 16 runs that start; below at
// breakaway 0.4 Nm, sliding a tenth of it, no load), measured 2026-12-03.
//
// The rest check through the harness (the fifth to seventh cases): the
// hand of the release (FrictionCase::carry) carries the elbow before the
// step and lets go, and the step's time comes kARestWaitS (3 s) after the
// engaging sample. The elbow still but off its anchor, held there by its
// friction against the PD; sliding through the anchor's band at the
// step's time; back on the anchor after an excursion that ended more, and
// less, than elbow::kCandidateAStepRestS before the step. The boundary
// itself (the exact timing and the band's edge) is the unit tests'.
//
// The flexible joint (x7::TwoMassArm, the 13 Hz mode of Part 5's hold
// (c)) has no friction: the owner's C2 to C4 are not expected to hold on
// it and are not applied there. A pass is necessary, never sufficient.
namespace {

constexpr double kAStepWaitS = 2.0;  // [s after the engaging sample]
static_assert(kAStepWaitS >= elbow::kRampS + kStillBeforeReleaseS,
              "the ramp completes and the joint rests before the step");
static_assert(kAStepWaitS >= elbow::kRampS + elbow::kCandidateAStepRestS,
              "the rest check's span lies after the ramp");
// The rest-check cases' wait: room for the carry before the step [s after
// the engaging sample].
constexpr double kARestWaitS = 3.0;

// Part 3's harness in its step mode at candidate A: the step's direction
// `sign`, the load toward the new reference.
FrictionCase aStep(double fs, double ratio, double rotor, int sign,
                   double load_nm, double wait_s = kAStepWaitS) {
  FrictionCase c = aRelease(fs, ratio, rotor, sign, load_nm);
  c.step = true;
  c.step_rad = elbow::kCandidateAStepRad;
  c.step_delay_s = wait_s;
  return c;
}

const char* stepStateName(JointPd::StepState s) {
  switch (s) {
    case JointPd::StepState::kNone: return "none";
    case JointPd::StepState::kPending: return "pending";
    case JointPd::StepState::kTaken: return "taken";
    case JointPd::StepState::kNotAtRest: return "not at rest";
    case JointPd::StepState::kNotALift: return "not a lift";
  }
  return "?";
}

// The step scenario's preconditions, not its outcome.
void checkStepScenario(const FrictionCase& c, const FrictionResult& r) {
  INFO("step Fs " << c.fs << " ratio " << c.ratio << " rotor " << c.rotor
                  << " step " << c.sign * kRadToDeg * c.step_rad << " load "
                  << c.load_nm << " wait " << c.step_delay_s << ": "
                  << rtctrl::arm::describe(r.end));
  CHECK(r.done);  // 4 s after the step
  CHECK(r.step_after_engage_s >= elbow::kRampS);  // the ramp has completed
  CHECK(r.rest_at_release);       // every arm joint still for 0.2 s
  CHECK(r.on_reference_at_step);  // the elbow on its anchor's count
  CHECK(std::fabs(r.d_actual_deg - kRadToDeg * c.step_rad) < 0.5);
  // so the rest check passed: the step was taken
  CHECK(r.step_state == JointPd::StepState::kTaken);
}

void printStep(const FrictionCase& c, const FrictionResult& r) {
  char joint[16] = "-";  // no other joint moved at all
  if (r.other_joint >= 0) {
    std::snprintf(joint, sizeof joint, "j%d", r.other_joint);
  }
  char stop[96] = "";
  if (r.stop.kind != MotionEnvelope::Kind::kNone) {
    std::snprintf(stop, sizeof stop, " | motion stop: %s j%d %+.3f s",
                  x7::gravity::motionStopKindName(r.stop.kind), r.stop.joint,
                  r.stop.t - r.t_release);
  }
  std::printf(
      "step kp %4.1f kd %.2f cap %.1f Fs %.2f Fk %.4f rotor %.3f step %+3.0f "
      "load %+.2f | step %.3f s (%.3f after the engagement) %s at %+6.2f deg "
      "still %d on ref %d others %.3f deg | moved %d started %d residual "
      "%+6.2f deg overshoot %5.2f deg peak %5.2f rad/s peak 10/20/50 ms "
      "encoder speed %5.2f %5.2f %5.2f stop's speed %5.3f settle %5.3f s "
      "rest %d | others %6.3f deg %s | capped %4llu of %4llu%s%s\n",
      c.kp, c.kd, c.cap, c.fs, c.ratio * c.fs, c.rotor,
      c.sign * kRadToDeg * c.step_rad, c.load_nm, r.t_release,
      r.step_after_engage_s, stepStateName(r.step_state), r.d_actual_deg,
      r.rest_at_release ? 1 : 0, r.on_reference_at_step ? 1 : 0,
      r.hand_other_deg, r.moved ? 1 : 0, r.started ? 1 : 0, r.residual_deg,
      r.overshoot_deg, r.peak_speed, r.est_speed[0], r.est_speed[1],
      r.est_speed[2], r.stop_speed, r.settle_s, r.rest_end ? 1 : 0,
      r.other_deg, joint, static_cast<unsigned long long>(r.clamped),
      static_cast<unsigned long long>(r.samples), stop,
      r.done ? "" : " | INCOMPLETE");
}

FrictionResult runStepAndPrint(const FrictionCase& c) {
  const FrictionResult r = runFriction(c);
  printStep(c, r);
  checkStepScenario(c, r);
  return r;
}

// The peak encoder speeds minus the true peak speed over a set of runs,
// and the largest peak 10 ms encoder speed.
struct EstSpread {
  int runs = 0;
  double lo[kEstWindows] = {};
  double hi[kEstWindows] = {};
  double top10 = 0.0;  // [rad/s]

  void add(const FrictionResult& r) {
    for (int w = 0; w < kEstWindows; ++w) {
      const double d = r.est_speed[w] - r.peak_speed;
      lo[w] = runs == 0 ? d : std::min(lo[w], d);
      hi[w] = runs == 0 ? d : std::max(hi[w], d);
    }
    top10 = std::max(top10, r.est_speed[0]);
    ++runs;
  }
  void print(const char* what) const {
    std::printf(
        "elbow PD A %s, the peak encoder speed minus the true peak speed "
        "over %d runs [rad/s]:",
        what, runs);
    for (int w = 0; w < kEstWindows; ++w) {
      std::printf(" %.0f ms %+.3f..%+.3f;", 1e3 * kEstWindowsS[w], lo[w],
                  hi[w]);
    }
    std::printf(" the largest peak 10 ms encoder speed %.3f rad/s\n", top10);
  }
};

// A rest-check run (the fifth to seventh cases): A's step after
// kARestWaitS, the hand carrying the elbow along `legs` from carry_from_s
// after the engaging sample (FrictionCase::carry).
FrictionCase aRestCheck(double fs, double ratio, double rotor, int sign,
                        double carry_from_s,
                        std::vector<FrictionCase::CarryLeg> legs) {
  FrictionCase c = aStep(fs, ratio, rotor, sign, 0.0, kARestWaitS);
  c.carry_from_s = carry_from_s;
  c.carry = std::move(legs);
  return c;
}

void printRestCheck(const char* what, const FrictionCase& c,
                    const FrictionResult& r) {
  const double t_engage = r.t_release - r.step_after_engage_s;
  std::printf(
      "step rest check, %s: Fs %.2f Fk %.4f rotor %.3f step %+3.0f | carry "
      "from %.2f s:",
      what, c.fs, c.ratio * c.fs, c.rotor, c.sign * kRadToDeg * c.step_rad,
      c.carry_from_s);
  for (const FrictionCase::CarryLeg& leg : c.carry) {
    std::printf(" to %+.0f counts in %.2f s,", leg.counts, leg.s);
  }
  char stop[96] = "none";
  if (r.stop.kind != MotionEnvelope::Kind::kNone) {
    std::snprintf(stop, sizeof stop, "%s j%d %+.3f s",
                  x7::gravity::motionStopKindName(r.stop.kind), r.stop.joint,
                  r.stop.t - r.t_release);
  }
  std::printf(
      " let go %.3f s (after the engagement) | decided %.3f s: %s; reading "
      "%+ld counts from the anchor's, out of the band last %.3f s before, "
      "still %d, sliding %d (%.4f rad/s), hand on %d; PD answer %+.4f Nm, "
      "jump %+.3e Nm | to the end (%.0f s): reference off the anchor at "
      "most %.4f rad, reading moved %ld counts, true position %.4f mrad, at "
      "rest at the end %d | motion stop: %s (its largest mean speed %.3f "
      "rad/s)%s\n",
      r.t_carry_release < 0.0 ? -1.0 : r.t_carry_release - t_engage,
      r.step_after_engage_s, stepStateName(r.step_state), r.step_off_counts,
      r.band_left_s, r.rest_at_release ? 1 : 0, r.step_sliding ? 1 : 0,
      r.step_speed, r.hand_at_step ? 1 : 0, r.tau_step, r.tau_jump,
      kAfterReleaseS, r.ref_off_anchor, r.enc_moved, 1e3 * r.true_moved,
      r.rest_end ? 1 : 0, stop, r.stop_speed, r.done ? "" : " | INCOMPLETE");
}

// A step not taken: dropped for good, the run stays a hold.
void checkNotTaken(const FrictionResult& r) {
  CHECK(r.done);  // 4 s after the step's time
  CHECK(r.step_state == JointPd::StepState::kNotAtRest);
  // the reference at the anchor from the engagement to the end
  CHECK(r.ref_off_anchor == 0.0);
  CHECK(r.stop.kind == MotionEnvelope::Kind::kNone);
}

// The corners of the screen's friction, as Part 5's first case.
bool aCorner(const FrictionCase& c) {
  return (c.fs == 0.4 || c.fs == 0.9) && (c.ratio == 1.0 || c.ratio == 0.5) &&
         (c.rotor == kRotors[0] || c.rotor == kRotors[2]);
}

// ----- the flexible joint's step

struct FlexStepResult {
  bool done = false;           // the run went on to 4 s after the step
  double t_step = -1.0;        // [s] the step's sample (as in the step mode)
  bool on_reference = false;   // the link's reading on the anchor's count
  // the rest check's outcome there (JointPd::startStep)
  JointPd::StepState step_state = JointPd::StepState::kNone;
  double rest_speed = 0.0;     // [rad/s] largest |link speed| from the
                               // engagement to the step
  double peak_speed = 0.0;     // [rad/s] largest |link speed| after it
  double est10 = 0.0;          // [rad/s] peak 10 ms encoder speed, link
  double peak_deflection = 0.0;  // [rad] largest |q_m - q_l| after it
  double overshoot_deg = 0.0;  // the link past the new reference
  double residual_deg = 0.0;   // + short of the new reference, - past it
  double settle_s = 0.0;       // [s after the step] the last sample with
                               // the link's encoder more than 2 counts from
                               // its final reading (0 when never)
  double pp_before = 0.0;      // [rad] the link's peak-to-peak (true) over
  double pp_last = 0.0;        //   the second before the last, the last
  long enc_pp_before = 0;      // [counts] the same on its encoder
  long enc_pp_last = 0;
  bool capped_end = false;     // the PD's last update was capped
  std::uint64_t capped_last = 0;  // capped updates in the last second
  std::uint64_t clamped = 0;   // after the step
  std::uint64_t samples = 0;
  MotionEnvelope::Stop stop;   // the first, had the stop been running
  double stop_speed = 0.0;     // [rad/s] its largest mean speed inside
                               // its limits (FrictionResult::stop_speed)
};

// The app's timing on the flexible joint: the deferred engagement at the
// marker, the gain ramp, the step elbow::kCandidateAStepDelayS after the
// engaging sample (the full wait: this fixture is cheap), 4 s after it.
// The motion stop runs as an observer over the link's measured position
// from the engaging sample on (FlexProbe's, armed at the engagement).
struct FlexStepProbe : CycleObserver {
  FlexStepProbe(x7::TwoMassArm& plant, JointPd& pd, int joint, int sign,
                double step_rad, FlexStepResult& r)
      : plant_(plant), pd_(pd), joint_(joint), sign_(sign),
        step_rad_(step_rad), r_(r) {
    history_.reserve(static_cast<std::size_t>(kAfterReleaseS / 0.001) + 16);
  }

  bool observe(double t, const JointState& state, const CommandSnapshot&,
               const JointCommand&, const CommandReceipt&) override {
    const int j = joint_;
    if (!engage_asked_ && t >= kEngageS) engage_asked_ = pd_.engage();
    if (!pd_.engaged()) return true;
    double measured[kCanonicalDof];
    for (int i = 0; i < kCanonicalDof; ++i) measured[i] = state.q[i];
    if (!envelope_.armed()) {
      envelope_.arm(t, measured);
      if (!pd_.startStep(j, pd_.engageTime() + elbow::kCandidateAStepDelayS,
                         sign_ * step_rad_, kStepRestBand,
                         elbow::kCandidateAStepRestS)) {
        return false;  // not done
      }
    } else if (!envelope_.stopped() && envelope_.update(t, measured)) {
      r_.stop = envelope_.stop();
    }
    const double link = plant_.linkPos(j);
    const double q_ref = pd_.anchor(j) + sign_ * step_rad_;
    const long counts = std::lround(state.q[j] / kPosLsb);
    if (r_.t_step < 0.0) {
      r_.rest_speed = std::max(r_.rest_speed, std::fabs(plant_.linkVel(j)));
      r_.step_state = pd_.stepState(j);
      if (r_.step_state == JointPd::StepState::kPending) return true;
      // the deciding update (taken: the first with the new reference)
      r_.t_step = t;
      r_.on_reference = counts == std::lround(pd_.anchor(j) / kPosLsb);
      clamped_step_ = pd_.clampedUpdates(j);
      history_.emplace_back(0.0, counts);
      return true;
    }
    const double since = t - r_.t_step;
    ++r_.samples;
    r_.peak_speed = std::max(r_.peak_speed, std::fabs(plant_.linkVel(j)));
    r_.peak_deflection = std::max(r_.peak_deflection,
                                  std::fabs(plant_.motorPos(j) - link));
    r_.overshoot_deg =
        std::max(r_.overshoot_deg, kRadToDeg * sign_ * (link - q_ref));
    history_.emplace_back(since, counts);
    if (since >= kAfterReleaseS - 2.0 && since < kAfterReleaseS - 1.0) {
      before_.add(link, counts);
    } else if (since >= kAfterReleaseS - 1.0) {
      last_.add(link, counts);
      if (pd_.telemetry(j).clamped) ++r_.capped_last;
    }
    if (since < kAfterReleaseS - 1e-9) return true;
    // the end: 4 s after the step
    r_.residual_deg = -kRadToDeg * sign_ * (link - q_ref);
    r_.capped_end = pd_.telemetry(j).clamped;
    r_.clamped = pd_.clampedUpdates(j) - clamped_step_;
    for (auto it = history_.rbegin(); it != history_.rend(); ++it) {
      if (std::labs(it->second - counts) > kMovedCounts) {
        r_.settle_s = it->first;
        break;
      }
    }
    r_.est10 = encoderSpeed(history_, kEstWindowsS[0], kAfterReleaseS);
    r_.pp_before = before_.hi - before_.lo;
    r_.pp_last = last_.hi - last_.lo;
    r_.enc_pp_before = before_.c_hi - before_.c_lo;
    r_.enc_pp_last = last_.c_hi - last_.c_lo;
    for (int i = 0; i < x7::gravity::kStopJoints; ++i) {
      r_.stop_speed = std::max(r_.stop_speed, envelope_.maxSpeed(i));
    }
    r_.done = true;
    return false;
  }

  struct Range {
    double lo = 1e9, hi = -1e9;
    long c_lo = 0, c_hi = 0;
    bool any = false;
    void add(double q, long c) {
      lo = std::min(lo, q);
      hi = std::max(hi, q);
      c_lo = any ? std::min(c_lo, c) : c;
      c_hi = any ? std::max(c_hi, c) : c;
      any = true;
    }
  };

  x7::TwoMassArm& plant_;
  JointPd& pd_;
  const int joint_;
  const int sign_;
  const double step_rad_;  // [rad] unsigned
  FlexStepResult& r_;
  MotionEnvelope envelope_;
  bool engage_asked_ = false;
  std::uint64_t clamped_step_ = 0;
  Range before_, last_;
  std::vector<std::pair<double, long>> history_;  // (since, counts)
};

// runFlex's fixture (c's plant, loop and encoder) without the initial gear
// deflection (c.deflect is not used: the joint rests from the start), with
// the app's engagement and ramp, stepped in the direction `sign` by
// `step_rad` (the joint's own step in the tuning table when not given).
// `hysteresis` runs the PD with candidate A's optional velocity estimate
// (arm_pd::kVelocityHysteresis and kVelocityResidualTau).
FlexStepResult runFlexStep(const FlexCase& c, int sign, double step_rad = 0.0,
                           bool hysteresis = false) {
  if (step_rad <= 0.0) step_rad = tuning::arm_pd::kJoints[c.joint].step_rad;
  x7::TwoMassArm::Options topt;
  topt.control_dt = 0.001;
  topt.joints[c.joint] =
      x7::TwoMassArm::plantMode(c.j_l, c.j_m, c.f_hz, c.zeta);
  topt.joints[c.joint].b_l = c.b_l;
  x7::TwoMassArm plant{topt};
  x7::LaggedArmOptions lag;
  lag.delay_cycles = c.delay_cycles;
  lag.first_passthrough = false;
  lag.quantize_pos = c.quantize;
  x7::LaggedArm lagged{plant, kVelTau, lag};
  ChainModel model{kModelPath};
  model.scaleMassProperties(1e-9);  // no gravity, as runFlex
  JointMap map{model};
  JointPd pd{model, map};
  pd.setJoint(c.joint, c.kp, c.kd, c.cap);
  pd.setVelocityFilterTau(elbow::kVelocityFilterTau);
  if (hysteresis) {
    pd.setVelocityHysteresis(tuning::arm_pd::kVelocityHysteresis);
    pd.setVelocityResidualTau(tuning::arm_pd::kVelocityResidualTau);
  }
  pd.setRampTime(elbow::kRampS);
  pd.setDeferredEngage(true);

  FlexStepResult r;
  REQUIRE(plant.setMode(ControlMode::Current));
  REQUIRE(plant.activate());
  FlexStepProbe probe{plant, pd, c.joint, sign, step_rad, r};
  RunReport report;
  const double run_cap_s =  // a backstop: the probe ends the run
      kEngageS + elbow::kCandidateAStepDelayS + kAfterReleaseS + 1.0;
  (void)rtctrl::arm::run(lagged, pd, run_cap_s, &probe, &report,
                         rtctrl::arm::replyPaced1kHzPolicy());
  return r;
}

}  // namespace

// (No commas in Part 6's names: a Catch2 filter splits there.)
TEST_CASE("elbow PD candidate A step: by 10 degrees on the screen's friction "
          "the elbow starts and rests within 2 s below 2 rad/s and at most 5 "
          "degrees past the new reference",
          "[joint_pd][elbow][sim][1khz][elbow_pd_a_step]") {
  // Part 5's first case with the step: breakaway 0.4 and 0.9 Nm, sliding
  // 1.0 and 0.5 times it, rotor inertia 0.005 and 0.05 kg m^2, both
  // directions: 16 runs. The hidden screen case below ran the step over
  // the screen's 54 runs (2026-12-03): every worst figure is on these
  // corners: peak speed 1.63 rad/s (0.4 Nm, 0.5, 0.005), overshoot 3.77
  // degrees and settling 0.60 s (0.4 Nm, 0.5, 0.05), residual +5.26
  // degrees (0.9 Nm, 1.0, 0.005) and -2.65 degrees (0.4 Nm, 0.5, 0.005),
  // and the peak 10 ms encoder speed 1.69 rad/s (0.4 Nm, 0.5, 0.005).
  AWorst worst;
  EstSpread spread;
  for (double fs : {0.4, 0.9}) {
    for (double ratio : {1.0, 0.5}) {
      for (double rotor : {kRotors[0], kRotors[2]}) {
        for (int sign : kSigns) {
          const FrictionCase c = aStep(fs, ratio, rotor, sign, 0.0);
          const FrictionResult r = runStepAndPrint(c);
          worst.add(r);
          spread.add(r);
          INFO("Fs " << fs << " ratio " << ratio << " rotor " << rotor
                     << " step " << sign * kRadToDeg * c.step_rad);
          checkReturn(r.started, r.settle_s, r.rest_end, r.peak_speed, r.stop,
                      r.overshoot_deg);
          // C3 on the speed the arm's run is scored with
          CHECK(r.est_speed[0] <= kAPeakSpeed);
        }
      }
    }
  }
  worst.print("step on the screen's friction");
  spread.print("step on the screen's friction");
}

TEST_CASE("elbow PD candidate A step: beyond the screen's friction the motion "
          "stop never fires and the elbow stays put only where breakaway and "
          "an opposing load reach the cap",
          "[joint_pd][elbow][sim][1khz][elbow_pd_a_step]") {
  // Part 5's second case with the step: the lightest rotor inertia, both
  // directions, breakaway 0.4 and 0.9 Nm, sliding a tenth of it with no
  // load and with 0.12 Nm aiding or opposing the motion toward the new
  // reference, and sliding half of it with the load either way: 20 runs.
  // The load acts from the engaging sample on; checkStepScenario checks
  // that the elbow is still at rest on its reference at the step.
  // Required: the motion stop never fires. The rest is printed. Measured
  // 2026-12-03: it does not fire, but at breakaway 0.4 Nm, sliding a tenth
  // of it, with the load aiding, the stop's own largest mean speed is
  // 1.994 rad/s, 0.006 rad/s inside its limit (true peak 2.03 rad/s,
  // peak 10 ms encoder speed 2.15 rad/s, overshoot 5.66 degrees: beyond
  // the screen, printed only).
  struct Variant {
    double ratio, load;
  };
  const Variant variants[] = {{kAOffScreenRatio, 0.0},
                              {kAOffScreenRatio, kAOffScreenLoadNm},
                              {kAOffScreenRatio, -kAOffScreenLoadNm},
                              {0.5, kAOffScreenLoadNm},
                              {0.5, -kAOffScreenLoadNm}};
  // By arithmetic, as in Part 5: 10 degrees from the new reference the PD
  // asks Kp x 0.175 rad = 1.40 Nm and the cap passes 1.0 Nm; with the load
  // the elbow feels 1.0 Nm + the load. Where that does not pass the
  // breakaway level (0.88 Nm against 0.9 Nm) the elbow stays at the old
  // reference, the PD at its cap on every update after the step: the
  // accepted limit. Everywhere else the margin is 0.1 Nm or more.
  const double pd_at_step =
      std::min(kA.kp * elbow::kCandidateAStepRad, kA.cap);
  AWorst worst;  // the runs that start
  EstSpread spread;
  int stays = 0;
  for (double fs : {0.4, 0.9}) {
    for (const Variant& v : variants) {
      for (int sign : kSigns) {
        const FrictionCase c = aStep(fs, v.ratio, kRotors[0], sign, v.load);
        const FrictionResult r = runStepAndPrint(c);
        INFO("Fs " << fs << " ratio " << v.ratio << " load " << v.load
                   << " step " << sign * kRadToDeg * c.step_rad);
        CHECK(r.stop.kind == MotionEnvelope::Kind::kNone);
        if (pd_at_step + c.load_nm <= c.fs) {
          ++stays;
          std::printf(
              "    did not start (the accepted limit): breakaway %.2f Nm "
              "against the PD's %.1f Nm cap and a load of %+.2f Nm\n",
              c.fs, kA.cap, c.load_nm);
          CHECK_FALSE(r.started);
          CHECK(r.samples > 0);
          CHECK(r.clamped == r.samples);
        } else {
          CHECK(r.started);
          worst.add(r);
          spread.add(r);
        }
      }
    }
  }
  // breakaway 0.9 Nm with the opposing load, both sliding ratios, both
  // directions
  CHECK(stays == 4);
  worst.print(
      "step beyond the screen's friction, the runs that start (printed, not "
      "asserted)");
  spread.print("step beyond the screen's friction, the runs that start");
}

TEST_CASE("elbow PD candidate A step: the step beside the release at the "
          "screen's corners",
          "[joint_pd][elbow][sim][1khz][elbow_pd_a_step]") {
  // The 16 corners of the first case, each run twice: the release (Part
  // 5's harness, from D) and the step toward the same side (the step's
  // direction is -D's: the joint moves the same way in both). One table
  // line per corner and the largest differences over the corners.
  // Printed only: the checks are each scenario's preconditions.
  struct Row {
    FrictionCase release, step;
    FrictionResult r_release, r_step;
  };
  std::vector<Row> rows;
  for (double fs : {0.4, 0.9}) {
    for (double ratio : {1.0, 0.5}) {
      for (double rotor : {kRotors[0], kRotors[2]}) {
        for (int sign : kSigns) {
          Row row;
          row.release = aRelease(fs, ratio, rotor, sign, 0.0);
          row.step = aStep(fs, ratio, rotor, -sign, 0.0);
          row.r_release = runAndPrint(row.release);
          row.r_step = runStepAndPrint(row.step);
          rows.push_back(row);
        }
      }
    }
  }
  std::printf(
      "\nelbow PD A release beside step: per corner the release from D and "
      "the step of the opposite sign (the same direction of motion); "
      "started (1/0); peak = the true peak speed, e10/e20/e50 = the peak "
      "10/20/50 ms encoder speed [rad/s]; overshoot and residual [deg]; "
      "settle [s]\n");
  std::printf(
      "%5s %5s %5s %4s %4s | release: %2s %5s %5s %5s %5s %5s %6s %6s | "
      "step: %2s %5s %5s %5s %5s %5s %6s %6s | step - release: %6s %6s "
      "%6s %6s %6s\n",
      "Fs", "ratio", "rotor", "D", "step", "st", "peak", "e10", "e20", "e50",
      "over", "settle", "resid", "st", "peak", "e10", "e20", "e50", "over",
      "settle", "resid", "peak", "e10", "over", "settle", "resid");
  constexpr int kFigures = 5;
  const char* names[kFigures] = {
      "peak speed [rad/s]", "peak 10 ms encoder speed [rad/s]",
      "overshoot [deg]", "settle [s]", "residual [deg]"};
  double lo[kFigures] = {};
  double hi[kFigures] = {};
  int started_differs = 0;
  bool first = true;
  for (const Row& row : rows) {
    const FrictionResult& a = row.r_release;
    const FrictionResult& b = row.r_step;
    const double d[kFigures] = {
        b.peak_speed - a.peak_speed, b.est_speed[0] - a.est_speed[0],
        b.overshoot_deg - a.overshoot_deg, b.settle_s - a.settle_s,
        b.residual_deg - a.residual_deg};
    for (int k = 0; k < kFigures; ++k) {
      lo[k] = first ? d[k] : std::min(lo[k], d[k]);
      hi[k] = first ? d[k] : std::max(hi[k], d[k]);
    }
    first = false;
    if (a.started != b.started) ++started_differs;
    std::printf(
        "%5.2f %5.2f %5.3f %+4.0f %+4.0f | release: %2d %5.2f %5.2f %5.2f "
        "%5.2f %5.2f %6.3f %+6.2f | step: %2d %5.2f %5.2f %5.2f %5.2f %5.2f "
        "%6.3f %+6.2f | step - release: %+6.2f %+6.2f %+6.2f %+6.3f "
        "%+6.2f\n",
        row.release.fs, row.release.ratio, row.release.rotor,
        row.release.sign * row.release.d_deg,
        row.step.sign * kRadToDeg * row.step.step_rad, a.started ? 1 : 0,
        a.peak_speed, a.est_speed[0], a.est_speed[1], a.est_speed[2],
        a.overshoot_deg, a.settle_s, a.residual_deg, b.started ? 1 : 0,
        b.peak_speed, b.est_speed[0], b.est_speed[1], b.est_speed[2],
        b.overshoot_deg, b.settle_s, b.residual_deg, d[0], d[1], d[2], d[3],
        d[4]);
  }
  std::printf(
      "elbow PD A step - release over the %zu corners (lowest..highest):",
      rows.size());
  for (int k = 0; k < kFigures; ++k) {
    std::printf(" %s %+.3f..%+.3f;", names[k], lo[k], hi[k]);
  }
  std::printf(" started differs in %d\n", started_differs);
}

TEST_CASE("elbow PD candidate A step: on the 13 Hz flexible joint the run "
          "completes and the oscillation does not grow",
          "[joint_pd][elbow][sim][1khz][flex][elbow_pd_a_step]") {
  // Part 5's hold (c) fixture (x7::TwoMassArm, the planted 13 Hz mode,
  // zeta 0.05, no link damping, one cycle of dead time, the encoder in
  // whole counts, no flicker, no gravity) at every motor inertia, both
  // directions: 6 runs. Engaged at the marker with the gain ramp, at rest
  // (no initial gear deflection), stepped by elbow::kCandidateAStepRad
  // elbow::kCandidateAStepDelayS after the engagement, 4 s after the step.
  // FRICTIONLESS: the owner's C2 to C4 are not expected to hold here and
  // are not applied. Asserted only: the step is taken (the fixture rests on
  // its anchor before it; so a dropped step cannot pass as an oscillation
  // that does not grow), the run completes, and the oscillation does not
  // grow (the link's peak-to-peak, true position, over the last second is
  // no larger than over the second before it). Printed: the peak link
  // speed (and the peak 10 ms encoder speed of the link's encoder), the
  // peak gear deflection, the link's overshoot past the new reference, the
  // time after which the link's encoder stays within 2 counts of its final
  // reading, whether the PD is capped at the end, and the first sample at
  // which the motion stop (an observer over the link's measured position,
  // its posture taken at the engagement) would have ended the run.
  // Measured 2026-12-03 (J_m 0.005, 0.02, 0.05; both directions alike):
  // peak link speed 1.99, 1.82, 1.47 rad/s; peak gear deflection 55.6,
  // 13.9, 5.6 mrad; overshoot 4.75, 5.36, 6.13 degrees; within 2 counts
  // of the final reading after 1.12, 1.55, 2.55 s; not capped at the end;
  // the motion stop never fires (its mean speed at most 1.87 rad/s).
  for (double j_m : kRotors) {
    for (int sign : kSigns) {
      FlexCase c;
      c.kp = kA.kp;
      c.kd = kA.kd;
      c.cap = kA.cap;
      c.j_m = j_m;
      const FlexStepResult r = runFlexStep(c, sign);
      char stop[96] = "none";
      if (r.stop.kind != MotionEnvelope::Kind::kNone) {
        std::snprintf(stop, sizeof stop, "%s j%d %+.3f s, value %.3f",
                      x7::gravity::motionStopKindName(r.stop.kind),
                      r.stop.joint, r.stop.t - r.t_step, r.stop.value);
      }
      std::printf(
          "elbow PD A flex step J_m %.3f step %+3.0f deg | step %.3f s, "
          "before it: link speed <= %.2g rad/s, on ref %d, %s | peak link "
          "speed %5.3f rad/s (peak 10 ms encoder speed %5.3f), peak gear "
          "deflection %6.2f mrad, overshoot %5.2f deg, residual %+6.3f deg, "
          "within 2 counts of the "
          "final reading after %5.3f s | link p2p second before last %5.2f "
          "mrad (%ld counts), last %5.2f mrad (%ld counts) | capped at the "
          "end %d, in the last second %llu, after the step %llu of %llu | "
          "motion stop: %s (its largest mean speed %5.3f rad/s)%s\n",
          j_m, sign * kRadToDeg * elbow::kCandidateAStepRad, r.t_step,
          r.rest_speed, r.on_reference ? 1 : 0, stepStateName(r.step_state),
          r.peak_speed, r.est10,
          1e3 * r.peak_deflection, r.overshoot_deg, r.residual_deg,
          r.settle_s, 1e3 * r.pp_before, r.enc_pp_before, 1e3 * r.pp_last,
          r.enc_pp_last, r.capped_end ? 1 : 0,
          static_cast<unsigned long long>(r.capped_last),
          static_cast<unsigned long long>(r.clamped),
          static_cast<unsigned long long>(r.samples), stop, r.stop_speed,
          r.done ? "" : " | INCOMPLETE");
      INFO("J_m " << j_m << " step " << sign);
      CHECK(r.step_state == JointPd::StepState::kTaken);
      CHECK(r.done);
      CHECK(r.pp_last <= r.pp_before);
    }
  }
}

TEST_CASE("elbow PD candidate A step: still off its anchor the elbow is not "
          "stepped and stays put",
          "[joint_pd][elbow][sim][1khz][elbow_pd_a_step]") {
  // The rest check through the harness: the elbow at rest OFF its anchor
  // at the step's time, held there by its friction against the PD. The
  // first case's setting at breakaway 0.9 Nm (sliding 1.0 times it, the
  // lightest rotor inertia): the hand carries the elbow from the gain
  // ramp's end on, over 1 s, to 57 counts (5.0 degrees, the reviewer's
  // example) from the anchor's reading on the side away from the step,
  // and lets go once every arm joint has been still for 0.1 s. There the
  // PD answers about Kp x 57 counts = 0.70 Nm, below the breakaway level,
  // and the elbow stays. The step's time comes kARestWaitS after the
  // engaging sample; both directions: 2 runs. Asserted: at the step's
  // time the hand is gone, the elbow at rest (every arm joint still for
  // 0.2 s, the elbow held by its friction) with its reading out of the
  // anchor's band; the step is not taken (kNotAtRest), the reference stays
  // at the anchor to the end (4 s on), the PD's answer does not jump at
  // the step's time (no change beyond 1e-9 Nm from the update before),
  // the elbow does not move (its reading and its true position unchanged,
  // at rest at the end), and the motion stop never fires (from the
  // engagement on, the carry included). Measured 2026-12-03 (both
  // directions alike): the hand let go 1.85 s after the engagement; at
  // the step's time the reading 57 counts off, the PD's answer 0.6995 Nm,
  // its change from the update before exactly 0; to the end the
  // reference, the reading and the true position exactly unchanged; the
  // stop's largest mean speed 0.180 rad/s (the carry).
  constexpr double kOffCounts = 57.0;
  for (int sign : kSigns) {
    const FrictionCase c =
        aRestCheck(0.9, 1.0, kRotors[0], sign, elbow::kRampS + kHandStartS,
                   {{1.0, -sign * kOffCounts}});
    const FrictionResult r = runFriction(c);
    printRestCheck("still off its anchor", c, r);
    INFO("step " << sign * kRadToDeg * c.step_rad << ": "
                 << rtctrl::arm::describe(r.end));
    // the scenario
    CHECK_FALSE(r.hand_at_step);
    CHECK(r.rest_at_release);
    CHECK_FALSE(r.step_sliding);
    CHECK(std::labs(r.step_off_counts) > elbow::kCandidateAStepRestCounts);
    CHECK(-sign * r.step_off_counts > 0);  // on the side it was carried to
    CHECK(std::fabs(r.tau_step) < c.fs);  // held against the PD
    // the outcome
    checkNotTaken(r);
    CHECK(std::fabs(r.tau_jump) <= 1e-9);
    CHECK(r.enc_moved == 0);
    CHECK(r.true_moved == 0.0);
    CHECK(r.rest_end);
  }
}

TEST_CASE("elbow PD candidate A step: sliding through its anchor's band at "
          "the step's time the elbow is not stepped",
          "[joint_pd][elbow][sim][1khz][elbow_pd_a_step]") {
  // The rest check through the harness: the elbow MOVING at the step's
  // time, its reading inside the anchor's band. The first case's setting
  // at breakaway 0.4 Nm (sliding 0.5 times it, the lightest rotor
  // inertia): the hand carries the elbow 6 counts from the anchor's
  // reading on the side away from the step over 0.6 s, then drags it
  // across the anchor to 6 counts on the step's side over 1.5 s (minimum
  // jerk, the target's speed at most 0.023 rad/s), the target on the
  // anchor's reading at the step's time (kARestWaitS after the engaging
  // sample); the hand lets go after the drag. Both directions: 2 runs.
  // Asserted: at the step's time the hand is on and the elbow sliding,
  // its reading within the band, which it entered less than
  // elbow::kCandidateAStepRestS before; the step is not taken
  // (kNotAtRest), the reference stays at the anchor to the end (4 s on),
  // and the motion stop never fires. The PD's answer moves with the elbow
  // here and is printed only. Measured 2026-12-03 (both directions alike):
  // at the step's time the reading on the anchor's count, the elbow
  // sliding at 0.023 rad/s, the band entered 0.092 s before; the PD's
  // answer 0.1 mNm, its change from the update before 0.04 mNm.
  constexpr double kSideCounts = 6.0;
  constexpr double kOutS = 0.6;
  constexpr double kAcrossS = 1.5;
  for (int sign : kSigns) {
    const FrictionCase c = aRestCheck(
        0.4, 0.5, kRotors[0], sign, kARestWaitS - kAcrossS / 2.0 - kOutS,
        {{kOutS, -sign * kSideCounts}, {kAcrossS, sign * kSideCounts}});
    const FrictionResult r = runFriction(c);
    printRestCheck("sliding through the band", c, r);
    INFO("step " << sign * kRadToDeg * c.step_rad << ": "
                 << rtctrl::arm::describe(r.end));
    // the scenario
    CHECK(r.hand_at_step);
    CHECK(r.step_sliding);
    CHECK(std::labs(r.step_off_counts) <= elbow::kCandidateAStepRestCounts);
    CHECK(r.band_left_s >= 0.0);
    CHECK(r.band_left_s < elbow::kCandidateAStepRestS);
    // the outcome
    checkNotTaken(r);
  }
}

TEST_CASE("elbow PD candidate A step: back on its anchor in time the elbow is "
          "stepped and scored as on the corners and too late it is not",
          "[joint_pd][elbow][sim][1khz][elbow_pd_a_step]") {
  // The rest check through the harness: an excursion out of the anchor's
  // band that ends with the elbow back within one count of its anchor and
  // at rest, more or less than elbow::kCandidateAStepRestS before the
  // step's time. The first case's corner of the highest peak speeds
  // (breakaway 0.4 Nm, sliding 0.5 times it, the lightest rotor inertia);
  // the hand (kCarryStiffness: it stops the elbow within 0.4 / 3000 rad,
  // 0.1 count, of its target) puts it back on the anchor's count. The
  // hand carries the elbow 20 counts from the
  // anchor's reading on the side away from the step over 0.3 s, back to
  // the anchor's reading over 0.4 s, and lets go once every arm joint has
  // been still for 0.1 s. The return ends kInTimeS (0.62 s) or kTooLateS
  // (0.22 s) before the step's time (kARestWaitS after the engaging
  // sample); the elbow's reading re-enters the band about 0.08 s before
  // that (printed: "out of the band last ... before"), so 0.7 s and 0.3 s
  // before the step's time, 0.2 s either side of the boundary. Both
  // directions: 4 runs. Asserted: at the step's time the hand is gone, the
  // elbow at rest with its reading within one count of the anchor's, and
  // out of the band last more (in time) or less (too late) than
  // elbow::kCandidateAStepRestS before. In time: the step is taken and
  // the response is scored as the first case's (C1 to C4, the peak 10 ms
  // encoder speed, the step's size). Too late: not taken, the reference at
  // the anchor to the end (4 s on), no jump of the PD's answer, the elbow
  // unmoved, the motion stop silent. The exact boundary (0.5 s, the
  // band's edge) is the unit tests' (JointPd's). Measured 2026-12-03 (both
  // directions alike): the reading back on the anchor's count, out of the
  // band last 0.701 s (in time) and 0.301 s (too late) before the step's
  // time, the hand gone 0.46 s and 0.06 s before it. In time: started,
  // peak 1.62 rad/s, peak 10 ms encoder speed 1.69 rad/s, overshoot 2.64
  // degrees, at rest after 0.203 s, residual -2.64 degrees (the first
  // case at this corner: peak 1.62 and 1.63 rad/s, 1.69 rad/s, overshoot
  // 2.62 and 2.65 degrees, at rest after 0.382 and 0.201 s, residual
  // -0.83 and -2.65 degrees). Too late: the PD's answer and the elbow
  // exactly unchanged.
  constexpr double kExcursionCounts = 20.0;
  constexpr double kOutS = 0.3;
  constexpr double kBackS = 0.4;
  constexpr double kInTimeS = 0.62;
  constexpr double kTooLateS = 0.22;
  for (int sign : kSigns) {
    for (bool in_time : {true, false}) {
      const double end_s = kARestWaitS - (in_time ? kInTimeS : kTooLateS);
      const FrictionCase c =
          aRestCheck(0.4, 0.5, kRotors[0], sign, end_s - kOutS - kBackS,
                     {{kOutS, -sign * kExcursionCounts}, {kBackS, 0.0}});
      const FrictionResult r = runFriction(c);
      printRestCheck(in_time ? "back on the anchor in time"
                             : "back on the anchor too late",
                     c, r);
      INFO("step " << sign * kRadToDeg * c.step_rad << " in time " << in_time
                   << ": " << rtctrl::arm::describe(r.end));
      // the scenario
      CHECK(r.done);
      CHECK_FALSE(r.hand_at_step);
      CHECK_FALSE(r.step_sliding);
      CHECK(std::labs(r.step_off_counts) <=
            elbow::kCandidateAStepRestCounts);
      CHECK(r.band_left_s >= 0.0);  // it did leave the band
      if (in_time) {
        printStep(c, r);
        CHECK(r.band_left_s > elbow::kCandidateAStepRestS);
        CHECK(r.rest_at_release);  // every arm joint still for 0.2 s
        CHECK(std::fabs(r.d_actual_deg - kRadToDeg * c.step_rad) < 0.5);
        // the outcome: taken, and scored as the first case
        CHECK(r.step_state == JointPd::StepState::kTaken);
        checkReturn(r.started, r.settle_s, r.rest_end, r.peak_speed, r.stop,
                    r.overshoot_deg);
        CHECK(r.est_speed[0] <= kAPeakSpeed);
      } else {
        CHECK(r.band_left_s < elbow::kCandidateAStepRestS);
        // the outcome
        checkNotTaken(r);
        CHECK(std::fabs(r.tau_jump) <= 1e-9);
        CHECK(r.enc_moved == 0);
        CHECK(r.true_moved == 0.0);
        CHECK(r.rest_end);
      }
    }
  }
}

// Hidden, exploratory, not part of the suite: the step over the screen's
// whole grid at A (breakaway 0.4, 0.65, 0.9 Nm; sliding 1.0, 0.75, 0.5
// times it; rotor inertia 0.005, 0.02, 0.05 kg m^2; both directions: 54
// runs at the regular cases' wait), to check that the regular case's 16
// corners hold the grid's worst run for each figure; then the 16 corners
// again at the app's full wait (elbow::kCandidateAStepDelayS), beside the
// shortened wait's. Asserted on the grid's runs: C3 on the peak 10 ms
// encoder speed (at most 2.0 rad/s; the speed the arm's run is scored
// with, reviewer 2026-12-03). Otherwise measurements only: the checks are
// the scenario's preconditions.
TEST_CASE("elbow PD candidate A step screen: the step over the screen's grid "
          "and the corners at the app's wait",
          "[.][elbow_pd_a_step_screen]") {
  std::printf(
      "\nelbow PD A step screen: Part 3's harness in its step mode (no "
      "hand; the reference steps by %.1f deg %.1f s after the engaging "
      "sample, the app's wait %.1f s in the last part). Exploratory: "
      "asserted about the outcome only the grid's peak 10 ms encoder speed, "
      "at most %.1f rad/s.\n",
      kRadToDeg * elbow::kCandidateAStepRad, kAStepWaitS,
      elbow::kCandidateAStepDelayS, kAPeakSpeed);
  struct Run {
    FrictionCase c;
    FrictionResult r;
  };
  std::vector<Run> runs;
  AWorst all;
  AWorst corners;
  EstSpread spread;
  for (double fs : kBreakaways) {
    for (double ratio : kSlidingRatios) {
      for (double rotor : kRotors) {
        for (int sign : kSigns) {
          const FrictionCase c = aStep(fs, ratio, rotor, sign, 0.0);
          const FrictionResult r = runStepAndPrint(c);
          runs.push_back({c, r});
          all.add(r);
          spread.add(r);
          if (aCorner(c)) corners.add(r);
          INFO("Fs " << fs << " ratio " << ratio << " rotor " << rotor
                     << " step " << sign * kRadToDeg * c.step_rad);
          CHECK(r.est_speed[0] <= kAPeakSpeed);  // C3, scored speed
        }
      }
    }
  }
  all.print("step screen, the whole grid");
  corners.print("step screen, the corners");
  spread.print("step screen, the whole grid");
  struct Figure {
    const char* name;
    double (*get)(const FrictionResult&);
    int worse;  // +1: the largest is the worst, -1: the smallest
  };
  const Figure figures[] = {
      {"peak speed [rad/s]",
       [](const FrictionResult& r) { return r.peak_speed; }, 1},
      {"peak 10 ms encoder speed [rad/s]",
       [](const FrictionResult& r) { return r.est_speed[0]; }, 1},
      {"overshoot [deg]",
       [](const FrictionResult& r) { return r.overshoot_deg; }, 1},
      {"settle [s]", [](const FrictionResult& r) { return r.settle_s; }, 1},
      {"residual highest [deg]",
       [](const FrictionResult& r) { return r.residual_deg; }, 1},
      {"residual lowest [deg]",
       [](const FrictionResult& r) { return r.residual_deg; }, -1}};
  for (const Figure& f : figures) {
    const Run* grid = nullptr;
    const Run* corner = nullptr;
    for (const Run& run : runs) {
      const double v = f.worse * f.get(run.r);
      if (grid == nullptr || v > f.worse * f.get(grid->r)) grid = &run;
      if (aCorner(run.c) &&
          (corner == nullptr || v > f.worse * f.get(corner->r))) {
        corner = &run;
      }
    }
    REQUIRE(grid != nullptr);
    REQUIRE(corner != nullptr);
    std::printf(
        "elbow PD A step screen, worst %-32s grid %+8.3f (Fs %.2f ratio %.2f "
        "rotor %.3f step %+3.0f), corners %+8.3f (Fs %.2f ratio %.2f rotor "
        "%.3f step %+3.0f): %s\n",
        f.name, f.get(grid->r), grid->c.fs, grid->c.ratio, grid->c.rotor,
        grid->c.sign * kRadToDeg * grid->c.step_rad, f.get(corner->r),
        corner->c.fs, corner->c.ratio, corner->c.rotor,
        corner->c.sign * kRadToDeg * corner->c.step_rad,
        f.get(corner->r) == f.get(grid->r) ? "on a corner"
                                           : "NOT ON A CORNER");
  }
  // the corners at the app's full wait, beside the regular cases' wait
  std::printf(
      "\nelbow PD A step, the corners at the app's wait (%.1f s) minus at "
      "the regular cases' (%.1f s):\n",
      elbow::kCandidateAStepDelayS, kAStepWaitS);
  constexpr int kFigures = 5;
  double worst_diff[kFigures] = {};
  int started_differs = 0;
  for (const Run& run : runs) {
    if (!aCorner(run.c)) continue;
    FrictionCase c = run.c;
    c.step_delay_s = elbow::kCandidateAStepDelayS;
    const FrictionResult r = runStepAndPrint(c);
    const double d[kFigures] = {r.peak_speed - run.r.peak_speed,
                                r.est_speed[0] - run.r.est_speed[0],
                                r.overshoot_deg - run.r.overshoot_deg,
                                r.settle_s - run.r.settle_s,
                                r.residual_deg - run.r.residual_deg};
    for (int k = 0; k < kFigures; ++k) {
      worst_diff[k] = std::max(worst_diff[k], std::fabs(d[k]));
    }
    if (r.started != run.r.started) ++started_differs;
    std::printf(
        "    Fs %.2f ratio %.2f rotor %.3f step %+3.0f: peak %+.3f rad/s, "
        "peak 10 ms encoder speed %+.3f rad/s, overshoot %+.3f deg, settle "
        "%+.3f s, "
        "residual %+.3f deg, started %d -> %d\n",
        c.fs, c.ratio, c.rotor, c.sign * kRadToDeg * c.step_rad, d[0], d[1],
        d[2], d[3], d[4], run.r.started ? 1 : 0, r.started ? 1 : 0);
  }
  std::printf(
      "elbow PD A step, the app's wait against the regular cases': largest "
      "|difference| peak %.3f rad/s, peak 10 ms encoder speed %.3f rad/s, "
      "overshoot %.3f deg, settle %.3f s, residual %.3f deg; started "
      "differs in %d\n",
      worst_diff[0], worst_diff[1], worst_diff[2], worst_diff[3],
      worst_diff[4], started_differs);
}

// A table for the review note; not part of the suite. Run with
// integration_tests "[arm_flex_step]". The reference step on the flexible
// joint, frictionless, over the transmission's stiffness, the rotor and the
// dead time. Joints: RTCTRL_FLEX_JOINTS ("3,4,5,6"; default the three small
// joints 4, 5, 6). Gains: each joint's candidate A, or every triple of
// RTCTRL_FLEX_GAINS ("kp:kd:cap;kp:kd:cap"). Step: each joint's own, or
// RTCTRL_STEP_DEG. RTCTRL_VEL_HYST=1: with candidate A's optional velocity
// hysteresis.
TEST_CASE("arm PD explore flex step: the reference step over the "
          "transmission's stiffness",
          "[.][arm_flex_step]") {
  struct Gains {
    double kp, kd, cap;
  };
  std::vector<Gains> gains;
  if (const char* e = std::getenv("RTCTRL_FLEX_GAINS")) {
    std::string text{e};
    std::size_t at = 0;
    while (at < text.size()) {
      const std::size_t end = std::min(text.find(';', at), text.size());
      Gains g{};
      REQUIRE(std::sscanf(text.substr(at, end - at).c_str(), "%lf:%lf:%lf",
                          &g.kp, &g.kd, &g.cap) == 3);
      gains.push_back(g);
      at = end + 1;
    }
  }
  std::vector<int> joints = {4, 5, 6};
  if (const char* e = std::getenv("RTCTRL_FLEX_JOINTS")) {
    joints.clear();
    for (const char* c = e; *c != '\0'; ++c) {
      if (*c >= '0' && *c <= '6') joints.push_back(*c - '0');
    }
  }
  double step_deg = 0.0;  // 0: the tuning table's
  if (const char* e = std::getenv("RTCTRL_STEP_DEG")) step_deg = std::atof(e);
  const bool hysteresis = exploreHysteresis();
  if (hysteresis) std::printf("velocity hysteresis on\n");
  // the link inertia about each joint's axis [kg m^2], the smaller of the
  // flexible hold screen's two ends
  const double link[] = {0.038, 0.059, 0.018, kElbowLinkInertia,
                         0.0003, 0.0005, 0.0002};
  // the transmission: a planted mode [Hz] (> 0) or a stiffness [Nm/rad] (< 0)
  const double transmissions[] = {13.0, -1.5, -3.0,  -5.0,  -10.0,
                                  -15.0, -20.0, -30.0, -50.0, -81.0};
  for (int j : joints) {
    const tuning::arm_pd::Joint& row = tuning::arm_pd::kJoints[j];
    std::vector<Gains> sets = gains;
    if (sets.empty()) {
      sets.push_back({row.candidate_a.kp, row.candidate_a.kd,
                      row.candidate_a_cap_nm});
    }
    for (const Gains& g : sets) {
      for (double j_m : {0.005, 0.01, 0.02, 0.05}) {
        for (double tr : transmissions) {
          for (int delay : {1, 3}) {
            FlexCase c;
            c.joint = j;
            c.j_l = link[j];
            c.j_m = j_m;
            c.kp = g.kp;
            c.kd = g.kd;
            c.cap = g.cap;
            c.zeta = 0.05;
            c.f_hz = tr > 0.0 ? tr
                              : std::sqrt(-tr * (1.0 / j_m + 1.0 / c.j_l)) /
                                    (2.0 * M_PI);
            c.delay_cycles = delay;
            const double k_g =
                x7::TwoMassArm::plantMode(c.j_l, c.j_m, c.f_hz, c.zeta).k_g;
            const FlexStepResult r =
                runFlexStep(c, +1, step_deg > 0.0 ? step_deg / kRadToDeg : 0.0,
                            hysteresis);
            std::printf(
                "flexstep kp %.2f kd %.3f cap %.2f | j%d J_m %.3f k %6.2f "
                "Nm/rad (%5.1f Hz) delay %d | %s done %d | peak link speed "
                "%6.2f rad/s overshoot %6.2f deg settle %5.2f s | last "
                "second: link %6.2f deg p2p, capped %4llu | stop %s (largest "
                "mean %5.2f rad/s)\n",
                c.kp, c.kd, c.cap, j, j_m, k_g, c.f_hz, delay,
                stepStateName(r.step_state), r.done ? 1 : 0, r.peak_speed,
                r.overshoot_deg, r.settle_s, kRadToDeg * r.pp_last,
                static_cast<unsigned long long>(r.capped_last),
                r.stop.kind == MotionEnvelope::Kind::kNone
                    ? "none"
                    : x7::gravity::motionStopKindName(r.stop.kind),
                r.stop_speed);
          }
        }
      }
    }
  }
}
