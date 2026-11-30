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
// A pass is necessary, never sufficient.
#include <catch2/catch_test_macros.hpp>
#include <catch2/matchers/catch_matchers_floating_point.hpp>

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <stdexcept>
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
  FlexProbe(x7::TwoMassArm& plant, JointPd& pd, const FlexCase& c)
      : plant_(plant), pd_(pd), case_(c) {}

  bool observe(double t, const JointState& state, const CommandSnapshot&,
               const JointCommand&, const CommandReceipt&) override {
    const int j = case_.joint;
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
};

FlexResult runFlex(const FlexCase& c) {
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
  pd.setRampTime(0.0);

  FlexResult r;
  REQUIRE(plant.setMode(ControlMode::Current));
  REQUIRE(plant.activate());
  plant.deflectGear(c.joint, c.deflect);
  FlexProbe probe{plant, pd, c};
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
