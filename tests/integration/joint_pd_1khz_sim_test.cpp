// Sim acceptance of the wrist PD with gravity feedforward (arm::JointPd)
// in the reply-paced 1 kHz regime: a 1 ms control period, one cycle of
// command dead time, encoder quantization and missed feedback ticks, run
// under replyPaced1kHzPolicy(). Every other joint floats on gravity
// compensation, as on the arm.
//
// What the sim covers: the loop's stability and tracking against dead
// time, quantization, gaps and the uncertainty of the wrist's inertia
// (this project's 0.05 kg m^2 reflected-inertia assumption and a tenth of
// it, near the identification of Oaki et al. 2026). What it does not:
// backlash, gear flexibility and Coulomb friction. A pass is necessary,
// never sufficient.
#include <catch2/catch_test_macros.hpp>
#include <catch2/matchers/catch_matchers_floating_point.hpp>

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <vector>

#include "common/gap_arm.hpp"
#include "common/lagged_arm.hpp"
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
namespace wrist = rtctrl::arm::tuning::wrist_pd;

namespace {

constexpr double kVelTau = 0.12;  // LaggedArm's servo-style dq lag [s]
constexpr double kPosLsb = x7::LaggedArm::kPosLsb;

struct Case {
  double kp = 0.0;
  double kd = 0.0;
  double cap = wrist::kTorqueCapNm;
  double vel_tau = wrist::kVelocityFilterTau;
  double reflected_inertia = 0.05;
  double control_dt = 0.001;
  int delay_cycles = 1;
  bool gaps = true;
  // disturbance on the wrist: `disturbance` Nm from 1 s to load_end
  double disturbance = 0.0;
  double load_end = 2.0;
  // reference motion starting at 1 s (0 = hold)
  double move_amplitude = 0.0;
  double duration = 4.0;
};

struct Result {
  bool ran = false;
  RunEnd end = RunEnd::kCycleCap;
  double max_error = 0.0;       // [rad] |q_ref - q| over the run (true q)
  double error_loaded = 0.0;    // [rad] q_ref - q just before 2 s
  double overshoot = 0.0;       // [rad] past the reference after unloading
  double final_error = 0.0;     // [rad] |q_ref - q| at the end
  double settle_ripple = 0.0;   // [rad] peak-to-peak of q, last 0.5 s
  double torque_ripple = 0.0;   // [Nm] peak-to-peak of tau_pd, last 0.5 s
  double max_feedback = 0.0;    // [Nm] largest |tau_pd| over the run
  double max_other_drift = 0.0; // [rad] largest drift of another joint
  std::uint64_t clamped = 0;
  int gaps = 0;
};

// Records the wrist's true position against the reference and applies the
// disturbance schedule.
struct Probe : CycleObserver {
  Probe(SimArm& sim, JointPd& pd, const Case& c, Result& r)
      : sim_(sim), pd_(pd), case_(c), result_(r) {}

  bool observe(double t, const JointState&, const CommandSnapshot&,
               const JointCommand&, const CommandReceipt&) override {
    JointState truth;
    if (!sim_.readState(truth)) return false;
    const auto& tm = pd_.telemetry(wrist::kJoint);
    const double q = truth.q[wrist::kJoint];
    const double e = tm.q_ref - q;
    result_.max_error = std::max(result_.max_error, std::fabs(e));
    result_.max_feedback =
        std::max(result_.max_feedback, std::fabs(tm.tau_pd));
    if (case_.disturbance != 0.0) {
      if (!loaded_ && t >= 1.0) {
        sim_.setDisturbance(wrist::kJoint, case_.disturbance);
        loaded_ = true;
      }
      if (loaded_ && !unloaded_ && t >= case_.load_end) {
        result_.error_loaded = e;
        sim_.setDisturbance(wrist::kJoint, 0.0);
        unloaded_ = true;
      }
      if (unloaded_) {
        // the load pushed q along its sign; past the reference on the
        // other side is overshoot
        const double past = case_.disturbance > 0.0 ? e : -e;
        result_.overshoot = std::max(result_.overshoot, past);
      }
    }
    if (case_.move_amplitude != 0.0 && !moved_ && t >= 1.0) {
      moved_ = pd_.startMove(wrist::kJoint, t, case_.move_amplitude,
                             wrist::kMovePeakSpeed);
      if (!moved_) return false;
    }
    if (t >= case_.duration - 0.5) {
      q_lo_ = std::min(q_lo_, q);
      q_hi_ = std::max(q_hi_, q);
      tau_lo_ = std::min(tau_lo_, tm.tau_pd);
      tau_hi_ = std::max(tau_hi_, tm.tau_pd);
      result_.settle_ripple = q_hi_ - q_lo_;
      result_.torque_ripple = tau_hi_ - tau_lo_;
      result_.final_error = std::fabs(e);
    }
    return true;
  }

  SimArm& sim_;
  JointPd& pd_;
  const Case& case_;
  Result& result_;
  bool loaded_ = false;
  bool unloaded_ = false;
  bool moved_ = false;
  double q_lo_ = 1e9, q_hi_ = -1e9, tau_lo_ = 1e9, tau_hi_ = -1e9;
};

Result runCase(const Case& c) {
  SimArm::Options opt;
  opt.model_path = "models/crane_x7/crane_x7.ztk";
  // a gravity-loaded mid-range posture, the wrist away from its limits
  opt.initial_q8 = {0.3, 0.6, 0.2, -1.3, 0.4, -0.4, 0.1, 0.2};
  opt.control_dt = c.control_dt;
  opt.reflected_inertia = c.reflected_inertia;
  SimArm sim{opt};
  x7::LaggedArmOptions lag;
  lag.delay_cycles = c.delay_cycles;
  lag.first_passthrough = false;
  x7::LaggedArm lagged{sim, kVelTau, lag};
  ChainModel model{opt.model_path};
  JointMap map{model};
  JointPd pd{model, map};
  pd.setJoint(wrist::kJoint, c.kp, c.kd, c.cap);
  pd.setVelocityFilterTau(c.vel_tau);
  pd.setRampTime(wrist::kRampS);

  Result r;
  REQUIRE(sim.setMode(ControlMode::Current));
  REQUIRE(sim.activate());
  JointState initial;
  REQUIRE(sim.readState(initial));
  Probe probe{sim, pd, c, r};
  RunReport report;
  // About one gap per 100 cycles, 1 to 3 missed ticks, as in the float's
  // 1 kHz acceptance: far more often than the arm shows.
  const x7::RandomGaps frequent{20261130, 100.0, 1, 3};
  if (c.gaps) {
    x7::GapArm robot(lagged, frequent);
    r.ran = rtctrl::arm::run(robot, pd, c.duration, &probe, &report,
                             rtctrl::arm::replyPaced1kHzPolicy());
    r.gaps = static_cast<int>(robot.gaps());
  } else {
    r.ran = c.control_dt > 0.005
                ? rtctrl::arm::run(lagged, pd, c.duration, &probe, &report)
                : rtctrl::arm::run(lagged, pd, c.duration, &probe, &report,
                                   rtctrl::arm::replyPaced1kHzPolicy());
  }
  r.end = report.end;
  r.clamped = pd.clampedUpdates(wrist::kJoint);
  JointState final;
  REQUIRE(sim.readState(final));
  for (int i = 0; i < kCanonicalDof; ++i) {
    if (i == wrist::kJoint) continue;
    r.max_other_drift =
        std::max(r.max_other_drift, std::fabs(final.q[i] - initial.q[i]));
  }
  return r;
}

void print(const char* what, const Case& c, const Result& r) {
  std::printf(
      "wrist PD sim %-22s kp %.2f kd %.3f J %.3f dt %.0f ms delay %d "
      "vel_tau %.0f ms gaps %3d | max err %6.2f mrad, loaded %6.2f, "
      "overshoot %5.2f, final %5.2f, ripple q %5.2f mrad tau %6.1f mNm, "
      "max |tau_pd| %5.1f mNm, clamped %llu, others %5.1f mrad\n",
      what, c.kp, c.kd, c.reflected_inertia, 1e3 * c.control_dt,
      c.delay_cycles, 1e3 * c.vel_tau, r.gaps, 1e3 * r.max_error,
      1e3 * r.error_loaded, 1e3 * r.overshoot, 1e3 * r.final_error,
      1e3 * r.settle_ripple, 1e3 * r.torque_ripple, 1e3 * r.max_feedback,
      static_cast<unsigned long long>(r.clamped), 1e3 * r.max_other_drift);
}

constexpr double kInertias[] = {0.05, 0.005};

}  // namespace

// Tables for tuning and for the docs; not part of the suite. Run with
// integration_tests "[wrist_pd_explore]".
TEST_CASE("wrist PD explore margins", "[.][wrist_pd_explore]") {
  for (double J : kInertias) {
    for (int delay : {1, 3, 6}) {
      for (double scale : {1.0, 2.0, 4.0}) {
        Case c;
        c.kp = scale * wrist::kLevels[2].kp;
        c.kd = scale * wrist::kLevels[2].kd;
        c.reflected_inertia = J;
        c.delay_cycles = delay;
        c.disturbance = 0.2;
        const Result r = runCase(c);
        print(r.ran ? "margin hold" : "margin hold ABORT", c, r);
      }
    }
    for (int delay : {1, 2, 3}) {
      for (const auto& level : wrist::kLevels) {
        Case c;
        c.kp = level.kp;
        c.kd = level.kd;
        c.reflected_inertia = J;
        c.control_dt = 0.01;
        c.delay_cycles = delay;
        c.gaps = false;
        c.disturbance = 0.2;
        const Result r = runCase(c);
        print(r.ran ? "100 Hz hold" : "100 Hz hold ABORT", c, r);
        Case m = c;
        m.disturbance = 0.0;
        m.move_amplitude = wrist::kMoveAmplitude;
        m.duration = 5.0;
        const Result rm = runCase(m);
        print(rm.ran ? "100 Hz move" : "100 Hz move ABORT", m, rm);
      }
    }
  }
}

TEST_CASE("wrist PD explore", "[.][wrist_pd_explore]") {
  for (double J : kInertias) {
    for (double vt : {0.002, 0.003, 0.005}) {
      for (const auto& level : wrist::kLevels) {
        Case c;
        c.kp = level.kp;
        c.kd = level.kd;
        c.reflected_inertia = J;
        c.vel_tau = vt;
        c.disturbance = 0.2;
        print("hold+load", c, runCase(c));
        Case m = c;
        m.disturbance = 0.0;
        m.move_amplitude = wrist::kMoveAmplitude;
        m.duration = 5.0;
        print("move", m, runCase(m));
      }
    }
  }
}

TEST_CASE("the wrist PD holds against a load and recovers at 1 kHz, every "
          "level, both inertia assumptions",
          "[joint_pd][sim][1khz]") {
  constexpr double kLoad = 0.2;  // [Nm], inside the cap
  for (double J : kInertias) {
    for (const auto& level : wrist::kLevels) {
      Case c;
      c.kp = level.kp;
      c.kd = level.kd;
      c.reflected_inertia = J;
      c.disturbance = kLoad;
      const Result r = runCase(c);
      print("hold+load", c, r);
      INFO("kp " << level.kp << " J " << J);
      REQUIRE(r.ran);
      CHECK(r.end == RunEnd::kCompleted);
      CHECK(r.gaps > 20);  // the missed ticks were really injected
      CHECK(r.clamped == 0);
      // the load deflects the wrist by tau / Kp (no integral term)
      const double expected = kLoad / level.kp;
      if (J < 0.01) {
        // near the identified inertia: well damped, so the deflection has
        // settled after 1 s of load, and the wrist is back within one
        // encoder step after it
        CHECK_THAT(-r.error_loaded, WithinAbs(expected, 0.05 * expected));
        CHECK(r.overshoot < 0.005);
        CHECK(r.final_error < 1.05 * kPosLsb);
        CHECK(r.settle_ripple < 1.05 * kPosLsb);
      } else {
        // ten times the inertia, with no friction in the sim: lightly
        // damped (ratio about 0.2), still ringing around tau / Kp when the
        // load ends, but bounded and decaying
        CHECK(r.max_error < 2.0 * expected);
        CHECK(r.overshoot < 0.6 * expected);
        CHECK(r.final_error < 0.15 * expected);
      }
      CHECK(r.max_other_drift < 0.05);  // the other joints still float
    }
  }
}

TEST_CASE("the wrist PD tracks the 0.3 rad out-and-back motion at 1 kHz",
          "[joint_pd][sim][1khz]") {
  for (double J : kInertias) {
    for (const auto& level : wrist::kLevels) {
      Case c;
      c.kp = level.kp;
      c.kd = level.kd;
      c.reflected_inertia = J;
      c.move_amplitude = wrist::kMoveAmplitude;
      c.duration = 5.0;
      const Result r = runCase(c);
      print("move", c, r);
      INFO("kp " << level.kp << " J " << J);
      REQUIRE(r.ran);
      CHECK(r.end == RunEnd::kCompleted);
      // the motion needs well under the cap: at most 0.16 Nm here with
      // the heavy inertia and 0.11 Nm with the light one (at level 3,
      // where the encoder steps show in the damping term)
      CHECK(r.clamped == 0);
      CHECK(r.max_feedback < 0.5 * wrist::kTorqueCapNm);
      CHECK(r.max_error < (J < 0.01 ? 0.015 : 0.100));
      CHECK(r.final_error < 2.0 * kPosLsb);
      CHECK(r.max_other_drift < 0.05);
    }
  }
}

TEST_CASE("the wrist PD keeps its margin at twice the top gain with 5 ms "
          "of extra dead time",
          "[joint_pd][sim][1khz]") {
  const auto& top = wrist::kLevels[wrist::kLevelCount - 1];
  for (double J : kInertias) {
    Case c;
    c.kp = 2.0 * top.kp;
    c.kd = 2.0 * top.kd;
    c.reflected_inertia = J;
    c.delay_cycles = 6;
    c.disturbance = 0.2;
    const Result r = runCase(c);
    print("margin", c, r);
    INFO("J " << J);
    REQUIRE(r.ran);
    CHECK(r.end == RunEnd::kCompleted);
    CHECK(r.clamped == 0);
    CHECK(r.overshoot < 0.4 * 0.2 / c.kp);
    CHECK(r.final_error < 1.05 * kPosLsb);
  }
}

TEST_CASE("the wrist PD's feedback torque never exceeds the cap",
          "[joint_pd][sim][1khz]") {
  // A short push above the cap: the feedback saturates, the wrist gives
  // way, and it comes back once the push ends.
  const auto& top = wrist::kLevels[wrist::kLevelCount - 1];
  Case c;
  c.kp = top.kp;
  c.kd = top.kd;
  c.reflected_inertia = 0.05;
  c.disturbance = 0.9;
  c.load_end = 1.3;
  c.duration = 5.0;
  const Result r = runCase(c);
  print("push above the cap", c, r);
  REQUIRE(r.ran);
  CHECK(r.end == RunEnd::kCompleted);
  CHECK(r.clamped > 100);
  CHECK(r.max_feedback == wrist::kTorqueCapNm);
  CHECK(r.max_error > wrist::kTorqueCapNm / top.kp);  // it gave way
  CHECK(r.final_error < 0.01);
}

TEST_CASE("the wrist PD at 100 Hz: level 1 holds, level 3 does not with "
          "the light inertia",
          "[joint_pd][sim]") {
  // The comparison run of the wrist sitting (level 1 on the 100 Hz loop)
  // and the reason the ladder exists: with two cycles of dead time at
  // 10 ms, the top level limit-cycles against the cap on the light
  // inertia, where the 1 kHz loop holds it with margin (above).
  for (double J : kInertias) {
    Case c;
    c.kp = wrist::kLevels[0].kp;
    c.kd = wrist::kLevels[0].kd;
    c.reflected_inertia = J;
    c.control_dt = 0.01;
    c.delay_cycles = 2;
    c.gaps = false;
    c.disturbance = 0.2;
    const Result r = runCase(c);
    print("100 Hz level 1", c, r);
    INFO("J " << J);
    REQUIRE(r.ran);
    CHECK(r.clamped == 0);
    CHECK(r.final_error < 0.15 * 0.2 / c.kp);
  }
  Case c;
  c.kp = wrist::kLevels[2].kp;
  c.kd = wrist::kLevels[2].kd;
  c.reflected_inertia = 0.005;
  c.control_dt = 0.01;
  c.delay_cycles = 2;
  c.gaps = false;
  c.disturbance = 0.2;
  const Result r = runCase(c);
  print("100 Hz level 3", c, r);
  REQUIRE(r.ran);
  CHECK(r.clamped > 100);  // saturating oscillation
  CHECK(r.settle_ripple > 0.05);
}
