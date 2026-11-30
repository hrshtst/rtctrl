// Sim acceptance of the wrist PD with gravity feedforward (arm::JointPd)
// in the reply-paced 1 kHz regime: a 1 ms control period, one cycle of
// command dead time, encoder quantization and missed feedback ticks, run
// under replyPaced1kHzPolicy(). Every other joint floats on gravity
// compensation, as on the arm. The hold and motion cases run with both
// velocity estimates the app offers (the default, and the hysteresis of
// x7_pd --velocity-hysteresis); two more cases show what the hysteresis
// buys (the encoder flicker measured on the arm no longer reaches the
// torque) and what it costs (the margin corner).
//
// What the sim covers: the loop's stability and tracking against dead
// time, quantization, gaps and two settings of the simulated inertia:
// SimArm adds one reflected-inertia value to EVERY joint's diagonal, this
// project's 0.05 kg m^2 engineering estimate, and the cases repeat with a
// tenth of it. Neither is a measurement of the wrist (the per-axis
// constants of Oaki et al. 2026 are of that order, but they are settings
// of their motion controller). What it does not cover: backlash, gear
// flexibility and Coulomb friction. It is not free of dissipation: SimArm
// subtracts a small inertia-scaled viscous torque on every joint
// (Options::numeric_damping_ratio). A pass is necessary, never
// sufficient.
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
  // the velocity estimate: the default, or (useHysteresis) the app's
  // --velocity-hysteresis
  double vel_hysteresis = 0.0;
  double residual_tau = 0.0;
  double flicker = 0.0;  // LaggedArmOptions::pos_flicker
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
  double torque_std = 0.0;      // [Nm] standard deviation of tau_pd, same
  double max_feedback = 0.0;    // [Nm] largest |tau_pd| over the run
  double max_other_drift = 0.0; // [rad] largest FINAL displacement of
                                // another joint
  double max_other_peak = 0.0;  // [rad] largest displacement of another
                                // joint at any time in the run (a joint
                                // that swings out and returns shows here
                                // and not in the final figure)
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
    if (!have_initial_) {
      for (int i = 0; i < kCanonicalDof; ++i) q_initial_[i] = truth.q[i];
      have_initial_ = true;
    }
    for (int i = 0; i < kCanonicalDof; ++i) {
      if (i == wrist::kJoint) continue;
      result_.max_other_peak = std::max(
          result_.max_other_peak, std::fabs(truth.q[i] - q_initial_[i]));
    }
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
  opt.model_path = "models/crane_x7/crane_x7.ztk";
  // a gravity-loaded mid-range posture, the wrist away from its limits
  opt.initial_q8 = {0.3, 0.6, 0.2, -1.3, 0.4, -0.4, 0.1, 0.2};
  opt.control_dt = c.control_dt;
  opt.reflected_inertia = c.reflected_inertia;
  SimArm sim{opt};
  x7::LaggedArmOptions lag;
  lag.delay_cycles = c.delay_cycles;
  lag.first_passthrough = false;
  lag.pos_flicker = c.flicker;
  x7::LaggedArm lagged{sim, kVelTau, lag};
  ChainModel model{opt.model_path};
  JointMap map{model};
  JointPd pd{model, map};
  pd.setJoint(wrist::kJoint, c.kp, c.kd, c.cap);
  pd.setVelocityFilterTau(c.vel_tau);
  pd.setVelocityHysteresis(c.vel_hysteresis);
  pd.setVelocityResidualTau(c.residual_tau);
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
      "vel_tau %.0f ms hyst %.2f cnt res %.0f ms flicker %.1f gaps %3d | max err %6.2f "
      "mrad, loaded %6.2f, overshoot %5.2f, final %5.2f, ripple q %5.2f "
      "mrad tau %6.1f mNm (std %5.1f), max |tau_pd| %5.1f mNm, clamped "
      "%llu, others final %5.1f peak %5.1f mrad\n",
      what, c.kp, c.kd, c.reflected_inertia, 1e3 * c.control_dt,
      c.delay_cycles, 1e3 * c.vel_tau, c.vel_hysteresis / kPosLsb,
      1e3 * c.residual_tau, c.flicker, r.gaps, 1e3 * r.max_error, 1e3 * r.error_loaded,
      1e3 * r.overshoot, 1e3 * r.final_error, 1e3 * r.settle_ripple,
      1e3 * r.torque_ripple, 1e3 * r.torque_std, 1e3 * r.max_feedback,
      static_cast<unsigned long long>(r.clamped), 1e3 * r.max_other_drift,
      1e3 * r.max_other_peak);
}

constexpr double kInertias[] = {0.05, 0.005};

void useHysteresis(Case& c) {
  c.vel_hysteresis = wrist::kVelocityHysteresis;
  c.residual_tau = wrist::kVelocityResidualTau;
}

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

TEST_CASE("wrist PD explore velocity hysteresis", "[.][wrist_pd_explore]") {
  struct Variant {
    double vel_tau, width, residual_tau;
  };
  const Variant variants[] = {{0.003, 0.0, 0.0},   {0.010, 0.0, 0.0},
                              {0.020, 0.0, 0.0},   {0.003, 1.01, 0.0},
                              {0.003, 1.01, 0.010}, {0.003, 1.01, 0.020},
                              {0.003, 1.01, 0.030}};
  for (double J : kInertias) {
    for (const auto& v : variants) {
      for (const auto& level : wrist::kLevels) {
        for (double flicker : {0.0, 0.5}) {
          for (double duration : {4.0, 8.0}) {
            Case c;
            c.kp = level.kp;
            c.kd = level.kd;
            c.reflected_inertia = J;
            c.vel_tau = v.vel_tau;
            c.vel_hysteresis = v.width * kPosLsb;
            c.residual_tau = v.residual_tau;
            c.flicker = flicker;
            c.disturbance = 0.2;
            c.duration = duration;
            print(duration > 5.0 ? "hyst hold 8 s" : "hyst hold 4 s", c,
                  runCase(c));
          }
        }
      }
    }
  }
}

TEST_CASE("wrist PD explore estimator margin", "[.][wrist_pd_explore]") {
  struct Variant {
    double vel_tau, width, residual_tau;
  };
  const Variant variants[] = {
      {0.003, 0.0, 0.0},    {0.005, 0.0, 0.0},    {0.010, 0.0, 0.0},
      {0.020, 0.0, 0.0},    {0.003, 1.01, 0.0},   {0.003, 1.01, 0.005},
      {0.003, 1.01, 0.010}, {0.003, 1.01, 0.020}, {0.003, 1.01, 0.030}};
  const auto& top = wrist::kLevels[wrist::kLevelCount - 1];
  for (double J : kInertias) {
    for (const auto& v : variants) {
      // the margin corner (twice the top gain, 5 ms of extra dead time),
      // without and with flicker, then the top level with flicker
      for (int which : {0, 1, 2}) {
        Case c;
        c.kp = (which == 2 ? 1.0 : 2.0) * top.kp;
        c.kd = (which == 2 ? 1.0 : 2.0) * top.kd;
        c.reflected_inertia = J;
        c.delay_cycles = which == 2 ? 1 : 6;
        c.vel_tau = v.vel_tau;
        c.vel_hysteresis = v.width * kPosLsb;
        c.residual_tau = v.residual_tau;
        c.flicker = which == 0 ? 0.0 : 0.5;
        c.disturbance = 0.2;
        c.duration = 8.0;
        print(which == 0 ? "margin" : which == 1 ? "margin+flicker"
                                                 : "level 3+flicker",
              c, runCase(c));
      }
    }
  }
}

TEST_CASE("the wrist PD holds against a load and recovers at 1 kHz, every "
          "level, both inertia assumptions",
          "[joint_pd][sim][1khz]") {
  constexpr double kLoad = 0.2;  // [Nm], inside the cap
  for (bool hysteresis : {false, true}) {
  for (double J : kInertias) {
    for (const auto& level : wrist::kLevels) {
      Case c;
      c.kp = level.kp;
      c.kd = level.kd;
      c.reflected_inertia = J;
      c.disturbance = kLoad;
      if (hysteresis) useHysteresis(c);
      const Result r = runCase(c);
      print("hold+load", c, r);
      INFO("kp " << level.kp << " J " << J << " hysteresis " << hysteresis);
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
      CHECK(r.max_other_peak < 0.05);   // and never swung out meanwhile
    }
  }
  }
}

TEST_CASE("the wrist PD tracks the 0.3 rad out-and-back motion at 1 kHz",
          "[joint_pd][sim][1khz]") {
  for (bool hysteresis : {false, true}) {
  for (double J : kInertias) {
    for (const auto& level : wrist::kLevels) {
      Case c;
      c.kp = level.kp;
      c.kd = level.kd;
      c.reflected_inertia = J;
      c.move_amplitude = wrist::kMoveAmplitude;
      c.duration = 5.0;
      if (hysteresis) useHysteresis(c);
      const Result r = runCase(c);
      print("move", c, r);
      INFO("kp " << level.kp << " J " << J << " hysteresis " << hysteresis);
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
      CHECK(r.max_other_peak < 0.05);
    }
  }
  }
}

TEST_CASE("encoder flicker reaches the torque through the damping term, "
          "and the velocity hysteresis keeps most of it out",
          "[joint_pd][sim][1khz]") {
  // The wrist encoder on the arm flickers by one count at rest (100 to 500
  // changes per second, 2026-11-30); the simulated one does so at the
  // upper end of that. Held at rest, no load, the last 0.5 s of 8 s.
  for (double J : kInertias) {
    for (const auto& level : wrist::kLevels) {
      Case c;
      c.kp = level.kp;
      c.kd = level.kd;
      c.reflected_inertia = J;
      c.flicker = 0.5;
      c.duration = 8.0;
      const Result raw = runCase(c);
      print("flicker", c, raw);
      Case h = c;
      useHysteresis(h);
      const Result hyst = runCase(h);
      print("flicker", h, hyst);
      INFO("kp " << level.kp << " J " << J);
      REQUIRE(raw.ran);
      REQUIRE(hyst.ran);
      CHECK(raw.end == RunEnd::kCompleted);
      CHECK(hyst.end == RunEnd::kCompleted);
      // The default estimate: one count in one cycle is 1.53 rad/s, a
      // quarter of it after the 3 ms low-pass. The arm showed a commanded
      // ripple of up to 0.2 * Kd (standard deviation, in Nm); the sim's
      // steadier flicker gives a little more.
      CHECK(raw.torque_std > 0.2 * level.kd);
      // With the hysteresis the ripple is at most a quarter of that...
      CHECK(hyst.torque_std < 0.25 * raw.torque_std);
      // ...and neither estimate lets the flicker move the joint by a count
      CHECK(raw.settle_ripple < 1.5 * kPosLsb);
      CHECK(hyst.settle_ripple < 1.5 * kPosLsb);
      CHECK(raw.clamped == 0);
      CHECK(hyst.clamped == 0);
    }
  }
}

TEST_CASE("the velocity hysteresis costs margin: at twice the top gain "
          "with 5 ms of extra dead time it no longer settles on the light "
          "inertia",
          "[joint_pd][sim][1khz]") {
  // Any smoothing of the velocity is phase lag in the damping. The default
  // estimate settles at this corner; the hysteresis variant is left with a
  // bounded oscillation of a few counts there (and a plain low-pass of
  // 10 ms does the same). At the nominal dead time it settles even at
  // twice the top gain. This is the reason the hysteresis is an option and
  // not the default.
  const auto& top = wrist::kLevels[wrist::kLevelCount - 1];
  Case corner;
  corner.kp = 2.0 * top.kp;
  corner.kd = 2.0 * top.kd;
  corner.reflected_inertia = 0.005;
  corner.delay_cycles = 6;
  corner.disturbance = 0.2;
  corner.duration = 8.0;
  const Result raw = runCase(corner);
  print("corner", corner, raw);
  REQUIRE(raw.ran);
  CHECK(raw.clamped == 0);
  CHECK(raw.settle_ripple < 1.05 * kPosLsb);
  CHECK(raw.torque_std < 0.001);

  Case with = corner;
  useHysteresis(with);
  const Result hyst = runCase(with);
  print("corner", with, hyst);
  REQUIRE(hyst.ran);
  CHECK(hyst.end == RunEnd::kCompleted);
  CHECK(hyst.settle_ripple > 2.0 * kPosLsb);   // it does not settle
  CHECK(hyst.settle_ripple < 10.0 * kPosLsb);  // but stays bounded
  CHECK(hyst.torque_std > 0.02);

  Case nominal = with;
  nominal.delay_cycles = 1;
  const Result at_nominal = runCase(nominal);
  print("2x gain", nominal, at_nominal);
  REQUIRE(at_nominal.ran);
  CHECK(at_nominal.clamped == 0);
  CHECK(at_nominal.settle_ripple < 1.05 * kPosLsb);
  CHECK(at_nominal.torque_std < 0.001);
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
