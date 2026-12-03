// arm::JointPd: joint PD with gravity feedforward (the first feedback
// controller of the reply-paced 1 kHz loop). Pure logic on the kinematic
// model; the closed loop is tests/integration/joint_pd_1khz_sim_test.cpp.
#include <catch2/catch_test_macros.hpp>
#include <catch2/matchers/catch_matchers_floating_point.hpp>

#include <algorithm>
#include <cmath>
#include <initializer_list>
#include <limits>
#include <stdexcept>
#include <string>

#include "rtctrl/arm/crane_x7_tuning.hpp"
#include "rtctrl/arm/gravity_comp.hpp"
#include "rtctrl/arm/joint_pd.hpp"
#include "rtctrl/dxl/conversions.hpp"
#include "rtctrl/model/chain_model.hpp"
#include "rtctrl/model/joint_map.hpp"

using Catch::Matchers::WithinAbs;
using rtctrl::arm::ControlMode;
using rtctrl::arm::GravityComp;
using rtctrl::arm::JointCommand;
using rtctrl::arm::JointPd;
using rtctrl::arm::JointState;
using rtctrl::model::ChainModel;
using rtctrl::model::JointMap;
using rtctrl::model::kCanonicalDof;

namespace {

constexpr const char* kModelPath = "models/crane_x7/crane_x7.ztk";
constexpr int kWrist = 6;
constexpr double kDt = 0.001;

void setPose(JointState& s) {
  const double q[kCanonicalDof] = {0.2, 0.6, -0.3, -1.1, 0.25, -0.45, 0.5,
                                   0.3};
  for (int i = 0; i < kCanonicalDof; ++i) s.q[i] = q[i];
}

struct Fixture {
  ChainModel model{kModelPath};
  JointMap map{model};
  JointPd pd{model, map};
  GravityComp gravity{model, map};
  JointState state;
  JointCommand cmd;
  JointCommand ref;

  Fixture() { setPose(state); }

  // One update at run time t; `ref` holds GravityComp's command for the
  // same state.
  void step(double t) {
    pd.update(state, cmd, t);
    gravity.update(state, ref, t);
  }
};

}  // namespace

TEST_CASE("JointPd with no joint enabled is GravityComp, exactly",
          "[joint_pd]") {
  Fixture f;
  for (int k = 0; k < 50; ++k) {
    // a moving posture, so a stray velocity or reference term would show
    for (int i = 0; i < kCanonicalDof; ++i) f.state.q[i] += 0.003 * (i + 1);
    f.step(k * kDt);
    CHECK(f.cmd.mode == ControlMode::Current);
    for (int i = 0; i < kCanonicalDof; ++i) {
      INFO("cycle " << k << " joint " << i);
      CHECK(f.cmd.tau[i] == f.ref.tau[i]);
      CHECK_FALSE(f.pd.telemetry(i).enabled);
    }
  }
}

TEST_CASE("JointPd leaves every other joint at gravity alone",
          "[joint_pd]") {
  Fixture f;
  f.pd.setJoint(kWrist, 5.0, 0.25, 0.5);
  f.pd.setRampTime(0.0);
  for (int k = 0; k < 200; ++k) {
    for (int i = 0; i < kCanonicalDof; ++i) f.state.q[i] += 0.002 * (i + 1);
    f.step(k * kDt);
    for (int i = 0; i < kCanonicalDof; ++i) {
      if (i == kWrist) continue;
      INFO("cycle " << k << " joint " << i);
      CHECK(f.cmd.tau[i] == f.ref.tau[i]);
    }
  }
  // the wrist did get a feedback torque (it moved away from its anchor)
  CHECK(f.pd.telemetry(kWrist).tau_pd != 0.0);
}

TEST_CASE("JointPd anchors at the first sample and adds no torque there",
          "[joint_pd]") {
  Fixture f;
  f.pd.setJoint(kWrist, 5.0, 0.25, 0.5);
  f.pd.setRampTime(0.0);
  CHECK_FALSE(f.pd.started());
  f.step(0.0);
  CHECK(f.pd.started());
  CHECK(f.cmd.tau[kWrist] == f.ref.tau[kWrist]);
  CHECK(f.pd.telemetry(kWrist).enabled);
  CHECK(f.pd.telemetry(kWrist).q_ref == f.state.q[kWrist]);
  CHECK(f.pd.telemetry(kWrist).tau_pd == 0.0);
  // gains cannot change once the run has started
  CHECK_THROWS_AS(f.pd.setJoint(5, 1.0, 0.1, 0.5), std::logic_error);
}

TEST_CASE("JointPd applies Kp on the position error once the estimate "
          "has settled",
          "[joint_pd]") {
  Fixture f;
  const double kp = 2.5, kd = 0.15, cap = 0.5;
  f.pd.setJoint(kWrist, kp, kd, cap);
  f.pd.setRampTime(0.0);
  f.step(0.0);
  const double anchor = f.state.q[kWrist];
  f.state.q[kWrist] = anchor - 0.04;  // then held: velocity decays to zero
  for (int k = 1; k <= 200; ++k) f.step(k * kDt);
  const auto& tm = f.pd.telemetry(kWrist);
  CHECK_THAT(tm.v, WithinAbs(0.0, 1e-9));
  CHECK_THAT(tm.tau_pd, WithinAbs(kp * 0.04, 1e-9));
  CHECK_FALSE(tm.clamped);
  CHECK_THAT(f.cmd.tau[kWrist] - f.ref.tau[kWrist],
             WithinAbs(kp * 0.04, 1e-9));
}

TEST_CASE("JointPd caps the feedback torque and counts the clamped cycles",
          "[joint_pd]") {
  Fixture f;
  const double cap = 0.5;
  f.pd.setJoint(kWrist, 5.0, 0.0, cap);
  f.pd.setRampTime(0.0);
  f.step(0.0);
  const double anchor = f.state.q[kWrist];
  f.state.q[kWrist] = anchor + 0.3;  // 1.5 Nm asked for
  f.step(kDt);
  CHECK(f.pd.telemetry(kWrist).tau_pd == -cap);
  CHECK(f.pd.telemetry(kWrist).clamped);
  CHECK(f.cmd.tau[kWrist] == f.ref.tau[kWrist] - cap);
  f.state.q[kWrist] = anchor - 0.3;
  f.step(2 * kDt);
  CHECK(f.pd.telemetry(kWrist).tau_pd == cap);
  CHECK(f.pd.clampedUpdates(kWrist) == 2);
  f.state.q[kWrist] = anchor - 0.05;  // 0.25 Nm: inside the cap
  f.step(3 * kDt);
  CHECK_FALSE(f.pd.telemetry(kWrist).clamped);
  CHECK(f.pd.clampedUpdates(kWrist) == 2);
  // the gravity term itself is never clamped
  CHECK(f.cmd.tau[1] == f.ref.tau[1]);
}

TEST_CASE("JointPd ramps its gains in after the first sample",
          "[joint_pd]") {
  Fixture f;
  const double kp = 2.0;
  f.pd.setJoint(kWrist, kp, 0.0, 0.5);
  f.pd.setRampTime(0.5);
  f.step(0.0);
  f.state.q[kWrist] -= 0.1;
  f.step(0.125);
  CHECK_THAT(f.pd.telemetry(kWrist).tau_pd, WithinAbs(0.25 * kp * 0.1, 1e-12));
  f.step(0.25);
  CHECK_THAT(f.pd.telemetry(kWrist).tau_pd, WithinAbs(0.5 * kp * 0.1, 1e-12));
  f.step(0.5);
  CHECK_THAT(f.pd.telemetry(kWrist).tau_pd, WithinAbs(kp * 0.1, 1e-12));
  f.step(2.0);
  CHECK_THAT(f.pd.telemetry(kWrist).tau_pd, WithinAbs(kp * 0.1, 1e-12));
}

TEST_CASE("JointPd estimates velocity over the measured interval",
          "[joint_pd]") {
  Fixture f;
  f.pd.setJoint(kWrist, 0.0, 0.2, 0.5);
  f.pd.setRampTime(0.0);
  f.pd.setVelocityFilterTau(0.003);
  const double omega = 0.4;  // [rad/s]
  const double q0 = f.state.q[kWrist];
  double t = 0.0;
  f.step(t);
  // 1 ms samples with a 2, 3 and 4 ms interval mixed in (missed ticks):
  // the difference quotient uses the measured interval, so the estimate
  // converges on the true rate and a gap does not disturb it.
  for (int k = 1; k <= 300; ++k) {
    t += (k % 50 == 0) ? 0.001 * (2 + (k / 50) % 3) : 0.001;
    f.state.q[kWrist] = q0 + omega * t;
    f.step(t);
    if (k > 100) {
      INFO("cycle " << k);
      CHECK_THAT(f.pd.telemetry(kWrist).v, WithinAbs(omega, 1e-6));
    }
  }
  // Kd acts against the motion (reference at rest)
  CHECK_THAT(f.pd.telemetry(kWrist).tau_pd, WithinAbs(-0.2 * omega, 1e-6));
}

TEST_CASE("JointPd's raw velocity is the backward difference", "[joint_pd]") {
  Fixture f;
  f.pd.setJoint(kWrist, 0.0, 0.1, 0.5);
  f.pd.setRampTime(0.0);
  f.pd.setVelocityFilterTau(0.0);
  f.step(0.0);
  f.state.q[kWrist] += 0.002;
  f.step(0.004);
  CHECK_THAT(f.pd.telemetry(kWrist).v, WithinAbs(0.5, 1e-12));
}

TEST_CASE("JointPd's velocity hysteresis ignores a one-count flicker and "
          "passes real motion",
          "[joint_pd]") {
  const double lsb = 2.0 * M_PI / 4096.0;
  // Without it: a reading that toggles by one count every cycle gives
  // velocity spikes, which Kd turns into torque.
  {
    Fixture f;
    f.pd.setJoint(kWrist, 0.0, 0.25, 0.5);
    f.pd.setRampTime(0.0);
    const double q0 = f.state.q[kWrist];
    f.step(0.0);
    double worst = 0.0;
    for (int k = 1; k <= 200; ++k) {
      f.state.q[kWrist] = q0 + (k % 2 == 1 ? lsb : 0.0);
      f.step(k * 0.001);
      worst = std::max(worst, std::fabs(f.pd.telemetry(kWrist).tau_pd));
    }
    CHECK(worst > 0.05);  // 0.25 Nm s/rad on a quarter of 1.53 rad/s
  }
  // With it: the first count moves the held position by less than the
  // band's slack, and after that the flicker is invisible.
  {
    Fixture f;
    f.pd.setJoint(kWrist, 0.0, 0.25, 0.5);
    f.pd.setRampTime(0.0);
    f.pd.setVelocityHysteresis(1.01 * lsb);
    const double q0 = f.state.q[kWrist];
    f.step(0.0);
    for (int k = 1; k <= 200; ++k) {
      f.state.q[kWrist] = q0 + (k % 2 == 1 ? lsb : 0.0);
      f.step(k * 0.001);
      INFO("cycle " << k);
      CHECK(f.pd.telemetry(kWrist).v == 0.0);
      CHECK(f.pd.telemetry(kWrist).tau_pd == 0.0);
    }
    // a flicker to the other side as well (three counts in all) still
    // fits the band
    for (int k = 201; k <= 400; ++k) {
      f.state.q[kWrist] = q0 + (k % 3 - 1) * lsb;
      f.step(k * 0.001);
    }
    CHECK_THAT(f.pd.telemetry(kWrist).v, WithinAbs(0.0, 1e-9));
  }
  // Real motion passes: at a steady rate the estimate converges on the
  // rate (the held position trails by the width, its difference is the
  // reading's), and after a reversal it reads zero for 2 * width.
  {
    Fixture f;
    f.pd.setJoint(kWrist, 0.0, 0.25, 0.5);
    f.pd.setRampTime(0.0);
    const double width = 1.01 * lsb;
    f.pd.setVelocityHysteresis(width);
    const double omega = 0.4;  // [rad/s]
    const double q0 = f.state.q[kWrist];
    f.step(0.0);
    double t = 0.0;
    for (int k = 1; k <= 200; ++k) {
      t = k * 0.001;
      f.state.q[kWrist] = q0 + omega * t;
      f.step(t);
    }
    CHECK_THAT(f.pd.telemetry(kWrist).v, WithinAbs(omega, 1e-6));
    const double q_turn = f.state.q[kWrist];
    // back by less than 2 * width, slowly: the estimate decays to zero and
    // stays there
    for (int k = 1; k <= 100; ++k) {
      t += 0.001;
      f.state.q[kWrist] = q_turn - 1.9 * width * std::min(1.0, k / 50.0);
      f.step(t);
    }
    CHECK_THAT(f.pd.telemetry(kWrist).v, WithinAbs(0.0, 1e-6));
    // further back: it moves again
    for (int k = 1; k <= 200; ++k) {
      t += 0.001;
      f.state.q[kWrist] = q_turn - 1.9 * width - omega * 0.001 * k;
      f.step(t);
    }
    CHECK_THAT(f.pd.telemetry(kWrist).v, WithinAbs(-omega, 1e-6));
  }
}

TEST_CASE("JointPd's residual path damps motion inside the hysteresis band",
          "[joint_pd]") {
  const double lsb = 2.0 * M_PI / 4096.0;
  const double width = 1.01 * lsb;
  // a slow ramp of 0.8 * width over 100 ms, well inside the band
  const double rate = 0.8 * width / 0.1;
  for (double residual_tau : {0.0, 0.030}) {
    Fixture f;
    f.pd.setJoint(kWrist, 0.0, 0.25, 0.5);
    f.pd.setRampTime(0.0);
    f.pd.setVelocityHysteresis(width);
    f.pd.setVelocityResidualTau(residual_tau);
    const double q0 = f.state.q[kWrist];
    f.step(0.0);
    for (int k = 1; k <= 100; ++k) {
      f.state.q[kWrist] = q0 + rate * 0.001 * k;
      f.step(0.001 * k);
    }
    INFO("residual tau " << residual_tau);
    if (residual_tau == 0.0) {
      CHECK(f.pd.telemetry(kWrist).v == 0.0);  // blind inside the band
    } else {
      // 100 ms is more than three time constants: within 5 % of the rate
      CHECK_THAT(f.pd.telemetry(kWrist).v, WithinAbs(rate, 0.05 * rate));
    }
  }
  // and the two paths together follow a real motion without double
  // counting: once the band is left the residual is constant
  Fixture f;
  f.pd.setJoint(kWrist, 0.0, 0.25, 0.5);
  f.pd.setRampTime(0.0);
  f.pd.setVelocityHysteresis(width);
  f.pd.setVelocityResidualTau(0.030);
  const double omega = 0.4;
  const double q0 = f.state.q[kWrist];
  f.step(0.0);
  for (int k = 1; k <= 400; ++k) {
    f.state.q[kWrist] = q0 + omega * 0.001 * k;
    f.step(0.001 * k);
  }
  CHECK_THAT(f.pd.telemetry(kWrist).v, WithinAbs(omega, 1e-4));
  CHECK_THROWS_AS(f.pd.setVelocityResidualTau(-0.001), std::invalid_argument);
}

TEST_CASE("JointPd with a zero velocity hysteresis differentiates the raw "
          "reading",
          "[joint_pd]") {
  Fixture a;
  Fixture b;
  for (Fixture* f : {&a, &b}) {
    f->pd.setJoint(kWrist, 2.0, 0.2, 0.5);
    f->pd.setRampTime(0.0);
  }
  b.pd.setVelocityHysteresis(0.0);
  for (int k = 0; k <= 100; ++k) {
    const double q = 0.01 * std::sin(0.05 * k);
    a.state.q[kWrist] = q;
    b.state.q[kWrist] = q;
    a.step(k * 0.001);
    b.step(k * 0.001);
    CHECK(a.cmd.tau[kWrist] == b.cmd.tau[kWrist]);
  }
  CHECK_THROWS_AS(b.pd.setVelocityHysteresis(1e-3), std::logic_error);
  Fixture c;
  CHECK_THROWS_AS(c.pd.setVelocityHysteresis(-1e-3), std::invalid_argument);
}

TEST_CASE("a deferred JointPd is gravity compensation until engage(), then "
          "anchors where the joint is at that moment",
          "[joint_pd]") {
  Fixture f;
  const double kp = 4.2, kd = 0.7;
  f.pd.setJoint(kWrist, kp, kd, 0.5);
  f.pd.setRampTime(0.5);
  f.pd.setDeferredEngage(true);
  const double q0 = f.state.q[kWrist];
  // The supported phase: the joint is carried 30 degrees away from where
  // it was at the first sample, over 2 s. No feedback at all.
  const double carried = 30.0 * M_PI / 180.0;
  double t = 0.0;
  f.step(t);
  for (int k = 1; k <= 2000; ++k) {
    t = 0.001 * k;
    f.state.q[kWrist] = q0 + carried * k / 2000.0;
    f.step(t);
    INFO("cycle " << k);
    REQUIRE(f.cmd.tau[kWrist] == f.ref.tau[kWrist]);
    REQUIRE(f.pd.telemetry(kWrist).tau_pd == 0.0);
    REQUIRE(f.pd.telemetry(kWrist).q_ref == f.state.q[kWrist]);
    REQUIRE_FALSE(f.pd.telemetry(kWrist).clamped);
  }
  CHECK_FALSE(f.pd.engaged());
  CHECK(f.pd.engageTime() < 0.0);
  // the estimate kept running: it reads the carrying speed
  CHECK_THAT(f.pd.telemetry(kWrist).v, WithinAbs(carried / 2.0, 1e-3));
  // a motion cannot be planned before there is an anchor
  CHECK_FALSE(f.pd.startMove(kWrist, t + 1.0, 0.3, 0.5));

  // Still for 0.2 s, then the operator's release.
  for (int k = 1; k <= 200; ++k) {
    t += 0.001;
    f.step(t);
  }
  CHECK(f.pd.engage());
  CHECK_FALSE(f.pd.engage());       // once only
  CHECK_FALSE(f.pd.engaged());      // the next sample engages
  t += 0.001;
  f.step(t);
  CHECK(f.pd.engaged());
  CHECK_THAT(f.pd.engageTime(), WithinAbs(t, 1e-12));
  CHECK_THAT(f.pd.anchor(kWrist), WithinAbs(q0 + carried, 1e-12));
  // zero correction at capture, although the joint is 30 degrees from the
  // first sample (4.2 Nm/rad there would ask for 2.2 Nm)
  CHECK(f.pd.telemetry(kWrist).tau_pd == 0.0);
  CHECK(f.cmd.tau[kWrist] == f.ref.tau[kWrist]);
  CHECK(f.pd.clampedUpdates(kWrist) == 0);
  const double t_engage = t;

  // A small displacement afterwards: the correction is about the NEW
  // anchor, and the ramp counts from the engaging sample.
  const double d = 0.02;
  f.state.q[kWrist] = q0 + carried + d;
  f.step(t_engage + 0.25);
  f.step(t_engage + 0.2501);  // let the one-step velocity spike pass
  for (int k = 1; k <= 60; ++k) f.step(t_engage + 0.2501 + 0.001 * k);
  const double t_mid = t_engage + 0.2501 + 0.060;
  CHECK_THAT(f.pd.telemetry(kWrist).tau_pd,
             WithinAbs((t_mid - t_engage) / 0.5 * kp * -d, 1e-4));
  f.step(t_engage + 2.0);
  f.step(t_engage + 2.1);
  CHECK_THAT(f.pd.telemetry(kWrist).tau_pd, WithinAbs(kp * -d, 1e-6));
  CHECK_THAT(f.pd.telemetry(kWrist).q_ref, WithinAbs(q0 + carried, 1e-12));
  // and now a motion can be planned
  CHECK(f.pd.startMove(kWrist, t_engage + 3.0, 0.3, 0.5));
}

TEST_CASE("JointPd engages by itself unless deferred, and the deferral is "
          "fixed before the start",
          "[joint_pd]") {
  Fixture f;
  f.pd.setJoint(kWrist, 2.0, 0.2, 0.5);
  CHECK_FALSE(f.pd.engage());  // not deferred: nothing to ask for
  CHECK_FALSE(f.pd.engaged());
  f.step(0.0);
  CHECK(f.pd.engaged());
  CHECK_THAT(f.pd.engageTime(), WithinAbs(0.0, 1e-12));
  CHECK_THAT(f.pd.anchor(kWrist), WithinAbs(f.state.q[kWrist], 1e-12));
  CHECK_THROWS_AS(f.pd.setDeferredEngage(true), std::logic_error);
}

TEST_CASE("JointPd holds its state on a duplicate sample", "[joint_pd]") {
  Fixture f;
  f.pd.setJoint(kWrist, 2.0, 0.2, 0.5);
  f.pd.setRampTime(0.0);
  f.step(0.0);
  f.state.q[kWrist] += 0.01;
  f.step(kDt);
  const double tau = f.cmd.tau[kWrist];
  const auto before = f.pd.telemetry(kWrist);
  // same time again, with a different posture: nothing may change
  f.state.q[kWrist] += 0.05;
  f.step(kDt);
  for (int i = 0; i < kCanonicalDof; ++i) {
    if (i != kWrist) continue;
    CHECK(f.cmd.tau[i] == tau);
  }
  CHECK(f.pd.telemetry(kWrist).v == before.v);
  CHECK(f.pd.telemetry(kWrist).tau_pd == before.tau_pd);
  // and the next fresh sample differences against the last accepted one
  f.step(2 * kDt);
  CHECK_THAT(f.pd.telemetry(kWrist).v,
             WithinAbs(before.v + (kDt / (0.003 + kDt)) *
                                      (0.05 / kDt - before.v),
                       1e-9));
}

TEST_CASE("JointPd's reference motion goes out and back within the peak "
          "speed",
          "[joint_pd]") {
  Fixture f;
  f.pd.setJoint(kWrist, 1.0, 0.0, 0.5);
  f.pd.setRampTime(0.0);
  const double amp = -0.3, peak = 0.5;
  // refused on a joint without PD
  CHECK_FALSE(f.pd.startMove(5, 1.0, amp, peak));
  CHECK(f.pd.moveEnd(kWrist) < 0.0);
  f.step(0.0);
  const double anchor = f.state.q[kWrist];
  REQUIRE(f.pd.startMove(kWrist, 1.0, amp, peak));
  // one motion at a time
  CHECK_FALSE(f.pd.startMove(kWrist, 1.5, amp, peak));
  const double leg = (15.0 / 8.0) * 0.3 / peak;  // 1.125 s
  CHECK_THAT(f.pd.moveEnd(kWrist), WithinAbs(1.0 + 2.0 * leg, 1e-12));

  double fastest = 0.0, farthest = 0.0, prev_ref = anchor, prev_t = 0.0;
  double reached_at_turn = 0.0;
  for (int k = 1; k <= 4000; ++k) {
    const double t = k * kDt;
    f.step(t);
    const auto& tm = f.pd.telemetry(kWrist);
    if (t <= 1.0) {
      CHECK(tm.q_ref == anchor);
      CHECK(tm.dq_ref == 0.0);
    }
    fastest = std::max(fastest, std::fabs(tm.dq_ref));
    farthest = std::max(farthest, std::fabs(tm.q_ref - anchor));
    // the reference is continuous and its rate matches its slope
    CHECK(std::fabs(tm.q_ref - prev_ref) <= peak * (t - prev_t) + 1e-12);
    if (std::fabs(t - (1.0 + leg)) < 0.5 * kDt) {
      reached_at_turn = tm.q_ref - anchor;
    }
    prev_ref = tm.q_ref;
    prev_t = t;
  }
  CHECK_THAT(fastest, WithinAbs(peak, 1e-3));
  CHECK(fastest <= peak + 1e-12);
  CHECK_THAT(farthest, WithinAbs(0.3, 1e-6));
  CHECK_THAT(reached_at_turn, WithinAbs(amp, 1e-4));
  // back at the anchor, at rest, and a new motion may start
  CHECK(f.pd.telemetry(kWrist).q_ref == anchor);
  CHECK(f.pd.telemetry(kWrist).dq_ref == 0.0);
  CHECK(f.pd.startMove(kWrist, 4.5, 0.1, peak));
}

// JointPd::startStep: the reference step of x7_pd --level A --step, on the
// elbow with candidate A's gains, cap and step (crane_x7_tuning.hpp), and
// its rest check with candidate A's band and rest time unless a case says
// otherwise.
namespace {
namespace elbow_pd = rtctrl::arm::tuning::elbow_pd;
constexpr int kElbowJoint = elbow_pd::kJoint;
using StepState = JointPd::StepState;
// One encoder count [rad], and candidate A's rest band: (counts + 0.5)
// counts, since readings differ from the anchor by whole counts.
constexpr double kCountRad = 2.0 * M_PI / rtctrl::dxl::kPulsesPerRevolution;
constexpr double kRestBand =
    (elbow_pd::kCandidateAStepRestCounts + 0.5) * kCountRad;
constexpr double kRestS = elbow_pd::kCandidateAStepRestS;
}  // namespace

namespace Catch {
template <>
struct StringMaker<StepState> {
  static std::string convert(StepState s) {
    switch (s) {
      case StepState::kNone: return "kNone";
      case StepState::kPending: return "kPending";
      case StepState::kTaken: return "kTaken";
      case StepState::kNotAtRest: return "kNotAtRest";
    }
    return "?";
  }
};
}  // namespace Catch

TEST_CASE("JointPd's reference step: the anchor through t_start, the anchor "
          "plus the step after it, for either sign, and it stays",
          "[joint_pd]") {
  const double kp = elbow_pd::kCandidateA.kp;
  const double kd = elbow_pd::kCandidateA.kd;
  const double cap = elbow_pd::kCandidateATorqueCapNm;
  const double step = elbow_pd::kCandidateAStepRad;
  // A asks for 8 x 0.1745 = 1.40 Nm at the step: the cap passes 1.0 Nm.
  REQUIRE(kp * step > cap);
  for (const double sign : {1.0, -1.0}) {
    INFO("sign " << sign);
    Fixture f;
    f.pd.setJoint(kElbowJoint, kp, kd, cap);
    f.pd.setRampTime(0.0);
    f.step(0.0);
    const double anchor = f.state.q[kElbowJoint];
    const double t_start = 1.0;
    CHECK(f.pd.stepState(kElbowJoint) == StepState::kNone);
    REQUIRE(f.pd.startStep(kElbowJoint, t_start, sign * step, kRestBand,
                           kRestS));
    CHECK(f.pd.stepState(kElbowJoint) == StepState::kPending);
    CHECK(f.pd.moveEnd(kElbowJoint) < 0.0);  // a step is not a motion
    // The joint stays where it is (nothing moves it here): at rest on its
    // anchor, so the step is taken.
    bool first_after = true;
    for (int k = 1; k <= 4000; ++k) {
      const double t = k * kDt;
      f.step(t);
      const auto& tm = f.pd.telemetry(kElbowJoint);
      INFO("t " << t);
      REQUIRE(tm.dq_ref == 0.0);
      if (t <= t_start) {
        // up to and including t_start: the anchor, no feedback
        REQUIRE(f.pd.stepState(kElbowJoint) == StepState::kPending);
        REQUIRE(tm.q_ref == anchor);
        REQUIRE(tm.tau_pd == 0.0);
        REQUIRE_FALSE(tm.clamped);
        continue;
      }
      // from the first update after t_start on: the whole step, at once,
      // and never back
      REQUIRE(f.pd.stepState(kElbowJoint) == StepState::kTaken);
      REQUIRE(tm.q_ref == anchor + sign * step);
      // the error is the whole step: the cap, in the step's direction
      REQUIRE(tm.tau_pd == sign * cap);
      REQUIRE(tm.clamped);
      REQUIRE(f.cmd.tau[kElbowJoint] == f.ref.tau[kElbowJoint] + sign * cap);
      if (first_after) {
        CHECK(k == 1001);  // the first update after t_start = 1.0 s
        first_after = false;
      }
    }
    CHECK_FALSE(first_after);
    CHECK(f.pd.clampedUpdates(kElbowJoint) == 3000);
    // every other joint is gravity alone throughout
    for (int i = 0; i < kCanonicalDof; ++i) {
      if (i != kElbowJoint) CHECK(f.cmd.tau[i] == f.ref.tau[i]);
    }
  }
}

TEST_CASE("JointPd's reference step within the cap is the law, and follows "
          "the joint as it arrives",
          "[joint_pd]") {
  const double step = elbow_pd::kCandidateAStepRad;
  const double cap = elbow_pd::kCandidateATorqueCapNm;
  for (const double sign : {1.0, -1.0}) {
    INFO("sign " << sign);
    // Gains that do not saturate at the step: 2 x 0.1745 = 0.35 Nm.
    Fixture f;
    const double kp = 2.0;
    f.pd.setJoint(kElbowJoint, kp, 0.0, cap);
    f.pd.setRampTime(0.0);
    f.step(0.0);
    const double anchor = f.state.q[kElbowJoint];
    // rest_s 0.5: the window of the deciding update (0.501) reaches back to
    // 0.001, after the call
    REQUIRE(f.pd.startStep(kElbowJoint, 0.5, sign * step, kRestBand, kRestS));
    f.step(0.5);
    CHECK(f.pd.telemetry(kElbowJoint).tau_pd == 0.0);
    f.step(0.501);
    const auto& tm = f.pd.telemetry(kElbowJoint);
    CHECK(tm.q_ref == anchor + sign * step);
    CHECK_THAT(tm.tau_pd, WithinAbs(sign * kp * step, 1e-12));
    CHECK_FALSE(tm.clamped);
    CHECK(f.pd.clampedUpdates(kElbowJoint) == 0);
    // The joint arrives at the new reference: the error, and the
    // feedback, go to zero (the reference stays).
    f.state.q[kElbowJoint] = anchor + sign * step;
    for (int k = 1; k <= 100; ++k) f.step(0.501 + k * kDt);
    CHECK(f.pd.telemetry(kElbowJoint).q_ref == anchor + sign * step);
    CHECK_THAT(f.pd.telemetry(kElbowJoint).tau_pd, WithinAbs(0.0, 1e-12));
    // and with candidate A's gains the cap holds until the error is within
    // cap / kp, then the law
    Fixture g;
    const double kp_a = elbow_pd::kCandidateA.kp;
    g.pd.setJoint(kElbowJoint, kp_a, 0.0, cap);
    g.pd.setRampTime(0.0);
    g.step(0.0);
    const double anchor_g = g.state.q[kElbowJoint];
    // rest_s 0: the deciding update (t = 0.001, the elbow still on its
    // anchor) is the whole window
    REQUIRE(g.pd.startStep(kElbowJoint, 0.0005, sign * step, kRestBand, 0.0));
    double t = 0.0;
    for (int k = 0; k <= 100; ++k) {
      t += kDt;
      // the joint walks to the new reference over 0.1 s
      g.state.q[kElbowJoint] = anchor_g + sign * step * (k / 100.0);
      g.step(t);
      const double error = step * (1.0 - k / 100.0);
      const auto& tg = g.pd.telemetry(kElbowJoint);
      INFO("k " << k << " error " << error);
      if (kp_a * error > cap) {
        CHECK(tg.tau_pd == sign * cap);
        CHECK(tg.clamped);
      } else {
        CHECK_THAT(tg.tau_pd, WithinAbs(sign * kp_a * error, 1e-12));
        CHECK_FALSE(tg.clamped);
      }
    }
  }
}

TEST_CASE("JointPd's gain ramp scales the feedback of a step that comes "
          "inside it",
          "[joint_pd]") {
  const double step = elbow_pd::kCandidateAStepRad;
  // not deferred: the ramp counts from the first sample (t = 0)
  {
    Fixture f;
    const double kp = 2.0;
    f.pd.setJoint(kElbowJoint, kp, 0.0, 1.0);
    f.pd.setRampTime(0.5);
    f.step(0.0);
    // rest_s 0.1: the deciding update (0.125) watched from 0.025 on
    REQUIRE(f.pd.startStep(kElbowJoint, 0.1, step, kRestBand, 0.1));
    f.step(0.1);
    CHECK(f.pd.telemetry(kElbowJoint).tau_pd == 0.0);
    f.step(0.125);
    CHECK_THAT(f.pd.telemetry(kElbowJoint).tau_pd,
               WithinAbs(0.25 * kp * step, 1e-12));
    f.step(0.25);
    CHECK_THAT(f.pd.telemetry(kElbowJoint).tau_pd,
               WithinAbs(0.5 * kp * step, 1e-12));
    f.step(0.75);
    CHECK_THAT(f.pd.telemetry(kElbowJoint).tau_pd, WithinAbs(kp * step, 1e-12));
  }
  // deferred: the ramp counts from the engaging sample, and the capped law
  // is ramped before the cap (A asks for 1.40 Nm: ramped to 0.35 at a
  // quarter, under the cap)
  {
    Fixture f;
    const double kp = elbow_pd::kCandidateA.kp;
    const double cap = elbow_pd::kCandidateATorqueCapNm;
    f.pd.setJoint(kElbowJoint, kp, 0.0, cap);
    f.pd.setRampTime(0.5);
    f.pd.setDeferredEngage(true);
    f.step(0.0);
    f.step(1.0);
    REQUIRE(f.pd.engage());
    f.step(2.0);  // the engaging sample
    REQUIRE(f.pd.engaged());
    REQUIRE(f.pd.startStep(kElbowJoint, 2.0, -step, kRestBand, 0.1));
    f.step(2.125);
    CHECK(f.pd.stepState(kElbowJoint) == StepState::kTaken);
    CHECK_THAT(f.pd.telemetry(kElbowJoint).tau_pd,
               WithinAbs(-0.25 * kp * step, 1e-12));
    CHECK_FALSE(f.pd.telemetry(kElbowJoint).clamped);
    f.step(2.5);
    CHECK(f.pd.telemetry(kElbowJoint).tau_pd == -cap);
    CHECK(f.pd.telemetry(kElbowJoint).clamped);
  }
}

TEST_CASE("JointPd refuses a step that cannot be taken", "[joint_pd]") {
  const double step = elbow_pd::kCandidateAStepRad;
  const double nan = std::nan("");
  const double inf = std::numeric_limits<double>::infinity();
  // before a deferred controller has engaged: there is no anchor yet
  const double b = kRestBand;
  const double r = kRestS;
  {
    Fixture f;
    f.pd.setJoint(kElbowJoint, 8.0, 0.25, 1.0);
    f.pd.setDeferredEngage(true);
    CHECK_FALSE(f.pd.startStep(kElbowJoint, 5.0, step, b, r));  // not started
    f.step(0.0);
    f.step(0.001);
    CHECK_FALSE(f.pd.startStep(kElbowJoint, 5.0, step, b, r));
    REQUIRE(f.pd.engage());
    // requested, not yet engaged
    CHECK_FALSE(f.pd.startStep(kElbowJoint, 5.0, step, b, r));
    CHECK(f.pd.stepState(kElbowJoint) == StepState::kNone);
    f.step(0.002);
    CHECK(f.pd.startStep(kElbowJoint, 5.0, step, b, r));  // engaged: accepted
    CHECK(f.pd.stepState(kElbowJoint) == StepState::kPending);
  }
  // on a joint without PD, and invalid amplitudes, times, rest bands and
  // rest times; none of them uses up the joint's one step
  {
    Fixture f;
    f.pd.setJoint(kElbowJoint, 8.0, 0.25, 1.0);
    f.step(0.0);
    CHECK_FALSE(f.pd.startStep(kWrist, 1.0, step, b, r));
    CHECK_FALSE(f.pd.startStep(kElbowJoint, 1.0, 0.0, b, r));
    CHECK_FALSE(f.pd.startStep(kElbowJoint, 1.0, -0.0, b, r));
    CHECK_FALSE(f.pd.startStep(kElbowJoint, 1.0, nan, b, r));
    CHECK_FALSE(f.pd.startStep(kElbowJoint, 1.0, inf, b, r));
    CHECK_FALSE(f.pd.startStep(kElbowJoint, 1.0, -inf, b, r));
    CHECK_FALSE(f.pd.startStep(kElbowJoint, nan, step, b, r));
    CHECK_FALSE(f.pd.startStep(kElbowJoint, inf, step, b, r));
    CHECK_FALSE(f.pd.startStep(kElbowJoint, -inf, step, b, r));
    // the rest band and the rest time: negative or not finite
    for (const double bad : {-1e-12, -kCountRad, nan, inf, -inf}) {
      INFO("bad " << bad);
      CHECK_FALSE(f.pd.startStep(kElbowJoint, 1.0, step, bad, r));
      CHECK_FALSE(f.pd.startStep(kElbowJoint, 1.0, step, b, bad));
      CHECK_FALSE(f.pd.startStep(kElbowJoint, 1.0, step, bad, bad));
    }
    CHECK_THROWS_AS(f.pd.startStep(-1, 1.0, step, b, r), std::out_of_range);
    CHECK_THROWS_AS(f.pd.startStep(kCanonicalDof, 1.0, step, b, r),
                    std::out_of_range);
    CHECK_THROWS_AS(f.pd.stepState(-1), std::out_of_range);
    CHECK_THROWS_AS(f.pd.stepState(kCanonicalDof), std::out_of_range);
    CHECK(f.pd.stepState(kWrist) == StepState::kNone);
    // the refused calls left no step: the reference stays at the anchor
    CHECK(f.pd.stepState(kElbowJoint) == StepState::kNone);
    const double anchor = f.state.q[kElbowJoint];
    f.step(1.5);
    CHECK(f.pd.telemetry(kElbowJoint).q_ref == anchor);
    CHECK(f.pd.stepState(kElbowJoint) == StepState::kNone);
    // the first valid one is accepted (a zero band and a zero rest time
    // are valid: the deciding reading on the anchor itself), a second
    // (either sign) is refused, and the first stays in force
    CHECK(f.pd.startStep(kElbowJoint, 2.0, step, 0.0, 0.0));
    CHECK_FALSE(f.pd.startStep(kElbowJoint, 3.0, -step, b, r));
    CHECK_FALSE(f.pd.startStep(kElbowJoint, 2.0, step, b, r));
    f.step(4.0);
    CHECK(f.pd.stepState(kElbowJoint) == StepState::kTaken);
    CHECK(f.pd.telemetry(kElbowJoint).q_ref == anchor + step);
    // and a motion or a step after a step is refused as well
    CHECK_FALSE(f.pd.startMove(kElbowJoint, 5.0, 0.2, 0.3));
    CHECK_FALSE(f.pd.startStep(kElbowJoint, 5.0, step, b, r));
    CHECK(f.pd.moveEnd(kElbowJoint) < 0.0);
    f.step(6.0);
    CHECK(f.pd.stepState(kElbowJoint) == StepState::kTaken);
    CHECK(f.pd.telemetry(kElbowJoint).q_ref == anchor + step);
    CHECK(f.pd.telemetry(kElbowJoint).dq_ref == 0.0);
  }
  // after a motion: refused while it is pending, running, and once it is
  // over (one reference change per joint)
  {
    Fixture f;
    f.pd.setJoint(kElbowJoint, 8.0, 0.25, 1.0);
    f.step(0.0);
    REQUIRE(f.pd.startMove(kElbowJoint, 1.0, 0.2, 0.3));
    CHECK_FALSE(f.pd.startStep(kElbowJoint, 0.5, step, b, r));  // pending
    f.step(1.5);
    CHECK_FALSE(f.pd.startStep(kElbowJoint, 2.0, step, b, r));  // running
    f.step(f.pd.moveEnd(kElbowJoint) + 0.1);
    CHECK_FALSE(f.pd.startStep(kElbowJoint, 10.0, step, b, r));  // over
    CHECK(f.pd.stepState(kElbowJoint) == StepState::kNone);
    f.step(11.0);
    CHECK(f.pd.telemetry(kElbowJoint).q_ref == f.state.q[kElbowJoint]);
  }
}

// JointPd::startStep's rest check. Most cases run on a binary time grid
// (1/1024 s), where t - rest_s is exact, so the window's edge falls exactly
// on an update: the step asked for at t_start = 2.0 s is decided by the
// first update after it, k = 2049 (t = 2049/1024 s), and with rest_s =
// 0.5 s its window runs from k = 1537 (t - rest_s = 1537/1024 s) through
// 2049, both ends included.
namespace {
constexpr double kBinDt = 1.0 / 1024.0;
constexpr int kDecide = 2049;       // the first update after t_start = 2.0
constexpr int kWindowFirst = 1537;  // its t - rest_s, for rest_s = 0.5

// The elbow under candidate A's gains, applied at once (no ramp), anchored
// at its first sample (run time 0) at q0.
void elbowAnchoredAt(Fixture& f, double q0) {
  f.pd.setJoint(kElbowJoint, elbow_pd::kCandidateA.kp,
                elbow_pd::kCandidateA.kd, elbow_pd::kCandidateATorqueCapNm);
  f.pd.setRampTime(0.0);
  f.state.q[kElbowJoint] = q0;
  f.step(0.0);
}

// One rest-check run on the binary grid: the elbow anchored at exactly
// -1.0 rad, the step (+10 degrees) asked for right after the first sample
// for t_start = 2.0 s with `band` and `rest_s`; on update k (1..kDecide)
// the elbow reads at_k(k). Checks kPending and the anchor through k =
// 2048, and that the deciding update's feedback is the law on the
// reference it decided (the anchor's when dropped: no jump). Returns the
// state after the deciding update.
template <typename Reading>
StepState restRun(double band, double rest_s, Reading at_k) {
  Fixture f;
  const double anchor = -1.0;
  elbowAnchoredAt(f, anchor);
  const double step = elbow_pd::kCandidateAStepRad;
  REQUIRE(f.pd.startStep(kElbowJoint, 2.0, step, band, rest_s));
  for (int k = 1; k < kDecide; ++k) {
    f.state.q[kElbowJoint] = at_k(k);
    f.step(k * kBinDt);
    INFO("k " << k);
    REQUIRE(f.pd.stepState(kElbowJoint) == StepState::kPending);
    REQUIRE(f.pd.telemetry(kElbowJoint).q_ref == anchor);
  }
  const double tau_before = f.pd.telemetry(kElbowJoint).tau_pd;
  const double q_before = f.state.q[kElbowJoint];
  f.state.q[kElbowJoint] = at_k(kDecide);
  f.step(kDecide * kBinDt);
  const StepState s = f.pd.stepState(kElbowJoint);
  REQUIRE(s != StepState::kPending);
  const auto& tm = f.pd.telemetry(kElbowJoint);
  if (s == StepState::kTaken) {
    CHECK(tm.q_ref == anchor + step);
  } else {
    // dropped: the hold's reference, and with the elbow where it was the
    // update before, the hold's feedback (no jump; only the velocity
    // estimate's decay, far below 1e-12 Nm, between the two)
    CHECK(tm.q_ref == anchor);
    if (f.state.q[kElbowJoint] == q_before) {
      CHECK_THAT(tm.tau_pd, WithinAbs(tau_before, 1e-12));
    }
  }
  CHECK(tm.dq_ref == 0.0);
  return s;
}
}  // namespace

TEST_CASE("JointPd's step rest check: taken when every reading of the last "
          "rest_s lay within the band, its edges included",
          "[joint_pd]") {
  // A band of 0.25 rad about the anchor at -1.0 rad: the edges -0.75 and
  // -1.25 are exact, and |q - anchor| is exactly 0.25 there.
  const double band = 0.25;
  REQUIRE(std::fabs(-0.75 - -1.0) == band);
  REQUIRE(std::fabs(-1.25 - -1.0) == band);
  // the whole window (and the deciding update) on the edges, alternating
  CHECK(restRun(band, 0.5, [](int k) {
          return k < kWindowFirst ? -1.0 : (k % 2 == 0 ? -0.75 : -1.25);
        }) == StepState::kTaken);
  // the deciding reading just beyond the edge (the next double away from
  // the anchor): dropped
  CHECK(restRun(band, 0.5, [](int k) {
          return k < kDecide ? -1.0 : std::nextafter(-0.75, 0.0);
        }) == StepState::kNotAtRest);
  CHECK(restRun(band, 0.5, [](int k) {
          return k < kDecide ? -1.0 : std::nextafter(-1.25, -2.0);
        }) == StepState::kNotAtRest);
  // a reading anywhere in the window just beyond the edge: dropped
  CHECK(restRun(band, 0.5, [](int k) {
          return k == 1800 ? std::nextafter(-1.25, -2.0) : -1.0;
        }) == StepState::kNotAtRest);
}

TEST_CASE("JointPd's step rest check with candidate A's band: one count "
          "away is at rest, two counts are not",
          "[joint_pd]") {
  // The elbow anchored on a whole count (1024 pulses: -pi/2), readings on
  // whole counts (the servo's), the step at t_start = 1.0 s on the 1 ms
  // grid (deciding update 1.001 s, window from 0.501 s), rest 0.5 s.
  using rtctrl::dxl::pulseToRad;
  REQUIRE(elbow_pd::kCandidateAStepRestCounts == 1);
  REQUIRE(kRestS == 0.5);
  REQUIRE_THAT(kRestBand, WithinAbs(1.5 * 2.0 * M_PI / 4096.0, 1e-15));
  const double step = elbow_pd::kCandidateAStepRad;
  for (const int away : {1, 2}) {
    for (const bool only_deciding : {false, true}) {
      INFO("counts away " << away << ", only at the deciding update "
                          << only_deciding);
      Fixture f;
      const double anchor = pulseToRad(1024);
      elbowAnchoredAt(f, anchor);
      REQUIRE(f.pd.startStep(kElbowJoint, 1.0, step, kRestBand, kRestS));
      for (int k = 1; k <= 1001; ++k) {
        // either side, every update from 0.4 s on (through the whole
        // window), or at the deciding update only
        const int side = k % 2 == 0 ? 1 : -1;
        const bool off = only_deciding ? k == 1001 : k >= 400;
        f.state.q[kElbowJoint] = pulseToRad(1024 + (off ? side * away : 0));
        f.step(k * kDt);
      }
      const StepState want =
          away == 1 ? StepState::kTaken : StepState::kNotAtRest;
      CHECK(f.pd.stepState(kElbowJoint) == want);
      CHECK(f.pd.telemetry(kElbowJoint).q_ref ==
            (want == StepState::kTaken ? anchor + step : anchor));
    }
  }
}

TEST_CASE("JointPd's step rest check: the window's edges, pinned",
          "[joint_pd]") {
  // The window of the deciding update k = 2049 runs from t - rest_s =
  // 1537/1024 s, INCLUDED: the code compares the time of the last reading
  // outside the band with `>= t - rest_s`. A reading out of the band
  // (0.1 rad off; the band is A's) on one update only, then back on the
  // anchor.
  struct Case {
    const char* what;
    int out1;  // the updates out of the band (-1: none)
    int out2;
    StepState want;
  };
  const Case cases[] = {
      {"well before the window", 1000, -1, StepState::kTaken},
      // the update just before the window's start: outside the window
      {"the update before t - rest_s", kWindowFirst - 1, -1,
       StepState::kTaken},
      // exactly at t - rest_s: inside the window
      {"exactly at t - rest_s", kWindowFirst, -1, StepState::kNotAtRest},
      {"inside the window, back in the band after", 1800, -1,
       StepState::kNotAtRest},
      {"the update before the deciding one", kDecide - 1, -1,
       StepState::kNotAtRest},
      {"the deciding update itself", kDecide, -1, StepState::kNotAtRest},
      // the LAST excursion decides: an early one does not hide a later one
      {"before the window and inside it", 1000, 1600, StepState::kNotAtRest},
      {"twice before the window", 1000, kWindowFirst - 1, StepState::kTaken},
  };
  for (const Case& c : cases) {
    INFO(c.what);
    const int o1 = c.out1, o2 = c.out2;
    CHECK(restRun(kRestBand, 0.5, [o1, o2](int k) {
            return k == o1 || k == o2 ? -1.0 + 0.1 : -1.0;
          }) == c.want);
  }
}

TEST_CASE("JointPd's step rest check: a joint still but off its anchor by "
          "more than the band is not at rest, and its hold goes on",
          "[joint_pd]") {
  // The elbow moved 2 counts off its anchor right after the first sample
  // and still there for the whole run: the step is dropped, the reference
  // stays at the anchor for good, the feedback is the hold's law (Kp x
  // error, the velocity estimate settled to zero) through the step time
  // with no jump, and the joint's one reference change is used up.
  using rtctrl::dxl::pulseToRad;
  Fixture f;
  const double anchor = pulseToRad(1024);
  elbowAnchoredAt(f, anchor);
  const double kp = elbow_pd::kCandidateA.kp;
  const double step = elbow_pd::kCandidateAStepRad;
  const double q_off = pulseToRad(1026);
  REQUIRE(std::fabs(q_off - anchor) > kRestBand);
  REQUIRE(f.pd.startStep(kElbowJoint, 8.0, step, kRestBand, kRestS));
  f.state.q[kElbowJoint] = q_off;
  double tau_prev = 0.0;
  bool decided = false;
  // on the binary grid: the step time 8.0 s is update 8192 exactly
  for (int k = 1; k <= 12 * 1024; ++k) {
    const double t = k * kBinDt;
    if (k == 10 * 1024) {
      // back on the anchor long after the decision: still no step
      f.state.q[kElbowJoint] = anchor;
    }
    f.step(t);
    INFO("t " << t);
    const auto& tm = f.pd.telemetry(kElbowJoint);
    REQUIRE(tm.q_ref == anchor);
    REQUIRE(tm.dq_ref == 0.0);
    REQUIRE(f.pd.stepState(kElbowJoint) ==
            (t <= 8.0 ? StepState::kPending : StepState::kNotAtRest));
    if (t > 1.0 && k < 10 * 1024) {
      // the hold's law on the still joint: 8 x (-2 counts), not capped
      REQUIRE_THAT(tm.tau_pd, WithinAbs(kp * (anchor - q_off), 1e-12));
      REQUIRE_FALSE(tm.clamped);
      if (!decided && t > 8.0) {
        decided = true;
        CHECK(k == 8 * 1024 + 1);
        // no jump at the deciding update
        CHECK_THAT(tm.tau_pd, WithinAbs(tau_prev, 1e-12));
      }
    }
    tau_prev = tm.tau_pd;
    if (k == 9 * 1024) {
      // a dropped step uses up the joint's reference change
      CHECK_FALSE(f.pd.startStep(kElbowJoint, 9.5, step, kRestBand, kRestS));
      CHECK_FALSE(f.pd.startMove(kElbowJoint, 9.5, 0.2, 0.3));
      CHECK(f.pd.moveEnd(kElbowJoint) < 0.0);
    }
  }
  CHECK(decided);
  CHECK(f.pd.clampedUpdates(kElbowJoint) == 0);
  CHECK_THAT(f.pd.telemetry(kElbowJoint).tau_pd, WithinAbs(0.0, 1e-12));
}

TEST_CASE("JointPd's step rest check with rest_s 0: the deciding reading "
          "alone counts",
          "[joint_pd]") {
  // out of the band on every update up to the one before the deciding one:
  // taken; out on the deciding update only: dropped
  CHECK(restRun(kRestBand, 0.0, [](int k) {
          return k < kDecide ? -1.0 + 0.1 : -1.0;
        }) == StepState::kTaken);
  CHECK(restRun(kRestBand, 0.0, [](int k) {
          return k == kDecide ? -1.0 + 0.1 : -1.0;
        }) == StepState::kNotAtRest);
  // with a zero band, exactly on the anchor is at rest
  CHECK(restRun(0.0, 0.0, [](int) { return -1.0; }) == StepState::kTaken);
}

TEST_CASE("JointPd's step rest check: a window not fully watched is not at "
          "rest",
          "[joint_pd]") {
  // Readings are watched from the update after startStep on; the call
  // comes after the update at t = 1.0 s (k = 1024). With rest_s 0.5 s the
  // window's start must lie AFTER 1.0 s: for the step at 1535/1024 s
  // (deciding update k = 1536) it lies at 1.0 s exactly, the unwatched
  // update itself: not at rest; for the step at 1536/1024 s (deciding k =
  // 1537) it lies at 1025/1024 s, the first watched update: taken. A step
  // time already past at the call is decided by the next update, whose
  // window reaches before the call: not at rest. The elbow never moves.
  struct Case {
    double t_start;
    int decide;
    StepState want;
  };
  const Case cases[] = {
      {1535.0 / 1024.0, 1536, StepState::kNotAtRest},
      {1536.0 / 1024.0, 1537, StepState::kTaken},
      {0.5, 1025, StepState::kNotAtRest},
  };
  for (const Case& c : cases) {
    INFO("t_start " << c.t_start);
    Fixture f;
    elbowAnchoredAt(f, -1.0);
    for (int k = 1; k <= 1024; ++k) f.step(k * kBinDt);
    REQUIRE(f.pd.startStep(kElbowJoint, c.t_start,
                           elbow_pd::kCandidateAStepRad, kRestBand, 0.5));
    for (int k = 1025; k <= c.decide; ++k) {
      REQUIRE(f.pd.stepState(kElbowJoint) == StepState::kPending);
      f.step(k * kBinDt);
    }
    CHECK(f.pd.stepState(kElbowJoint) == c.want);
    CHECK(f.pd.telemetry(kElbowJoint).q_ref ==
          (c.want == StepState::kTaken ? -1.0 + elbow_pd::kCandidateAStepRad
                                       : -1.0));
  }
}

TEST_CASE("JointPd's step rest check: asked for before the first update, "
          "the window must begin after that update",
          "[joint_pd]") {
  // A controller that engages on its first sample (not deferred) accepts a
  // step before any update. The watch begins with the first update (run
  // time 0, the anchor's own reading); with rest_s 0.5 s the window's
  // start must lie AFTER it: the step at 0.25 s (deciding k = 257, window
  // from before the run) and the step at 511/1024 s (deciding k = 512,
  // window from 0 exactly) are not at rest; the step at 0.5 s (deciding k
  // = 513, window from 1/1024 s) is taken. The elbow never moves.
  struct Case {
    double t_start;
    int decide;
    StepState want;
  };
  const Case cases[] = {
      {0.25, 257, StepState::kNotAtRest},
      {511.0 / 1024.0, 512, StepState::kNotAtRest},
      {0.5, 513, StepState::kTaken},
  };
  for (const Case& c : cases) {
    INFO("t_start " << c.t_start);
    Fixture f;
    f.pd.setJoint(kElbowJoint, elbow_pd::kCandidateA.kp,
                  elbow_pd::kCandidateA.kd, elbow_pd::kCandidateATorqueCapNm);
    f.pd.setRampTime(0.0);
    f.state.q[kElbowJoint] = -1.0;
    REQUIRE(f.pd.startStep(kElbowJoint, c.t_start,
                           elbow_pd::kCandidateAStepRad, kRestBand, 0.5));
    for (int k = 0; k <= c.decide; ++k) {
      REQUIRE(f.pd.stepState(kElbowJoint) == StepState::kPending);
      f.step(k * kBinDt);
    }
    CHECK(f.pd.stepState(kElbowJoint) == c.want);
    CHECK(f.pd.telemetry(kElbowJoint).q_ref ==
          (c.want == StepState::kTaken ? -1.0 + elbow_pd::kCandidateAStepRad
                                       : -1.0));
  }
}

TEST_CASE("JointPd's dropped step stays dropped: the anchor for good, and "
          "no second reference change",
          "[joint_pd]") {
  // Deferred engagement, as x7_pd runs it: the step asked for in the
  // engaging update's cycle for 8 s later, the elbow moving 0.1 rad off
  // and back 0.3 s before that time. Each state at its update: kNone before
  // the call, kPending through the step time, kNotAtRest from the first
  // update after it on, whatever the elbow does next.
  Fixture f;
  const double kp = elbow_pd::kCandidateA.kp;
  f.pd.setJoint(kElbowJoint, kp, elbow_pd::kCandidateA.kd,
                elbow_pd::kCandidateATorqueCapNm);
  f.pd.setDeferredEngage(true);
  f.state.q[kElbowJoint] = -1.0;
  f.step(0.0);
  f.step(kBinDt);
  REQUIRE(f.pd.engage());
  f.step(2 * kBinDt);  // the engaging sample
  REQUIRE(f.pd.engaged());
  CHECK(f.pd.stepState(kElbowJoint) == StepState::kNone);
  const double t_start = f.pd.engageTime() + 8.0;
  REQUIRE(f.pd.startStep(kElbowJoint, t_start, elbow_pd::kCandidateAStepRad,
                         kRestBand, kRestS));
  CHECK(f.pd.stepState(kElbowJoint) == StepState::kPending);
  for (int k = 3; k <= 12 * 1024; ++k) {
    const double t = k * kBinDt;
    const double s = t - t_start;
    f.state.q[kElbowJoint] = (s > -0.35 && s < -0.25) ? -0.9 : -1.0;
    f.step(t);
    INFO("t " << t);
    REQUIRE(f.pd.stepState(kElbowJoint) ==
            (t <= t_start ? StepState::kPending : StepState::kNotAtRest));
    REQUIRE(f.pd.telemetry(kElbowJoint).q_ref == -1.0);
    if (k % 1024 == 0) {
      CHECK_FALSE(f.pd.startStep(kElbowJoint, t + 1.0,
                                 elbow_pd::kCandidateAStepRad, kRestBand,
                                 kRestS));
      CHECK_FALSE(f.pd.startMove(kElbowJoint, t + 1.0, 0.2, 0.3));
    }
  }
  // back on the anchor, at rest: the hold, no feedback
  CHECK_THAT(f.pd.telemetry(kElbowJoint).tau_pd, WithinAbs(0.0, 1e-12));
  CHECK(f.pd.moveEnd(kElbowJoint) < 0.0);
}

TEST_CASE("JointPd refuses invalid settings", "[joint_pd]") {
  Fixture f;
  CHECK_THROWS_AS(f.pd.setJoint(-1, 1.0, 0.1, 0.5), std::out_of_range);
  CHECK_THROWS_AS(f.pd.setJoint(kCanonicalDof, 1.0, 0.1, 0.5),
                  std::out_of_range);
  CHECK_THROWS_AS(f.pd.setJoint(kWrist, -1.0, 0.1, 0.5),
                  std::invalid_argument);
  CHECK_THROWS_AS(f.pd.setJoint(kWrist, 1.0, -0.1, 0.5),
                  std::invalid_argument);
  CHECK_THROWS_AS(f.pd.setJoint(kWrist, 1.0, 0.1, 0.0),
                  std::invalid_argument);
  CHECK_THROWS_AS(f.pd.setJoint(kWrist, std::nan(""), 0.1, 0.5),
                  std::invalid_argument);
  CHECK_THROWS_AS(f.pd.setVelocityFilterTau(-0.001), std::invalid_argument);
  CHECK_THROWS_AS(f.pd.setRampTime(-1.0), std::invalid_argument);
  f.pd.setJoint(kWrist, 1.0, 0.1, 0.5);
  CHECK_FALSE(f.pd.startMove(kWrist, 1.0, 0.3, 0.0));
  CHECK_FALSE(f.pd.startMove(kWrist, 1.0, std::nan(""), 0.5));
}

TEST_CASE("JointPd adds a bias torque outside the cap, once engaged, and "
          "refuses one beyond its limit",
          "[joint_pd]") {
  // x7_pd's breakaway probe: the elbow with no feedback (zero gains) and a
  // bias its caller sets every cycle.
  constexpr int kElbow = 3;
  Fixture f;
  f.pd.setJoint(kElbow, 0.0, 0.0, 0.5);
  f.pd.setBiasLimit(kElbow, 1.0);
  f.pd.setDeferredEngage(true);

  // before the engagement a bias is accepted but not applied
  CHECK(f.pd.setBias(kElbow, 0.3));
  f.step(0.0);
  f.step(kDt);
  CHECK(f.cmd.tau[kElbow] == f.ref.tau[kElbow]);
  CHECK(f.pd.telemetry(kElbow).tau_bias == 0.0);
  CHECK(f.pd.telemetry(kElbow).tau_g == f.ref.tau[kElbow]);

  REQUIRE(f.pd.engage());
  f.step(2 * kDt);  // the engaging sample: bias from here on
  CHECK_THAT(f.cmd.tau[kElbow], WithinAbs(f.ref.tau[kElbow] + 0.3, 1e-12));
  CHECK(f.pd.telemetry(kElbow).tau_bias == 0.3);
  CHECK(f.pd.telemetry(kElbow).tau_pd == 0.0);
  CHECK(f.pd.telemetry(kElbow).tau_g == f.ref.tau[kElbow]);

  // a new value applies from the next update; the sign is the caller's
  CHECK(f.pd.setBias(kElbow, -1.0));
  f.step(3 * kDt);
  CHECK_THAT(f.cmd.tau[kElbow], WithinAbs(f.ref.tau[kElbow] - 1.0, 1e-12));
  // every other joint is gravity alone throughout
  for (int i = 0; i < kCanonicalDof; ++i) {
    if (i != kElbow) CHECK(f.cmd.tau[i] == f.ref.tau[i]);
  }

  // beyond the limit, or not finite: refused, and the bias becomes zero
  CHECK_FALSE(f.pd.setBias(kElbow, 1.0 + 1e-9));
  f.step(4 * kDt);
  CHECK(f.cmd.tau[kElbow] == f.ref.tau[kElbow]);
  CHECK(f.pd.setBias(kElbow, 0.5));
  CHECK_FALSE(f.pd.setBias(kElbow, std::nan("")));
  f.step(5 * kDt);
  CHECK(f.cmd.tau[kElbow] == f.ref.tau[kElbow]);
  // a joint that is not enabled takes none
  CHECK_FALSE(f.pd.setBias(kWrist, 0.1));
  f.step(6 * kDt);
  CHECK(f.cmd.tau[kWrist] == f.ref.tau[kWrist]);
}

TEST_CASE("JointPd's bias adds to the capped feedback and has no limit "
          "unless one is set",
          "[joint_pd]") {
  Fixture f;
  f.pd.setJoint(kWrist, 2.0, 0.0, 0.1);
  f.pd.setRampTime(0.0);
  // no limit set: every bias is refused
  CHECK_FALSE(f.pd.setBias(kWrist, 1e-6));
  f.pd.setBiasLimit(kWrist, 0.4);
  f.step(0.0);
  f.state.q[kWrist] += 0.2;  // 0.4 Nm of error against a 0.1 Nm cap
  CHECK(f.pd.setBias(kWrist, 0.4));
  f.step(kDt);
  CHECK(f.pd.telemetry(kWrist).clamped);
  CHECK_THAT(f.pd.telemetry(kWrist).tau_pd, WithinAbs(-0.1, 1e-12));
  // gravity, the capped feedback and the whole bias
  CHECK_THAT(f.cmd.tau[kWrist],
             WithinAbs(f.ref.tau[kWrist] - 0.1 + 0.4, 1e-12));
  // the limit is set before the start only, on an enabled joint
  CHECK_THROWS_AS(f.pd.setBiasLimit(kWrist, 0.5), std::logic_error);
  Fixture g;
  CHECK_THROWS_AS(g.pd.setBiasLimit(kWrist, 0.5), std::invalid_argument);
  g.pd.setJoint(kWrist, 1.0, 0.1, 0.5);
  CHECK_THROWS_AS(g.pd.setBiasLimit(kWrist, -0.1), std::invalid_argument);
  CHECK_THROWS_AS(g.pd.setBiasLimit(kWrist, std::nan("")),
                  std::invalid_argument);
}
