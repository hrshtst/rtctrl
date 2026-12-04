// arm::JointPd: joint PD with gravity feedforward (the first feedback
// controller of the reply-paced 1 kHz loop). Pure logic on the kinematic
// model; the closed loop is tests/integration/joint_pd_1khz_sim_test.cpp.
#include <catch2/catch_test_macros.hpp>
#include <catch2/matchers/catch_matchers_floating_point.hpp>

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <initializer_list>
#include <limits>
#include <stdexcept>
#include <string>
#include <vector>

#include "rtctrl/arm/crane_x7_tuning.hpp"
#include "rtctrl/arm/gravity_comp.hpp"
#include "rtctrl/arm/joint_pd.hpp"
#include "rtctrl/dxl/conversions.hpp"
#include "rtctrl/model/chain_model.hpp"
#include "rtctrl/model/joint_map.hpp"
#include "rtctrl/model/trajectory.hpp"
#include "rtctrl/model/zvector.hpp"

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

// JointPd::startTrack: the elbow and the wrist follow one motion of the
// whole arm (a minimum-jerk motion of all 8 joints) after a home move from
// their anchors to its first frame. The cases run on the binary grid
// (kBinDt = 1/1024 s) with the anchors and the first frame on binary
// values, so every time of the track is exact: the home move lasts 15/8 x
// 0.375 rad / 0.5 rad/s = 1440/1024 s from t_start = 1.0 s (update 1024)
// to update 2464, its middle is update 1744, and with a rest of 0.25 s the
// deciding update is 2720.
namespace {
using TrackState = JointPd::TrackState;
using TrackOptions = JointPd::TrackOptions;
using TrackFeedforward = JointPd::TrackFeedforward;
using rtctrl::model::MinJerkTrajectory;
using rtctrl::model::Trajectory;
using rtctrl::model::ZVector;

constexpr double kElbowAnchor = -1.0;
constexpr double kWristAnchor = 0.5;
// The motion's first frame: the elbow 0.375 rad on from its anchor, the
// wrist 0.125 rad back (a third of the elbow's distance).
constexpr double kElbowFirst = -0.625;
constexpr double kWristFirst = 0.375;
constexpr double kTrkPeak = 0.5;       // [rad/s] home_peak_speed
constexpr double kTrkRest = 0.25;      // [s] home_rest_s
constexpr double kTrkTol = 0.03125;    // [rad] arrival_tol
constexpr double kTrkStart = 1.0;      // [s] t_start
constexpr double kTrkHomeT = 1.40625;  // [s] 15/8 x 0.375 / 0.5
constexpr double kMotionS = 2.0;       // [s] the motion's duration
constexpr int kTrkStartK = 1024;
constexpr int kTrkMidK = 1744;
constexpr int kTrkHomeEndK = 2464;
constexpr int kTrkDecideK = 2720;
constexpr int kTrkJoints[] = {kElbowJoint, kWrist};

TrackOptions trackOptions(double rest_s = kTrkRest) {
  TrackOptions o;
  o.home_peak_speed = kTrkPeak;
  o.home_rest_s = rest_s;
  o.arrival_tol = kTrkTol;
  return o;
}

// The motion: all 8 joints over kMotionS from the first frame (the elbow
// and the wrist at kElbowFirst and kWristFirst, every other joint at the
// fixture's pose) to a last frame 0.5 rad on for the elbow, 0.25 rad back
// for the wrist, and a little on for every other joint.
MinJerkTrajectory trackMotion() {
  JointState pose;
  setPose(pose);
  ZVector q0(kCanonicalDof);
  ZVector qf(kCanonicalDof);
  for (int i = 0; i < kCanonicalDof; ++i) {
    q0[i] = pose.q[i];
    qf[i] = pose.q[i] + 0.05 * (i + 1);
  }
  q0[kElbowJoint] = kElbowFirst;
  qf[kElbowJoint] = kElbowFirst + 0.5;
  q0[kWrist] = kWristFirst;
  qf[kWrist] = kWristFirst - 0.25;
  return MinJerkTrajectory(q0.get(), qf.get(), kMotionS);
}

// A motion of any size and duration that stays at zero; counts its
// samples.
class StubMotion : public Trajectory {
 public:
  StubMotion(int size, double duration) : size_(size), duration_(duration) {}
  int size() const override { return size_; }
  double duration() const override { return duration_; }
  void sample(double, zVec q, zVec dq, zVec ddq) const override {
    ++samples;
    for (int i = 0; i < zVecSizeNC(q); ++i) {
      zVecElemNC(q, i) = 0.0;
      if (dq != nullptr) zVecElemNC(dq, i) = 0.0;
      if (ddq != nullptr) zVecElemNC(ddq, i) = 0.0;
    }
  }
  mutable int samples = 0;

 private:
  int size_;
  double duration_;
};

// trackMotion() with one joint's values replaced by NaN from motion time
// `from` on (position, rate and acceleration alike).
class PoisonedMotion : public Trajectory {
 public:
  PoisonedMotion(int joint, double from)
      : inner_(trackMotion()), joint_(joint), from_(from) {}
  int size() const override { return inner_.size(); }
  double duration() const override { return inner_.duration(); }
  void sample(double s, zVec q, zVec dq, zVec ddq) const override {
    inner_.sample(s, q, dq, ddq);
    if (s < from_) return;
    const double nan = std::nan("");
    zVecElemNC(q, joint_) = nan;
    if (dq != nullptr) zVecElemNC(dq, joint_) = nan;
    if (ddq != nullptr) zVecElemNC(ddq, joint_) = nan;
  }

 private:
  MinJerkTrajectory inner_;
  int joint_;
  double from_;
};

// The elbow and the wrist under PD with the case's gains, applied at once
// (no ramp), reading their anchors. The caller sets anything else it needs
// and runs the first update.
void trackJoints(Fixture& f, double kp = 2.0, double kd = 0.1,
                 double cap = 0.5) {
  for (int i : kTrkJoints) f.pd.setJoint(i, kp, kd, cap);
  f.pd.setRampTime(0.0);
  f.state.q[kElbowJoint] = kElbowAnchor;
  f.state.q[kWrist] = kWristAnchor;
}

// The elbow and the wrist read the last update's reference: joints that
// follow it one update late (on their first frames at the deciding
// update, which comes after a rest).
void followReference(Fixture& f) {
  for (int i : kTrkJoints) f.state.q[i] = f.pd.telemetry(i).q_ref;
}

// The minimum-jerk blend and its derivatives with respect to u, expanded
// (the header nests them).
double mjPos(double u) {
  return 10.0 * u * u * u - 15.0 * u * u * u * u + 6.0 * u * u * u * u * u;
}
double mjRate(double u) {
  return 30.0 * u * u - 60.0 * u * u * u + 30.0 * u * u * u * u;
}
double mjAcc(double u) { return 60.0 * u - 180.0 * u * u + 120.0 * u * u * u; }

// The feedforward the law asks for on a joint in the last update, from its
// telemetry's reference and the model's term `model`, before the bound and
// the ramp. The header's expression, term by term, so a comparison of the
// result is exact.
double rawFf(const TrackFeedforward& ff, const JointPd::Telemetry& tm,
             double model) {
  return model + ff.rotor * tm.ddq_ref +
         ff.friction * std::tanh(tm.dq_ref / ff.blend);
}

// Runs the track from the anchors on the binary grid to the deciding
// update: the joints read their anchors (0.375 and 0.125 rad off their
// first frames) until then, and elbow_at and wrist_at in it. Returns the
// state after the deciding update.
TrackState decideAt(Fixture& f, const Trajectory& motion, double elbow_at,
                    double wrist_at) {
  trackJoints(f);
  f.step(0.0);
  REQUIRE(f.pd.startTrack(motion, kTrkStart, trackOptions()));
  for (int k = 1; k < kTrkDecideK; ++k) f.step(k * kBinDt);
  REQUIRE(f.pd.trackState() == TrackState::kHomeRest);
  f.state.q[kElbowJoint] = elbow_at;
  f.state.q[kWrist] = wrist_at;
  f.step(kTrkDecideK * kBinDt);
  return f.pd.trackState();
}
}  // namespace

namespace Catch {
template <>
struct StringMaker<TrackState> {
  static std::string convert(TrackState s) {
    switch (s) {
      case TrackState::kNone: return "kNone";
      case TrackState::kPending: return "kPending";
      case TrackState::kHome: return "kHome";
      case TrackState::kHomeRest: return "kHomeRest";
      case TrackState::kTracking: return "kTracking";
      case TrackState::kDone: return "kDone";
      case TrackState::kNotArrived: return "kNotArrived";
    }
    return "?";
  }
};
}  // namespace Catch

TEST_CASE("JointPd refuses a track that cannot be followed, and any move or "
          "step after one",
          "[joint_pd]") {
  const MinJerkTrajectory motion = trackMotion();
  const TrackOptions opt = trackOptions();
  const double nan = std::nan("");
  const double inf = std::numeric_limits<double>::infinity();
  // before the first update of a controller that is not deferred: no
  // anchors yet
  {
    Fixture f;
    trackJoints(f);
    CHECK_FALSE(f.pd.startTrack(motion, kTrkStart, opt));
    f.step(0.0);
    CHECK(f.pd.startTrack(motion, kTrkStart, opt));
  }
  // a deferred controller before its engaging update, also once engage()
  // was asked for
  {
    Fixture f;
    trackJoints(f);
    f.pd.setDeferredEngage(true);
    f.step(0.0);
    CHECK_FALSE(f.pd.startTrack(motion, kTrkStart, opt));
    REQUIRE(f.pd.engage());
    CHECK_FALSE(f.pd.startTrack(motion, kTrkStart, opt));
    f.step(kBinDt);  // the engaging update
    REQUIRE(f.pd.engaged());
    CHECK(f.pd.startTrack(motion, kTrkStart, opt));
  }
  // no joint enabled
  {
    Fixture f;
    f.step(0.0);
    CHECK_FALSE(f.pd.startTrack(motion, kTrkStart, opt));
    CHECK(f.pd.trackState() == TrackState::kNone);
  }
  // an enabled joint with a step set, or a motion (one that is over, too)
  {
    Fixture f;
    trackJoints(f);
    f.step(0.0);
    REQUIRE(f.pd.startStep(kWrist, 0.5, 0.1, kRestBand, 0.0));
    CHECK_FALSE(f.pd.startTrack(motion, kTrkStart, opt));
    CHECK(f.pd.trackState() == TrackState::kNone);
  }
  {
    Fixture f;
    trackJoints(f);
    f.step(0.0);
    REQUIRE(f.pd.startMove(kElbowJoint, 0.5, 0.1, 0.5));
    CHECK_FALSE(f.pd.startTrack(motion, kTrkStart, opt));
    f.step(f.pd.moveEnd(kElbowJoint) + 0.1);
    CHECK_FALSE(f.pd.startTrack(motion, 10.0, opt));
    CHECK(f.pd.trackState() == TrackState::kNone);
  }
  // the motion, the time and the options; none of the refused calls starts
  // a track or samples the motion
  Fixture f;
  trackJoints(f);
  f.step(0.0);
  const StubMotion good(kCanonicalDof, 1.0);
  const StubMotion seven(kCanonicalDof - 1, 1.0);
  const StubMotion nine(kCanonicalDof + 1, 1.0);
  CHECK_FALSE(f.pd.startTrack(seven, kTrkStart, opt));
  CHECK_FALSE(f.pd.startTrack(nine, kTrkStart, opt));
  CHECK(seven.samples == 0);
  CHECK(nine.samples == 0);
  for (const double bad : {0.0, -0.0, -1.0, nan, inf, -inf}) {
    INFO("duration " << bad);
    const StubMotion m(kCanonicalDof, bad);
    CHECK_FALSE(f.pd.startTrack(m, kTrkStart, opt));
    CHECK(m.samples == 0);
  }
  for (const double bad : {nan, inf, -inf}) {
    INFO("t_start " << bad);
    CHECK_FALSE(f.pd.startTrack(good, bad, opt));
  }
  for (const double bad : {0.0, -0.5, nan, inf, -inf}) {
    INFO("home_peak_speed " << bad);
    TrackOptions o = opt;
    o.home_peak_speed = bad;
    CHECK_FALSE(f.pd.startTrack(good, kTrkStart, o));
  }
  for (const double bad : {-1e-12, -0.25, nan, inf, -inf}) {
    INFO("home_rest_s " << bad);
    TrackOptions o = opt;
    o.home_rest_s = bad;
    CHECK_FALSE(f.pd.startTrack(good, kTrkStart, o));
  }
  for (const double bad : {0.0, -0.01, nan, inf, -inf}) {
    INFO("arrival_tol " << bad);
    TrackOptions o = opt;
    o.arrival_tol = bad;
    CHECK_FALSE(f.pd.startTrack(good, kTrkStart, o));
  }
  CHECK(good.samples == 0);
  CHECK(f.pd.trackState() == TrackState::kNone);
  CHECK(f.pd.trackHomeDuration() < 0.0);
  CHECK(f.pd.trackMotionStart() < 0.0);
  // the refused calls left the hold on the anchors
  f.step(2.0);
  CHECK(f.pd.telemetry(kElbowJoint).q_ref == kElbowAnchor);
  CHECK(f.pd.telemetry(kWrist).q_ref == kWristAnchor);
  // a zero rest time is valid; the first frame is sampled here, once
  CHECK(f.pd.startTrack(good, 3.0, trackOptions(0.0)));
  CHECK(good.samples == 1);
  CHECK(f.pd.trackState() == TrackState::kPending);
  CHECK(f.pd.trackHomeDuration() > 0.0);
  // a second track is refused, with the same motion or another
  CHECK_FALSE(f.pd.startTrack(good, 3.0, opt));
  CHECK_FALSE(f.pd.startTrack(motion, 3.0, opt));
  CHECK(good.samples == 1);
  // and so is a move or a step on any joint (arguments they would take
  // without a track)
  for (int i : kTrkJoints) {
    INFO("joint " << i);
    CHECK_FALSE(f.pd.startMove(i, 5.0, 0.1, 0.5));
    CHECK_FALSE(f.pd.startStep(i, 5.0, 0.1, kRestBand, 0.0));
    CHECK(f.pd.moveEnd(i) < 0.0);
    CHECK(f.pd.stepState(i) == StepState::kNone);
  }
}

TEST_CASE("JointPd's track feedforward is set before the start only, on an "
          "enabled joint, with valid values",
          "[joint_pd]") {
  const double nan = std::nan("");
  const double inf = std::numeric_limits<double>::infinity();
  TrackFeedforward ok;
  ok.rotor = 0.02;
  ok.friction = 0.3;
  ok.limit = 0.5;
  Fixture f;
  // a joint that is not enabled
  CHECK_THROWS_AS(f.pd.setTrackFeedforward(kWrist, ok), std::invalid_argument);
  f.pd.setJoint(kWrist, 2.0, 0.1, 0.5);
  CHECK_THROWS_AS(f.pd.setTrackFeedforward(-1, ok), std::out_of_range);
  CHECK_THROWS_AS(f.pd.setTrackFeedforward(kCanonicalDof, ok),
                  std::out_of_range);
  // a negative or non-finite rotor, friction or limit
  for (const double bad : {-1e-12, -1.0, nan, inf, -inf}) {
    INFO("bad " << bad);
    TrackFeedforward ff = ok;
    ff.rotor = bad;
    CHECK_THROWS_AS(f.pd.setTrackFeedforward(kWrist, ff),
                    std::invalid_argument);
    ff = ok;
    ff.friction = bad;
    CHECK_THROWS_AS(f.pd.setTrackFeedforward(kWrist, ff),
                    std::invalid_argument);
    ff = ok;
    ff.limit = bad;
    CHECK_THROWS_AS(f.pd.setTrackFeedforward(kWrist, ff),
                    std::invalid_argument);
  }
  // a blend that is not positive and finite
  for (const double bad : {0.0, -0.02, nan, inf}) {
    INFO("blend " << bad);
    TrackFeedforward ff = ok;
    ff.blend = bad;
    CHECK_THROWS_AS(f.pd.setTrackFeedforward(kWrist, ff),
                    std::invalid_argument);
  }
  // valid: these values, and the defaults (no feedforward)
  CHECK_NOTHROW(f.pd.setTrackFeedforward(kWrist, ok));
  CHECK_NOTHROW(f.pd.setTrackFeedforward(kWrist, TrackFeedforward{}));
  CHECK_NOTHROW(f.pd.setTrackModelFeedforward(true));
  CHECK(f.pd.ffClampedUpdates(kWrist) == 0);
  CHECK_THROWS_AS(f.pd.ffClampedUpdates(-1), std::out_of_range);
  CHECK_THROWS_AS(f.pd.ffClampedUpdates(kCanonicalDof), std::out_of_range);
  // not after the start
  f.step(0.0);
  CHECK_THROWS_AS(f.pd.setTrackFeedforward(kWrist, ok), std::logic_error);
  CHECK_THROWS_AS(f.pd.setTrackModelFeedforward(false), std::logic_error);
}

TEST_CASE("JointPd's track: the home move takes the enabled joints from "
          "their anchors to the first frame in one duration, the farthest "
          "at the peak speed",
          "[joint_pd]") {
  Fixture f;
  trackJoints(f);
  f.step(0.0);
  const MinJerkTrajectory motion = trackMotion();
  REQUIRE(f.pd.startTrack(motion, kTrkStart, trackOptions()));
  CHECK(f.pd.trackState() == TrackState::kPending);
  // one duration for both, the elbow's (the farther joint)
  CHECK_THAT(f.pd.trackHomeDuration(), WithinAbs(kTrkHomeT, 1e-12));
  CHECK(f.pd.trackMotionStart() < 0.0);
  struct Leg {
    int i;
    double anchor;
    double first;
  };
  const Leg legs[] = {{kElbowJoint, kElbowAnchor, kElbowFirst},
                      {kWrist, kWristAnchor, kWristFirst}};
  double fastest[2] = {0.0, 0.0};
  double prev_ref[2] = {kElbowAnchor, kWristAnchor};
  // The joints stay on their anchors (nothing moves them here); before the
  // deciding update the reference does not depend on the readings.
  for (int k = 1; k < kTrkDecideK; ++k) {
    const double t = k * kBinDt;
    f.step(t);
    INFO("k " << k);
    const TrackState want = k <= kTrkStartK   ? TrackState::kPending
                            : k < kTrkHomeEndK ? TrackState::kHome
                                               : TrackState::kHomeRest;
    REQUIRE(f.pd.trackState() == want);
    for (int n = 0; n < 2; ++n) {
      const Leg& leg = legs[n];
      const auto& tm = f.pd.telemetry(leg.i);
      INFO("joint " << leg.i);
      if (want == TrackState::kPending) {
        REQUIRE(tm.q_ref == leg.anchor);
        REQUIRE(tm.dq_ref == 0.0);
        REQUIRE(tm.ddq_ref == 0.0);
      } else if (want == TrackState::kHome) {
        const double d = leg.first - leg.anchor;
        const double u = (t - kTrkStart) / kTrkHomeT;
        REQUIRE_THAT(tm.q_ref, WithinAbs(leg.anchor + d * mjPos(u), 1e-12));
        REQUIRE_THAT(tm.dq_ref, WithinAbs(d * mjRate(u) / kTrkHomeT, 1e-12));
        REQUIRE_THAT(tm.ddq_ref,
                     WithinAbs(d * mjAcc(u) / (kTrkHomeT * kTrkHomeT), 1e-12));
        if (k == kTrkStartK + 1) {
          // the first update after t_start: no jump off the anchor
          CHECK(std::fabs(tm.q_ref - leg.anchor) <=
                std::fabs(d) * mjPos(u) + 1e-15);
          CHECK(std::fabs(tm.q_ref - leg.anchor) < 1e-8);
        }
        if (k == kTrkMidK) {
          // mid-move: the rate peaks at 15/8 d / T, the acceleration is 0
          REQUIRE(u == 0.5);
          CHECK_THAT(tm.dq_ref, WithinAbs((15.0 / 8.0) * d / kTrkHomeT, 1e-12));
          CHECK_THAT(tm.ddq_ref, WithinAbs(0.0, 1e-12));
        }
        fastest[n] = std::max(fastest[n], std::fabs(tm.dq_ref));
      } else {
        // from t_start + T: the first frame, at rest
        REQUIRE(tm.q_ref == leg.first);
        REQUIRE(tm.dq_ref == 0.0);
        REQUIRE(tm.ddq_ref == 0.0);
      }
      // continuous throughout, within the peak speed between updates
      REQUIRE(std::fabs(tm.q_ref - prev_ref[n]) <= kTrkPeak * kBinDt + 1e-12);
      prev_ref[n] = tm.q_ref;
    }
  }
  // the elbow peaks at exactly the peak speed; the wrist, a third as far
  // in the same time, at a third of it
  CHECK_THAT(fastest[0], WithinAbs(kTrkPeak, 1e-12));
  CHECK_THAT(fastest[1], WithinAbs(kTrkPeak / 3.0, 1e-12));
}

TEST_CASE("JointPd's track: joints on or near the first frame take the "
          "shortest home move, 0.2 s",
          "[joint_pd]") {
  const MinJerkTrajectory motion = trackMotion();
  // on the first frame: the reference stays put through the home move
  {
    Fixture f;
    trackJoints(f);
    f.state.q[kElbowJoint] = kElbowFirst;
    f.state.q[kWrist] = kWristFirst;
    f.step(0.0);
    REQUIRE(f.pd.startTrack(motion, kTrkStart, trackOptions()));
    CHECK(f.pd.trackHomeDuration() == 0.2);
    // t_start + 0.2 lies between updates 1228 and 1229
    for (int k = 1; k <= 1300; ++k) {
      f.step(k * kBinDt);
      INFO("k " << k);
      REQUIRE(f.pd.trackState() == (k <= kTrkStartK ? TrackState::kPending
                                    : k <= 1228      ? TrackState::kHome
                                                     : TrackState::kHomeRest));
      for (int i : kTrkJoints) {
        const auto& tm = f.pd.telemetry(i);
        REQUIRE(tm.q_ref == f.state.q[i]);
        REQUIRE(tm.dq_ref == 0.0);
        REQUIRE(tm.ddq_ref == 0.0);
        REQUIRE(tm.tau_pd == 0.0);
      }
    }
  }
  // 1/64 rad off (0.06 s at the peak speed): the floor as well
  {
    Fixture f;
    trackJoints(f);
    f.state.q[kElbowJoint] = kElbowFirst - 0.015625;
    f.state.q[kWrist] = kWristFirst;
    f.step(0.0);
    REQUIRE(f.pd.startTrack(motion, kTrkStart, trackOptions()));
    CHECK(f.pd.trackHomeDuration() == 0.2);
  }
}

TEST_CASE("JointPd's track: the motion starts at the deciding update when "
          "every enabled joint reads within the tolerance of its first "
          "frame, edges included",
          "[joint_pd]") {
  const MinJerkTrajectory motion = trackMotion();
  ZVector q(kCanonicalDof);
  ZVector dq(kCanonicalDof);
  ZVector ddq(kCanonicalDof);
  motion.sample(0.0, q.get(), dq.get(), ddq.get());
  REQUIRE(q[kElbowJoint] == kElbowFirst);
  REQUIRE(q[kWrist] == kWristFirst);
  // the edges are exact on these values
  REQUIRE(std::fabs((kElbowFirst + kTrkTol) - kElbowFirst) == kTrkTol);
  REQUIRE(std::fabs((kElbowFirst - kTrkTol) - kElbowFirst) == kTrkTol);
  REQUIRE(std::fabs((kWristFirst - kTrkTol) - kWristFirst) == kTrkTol);
  REQUIRE(std::fabs((kWristFirst + kTrkTol) - kWristFirst) == kTrkTol);
  struct Case {
    const char* what;
    double elbow_at;
    double wrist_at;
    TrackState want;
  };
  const Case cases[] = {
      {"both on their first frames", kElbowFirst, kWristFirst,
       TrackState::kTracking},
      {"both at the tolerance", kElbowFirst + kTrkTol, kWristFirst - kTrkTol,
       TrackState::kTracking},
      {"both at the tolerance, the other side", kElbowFirst - kTrkTol,
       kWristFirst + kTrkTol, TrackState::kTracking},
      {"the elbow just beyond", std::nextafter(kElbowFirst + kTrkTol, 1.0),
       kWristFirst, TrackState::kNotArrived},
      {"the elbow just beyond, the other side",
       std::nextafter(kElbowFirst - kTrkTol, -2.0), kWristFirst,
       TrackState::kNotArrived},
      {"the wrist just beyond", kElbowFirst,
       std::nextafter(kWristFirst - kTrkTol, -1.0), TrackState::kNotArrived},
      {"the wrist well off", kElbowFirst, kWristFirst + 0.1,
       TrackState::kNotArrived},
  };
  for (const Case& c : cases) {
    INFO(c.what);
    Fixture f;
    CHECK(decideAt(f, motion, c.elbow_at, c.wrist_at) == c.want);
    for (int i : kTrkJoints) {
      INFO("joint " << i);
      const auto& tm = f.pd.telemetry(i);
      // the first frame either way: the motion's time 0, with its own rate
      // and acceleration there, or the hold on it
      CHECK(tm.q_ref == q[i]);
      CHECK(tm.dq_ref == dq[i]);
      CHECK(tm.ddq_ref == ddq[i]);
    }
    if (c.want == TrackState::kTracking) {
      CHECK(f.pd.trackMotionStart() == kTrkDecideK * kBinDt);
    } else {
      CHECK(f.pd.trackMotionStart() < 0.0);
    }
  }
  // updates far apart: the first one after t_start is already past the
  // deciding time, and decides
  Fixture f;
  trackJoints(f);
  f.state.q[kElbowJoint] = kElbowFirst;
  f.state.q[kWrist] = kWristFirst;
  f.step(0.0);
  REQUIRE(f.pd.startTrack(motion, kTrkStart, trackOptions()));
  f.step(kTrkStart);
  CHECK(f.pd.trackState() == TrackState::kPending);
  f.step(5.0);  // past 1.0 + 0.2 + 0.25
  CHECK(f.pd.trackState() == TrackState::kTracking);
  CHECK(f.pd.trackMotionStart() == 5.0);
  CHECK(f.pd.telemetry(kElbowJoint).q_ref == kElbowFirst);
}

TEST_CASE("JointPd's track: a joint off its first frame at the deciding "
          "update keeps the arm on the first frame for good",
          "[joint_pd]") {
  const MinJerkTrajectory motion = trackMotion();
  Fixture f;
  REQUIRE(decideAt(f, motion, kElbowFirst, kWristFirst + 0.1) ==
          TrackState::kNotArrived);
  // both joints on their first frames from the next update on: the motion
  // still never starts (the decision is made once)
  f.state.q[kElbowJoint] = kElbowFirst;
  f.state.q[kWrist] = kWristFirst;
  for (int k = kTrkDecideK + 1; k <= kTrkDecideK + 4 * 1024; ++k) {
    f.step(k * kBinDt);
    INFO("k " << k);
    REQUIRE(f.pd.trackState() == TrackState::kNotArrived);
    REQUIRE(f.pd.trackMotionStart() < 0.0);
    for (int i : kTrkJoints) {
      const auto& tm = f.pd.telemetry(i);
      REQUIRE(tm.q_ref == (i == kElbowJoint ? kElbowFirst : kWristFirst));
      REQUIRE(tm.dq_ref == 0.0);
      REQUIRE(tm.ddq_ref == 0.0);
    }
  }
  // the hold on the first frame: no feedback once there and still
  CHECK_THAT(f.pd.telemetry(kWrist).tau_pd, WithinAbs(0.0, 1e-12));
}

TEST_CASE("JointPd's track: the reference is the motion's sample at the "
          "time since its start, then its last frame at rest",
          "[joint_pd]") {
  const MinJerkTrajectory motion = trackMotion();
  Fixture f;
  REQUIRE(decideAt(f, motion, kElbowFirst, kWristFirst) ==
          TrackState::kTracking);
  const double t0 = f.pd.trackMotionStart();
  REQUIRE(t0 == kTrkDecideK * kBinDt);
  // uneven intervals (0.4 to 2.4 ms), with an update just before the
  // motion's end and one exactly at it
  const double gaps[] = {0.0007, 0.0013, 0.001, 0.0024, 0.0004};
  std::vector<double> times;
  double t = t0;
  for (int n = 0;; ++n) {
    t += gaps[n % 5];
    if (t >= t0 + kMotionS - 0.003) break;
    times.push_back(t);
  }
  times.push_back(t0 + kMotionS - 1.0 / 4096.0);
  times.push_back(t0 + kMotionS);
  t = t0 + kMotionS;
  for (int n = 0; n < 500; ++n) {
    t += gaps[n % 5];
    times.push_back(t);
  }
  ZVector q(kCanonicalDof);
  ZVector dq(kCanonicalDof);
  ZVector ddq(kCanonicalDof);
  ZVector q_end(kCanonicalDof);
  motion.sample(kMotionS, q_end.get());
  bool done_seen = false;
  int tracked = 0;
  for (const double tk : times) {
    followReference(f);
    f.step(tk);
    const double s = tk - t0;
    INFO("s " << s);
    if (s < kMotionS) {
      REQUIRE(f.pd.trackState() == TrackState::kTracking);
      motion.sample(s, q.get(), dq.get(), ddq.get());
      for (int i : kTrkJoints) {
        const auto& tm = f.pd.telemetry(i);
        REQUIRE(tm.q_ref == q[i]);
        REQUIRE(tm.dq_ref == dq[i]);
        REQUIRE(tm.ddq_ref == ddq[i]);
      }
      ++tracked;
    } else {
      REQUIRE(f.pd.trackState() == TrackState::kDone);
      if (!done_seen) {
        // the first update at or past the motion's duration
        CHECK(tk == t0 + kMotionS);
        done_seen = true;
      }
      for (int i : kTrkJoints) {
        const auto& tm = f.pd.telemetry(i);
        REQUIRE(tm.q_ref == q_end[i]);
        REQUIRE(tm.dq_ref == 0.0);
        REQUIRE(tm.ddq_ref == 0.0);
      }
    }
    // every other joint: gravity alone
    for (int i = 0; i < kCanonicalDof; ++i) {
      if (i == kElbowJoint || i == kWrist) continue;
      REQUIRE(f.cmd.tau[i] == f.ref.tau[i]);
    }
  }
  CHECK(done_seen);
  CHECK(tracked > 1000);
  CHECK(f.pd.trackMotionStart() == t0);
  // the last frame is the motion's end: the elbow 0.5 rad on
  CHECK_THAT(q_end[kElbowJoint], WithinAbs(kElbowFirst + 0.5, 1e-12));
}

TEST_CASE("JointPd's track feedforward: rotor and friction terms, bounded "
          "and counted, from the first update after t_start",
          "[joint_pd]") {
  const MinJerkTrajectory motion = trackMotion();
  // the elbow's friction term (0.3 Nm) beyond its bound once the reference
  // moves; the wrist's never bounded
  TrackFeedforward elbow_ff;
  elbow_ff.rotor = 0.02;
  elbow_ff.friction = 0.3;
  elbow_ff.blend = 0.02;
  elbow_ff.limit = 0.25;
  TrackFeedforward wrist_ff;
  wrist_ff.rotor = 0.01;
  wrist_ff.friction = 0.05;
  wrist_ff.blend = 0.05;
  wrist_ff.limit = 1.0;
  const TrackFeedforward* ffs[] = {&elbow_ff, &wrist_ff};
  Fixture f;
  trackJoints(f);
  f.pd.setTrackFeedforward(kElbowJoint, elbow_ff);
  f.pd.setTrackFeedforward(kWrist, wrist_ff);
  f.step(0.0);
  REQUIRE(f.pd.startTrack(motion, kTrkStart, trackOptions()));
  std::uint64_t bounded_count[2] = {0, 0};
  bool elbow_ff_home = false;
  bool elbow_ff_tracking = false;
  for (int k = 1; k <= kTrkDecideK + 2048 + 300; ++k) {
    followReference(f);
    f.step(k * kBinDt);
    INFO("k " << k);
    const TrackState s = f.pd.trackState();
    for (int n = 0; n < 2; ++n) {
      const int i = kTrkJoints[n];
      const auto& tm = f.pd.telemetry(i);
      INFO("joint " << i);
      if (s == TrackState::kPending) {
        REQUIRE(tm.tau_ff == 0.0);
        REQUIRE_FALSE(tm.ff_clamped);
      } else {
        // no ramp here: the bounded law itself
        const double raw = rawFf(*ffs[n], tm, 0.0);
        const double bounded =
            std::clamp(raw, -ffs[n]->limit, ffs[n]->limit);
        REQUIRE(tm.tau_ff == bounded);
        REQUIRE(tm.ff_clamped == (bounded != raw));
        if (bounded != raw) ++bounded_count[n];
        if (n == 0 && tm.tau_ff != 0.0) {
          if (s == TrackState::kHome) elbow_ff_home = true;
          if (s == TrackState::kTracking) elbow_ff_tracking = true;
        }
      }
      REQUIRE(f.pd.ffClampedUpdates(i) == bounded_count[n]);
      // gravity, the capped feedback with the bias, then the feedforward
      REQUIRE(f.cmd.tau[i] ==
              (f.ref.tau[i] + (tm.tau_pd + tm.tau_bias)) + tm.tau_ff);
    }
  }
  REQUIRE(f.pd.trackState() == TrackState::kDone);
  CHECK(elbow_ff_home);
  CHECK(elbow_ff_tracking);
  CHECK(bounded_count[0] > 100);
  CHECK(bounded_count[1] == 0);
  // at rest on the last frame the reference asks for none
  CHECK(f.pd.telemetry(kElbowJoint).tau_ff == 0.0);
}

TEST_CASE("JointPd's track feedforward is added outside the cap",
          "[joint_pd]") {
  const MinJerkTrajectory motion = trackMotion();
  const double cap = 0.1;
  Fixture f;
  trackJoints(f, 20.0, 0.0, cap);
  TrackFeedforward ff;
  ff.friction = 0.3;
  ff.limit = 0.5;
  f.pd.setTrackFeedforward(kElbowJoint, ff);
  f.step(0.0);
  REQUIRE(f.pd.startTrack(motion, kTrkStart, trackOptions()));
  // The elbow held on its anchor: at mid-move its reference is 0.1875 rad
  // ahead, 3.75 Nm of feedback asked for, and its rate is at the peak.
  for (int k = 1; k <= kTrkMidK; ++k) f.step(k * kBinDt);
  REQUIRE(f.pd.trackState() == TrackState::kHome);
  const auto& tm = f.pd.telemetry(kElbowJoint);
  CHECK(tm.clamped);
  CHECK(tm.tau_pd == cap);
  CHECK_FALSE(tm.ff_clamped);
  CHECK(tm.tau_ff == rawFf(ff, tm, 0.0));
  CHECK(tm.tau_ff > 0.29);  // 0.3 tanh(0.5 / 0.02)
  // gravity, the cap, and the whole feedforward on top
  CHECK(f.cmd.tau[kElbowJoint] ==
        (f.ref.tau[kElbowJoint] + (cap + 0.0)) + tm.tau_ff);
  CHECK(f.cmd.tau[kElbowJoint] - f.ref.tau[kElbowJoint] > cap + 0.29);
}

TEST_CASE("JointPd's track feedforward with a zero limit is none: the "
          "command of the same track without any feedforward",
          "[joint_pd]") {
  const MinJerkTrajectory motion = trackMotion();
  Fixture a;  // rotor, friction and the model's term, all with a zero limit
  Fixture b;  // no feedforward set
  TrackFeedforward ff;
  ff.rotor = 0.02;
  ff.friction = 0.3;
  ff.limit = 0.0;
  for (Fixture* f : {&a, &b}) trackJoints(*f);
  for (int i : kTrkJoints) a.pd.setTrackFeedforward(i, ff);
  a.pd.setTrackModelFeedforward(true);
  for (Fixture* f : {&a, &b}) {
    f->step(0.0);
    REQUIRE(f->pd.startTrack(motion, kTrkStart, trackOptions()));
  }
  for (int k = 1; k <= kTrkDecideK + 2048 + 100; ++k) {
    for (Fixture* f : {&a, &b}) {
      followReference(*f);
      f->step(k * kBinDt);
    }
    INFO("k " << k);
    REQUIRE(a.pd.trackState() == b.pd.trackState());
    for (int i = 0; i < kCanonicalDof; ++i) {
      REQUIRE(a.cmd.tau[i] == b.cmd.tau[i]);
    }
    for (int i : kTrkJoints) {
      REQUIRE(a.pd.telemetry(i).tau_ff == 0.0);
      REQUIRE_FALSE(a.pd.telemetry(i).ff_clamped);
    }
  }
  CHECK(a.pd.trackState() == TrackState::kDone);
  for (int i : kTrkJoints) CHECK(a.pd.ffClampedUpdates(i) == 0);
}

TEST_CASE("JointPd's track feedforward: none before t_start, none without a "
          "track, and no model evaluation there",
          "[joint_pd]") {
  const MinJerkTrajectory motion = trackMotion();
  TrackFeedforward ff;
  ff.rotor = 0.02;
  ff.friction = 0.3;
  ff.limit = 0.5;
  Fixture a;  // feedforward with the model's term, and a track
  Fixture b;  // the same settings, no track
  Fixture c;  // no feedforward at all, no track
  for (Fixture* f : {&a, &b, &c}) trackJoints(*f);
  for (Fixture* f : {&a, &b}) {
    for (int i : kTrkJoints) f->pd.setTrackFeedforward(i, ff);
    f->pd.setTrackModelFeedforward(true);
  }
  for (Fixture* f : {&a, &b, &c}) f->step(0.0);
  REQUIRE(a.pd.startTrack(motion, kTrkStart, trackOptions()));
  ZVector dis9(rtctrl::model::kModelDof);
  ZVector dis8(kCanonicalDof);
  bool a_differs = false;
  for (int k = 1; k <= 2 * 1024; ++k) {
    const double t = k * kBinDt;
    INFO("k " << k);
    for (Fixture* f : {&a, &b, &c}) {
      // the joints wander about their anchors, so the feedback acts
      f->state.q[kElbowJoint] = kElbowAnchor + 0.02 * std::sin(0.01 * k);
      f->state.q[kWrist] = kWristAnchor - 0.01 * std::sin(0.013 * k);
      f->state.q[1] = 0.6 + 1e-4 * k;
      f->pd.update(f->state, f->cmd, t);
      if (f == &b || (f == &a && a.pd.trackState() == TrackState::kPending)) {
        // the model each one shares with its GravityComp was last evaluated
        // at this update's readings (its gravity term): nothing else. (The
        // chain keeps a displacement within an ulp of what it was given;
        // a posture with the enabled joints at the anchors or a reference
        // lies more than 1e-5 rad away here.)
        f->model.jointDisplacement(dis9.get());
        f->map.reduce(dis9.get(), dis8.get());
        for (int i = 0; i < kCanonicalDof; ++i) {
          REQUIRE_THAT(dis8[i], WithinAbs(f->state.q[i], 1e-12));
        }
      }
      f->gravity.update(f->state, f->ref, t);
    }
    for (int i = 0; i < kCanonicalDof; ++i) {
      REQUIRE(b.cmd.tau[i] == c.cmd.tau[i]);
      if (t <= kTrkStart) {
        REQUIRE(a.cmd.tau[i] == c.cmd.tau[i]);
      } else if (a.cmd.tau[i] != c.cmd.tau[i]) {
        a_differs = true;
      }
    }
    for (int i : kTrkJoints) {
      REQUIRE(b.pd.telemetry(i).tau_ff == 0.0);
      if (t <= kTrkStart) REQUIRE(a.pd.telemetry(i).tau_ff == 0.0);
    }
  }
  // after t_start the track's own reference and feedforward (its home move
  // runs to 2.40625 s)
  CHECK(a.pd.trackState() == TrackState::kHome);
  CHECK(a_differs);
}

TEST_CASE("JointPd's track feedforward rises with the gain ramp, after its "
          "bound",
          "[joint_pd]") {
  // Not deferred: the ramp counts from the first update (t = 0); 4 s long,
  // it is still rising through the home move.
  const MinJerkTrajectory motion = trackMotion();
  Fixture f;
  trackJoints(f);
  f.pd.setRampTime(4.0);
  TrackFeedforward ff;
  ff.rotor = 0.02;
  ff.friction = 0.3;
  ff.limit = 0.25;
  f.pd.setTrackFeedforward(kElbowJoint, ff);
  f.step(0.0);
  REQUIRE(f.pd.startTrack(motion, kTrkStart, trackOptions()));
  int ramped = 0;
  int bounded_and_ramped = 0;
  for (int k = 1; k < kTrkHomeEndK; ++k) {
    const double t = k * kBinDt;
    f.step(t);
    const auto& tm = f.pd.telemetry(kElbowJoint);
    INFO("k " << k);
    if (k <= kTrkStartK) {
      REQUIRE(tm.tau_ff == 0.0);
      continue;
    }
    const double ramp = std::min(1.0, (t - f.pd.engageTime()) / 4.0);
    REQUIRE(ramp < 1.0);
    const double raw = rawFf(ff, tm, 0.0);
    const double bounded = std::clamp(raw, -ff.limit, ff.limit);
    REQUIRE(tm.tau_ff == ramp * bounded);
    if (bounded != 0.0) {
      REQUIRE(std::fabs(tm.tau_ff) < std::fabs(bounded));
      ++ramped;
    }
    if (bounded != raw) ++bounded_and_ramped;
  }
  CHECK(ramped > 1000);
  CHECK(bounded_and_ramped > 100);
}

TEST_CASE("JointPd's track model feedforward is ID - g at the reference "
          "posture, every other joint where it reads",
          "[joint_pd]") {
  const MinJerkTrajectory motion = trackMotion();
  // a second model, for an independent evaluation
  ChainModel model{kModelPath};
  JointMap map{model};
  ZVector qp(kCanonicalDof);
  ZVector dqp(kCanonicalDof);
  ZVector ddqp(kCanonicalDof);
  ZVector id(kCanonicalDof);
  ZVector g(kCanonicalDof);
  ZVector dis9(rtctrl::model::kModelDof);
  ZVector dis8(kCanonicalDof);
  TrackFeedforward elbow_ff;  // the model's term with rotor and friction
  elbow_ff.rotor = 0.02;
  elbow_ff.friction = 0.1;
  elbow_ff.limit = 100.0;
  TrackFeedforward wrist_ff;  // the model's term alone
  wrist_ff.limit = 100.0;
  const TrackFeedforward* ffs[] = {&elbow_ff, &wrist_ff};
  Fixture f;
  trackJoints(f);
  f.pd.setTrackFeedforward(kElbowJoint, elbow_ff);
  f.pd.setTrackFeedforward(kWrist, wrist_ff);
  f.pd.setTrackModelFeedforward(true);
  f.step(0.0);
  REQUIRE(f.pd.startTrack(motion, kTrkStart, trackOptions()));
  double largest = 0.0;  // |ID - g| on the elbow
  for (int k = 1; k <= kTrkDecideK + 2048 + 100; ++k) {
    const double t = k * kBinDt;
    INFO("k " << k);
    // The elbow and the wrist one update behind their reference (their
    // readings are not the posture), three other joints drifting (a stale
    // reading would show).
    followReference(f);
    f.state.q[0] = 0.2 + 1e-4 * k;
    f.state.q[1] = 0.6 - 5e-5 * k;
    f.state.q[7] = 0.3 + 2e-5 * k;
    f.pd.update(f.state, f.cmd, t);
    const TrackState s = f.pd.trackState();
    // the posture: the enabled joints at their reference, every other joint
    // at this update's reading, at rest
    for (int i = 0; i < kCanonicalDof; ++i) {
      const bool on = i == kElbowJoint || i == kWrist;
      qp[i] = on ? f.pd.telemetry(i).q_ref : f.state.q[i];
      dqp[i] = on ? f.pd.telemetry(i).dq_ref : 0.0;
      ddqp[i] = on ? f.pd.telemetry(i).ddq_ref : 0.0;
    }
    if (s != TrackState::kPending) {
      // the controller's model was last evaluated at that posture (within
      // the ulp the chain's stored displacement may differ by)
      f.model.jointDisplacement(dis9.get());
      f.map.reduce(dis9.get(), dis8.get());
      for (int i = 0; i < kCanonicalDof; ++i) {
        REQUIRE_THAT(dis8[i], WithinAbs(qp[i], 1e-12));
      }
    }
    f.gravity.update(f.state, f.ref, t);
    model.inverseDynamics(map, qp.get(), dqp.get(), ddqp.get(), id.get());
    model.gravityTorque(map, qp.get(), g.get());
    for (int n = 0; n < 2; ++n) {
      const int i = kTrkJoints[n];
      const auto& tm = f.pd.telemetry(i);
      INFO("joint " << i);
      if (s == TrackState::kPending) {
        REQUIRE(tm.tau_ff == 0.0);
        continue;
      }
      const double dyn = id[i] - g[i];
      REQUIRE_THAT(tm.tau_ff, WithinAbs(rawFf(*ffs[n], tm, dyn), 1e-12));
      REQUIRE_FALSE(tm.ff_clamped);
      if (n == 0) largest = std::max(largest, std::fabs(dyn));
    }
    // every other joint: gravity alone
    for (int i = 0; i < kCanonicalDof; ++i) {
      if (i == kElbowJoint || i == kWrist) continue;
      REQUIRE(f.cmd.tau[i] == f.ref.tau[i]);
    }
  }
  REQUIRE(f.pd.trackState() == TrackState::kDone);
  // the term is not negligible on this motion
  CHECK(largest > 1e-3);
}

TEST_CASE("JointPd's track holds its state on a duplicate sample",
          "[joint_pd]") {
  const MinJerkTrajectory motion = trackMotion();
  Fixture f;
  trackJoints(f);
  TrackFeedforward ff;
  ff.rotor = 0.02;
  ff.friction = 0.3;
  ff.limit = 0.25;
  f.pd.setTrackFeedforward(kElbowJoint, ff);
  f.pd.setTrackModelFeedforward(true);
  f.step(0.0);
  REQUIRE(f.pd.startTrack(motion, kTrkStart, trackOptions()));
  const int last = kTrkDecideK + 500;
  for (int k = 1; k <= last; ++k) {
    followReference(f);
    f.step(k * kBinDt);
  }
  REQUIRE(f.pd.trackState() == TrackState::kTracking);
  const double t0 = f.pd.trackMotionStart();
  const double t = last * kBinDt;
  double tau[kCanonicalDof];
  for (int i = 0; i < kCanonicalDof; ++i) tau[i] = f.cmd.tau[i];
  const JointPd::Telemetry before[2] = {f.pd.telemetry(kElbowJoint),
                                        f.pd.telemetry(kWrist)};
  REQUIRE(before[0].tau_ff != 0.0);
  const std::uint64_t ff_count = f.pd.ffClampedUpdates(kElbowJoint);
  const std::uint64_t cap_count = f.pd.clampedUpdates(kElbowJoint);
  // the same time again, with another posture: nothing may change
  f.state.q[kElbowJoint] += 0.05;
  f.state.q[kWrist] -= 0.05;
  f.state.q[1] += 0.05;
  f.step(t);
  for (int i = 0; i < kCanonicalDof; ++i) CHECK(f.cmd.tau[i] == tau[i]);
  CHECK(f.pd.trackState() == TrackState::kTracking);
  CHECK(f.pd.trackMotionStart() == t0);
  for (int n = 0; n < 2; ++n) {
    const auto& tm = f.pd.telemetry(kTrkJoints[n]);
    INFO("joint " << kTrkJoints[n]);
    CHECK(tm.q_ref == before[n].q_ref);
    CHECK(tm.dq_ref == before[n].dq_ref);
    CHECK(tm.ddq_ref == before[n].ddq_ref);
    CHECK(tm.v == before[n].v);
    CHECK(tm.tau_pd == before[n].tau_pd);
    CHECK(tm.tau_ff == before[n].tau_ff);
    CHECK(tm.ff_clamped == before[n].ff_clamped);
  }
  CHECK(f.pd.ffClampedUpdates(kElbowJoint) == ff_count);
  CHECK(f.pd.clampedUpdates(kElbowJoint) == cap_count);
  // the next fresh sample: the motion at its own time
  const double t_next = t + 0.0007;
  f.step(t_next);
  ZVector q(kCanonicalDof);
  ZVector dq(kCanonicalDof);
  ZVector ddq(kCanonicalDof);
  motion.sample(t_next - t0, q.get(), dq.get(), ddq.get());
  for (int i : kTrkJoints) {
    INFO("joint " << i);
    CHECK(f.pd.telemetry(i).q_ref == q[i]);
    CHECK(f.pd.telemetry(i).dq_ref == dq[i]);
    CHECK(f.pd.telemetry(i).ddq_ref == ddq[i]);
  }
}

TEST_CASE("JointPd refuses a track whose home move would begin in the past, "
          "and one whose first frame is not finite on an enabled joint",
          "[joint_pd]") {
  const MinJerkTrajectory motion = trackMotion();
  const TrackOptions opt = trackOptions();
  {
    Fixture f;
    trackJoints(f);
    f.step(0.0);
    f.step(0.5);
    // before the last update's time: refused; at it: taken, and the
    // reference is still the anchor's in the next update's first instant
    CHECK_FALSE(f.pd.startTrack(motion, 0.5 - 1e-9, opt));
    CHECK(f.pd.trackState() == TrackState::kNone);
    CHECK(f.pd.startTrack(motion, 0.5, opt));
    f.step(0.5 + 1e-6);
    CHECK(f.pd.trackState() == TrackState::kHome);
    CHECK(std::fabs(f.pd.telemetry(kElbowJoint).q_ref - kElbowAnchor) <
          1e-12);
  }
  {
    // NaN on an enabled joint's first frame: refused, nothing started
    Fixture f;
    trackJoints(f);
    f.step(0.0);
    const PoisonedMotion bad(kWrist, 0.0);
    CHECK_FALSE(f.pd.startTrack(bad, kTrkStart, opt));
    CHECK(f.pd.trackState() == TrackState::kNone);
    // the same on a joint that is not enabled is no obstacle: its
    // component is never used
    const PoisonedMotion unused(0, 0.0);
    CHECK(f.pd.startTrack(unused, kTrkStart, opt));
  }
}

TEST_CASE("JointPd's track ends on the last good reference, at rest, when "
          "the motion gives a value that is not finite",
          "[joint_pd]") {
  const double bad_from = 0.75;  // [s] of motion time
  Fixture f;
  trackJoints(f);
  TrackFeedforward ff;
  ff.rotor = 0.02;
  ff.friction = 0.3;
  ff.limit = 1.0;
  for (int i : kTrkJoints) f.pd.setTrackFeedforward(i, ff);
  const PoisonedMotion motion(kElbowJoint, bad_from);
  f.step(0.0);
  REQUIRE(f.pd.startTrack(motion, kTrkStart, trackOptions()));
  double t = 0.0;
  double last_good_elbow = 0.0, last_good_wrist = 0.0;
  bool seen_tracking = false, seen_bad = false;
  int after = 0;
  for (int k = 1; k <= 6000; ++k) {
    t = k * kBinDt;
    followReference(f);
    f.step(t);
    for (int i = 0; i < kCanonicalDof; ++i) {
      REQUIRE(std::isfinite(f.cmd.tau[i]));
    }
    for (int i : kTrkJoints) {
      REQUIRE(std::isfinite(f.pd.telemetry(i).q_ref));
      REQUIRE(std::isfinite(f.pd.telemetry(i).tau_ff));
    }
    if (f.pd.trackState() == TrackState::kTracking) {
      seen_tracking = true;
      REQUIRE_FALSE(f.pd.trackBadSample());
      last_good_elbow = f.pd.telemetry(kElbowJoint).q_ref;
      last_good_wrist = f.pd.telemetry(kWrist).q_ref;
    } else if (seen_tracking) {
      // the first update at or past the poisoned time, and every one after
      seen_bad = true;
      ++after;
      REQUIRE(f.pd.trackState() == TrackState::kDone);
      REQUIRE(f.pd.trackBadSample());
      REQUIRE(t - f.pd.trackMotionStart() >= bad_from);
      REQUIRE(f.pd.telemetry(kElbowJoint).q_ref == last_good_elbow);
      REQUIRE(f.pd.telemetry(kWrist).q_ref == last_good_wrist);
      REQUIRE(f.pd.telemetry(kElbowJoint).dq_ref == 0.0);
      REQUIRE(f.pd.telemetry(kWrist).dq_ref == 0.0);
      REQUIRE(f.pd.telemetry(kElbowJoint).ddq_ref == 0.0);
    }
  }
  CHECK(seen_tracking);
  CHECK(seen_bad);
  CHECK(after > 1000);
  // it ended before the motion's own end: the wrist is short of its last
  // frame
  CHECK(std::fabs(last_good_wrist - (kWristFirst - 0.25)) > 0.01);
}

TEST_CASE("JointPd's track without a bad sample never reports one",
          "[joint_pd]") {
  Fixture f;
  trackJoints(f);
  const MinJerkTrajectory motion = trackMotion();
  f.step(0.0);
  REQUIRE(f.pd.startTrack(motion, kTrkStart, trackOptions()));
  for (int k = 1; k <= 6000; ++k) {
    followReference(f);
    f.step(k * kBinDt);
  }
  CHECK(f.pd.trackState() == TrackState::kDone);
  CHECK_FALSE(f.pd.trackBadSample());
  CHECK(f.pd.telemetry(kWrist).q_ref == kWristFirst - 0.25);
}
