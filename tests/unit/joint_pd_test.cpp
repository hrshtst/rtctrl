// arm::JointPd: joint PD with gravity feedforward (the first feedback
// controller of the reply-paced 1 kHz loop). Pure logic on the kinematic
// model; the closed loop is tests/integration/joint_pd_1khz_sim_test.cpp.
#include <catch2/catch_test_macros.hpp>
#include <catch2/matchers/catch_matchers_floating_point.hpp>

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <functional>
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
      case StepState::kNotALift: return "kNotALift";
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
// deciding update is 2720. The peak acceleration of 4 rad/s^2 leaves the
// speed to decide there (the acceleration alone would need 0.74 s).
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
constexpr double kTrkAccel = 4.0;      // [rad/s^2] home_peak_accel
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
// The arrival_speed of the cases written for the arrival's position check
// alone: above any velocity estimate they produce (decideAt's readings
// jump up to 0.40625 rad onto the first frame in the deciding update,
// about 102 rad/s behind the estimate's low-pass).
constexpr double kTrkLooseSpeed = 1024.0;  // [rad/s]
// The arrival watch's cases: a dwell of 0.125 s watches the updates from
// kTrkWatchK = 2720 - 128 through the deciding one, at kTrkSpeed.
constexpr double kTrkDwell = 0.125;   // [s] arrival_dwell_s
constexpr double kTrkSpeed = 0.0625;  // [rad/s] arrival_speed
constexpr int kTrkWatchK = 2592;

// The options of the cases written before the arrival had a speed check
// and a dwell: the deciding update alone is watched, its position only.
TrackOptions trackOptions(double rest_s = kTrkRest) {
  TrackOptions o;
  o.home_peak_speed = kTrkPeak;
  o.home_peak_accel = kTrkAccel;
  o.home_rest_s = rest_s;
  o.arrival_tol = kTrkTol;
  o.arrival_dwell_s = 0.0;
  o.arrival_speed = kTrkLooseSpeed;
  // no loss of tracking in the cases that do not ask for one: readings
  // held far from a moving reference are part of several of them
  o.loss_error = 1024.0;
  o.loss_time_s = 0.0;
  return o;
}

// The loss watch's options: more than kLossError off for kLossTime.
constexpr double kLossError = 0.125;  // [rad]
constexpr double kLossTime = 0.25;    // [s] 256 updates
TrackOptions lossOptions() {
  TrackOptions o = trackOptions();
  o.loss_error = kLossError;
  o.loss_time_s = kLossTime;
  return o;
}

// The arrival watch's options: kTrkDwell (or `dwell`) at kTrkSpeed.
TrackOptions watchOptions(double dwell = kTrkDwell) {
  TrackOptions o = trackOptions();
  o.arrival_dwell_s = dwell;
  o.arrival_speed = kTrkSpeed;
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
      case TrackState::kHeld: return "kHeld";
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
  for (const double bad : {0.0, -0.0, -4.0, nan, inf, -inf}) {
    INFO("home_peak_accel " << bad);
    TrackOptions o = opt;
    o.home_peak_accel = bad;
    CHECK_FALSE(f.pd.startTrack(good, kTrkStart, o));
  }
  for (const double bad : {0.0, -0.0625, nan, inf, -inf}) {
    INFO("arrival_speed " << bad);
    TrackOptions o = opt;
    o.arrival_speed = bad;
    CHECK_FALSE(f.pd.startTrack(good, kTrkStart, o));
  }
  // a dwell that is negative, not finite, or longer than the rest (by the
  // least amount, too)
  for (const double bad : {-1e-12, -0.125, nan, inf, -inf,
                           std::nextafter(kTrkRest, 1.0), 2.0 * kTrkRest}) {
    INFO("arrival_dwell_s " << bad);
    TrackOptions o = opt;
    o.arrival_dwell_s = bad;
    CHECK_FALSE(f.pd.startTrack(good, kTrkStart, o));
  }
  {
    // the dwell bounded by this rest, not a default one: 0.125 s refused
    // with a rest of 0.0625 s
    TrackOptions o = opt;
    o.home_rest_s = 0.0625;
    o.arrival_dwell_s = 0.125;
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
      if (c.want == TrackState::kTracking) {
        // the motion's time 0, with its own rate and acceleration there
        CHECK(tm.q_ref == q[i]);
        CHECK(tm.dq_ref == dq[i]);
        CHECK(tm.ddq_ref == ddq[i]);
      } else {
        // the hold on this update's own readings, at rest
        CHECK(tm.q_ref == (i == kElbowJoint ? c.elbow_at : c.wrist_at));
        CHECK(tm.dq_ref == 0.0);
        CHECK(tm.ddq_ref == 0.0);
      }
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
          "update keeps the arm where it reads then, for good",
          "[joint_pd]") {
  const MinJerkTrajectory motion = trackMotion();
  Fixture f;
  REQUIRE(decideAt(f, motion, kElbowFirst, kWristFirst + 0.1) ==
          TrackState::kNotArrived);
  // the deciding update itself already holds on its own readings: no
  // position error is left to push against
  CHECK(f.pd.telemetry(kElbowJoint).q_ref == kElbowFirst);
  CHECK(f.pd.telemetry(kWrist).q_ref == kWristFirst + 0.1);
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
      // the readings of the deciding update, not the first frame and not
      // the readings since
      REQUIRE(tm.q_ref ==
              (i == kElbowJoint ? kElbowFirst : kWristFirst + 0.1));
      REQUIRE(tm.dq_ref == 0.0);
      REQUIRE(tm.ddq_ref == 0.0);
      REQUIRE(tm.tau_ff == 0.0);
    }
  }
  // the wrist now reads 0.1 rad off that hold and is at rest: the
  // feedback is the hold's own
  CHECK_THAT(f.pd.telemetry(kWrist).tau_pd,
             WithinAbs(std::clamp(2.0 * 0.1, -0.5, 0.5), 1e-9));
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

// The track's home duration under a peak acceleration, its arrival watch
// (a position and a speed through a dwell), its effort limit, and the
// telemetry of what the law applied.
namespace {
using TrackArrival = JointPd::TrackArrival;

// The minimum-jerk profile's peak acceleration is this times d / T^2.
const double kMjPeakAcc = 10.0 / std::sqrt(3.0);

// The first frame of the elbow or the wrist.
double firstOf(int i) { return i == kElbowJoint ? kElbowFirst : kWristFirst; }

// A quiet arrival: on the reference one update late (`follow`, the
// joint's reference in the update before) through the home move, then on
// the first frame, still.
double quietAt(int k, int i, double follow) {
  return k < kTrkHomeEndK ? follow : firstOf(i);
}

// The velocity estimates the law used on the elbow (v[0]) and the wrist
// (v[1]), by update.
struct VelocityLog {
  std::vector<double> v[2];
};

// One arrival run on the binary grid: the track on `motion` with options
// `o` from the anchors, on a controller the caller has set up (trackJoints
// and anything else) and not yet started. On update k (1 through the
// deciding update) joint i of the elbow and the wrist reads at(k, i,
// follow). Checks the state of every update before the deciding one; with
// `log`, keeps the velocity estimates. Returns the state after the
// deciding update.
template <typename Reading>
TrackState arrivalRun(Fixture& f, const Trajectory& motion,
                      const TrackOptions& o, Reading at,
                      VelocityLog* log = nullptr) {
  f.step(0.0);
  REQUIRE(f.pd.startTrack(motion, kTrkStart, o));
  if (log != nullptr) {
    for (int n = 0; n < 2; ++n) {
      log->v[n].push_back(f.pd.telemetry(kTrkJoints[n]).v);
    }
  }
  for (int k = 1; k <= kTrkDecideK; ++k) {
    for (int i : kTrkJoints) f.state.q[i] = at(k, i, f.pd.telemetry(i).q_ref);
    f.step(k * kBinDt);
    INFO("k " << k);
    if (k < kTrkDecideK) {
      REQUIRE(f.pd.trackState() == (k <= kTrkStartK    ? TrackState::kPending
                                    : k < kTrkHomeEndK ? TrackState::kHome
                                                       : TrackState::kHomeRest));
    }
    if (log != nullptr) {
      for (int n = 0; n < 2; ++n) {
        log->v[n].push_back(f.pd.telemetry(kTrkJoints[n]).v);
      }
    }
  }
  return f.pd.trackState();
}

// A motion out and back on the elbow: from its first frame kElbowFirst by
// `amp` and back over `duration`, q = first + amp (1 - cos(w s)) / 2 with
// w = 2 pi / duration, so its rate changes sign at half the duration; the
// wrist on kWristFirst and every other joint at the fixture's pose, still.
class ReversingMotion : public Trajectory {
 public:
  ReversingMotion(double amp, double duration)
      : amp_(amp), duration_(duration) {
    JointState pose;
    setPose(pose);
    for (int i = 0; i < kCanonicalDof; ++i) pose_[i] = pose.q[i];
    pose_[kElbowJoint] = kElbowFirst;
    pose_[kWrist] = kWristFirst;
  }
  int size() const override { return kCanonicalDof; }
  double duration() const override { return duration_; }
  void sample(double s, zVec q, zVec dq, zVec ddq) const override {
    const double w = 2.0 * M_PI / duration_;
    for (int i = 0; i < kCanonicalDof; ++i) {
      zVecElemNC(q, i) = pose_[i];
      if (dq != nullptr) zVecElemNC(dq, i) = 0.0;
      if (ddq != nullptr) zVecElemNC(ddq, i) = 0.0;
    }
    zVecElemNC(q, kElbowJoint) =
        kElbowFirst + amp_ * (1.0 - std::cos(w * s)) / 2.0;
    if (dq != nullptr) {
      zVecElemNC(dq, kElbowJoint) = amp_ * w * std::sin(w * s) / 2.0;
    }
    if (ddq != nullptr) {
      zVecElemNC(ddq, kElbowJoint) = amp_ * w * w * std::cos(w * s) / 2.0;
    }
  }

 private:
  double amp_;
  double duration_;
  double pose_[kCanonicalDof];
};

// Every field of two telemetries, equal.
void requireSameTelemetry(const JointPd::Telemetry& a,
                          const JointPd::Telemetry& b) {
  REQUIRE(a.enabled == b.enabled);
  REQUIRE(a.q_ref == b.q_ref);
  REQUIRE(a.dq_ref == b.dq_ref);
  REQUIRE(a.v == b.v);
  REQUIRE(a.tau_pd == b.tau_pd);
  REQUIRE(a.clamped == b.clamped);
  REQUIRE(a.tau_g == b.tau_g);
  REQUIRE(a.tau_bias == b.tau_bias);
  REQUIRE(a.ddq_ref == b.ddq_ref);
  REQUIRE(a.tau_ff == b.tau_ff);
  REQUIRE(a.ff_clamped == b.ff_clamped);
  REQUIRE(a.ff_model == b.ff_model);
  REQUIRE(a.ff_rotor == b.ff_rotor);
  REQUIRE(a.ff_friction == b.ff_friction);
  REQUIRE(a.tau_applied == b.tau_applied);
  REQUIRE(a.effort_clamped == b.effort_clamped);
}
}  // namespace

TEST_CASE("JointPd's track: the home move lasts long enough for both the "
          "peak speed and the peak acceleration, and never under 0.2 s",
          "[joint_pd]") {
  const MinJerkTrajectory motion = trackMotion();
  // The speed decides: the elbow's 0.375 rad at 0.5 rad/s takes 1.40625 s;
  // at 4 rad/s^2 it would take 0.74 s.
  {
    Fixture f;
    trackJoints(f);
    f.step(0.0);
    REQUIRE(f.pd.startTrack(motion, kTrkStart, trackOptions()));
    const double by_speed = (15.0 / 8.0) * 0.375 / kTrkPeak;
    const double by_accel = std::sqrt(kMjPeakAcc * 0.375 / kTrkAccel);
    REQUIRE(by_speed == kTrkHomeT);
    REQUIRE(by_accel < by_speed - 0.5);
    CHECK(f.pd.trackHomeDuration() == kTrkHomeT);
  }
  // The acceleration decides: at 0.5 rad/s^2 the elbow's 0.375 rad takes
  // sqrt(10/sqrt(3) x 0.375 / 0.5) = 2.08 s, longer than the speed's
  // 1.40625 s. Over the whole home move, on a grid four times finer than
  // the binary one, the elbow's reference acceleration never exceeds the
  // peak and comes within 1e-3 of it; the wrist's, a third as far, peaks
  // at a third; neither rate reaches the peak speed.
  {
    const double accel = 0.5;
    Fixture f;
    trackJoints(f);
    f.step(0.0);
    TrackOptions o = trackOptions();
    o.home_peak_accel = accel;
    REQUIRE(f.pd.startTrack(motion, kTrkStart, o));
    const double T = std::sqrt(kMjPeakAcc * 0.375 / accel);
    REQUIRE(T > kTrkHomeT + 0.5);
    CHECK_THAT(f.pd.trackHomeDuration(), WithinAbs(T, 1e-12));
    const double dt = kBinDt / 4.0;
    double peak_acc[2] = {0.0, 0.0};
    double peak_rate[2] = {0.0, 0.0};
    int home = 0;
    for (int k = 1; k * dt < kTrkStart + T + 0.01; ++k) {
      const double t = k * dt;
      f.step(t);
      INFO("t " << t);
      if (f.pd.trackState() != TrackState::kHome) continue;
      ++home;
      for (int n = 0; n < 2; ++n) {
        const auto& tm = f.pd.telemetry(kTrkJoints[n]);
        peak_acc[n] = std::max(peak_acc[n], std::fabs(tm.ddq_ref));
        peak_rate[n] = std::max(peak_rate[n], std::fabs(tm.dq_ref));
        REQUIRE(std::fabs(tm.ddq_ref) <= accel * (1.0 + 1e-12));
      }
    }
    CHECK(home > 4 * 2048);
    CHECK(peak_acc[0] >= accel * (1.0 - 1e-3));
    CHECK(peak_acc[1] <= accel / 3.0 * (1.0 + 1e-12));
    CHECK(peak_acc[1] >= accel / 3.0 * (1.0 - 1e-3));
    CHECK(peak_rate[0] < kTrkPeak - 0.1);
    CHECK_THAT(peak_rate[0], WithinAbs((15.0 / 8.0) * 0.375 / T, 1e-6));
  }
  // The floor decides: the elbow one encoder count off its first frame,
  // at 0.25 rad/s^2: 0.19 s by the acceleration, 0.006 s by the speed.
  {
    const double accel = 0.25;
    Fixture f;
    trackJoints(f);
    f.state.q[kElbowJoint] = kElbowFirst - kCountRad;
    f.state.q[kWrist] = kWristFirst;
    f.step(0.0);
    TrackOptions o = trackOptions();
    o.home_peak_accel = accel;
    const double by_speed = (15.0 / 8.0) * kCountRad / kTrkPeak;
    const double by_accel = std::sqrt(kMjPeakAcc * kCountRad / accel);
    REQUIRE(by_speed < 0.01);
    REQUIRE(by_accel > 0.18);
    REQUIRE(by_accel < 0.2);
    REQUIRE(f.pd.startTrack(motion, kTrkStart, o));
    CHECK(f.pd.trackHomeDuration() == 0.2);
  }
}

TEST_CASE("JointPd's track arrival: joints still within the tolerance "
          "through the whole dwell start the motion",
          "[joint_pd]") {
  // Off their first frames by less than the tolerance from the home move's
  // end on, still: the velocity estimate (low-passed at 3 ms) of the jump
  // onto those readings has died out long before the watch's first update.
  const MinJerkTrajectory motion = trackMotion();
  Fixture f;
  trackJoints(f);
  VelocityLog log;
  const auto at = [](int k, int i, double follow) {
    const double off = i == kElbowJoint ? 0.02 : -0.01;
    return k < kTrkHomeEndK ? follow : firstOf(i) + off;
  };
  CHECK(arrivalRun(f, motion, watchOptions(), at, &log) ==
        TrackState::kTracking);
  CHECK(f.pd.trackMotionStart() == kTrkDecideK * kBinDt);
  const TrackArrival a = f.pd.trackArrival();
  CHECK(a.joint == -1);
  CHECK_FALSE(a.by_speed);
  CHECK(a.value == 0.0);
  CHECK(a.t == 0.0);
  // the estimates the law used through the watch: within the speed, but
  // not throughout the rest (the jump onto the readings)
  for (int n = 0; n < 2; ++n) {
    for (int k = kTrkWatchK; k <= kTrkDecideK; ++k) {
      REQUIRE(std::fabs(log.v[n][k]) <= kTrkSpeed);
    }
    CHECK(std::fabs(log.v[n][kTrkHomeEndK]) > kTrkSpeed);
  }
}

TEST_CASE("JointPd's track arrival: a joint that moves in the dwell, within "
          "the tolerance, keeps the arm on the first frame; the same move "
          "before the dwell does not",
          "[joint_pd]") {
  // The wrist moves 0.01 rad (a third of the tolerance) in one update and
  // stays there: its velocity estimate (the law's, low-passed at 3 ms) is
  // 2.5 rad/s in that update and loses a quarter of it in each one after.
  // At update 2650, in the watch: not arrived, with the wrist's speed kept
  // (that update's estimate, and its time), though the estimate is long
  // back within the speed at the deciding update. At update 2500, 92
  // updates before the watch: arrived.
  const MinJerkTrajectory motion = trackMotion();
  struct Case {
    int move_k;
    TrackState want;
  };
  const Case cases[] = {{2650, TrackState::kNotArrived},
                        {2500, TrackState::kTracking}};
  for (const Case& c : cases) {
    INFO("the wrist moves at update " << c.move_k);
    Fixture f;
    trackJoints(f);
    VelocityLog log;
    const int move_k = c.move_k;
    const auto at = [move_k](int k, int i, double follow) {
      const double q = quietAt(k, i, follow);
      return i == kWrist && k >= move_k ? q + 0.01 : q;
    };
    CHECK(arrivalRun(f, motion, watchOptions(), at, &log) == c.want);
    // the same move: 2.5 rad/s, then within the speed by the deciding
    // update
    CHECK(log.v[1][move_k] > 2.0);
    CHECK(std::fabs(log.v[1][kTrkDecideK]) <= kTrkSpeed);
    const TrackArrival a = f.pd.trackArrival();
    if (c.want == TrackState::kNotArrived) {
      CHECK(a.joint == kWrist);
      CHECK(a.by_speed);
      CHECK(a.value == log.v[1][move_k]);
      CHECK(a.t == move_k * kBinDt);
      CHECK(f.pd.trackMotionStart() < 0.0);
      // the hold on the deciding update's reading
      CHECK(f.pd.telemetry(kWrist).q_ref == f.state.q[kWrist]);
      CHECK(f.pd.telemetry(kWrist).dq_ref == 0.0);
    } else {
      CHECK(a.joint == -1);
      CHECK(std::fabs(log.v[1][kTrkWatchK]) <= kTrkSpeed);
      CHECK(f.pd.trackMotionStart() == kTrkDecideK * kBinDt);
    }
  }
}

TEST_CASE("JointPd's track arrival: a joint off its first frame anywhere in "
          "the dwell keeps the arm on the first frame, though back on it by "
          "the deciding update",
          "[joint_pd]") {
  // The elbow 0.05 rad off (the tolerance is 0.03125 rad) in update 2650
  // only: on its first frame, and slow, again at the deciding update. Its
  // speed broke the watch in that update too, but a joint's position is
  // checked first.
  const MinJerkTrajectory motion = trackMotion();
  Fixture f;
  trackJoints(f);
  VelocityLog log;
  const auto at = [](int k, int i, double follow) {
    const double q = quietAt(k, i, follow);
    return i == kElbowJoint && k == 2650 ? q + 0.05 : q;
  };
  CHECK(arrivalRun(f, motion, watchOptions(), at, &log) ==
        TrackState::kNotArrived);
  const TrackArrival a = f.pd.trackArrival();
  CHECK(a.joint == kElbowJoint);
  CHECK_FALSE(a.by_speed);
  CHECK(a.value == (kElbowFirst + 0.05) - kElbowFirst);
  CHECK(a.t == 2650 * kBinDt);
  CHECK(std::fabs(log.v[0][2650]) > kTrkSpeed);
  // the deciding update's own readings would have passed
  CHECK(f.state.q[kElbowJoint] == kElbowFirst);
  CHECK(std::fabs(log.v[0][kTrkDecideK]) <= kTrkSpeed);
  CHECK(f.pd.trackMotionStart() < 0.0);
  CHECK(f.pd.telemetry(kElbowJoint).q_ref == kElbowFirst);
}

TEST_CASE("JointPd's track arrival: the tolerance and the speed themselves "
          "pass, the least beyond fails",
          "[joint_pd]") {
  // The raw backward difference (no low-pass) on the binary grid: a reading
  // that moves by 2^-14 rad in one update reads exactly 2^-14 x 1024 =
  // 0.0625 rad/s (kTrkSpeed) in that update, and 0 in the next. Each case
  // holds the readings from the home move's end on (the jump onto them
  // lies before the watch), and one joint may move once, at update 2650.
  const MinJerkTrajectory motion = trackMotion();
  const double at_speed = std::ldexp(1.0, -14);
  const double beyond_speed = at_speed + std::ldexp(1.0, -40);
  REQUIRE(at_speed / kBinDt == kTrkSpeed);
  const double e = kElbowFirst;
  const double w = kWristFirst;
  // the edges are exact on these values
  REQUIRE(std::fabs((e + kTrkTol) - e) == kTrkTol);
  REQUIRE(std::fabs((e - kTrkTol) - e) == kTrkTol);
  REQUIRE(std::fabs((w + kTrkTol) - w) == kTrkTol);
  REQUIRE(std::fabs((w - kTrkTol) - w) == kTrkTol);
  REQUIRE(((w + beyond_speed) - w) / kBinDt > kTrkSpeed);
  struct Case {
    const char* what;
    double elbow;  // the readings from the home move's end on
    double wrist;
    int joint;     // the joint that moves at update 2650 (-1: none) ...
    double later;  // ... to this reading
    TrackState want;
    bool by_speed;  // the reading kept, when not arrived
    int kept_k;     // its update
  };
  const TrackState ok = TrackState::kTracking;
  const TrackState no = TrackState::kNotArrived;
  const Case cases[] = {
      {"both at the tolerance", e + kTrkTol, w - kTrkTol, -1, 0.0, ok, false,
       0},
      {"both at the tolerance, the other side", e - kTrkTol, w + kTrkTol, -1,
       0.0, ok, false, 0},
      {"the elbow the least beyond", std::nextafter(e + kTrkTol, 1.0), w, -1,
       0.0, no, false, kTrkWatchK},
      {"the wrist the least beyond, the other side", e,
       std::nextafter(w - kTrkTol, -1.0), -1, 0.0, no, false, kTrkWatchK},
      {"the elbow moves from the tolerance to the least beyond", e + kTrkTol,
       w, kElbowJoint, std::nextafter(e + kTrkTol, 1.0), no, false, 2650},
      {"the wrist at the speed", e, w, kWrist, w + at_speed, ok, false, 0},
      {"the elbow at the speed, the other way", e, w, kElbowJoint,
       e - at_speed, ok, false, 0},
      {"the wrist the least beyond the speed", e, w, kWrist, w + beyond_speed,
       no, true, 2650},
      {"the elbow the least beyond the speed, the other way", e, w,
       kElbowJoint, e - beyond_speed, no, true, 2650},
  };
  for (const Case& c : cases) {
    INFO(c.what);
    Fixture f;
    trackJoints(f);
    f.pd.setVelocityFilterTau(0.0);
    VelocityLog log;
    const auto at = [&c](int k, int i, double follow) {
      if (k < kTrkHomeEndK) return follow;
      if (i == c.joint && k >= 2650) return c.later;
      return i == kElbowJoint ? c.elbow : c.wrist;
    };
    CHECK(arrivalRun(f, motion, watchOptions(), at, &log) == c.want);
    const TrackArrival a = f.pd.trackArrival();
    if (c.joint >= 0) {
      // the move's own estimate: the speed itself, or the least beyond
      const int n = c.joint == kElbowJoint ? 0 : 1;
      CHECK(log.v[n][2650] ==
            (c.later - (n == 0 ? c.elbow : c.wrist)) / kBinDt);
      CHECK(log.v[n][2651] == 0.0);
    }
    if (c.want == ok) {
      CHECK(a.joint == -1);
      continue;
    }
    const int kept = c.joint >= 0 ? c.joint
                     : std::fabs(c.elbow - e) > kTrkTol ? kElbowJoint
                                                        : kWrist;
    const int n = kept == kElbowJoint ? 0 : 1;
    CHECK(a.joint == kept);
    CHECK(a.by_speed == c.by_speed);
    CHECK(a.t == c.kept_k * kBinDt);
    if (c.by_speed) {
      CHECK(a.value == log.v[n][c.kept_k]);
      CHECK(std::fabs(a.value) == beyond_speed / kBinDt);
    } else {
      const double reading = c.joint >= 0 ? c.later
                             : n == 0     ? c.elbow
                                          : c.wrist;
      CHECK(a.value == reading - firstOf(kept));
      CHECK(std::fabs(a.value) > kTrkTol);
    }
  }
}

TEST_CASE("JointPd's track arrival: the watch begins at the deciding time "
          "less the dwell, and uses the estimate of each update itself",
          "[joint_pd]") {
  // The raw backward difference (no low-pass): a move shows in the speed in
  // its own update only. The watch's first update is kTrkWatchK = 2592.
  const MinJerkTrajectory motion = trackMotion();
  struct Case {
    const char* what;
    double dwell;  // [s]
    double speed;  // [rad/s] arrival_speed
    int k;         // the update of the excursion
    bool stays;    // the reading stays off after it (else: back after it)
    double off;    // [rad]
    TrackState want;
    bool by_speed;
  };
  const TrackState ok = TrackState::kTracking;
  const TrackState no = TrackState::kNotArrived;
  const Case cases[] = {
      // a position excursion of one update (the speed check left loose)
      {"off in the update before the watch", kTrkDwell, kTrkLooseSpeed,
       kTrkWatchK - 1, false, 0.05, ok, false},
      {"off in the watch's first update", kTrkDwell, kTrkLooseSpeed,
       kTrkWatchK, false, 0.05, no, false},
      // a move within the tolerance, kept (its speed in its update only)
      {"a move in the update before the watch", kTrkDwell, kTrkSpeed,
       kTrkWatchK - 1, true, 0.01, ok, false},
      {"a move in the watch's first update", kTrkDwell, kTrkSpeed,
       kTrkWatchK, true, 0.01, no, true},
      // the deciding update's own estimate (the update before read 0)
      {"a move in the deciding update", kTrkDwell, kTrkSpeed, kTrkDecideK,
       true, 0.01, no, true},
      // a zero dwell: the deciding update alone
      {"no dwell, off in the update before the deciding one", 0.0,
       kTrkLooseSpeed, kTrkDecideK - 1, false, 0.05, ok, false},
      {"no dwell, off in the deciding update", 0.0, kTrkLooseSpeed,
       kTrkDecideK, false, 0.05, no, false},
      // a dwell as long as the rest: from the home move's end, not before
      {"the whole rest, off in the home move's last update", kTrkRest,
       kTrkLooseSpeed, kTrkHomeEndK - 1, false, 0.05, ok, false},
      {"the whole rest, off in its first update", kTrkRest, kTrkLooseSpeed,
       kTrkHomeEndK, false, 0.05, no, false},
  };
  for (const Case& c : cases) {
    INFO(c.what);
    Fixture f;
    trackJoints(f);
    f.pd.setVelocityFilterTau(0.0);
    TrackOptions o = watchOptions(c.dwell);
    o.arrival_speed = c.speed;
    const auto at = [&c](int k, int i, double follow) {
      const double q = quietAt(k, i, follow);
      if (i != kElbowJoint) return q;
      return k == c.k || (c.stays && k > c.k) ? q + c.off : q;
    };
    VelocityLog log;
    CHECK(arrivalRun(f, motion, o, at, &log) == c.want);
    const TrackArrival a = f.pd.trackArrival();
    if (c.want == ok) {
      CHECK(a.joint == -1);
      continue;
    }
    CHECK(a.joint == kElbowJoint);
    CHECK(a.by_speed == c.by_speed);
    CHECK(a.t == c.k * kBinDt);
    if (c.by_speed) {
      CHECK(a.value == log.v[0][c.k]);
      CHECK(log.v[0][c.k - 1] == 0.0);
    }
  }
}

TEST_CASE("JointPd's track arrival keeps the first reading that broke the "
          "watch",
          "[joint_pd]") {
  // The raw backward difference (no low-pass). Several breaks in a row:
  // the earliest is kept; several in one update: the lowest joint, and in
  // one joint its position before its speed.
  const MinJerkTrajectory motion = trackMotion();
  struct Case {
    const char* what;
    int wrist_move_k;  // the wrist moves 0.01 rad here and stays (-1: no)
    int wrist_off_k;   // the wrist 0.05 rad off here, one update (-1: no)
    int elbow_move_k;  // the elbow moves 0.01 rad here and stays (-1: no)
    int elbow_off_k;   // the elbow 0.05 rad off here, one update (-1: no)
    int joint;         // the kept reading
    bool by_speed;
    int kept_k;
  };
  const Case cases[] = {
      {"the wrist's speed, then the elbow's position, then the wrist's", 2600,
       2700, -1, 2650, kWrist, true, 2600},
      {"the elbow's speed and the wrist's position in one update", -1, 2600,
       2600, -1, kElbowJoint, true, 2600},
      {"the wrist's position and speed in one update, the elbow's later", -1,
       2600, 2610, 2650, kWrist, false, 2600},
  };
  for (const Case& c : cases) {
    INFO(c.what);
    Fixture f;
    trackJoints(f);
    f.pd.setVelocityFilterTau(0.0);
    const auto at = [&c](int k, int i, double follow) {
      const double q = quietAt(k, i, follow);
      const bool elbow = i == kElbowJoint;
      const int move_k = elbow ? c.elbow_move_k : c.wrist_move_k;
      const int off_k = elbow ? c.elbow_off_k : c.wrist_off_k;
      double r = q;
      if (move_k >= 0 && k >= move_k) r += 0.01;
      if (k == off_k) r += 0.05;
      return r;
    };
    VelocityLog log;
    CHECK(arrivalRun(f, motion, watchOptions(), at, &log) ==
          TrackState::kNotArrived);
    const TrackArrival a = f.pd.trackArrival();
    CHECK(a.joint == c.joint);
    CHECK(a.by_speed == c.by_speed);
    CHECK(a.t == c.kept_k * kBinDt);
    const int n = c.joint == kElbowJoint ? 0 : 1;
    if (c.by_speed) {
      CHECK(a.value == log.v[n][c.kept_k]);
    } else {
      CHECK(a.value > kTrkTol);
    }
  }
}

TEST_CASE("JointPd's track effort limit is set before the start only, on an "
          "enabled joint, with a valid value",
          "[joint_pd]") {
  const double nan = std::nan("");
  const double inf = std::numeric_limits<double>::infinity();
  Fixture f;
  // a joint that is not enabled
  CHECK_THROWS_AS(f.pd.setTrackEffortLimit(kWrist, 0.5),
                  std::invalid_argument);
  f.pd.setJoint(kWrist, 2.0, 0.1, 0.5);
  CHECK_THROWS_AS(f.pd.setTrackEffortLimit(-1, 0.5), std::out_of_range);
  CHECK_THROWS_AS(f.pd.setTrackEffortLimit(kCanonicalDof, 0.5),
                  std::out_of_range);
  // a negative or non-finite limit
  for (const double bad : {-1e-12, -1.0, nan, inf, -inf}) {
    INFO("bad " << bad);
    CHECK_THROWS_AS(f.pd.setTrackEffortLimit(kWrist, bad),
                    std::invalid_argument);
  }
  // valid: a limit, and 0 (none)
  CHECK_NOTHROW(f.pd.setTrackEffortLimit(kWrist, 0.3));
  CHECK_NOTHROW(f.pd.setTrackEffortLimit(kWrist, 0.0));
  CHECK(f.pd.effortClampedUpdates(kWrist) == 0);
  CHECK_THROWS_AS(f.pd.effortClampedUpdates(-1), std::out_of_range);
  CHECK_THROWS_AS(f.pd.effortClampedUpdates(kCanonicalDof),
                  std::out_of_range);
  // not after the start
  f.step(0.0);
  CHECK_THROWS_AS(f.pd.setTrackEffortLimit(kWrist, 0.3), std::logic_error);
}

TEST_CASE("JointPd's track effort limit bounds a stalled joint's command "
          "beyond gravity, and counts the updates it acts in",
          "[joint_pd]") {
  // The elbow stalled: it reads its anchor through the home move, then its
  // first frame (as if carried there, before the watch), and stays there
  // through the motion. Each time its reference moves away, its feedback
  // (20 Nm/rad) reaches its 0.1 Nm cap within a few tens of updates, while
  // the friction feedforward (0.3 Nm) runs at its plateau: 0.4 Nm and more
  // asked for, against an effort limit of 0.3 Nm.
  const MinJerkTrajectory motion = trackMotion();
  const double cap = 0.1;
  const double limit = 0.3;
  Fixture f;
  trackJoints(f, 20.0, 0.0, cap);
  TrackFeedforward ff;
  ff.rotor = 0.02;
  ff.friction = 0.3;
  ff.limit = 0.5;
  f.pd.setTrackFeedforward(kElbowJoint, ff);
  f.pd.setTrackEffortLimit(kElbowJoint, limit);
  f.step(0.0);
  REQUIRE(f.pd.startTrack(motion, kTrkStart, watchOptions()));
  std::uint64_t count = 0;
  int both_home = 0;
  int both_tracking = 0;
  double largest_sum = 0.0;
  for (int k = 1; k <= kTrkDecideK + 2048 + 300; ++k) {
    f.state.q[kWrist] = f.pd.telemetry(kWrist).q_ref;
    f.state.q[kElbowJoint] = k < kTrkHomeEndK ? kElbowAnchor : kElbowFirst;
    f.step(k * kBinDt);
    INFO("k " << k);
    const TrackState s = f.pd.trackState();
    const auto& tm = f.pd.telemetry(kElbowJoint);
    const double sum = tm.tau_pd + tm.tau_bias + tm.tau_ff;
    const double bounded = std::clamp(sum, -limit, limit);
    REQUIRE(tm.tau_applied == bounded);
    REQUIRE(tm.effort_clamped == (bounded != sum));
    if (tm.effort_clamped) ++count;
    REQUIRE(f.pd.effortClampedUpdates(kElbowJoint) == count);
    // the command beyond gravity: within the limit, beyond rounding
    REQUIRE(f.cmd.tau[kElbowJoint] == f.ref.tau[kElbowJoint] + tm.tau_applied);
    REQUIRE(std::fabs(tm.tau_applied) <= limit);
    REQUIRE(std::fabs(f.cmd.tau[kElbowJoint] - f.ref.tau[kElbowJoint]) <=
            limit + 1e-12);
    // the terms of the feedforward (no model term here)
    REQUIRE(tm.ff_model == 0.0);
    REQUIRE(tm.ff_rotor == ff.rotor * tm.ddq_ref);
    REQUIRE(tm.ff_friction == ff.friction * std::tanh(tm.dq_ref / ff.blend));
    largest_sum = std::max(largest_sum, sum);
    if (tm.clamped && tm.tau_pd == cap && tm.tau_ff >= limit - cap) {
      // both saturated: the limit itself
      REQUIRE(tm.tau_applied == limit);
      REQUIRE_THAT(f.cmd.tau[kElbowJoint] - f.ref.tau[kElbowJoint],
                   WithinAbs(limit, 1e-12));
      if (s == TrackState::kHome) ++both_home;
      if (s == TrackState::kTracking) ++both_tracking;
    }
  }
  CHECK(f.pd.trackState() == TrackState::kDone);
  CHECK(both_home > 500);
  CHECK(both_tracking > 500);
  CHECK(largest_sum > limit + 0.1);
  CHECK(count >= static_cast<std::uint64_t>(both_home + both_tracking));
}

TEST_CASE("JointPd's track effort limit acts from startTrack on, while the "
          "track is pending too, and not before",
          "[joint_pd]") {
  // The elbow pushed 0.1 rad off its anchor and held there: its feedback
  // (20 Nm/rad) at its -0.5 Nm cap, with a bias of +0.1 Nm: -0.4 Nm in all.
  // The effort limit, 0.2 Nm, has no effect until the track is started
  // (after update 100), and bounds the command in every update after,
  // through kPending (no feedforward there) and the home move.
  const MinJerkTrajectory motion = trackMotion();
  const double limit = 0.2;
  Fixture f;
  trackJoints(f, 20.0, 0.0, 0.5);
  f.pd.setBiasLimit(kElbowJoint, 0.1);
  f.pd.setTrackEffortLimit(kElbowJoint, limit);
  f.step(0.0);
  REQUIRE(f.pd.setBias(kElbowJoint, 0.1));
  f.state.q[kElbowJoint] = kElbowAnchor + 0.1;
  std::uint64_t count = 0;
  for (int k = 1; k <= kTrkStartK + 200; ++k) {
    if (k == 101) {
      REQUIRE(f.pd.startTrack(motion, kTrkStart, watchOptions()));
    }
    f.step(k * kBinDt);
    INFO("k " << k);
    const auto& tm = f.pd.telemetry(kElbowJoint);
    if (k <= kTrkStartK) REQUIRE(tm.tau_pd == -0.5);
    const double sum = tm.tau_pd + tm.tau_bias + tm.tau_ff;
    if (k <= 100) {
      REQUIRE(f.pd.trackState() == TrackState::kNone);
      REQUIRE(tm.tau_applied == -0.5 + 0.1);
      REQUIRE_FALSE(tm.effort_clamped);
    } else {
      REQUIRE(f.pd.trackState() == (k <= kTrkStartK ? TrackState::kPending
                                                    : TrackState::kHome));
      REQUIRE(tm.tau_applied == std::clamp(sum, -limit, limit));
      if (k <= kTrkStartK) {
        REQUIRE(tm.tau_ff == 0.0);
        REQUIRE(tm.tau_applied == -limit);
        REQUIRE(tm.effort_clamped);
      }
      if (tm.effort_clamped) ++count;
    }
    REQUIRE(f.cmd.tau[kElbowJoint] == tm.tau_g + tm.tau_applied);
    REQUIRE(f.pd.effortClampedUpdates(kElbowJoint) == count);
  }
  CHECK(count >= static_cast<std::uint64_t>(kTrkStartK - 100));
}

TEST_CASE("JointPd's track effort limit holds on both sides of a reversal, "
          "where the friction feedforward changes sign",
          "[joint_pd]") {
  // The elbow's reference out by 0.25 rad and back over 2 s
  // (ReversingMotion), its rate changing sign at s = 1 s, while the elbow
  // stays on its first frame: its feedback (20 Nm/rad) is at its 0.1 Nm cap
  // through the half second about the reversal, the friction feedforward
  // (0.3 Nm) turns from + to - within it, and the effort limit, 0.15 Nm,
  // lies below the sum on either side (near 0.38 Nm before, -0.22 Nm
  // after).
  const ReversingMotion motion(0.25, kMotionS);
  const double cap = 0.1;
  const double limit = 0.15;
  Fixture f;
  trackJoints(f, 20.0, 0.0, cap);
  TrackFeedforward ff;
  ff.rotor = 0.02;
  ff.friction = 0.3;
  ff.limit = 0.5;
  f.pd.setTrackFeedforward(kElbowJoint, ff);
  f.pd.setTrackEffortLimit(kElbowJoint, limit);
  f.step(0.0);
  REQUIRE(f.pd.startTrack(motion, kTrkStart, watchOptions()));
  int at_plus = 0;
  int at_minus = 0;
  int inside = 0;
  int turns = 0;  // + to - changes of the applied torque's sign
  double last_sign = 0.0;
  bool rate_plus = false;
  bool rate_minus = false;
  for (int k = 1; k <= kTrkDecideK + 2048 + 100; ++k) {
    followReference(f);
    if (k > kTrkDecideK) f.state.q[kElbowJoint] = kElbowFirst;
    f.step(k * kBinDt);
    INFO("k " << k);
    const auto& tm = f.pd.telemetry(kElbowJoint);
    // every update: the combined bound of the capped feedback (with the
    // bias, 0 here) and the feedforward, from the telemetry
    const double bounded =
        std::clamp(tm.tau_pd + tm.tau_bias + tm.tau_ff, -limit, limit);
    REQUIRE(tm.tau_applied == bounded);
    REQUIRE(f.cmd.tau[kElbowJoint] == f.ref.tau[kElbowJoint] + bounded);
    REQUIRE(std::fabs(f.cmd.tau[kElbowJoint] - f.ref.tau[kElbowJoint]) <=
            limit + 1e-12);
    if (f.pd.trackState() != TrackState::kTracking) continue;
    const double s = k * kBinDt - f.pd.trackMotionStart();
    if (std::fabs(s - 1.0) > 0.25) continue;
    // about the reversal
    REQUIRE(tm.tau_pd == cap);
    if (tm.dq_ref > 0.0) rate_plus = true;
    if (tm.dq_ref < 0.0) rate_minus = true;
    if (tm.tau_applied == limit) {
      ++at_plus;
      REQUIRE(at_minus == 0);  // all of them before the reversal
      REQUIRE(tm.tau_ff > 0.0);
    } else if (tm.tau_applied == -limit) {
      ++at_minus;
      REQUIRE(tm.tau_ff < 0.0);
    } else {
      ++inside;
      REQUIRE_FALSE(tm.effort_clamped);
    }
    const double sign = tm.tau_applied > 0.0 ? 1.0 : -1.0;
    if (last_sign > 0.0 && sign < 0.0) ++turns;
    last_sign = sign;
  }
  CHECK(f.pd.trackState() == TrackState::kDone);
  CHECK(rate_plus);
  CHECK(rate_minus);
  CHECK(at_plus > 200);
  CHECK(at_minus > 200);
  CHECK(inside > 5);
  CHECK(turns == 1);
}

TEST_CASE("JointPd's track effort limit of 0, and any limit without a "
          "track, change nothing",
          "[joint_pd]") {
  TrackFeedforward ff;
  ff.rotor = 0.02;
  ff.friction = 0.3;
  ff.limit = 0.5;
  // With a track: a limit of 0 on both joints against no call at all; a
  // feedforward with the model's term, and a bias.
  {
    const MinJerkTrajectory motion = trackMotion();
    Fixture a;
    Fixture b;
    for (Fixture* f : {&a, &b}) {
      trackJoints(*f, 20.0, 0.1, 0.1);
      for (int i : kTrkJoints) f->pd.setTrackFeedforward(i, ff);
      f->pd.setTrackModelFeedforward(true);
      f->pd.setBiasLimit(kElbowJoint, 0.1);
    }
    for (int i : kTrkJoints) a.pd.setTrackEffortLimit(i, 0.0);
    for (Fixture* f : {&a, &b}) {
      f->step(0.0);
      REQUIRE(f->pd.setBias(kElbowJoint, 0.05));
      REQUIRE(f->pd.startTrack(motion, kTrkStart, watchOptions()));
    }
    double largest = 0.0;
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
        INFO("joint " << i);
        requireSameTelemetry(a.pd.telemetry(i), b.pd.telemetry(i));
        REQUIRE_FALSE(a.pd.telemetry(i).effort_clamped);
        largest = std::max(largest, std::fabs(a.pd.telemetry(i).tau_applied));
      }
    }
    CHECK(a.pd.trackState() == TrackState::kDone);
    // a bound at 0 would have shown
    CHECK(largest > 0.3);
    for (int i : kTrkJoints) CHECK(a.pd.effortClampedUpdates(i) == 0);
  }
  // Without a track: a limit of 0.01 Nm, far below this run's torques, on
  // both joints against no call; a hold with a bias on the elbow, a motion
  // on the wrist, both wandering about.
  {
    Fixture c;
    Fixture d;
    for (Fixture* f : {&c, &d}) {
      trackJoints(*f, 20.0, 0.1, 0.5);
      for (int i : kTrkJoints) f->pd.setTrackFeedforward(i, ff);
      f->pd.setBiasLimit(kElbowJoint, 0.1);
    }
    for (int i : kTrkJoints) c.pd.setTrackEffortLimit(i, 0.01);
    for (Fixture* f : {&c, &d}) {
      f->step(0.0);
      REQUIRE(f->pd.setBias(kElbowJoint, 0.05));
      REQUIRE(f->pd.startMove(kWrist, 0.5, 0.2, 0.5));
    }
    double largest = 0.0;
    for (int k = 1; k <= 3 * 1024; ++k) {
      for (Fixture* f : {&c, &d}) {
        f->state.q[kElbowJoint] = kElbowAnchor + 0.02 * std::sin(0.01 * k);
        f->state.q[kWrist] = kWristAnchor - 0.01 * std::sin(0.013 * k);
        f->step(k * kBinDt);
      }
      INFO("k " << k);
      for (int i = 0; i < kCanonicalDof; ++i) {
        REQUIRE(c.cmd.tau[i] == d.cmd.tau[i]);
      }
      for (int i : kTrkJoints) {
        INFO("joint " << i);
        requireSameTelemetry(c.pd.telemetry(i), d.pd.telemetry(i));
        REQUIRE_FALSE(c.pd.telemetry(i).effort_clamped);
        largest = std::max(largest, std::fabs(c.pd.telemetry(i).tau_applied));
      }
    }
    CHECK(c.pd.trackState() == TrackState::kNone);
    CHECK(largest > 0.1);
    for (int i : kTrkJoints) CHECK(c.pd.effortClampedUpdates(i) == 0);
  }
}

TEST_CASE("JointPd's telemetry: the applied torque is the command beyond "
          "gravity, on a hold, a step and a track",
          "[joint_pd]") {
  // A hold on the wrist: deferred, ramped, with a bias, the cap acting;
  // gravity alone (nothing applied) until it engages.
  {
    Fixture f;
    f.pd.setJoint(kWrist, 5.0, 0.25, 0.1);
    f.pd.setBiasLimit(kWrist, 0.2);
    f.pd.setDeferredEngage(true);
    f.pd.setRampTime(0.1);
    REQUIRE(f.pd.setBias(kWrist, 0.15));
    int clamped = 0;
    for (int k = 0; k <= 600; ++k) {
      if (k == 100) REQUIRE(f.pd.engage());
      f.state.q[kWrist] = 0.5 + 0.05 * std::sin(0.02 * k);
      f.step(k * kDt);
      INFO("k " << k);
      const auto& tm = f.pd.telemetry(kWrist);
      REQUIRE(tm.tau_g == f.ref.tau[kWrist]);
      REQUIRE(tm.tau_applied == tm.tau_pd + tm.tau_bias);
      REQUIRE(f.cmd.tau[kWrist] == tm.tau_g + tm.tau_applied);
      REQUIRE_THAT(f.cmd.tau[kWrist] - tm.tau_g,
                   WithinAbs(tm.tau_applied, 1e-12));
      REQUIRE_FALSE(tm.effort_clamped);
      if (!f.pd.engaged()) REQUIRE(tm.tau_applied == 0.0);
      if (tm.clamped) ++clamped;
    }
    CHECK(clamped > 10);
  }
  // A step on the elbow, candidate A's, at the cap.
  {
    Fixture f;
    f.pd.setJoint(kElbowJoint, elbow_pd::kCandidateA.kp,
                  elbow_pd::kCandidateA.kd, elbow_pd::kCandidateATorqueCapNm);
    f.pd.setRampTime(0.0);
    f.step(0.0);
    REQUIRE(f.pd.startStep(kElbowJoint, 0.5, elbow_pd::kCandidateAStepRad,
                           kRestBand, 0.0));
    for (int k = 1; k <= 1000; ++k) {
      f.step(k * kDt);
      INFO("k " << k);
      const auto& tm = f.pd.telemetry(kElbowJoint);
      REQUIRE(tm.tau_applied == tm.tau_pd + tm.tau_bias);
      REQUIRE(f.cmd.tau[kElbowJoint] == tm.tau_g + tm.tau_applied);
      REQUIRE_THAT(f.cmd.tau[kElbowJoint] - tm.tau_g,
                   WithinAbs(tm.tau_applied, 1e-12));
    }
    CHECK(f.pd.stepState(kElbowJoint) == StepState::kTaken);
    CHECK(f.pd.telemetry(kElbowJoint).tau_applied ==
          elbow_pd::kCandidateATorqueCapNm);
  }
  // A track with a feedforward on both joints: the elbow with an effort
  // limit (the bounded sum added once: exact), the wrist without (the
  // feedback with the bias, then the feedforward: within rounding).
  {
    const MinJerkTrajectory motion = trackMotion();
    const double limit = 0.2;
    Fixture f;
    trackJoints(f);
    TrackFeedforward ff;
    ff.rotor = 0.02;
    ff.friction = 0.3;
    ff.limit = 0.5;
    for (int i : kTrkJoints) f.pd.setTrackFeedforward(i, ff);
    f.pd.setTrackEffortLimit(kElbowJoint, limit);
    f.step(0.0);
    REQUIRE(f.pd.startTrack(motion, kTrkStart, watchOptions()));
    int bounded = 0;
    for (int k = 1; k <= kTrkDecideK + 2048 + 100; ++k) {
      followReference(f);
      f.step(k * kBinDt);
      INFO("k " << k);
      const auto& te = f.pd.telemetry(kElbowJoint);
      REQUIRE(te.tau_applied ==
              std::clamp(te.tau_pd + te.tau_bias + te.tau_ff, -limit, limit));
      REQUIRE(f.cmd.tau[kElbowJoint] == te.tau_g + te.tau_applied);
      REQUIRE_THAT(f.cmd.tau[kElbowJoint] - te.tau_g,
                   WithinAbs(te.tau_applied, 1e-12));
      if (te.effort_clamped) ++bounded;
      const auto& tw = f.pd.telemetry(kWrist);
      REQUIRE(tw.tau_applied == tw.tau_pd + tw.tau_bias + tw.tau_ff);
      REQUIRE(f.cmd.tau[kWrist] ==
              (tw.tau_g + (tw.tau_pd + tw.tau_bias)) + tw.tau_ff);
      REQUIRE_THAT(f.cmd.tau[kWrist] - tw.tau_g,
                   WithinAbs(tw.tau_applied, 1e-12));
      REQUIRE_FALSE(tw.effort_clamped);
    }
    CHECK(f.pd.trackState() == TrackState::kDone);
    CHECK(bounded > 100);
  }
}

TEST_CASE("JointPd's telemetry: the feedforward's three terms, before its "
          "bound and the ramp, the model's against a second model",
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
  // The elbow: the model's term, rotor and friction, bounded at 0.25 Nm
  // (the friction alone exceeds it once the reference moves). The wrist:
  // rotor and friction given, but no feedforward (a zero limit). A 4 s
  // ramp, still rising through the home move. The same settings without a
  // track: no terms at all.
  TrackFeedforward elbow_ff;
  elbow_ff.rotor = 0.02;
  elbow_ff.friction = 0.3;
  elbow_ff.limit = 0.25;
  TrackFeedforward wrist_ff;
  wrist_ff.rotor = 0.01;
  wrist_ff.friction = 0.05;
  wrist_ff.limit = 0.0;
  Fixture f;
  Fixture b;
  for (Fixture* x : {&f, &b}) {
    trackJoints(*x);
    x->pd.setRampTime(4.0);
    x->pd.setTrackFeedforward(kElbowJoint, elbow_ff);
    x->pd.setTrackFeedforward(kWrist, wrist_ff);
    x->pd.setTrackModelFeedforward(true);
    x->step(0.0);
  }
  REQUIRE(f.pd.startTrack(motion, kTrkStart, watchOptions()));
  double largest_model = 0.0;
  int bounded = 0;
  int ramped = 0;
  for (int k = 1; k <= kTrkDecideK + 2048 + 100; ++k) {
    const double t = k * kBinDt;
    INFO("k " << k);
    // the elbow and the wrist one update behind their reference, three
    // other joints drifting
    followReference(f);
    f.state.q[0] = 0.2 + 1e-4 * k;
    f.state.q[1] = 0.6 - 5e-5 * k;
    f.state.q[7] = 0.3 + 2e-5 * k;
    for (int i = 0; i < kCanonicalDof; ++i) b.state.q[i] = f.state.q[i];
    f.pd.update(f.state, f.cmd, t);
    b.pd.update(b.state, b.cmd, t);
    const TrackState s = f.pd.trackState();
    for (int i = 0; i < kCanonicalDof; ++i) {
      const bool on = i == kElbowJoint || i == kWrist;
      qp[i] = on ? f.pd.telemetry(i).q_ref : f.state.q[i];
      dqp[i] = on ? f.pd.telemetry(i).dq_ref : 0.0;
      ddqp[i] = on ? f.pd.telemetry(i).ddq_ref : 0.0;
    }
    model.inverseDynamics(map, qp.get(), dqp.get(), ddqp.get(), id.get());
    model.gravityTorque(map, qp.get(), g.get());
    for (int i : kTrkJoints) {
      INFO("joint " << i);
      const auto& tb = b.pd.telemetry(i);
      REQUIRE(tb.ff_model == 0.0);
      REQUIRE(tb.ff_rotor == 0.0);
      REQUIRE(tb.ff_friction == 0.0);
    }
    const auto& tw = f.pd.telemetry(kWrist);
    REQUIRE(tw.ff_model == 0.0);
    REQUIRE(tw.ff_rotor == 0.0);
    REQUIRE(tw.ff_friction == 0.0);
    REQUIRE(tw.tau_ff == 0.0);
    const auto& te = f.pd.telemetry(kElbowJoint);
    if (s == TrackState::kPending) {
      REQUIRE(te.ff_model == 0.0);
      REQUIRE(te.ff_rotor == 0.0);
      REQUIRE(te.ff_friction == 0.0);
      continue;
    }
    const double dyn = id[kElbowJoint] - g[kElbowJoint];
    REQUIRE_THAT(te.ff_model, WithinAbs(dyn, 1e-12));
    REQUIRE(te.ff_rotor == elbow_ff.rotor * te.ddq_ref);
    REQUIRE(te.ff_friction ==
            elbow_ff.friction * std::tanh(te.dq_ref / elbow_ff.blend));
    // the bound and the ramp act on their sum, after
    const double raw = te.ff_model + te.ff_rotor + te.ff_friction;
    const double bound = std::clamp(raw, -elbow_ff.limit, elbow_ff.limit);
    const double ramp = std::min(1.0, (t - f.pd.engageTime()) / 4.0);
    REQUIRE(te.tau_ff == ramp * bound);
    REQUIRE(te.ff_clamped == (bound != raw));
    if (bound != raw) ++bounded;
    if (ramp < 1.0 && raw != 0.0) ++ramped;
    largest_model = std::max(largest_model, std::fabs(te.ff_model));
  }
  CHECK(f.pd.trackState() == TrackState::kDone);
  CHECK(b.pd.trackState() == TrackState::kNone);
  CHECK(largest_model > 1e-3);
  CHECK(bounded > 100);
  CHECK(ramped > 1000);
}

// The friction level that follows the load (TrackFeedforward's load_lift
// and load_lower). The elbow's gravity term at the fixture's pose depends
// on the shoulder tilt's reading (joint 1, not enabled): with the tilt at
// -0.6 rad it is +0.85 to +1.30 Nm over the elbow's readings of these
// motions (-1.0 to -0.125 rad), with the tilt at +1.5 rad -0.59 to -1.23
// Nm. The elbow reads its reference of the update before, so its gravity
// term is that of the measured posture, never far from the reference's.
namespace {
constexpr double kTiltGravityUp = -0.6;  // the elbow's gravity term > 0
constexpr double kTiltGravityDown = 1.5;  // ... < 0

// The level the law uses on a joint in the last update, from its
// telemetry: the header's expression, so a comparison is exact.
double ffLevel(const TrackFeedforward& ff, const JointPd::Telemetry& tm) {
  const double load =
      tm.dq_ref * tm.tau_g > 0.0 ? ff.load_lift : ff.load_lower;
  return load > 0.0 ? ff.friction + load * std::fabs(tm.tau_g)
                    : ff.friction;
}

// The elbow and the wrist under PD (trackJoints), the shoulder tilt read
// at `tilt`, the elbow's feedforward `ff`, the track started on `motion`
// after the first update.
void loadTrack(Fixture& f, const Trajectory& motion,
               const TrackFeedforward& ff, double tilt) {
  trackJoints(f);
  f.state.q[1] = tilt;
  f.pd.setTrackFeedforward(kElbowJoint, ff);
  f.step(0.0);
  REQUIRE(f.pd.startTrack(motion, kTrkStart, trackOptions()));
}
}  // namespace

TEST_CASE("JointPd's track feedforward with zero load shares is the "
          "constant friction level",
          "[joint_pd]") {
  // The defaults and explicit zeros: the friction term is friction x
  // tanh(dq_ref / blend) to the bit on every update, with the elbow's
  // gravity term large (over 1 Nm) and the reference reversing, and the
  // two fixtures' commands and telemetry are the same.
  const ReversingMotion motion(0.25, kMotionS);
  TrackFeedforward ff;
  ff.rotor = 0.02;
  ff.friction = 0.3;
  ff.limit = 0.25;
  TrackFeedforward zeros = ff;
  zeros.load_lift = 0.0;
  zeros.load_lower = 0.0;
  Fixture a;  // the defaults
  Fixture b;  // explicit zeros
  loadTrack(a, motion, ff, kTiltGravityUp);
  loadTrack(b, motion, zeros, kTiltGravityUp);
  int moving = 0;
  int bounded = 0;
  for (int k = 1; k <= kTrkDecideK + 2048 + 100; ++k) {
    for (Fixture* f : {&a, &b}) {
      followReference(*f);
      f->step(k * kBinDt);
    }
    INFO("k " << k);
    for (int i = 0; i < kCanonicalDof; ++i) {
      REQUIRE(a.cmd.tau[i] == b.cmd.tau[i]);
    }
    requireSameTelemetry(a.pd.telemetry(kElbowJoint),
                         b.pd.telemetry(kElbowJoint));
    const auto& tm = a.pd.telemetry(kElbowJoint);
    REQUIRE(tm.tau_g == a.ref.tau[kElbowJoint]);
    REQUIRE(tm.tau_g > 0.5);
    if (a.pd.trackState() == TrackState::kPending) continue;
    REQUIRE(tm.ff_friction == ff.friction * std::tanh(tm.dq_ref / ff.blend));
    REQUIRE(tm.tau_ff == std::clamp(rawFf(ff, tm, 0.0), -ff.limit, ff.limit));
    if (tm.dq_ref != 0.0) ++moving;
    if (tm.ff_clamped) ++bounded;
  }
  CHECK(a.pd.trackState() == TrackState::kDone);
  CHECK(moving > 2000);
  CHECK(bounded > 100);
  CHECK(a.pd.ffClampedUpdates(kElbowJoint) ==
        static_cast<std::uint64_t>(bounded));
}

TEST_CASE("JointPd's track feedforward level: opposite gravity terms swap "
          "the load share for the same reference direction",
          "[joint_pd]") {
  // The elbow's reference moves one way only (trackMotion: on through the
  // home move and the motion). With the elbow's gravity term positive the
  // reference lifts and the level is friction + load_lift |g|; with it
  // negative the reference lowers and the level is friction + load_lower
  // |g|. The bound is far away, so the three terms reach the torque.
  const MinJerkTrajectory motion = trackMotion();
  TrackFeedforward ff;
  ff.rotor = 0.02;
  ff.friction = 0.05;
  ff.limit = 10.0;
  ff.load_lift = 0.4;
  ff.load_lower = 0.1;
  Fixture up;
  Fixture down;
  loadTrack(up, motion, ff, kTiltGravityUp);
  loadTrack(down, motion, ff, kTiltGravityDown);
  int lifting = 0;
  int lowering = 0;
  for (int k = 1; k <= kTrkDecideK + 2048 + 100; ++k) {
    INFO("k " << k);
    for (Fixture* f : {&up, &down}) {
      followReference(*f);
      f->step(k * kBinDt);
      const auto& tm = f->pd.telemetry(kElbowJoint);
      const bool is_up = f == &up;
      INFO((is_up ? "gravity term up" : "gravity term down"));
      REQUIRE(tm.tau_g == f->ref.tau[kElbowJoint]);
      REQUIRE((is_up ? tm.tau_g > 0.5 : tm.tau_g < -0.5));
      REQUIRE(tm.dq_ref >= 0.0);
      if (f->pd.trackState() == TrackState::kPending) continue;
      const double share = is_up ? ff.load_lift : ff.load_lower;
      const double level = ff.friction + share * std::fabs(tm.tau_g);
      REQUIRE(tm.ff_friction == level * std::tanh(tm.dq_ref / ff.blend));
      REQUIRE(tm.ff_model == 0.0);
      REQUIRE(tm.ff_rotor == ff.rotor * tm.ddq_ref);
      REQUIRE_FALSE(tm.ff_clamped);
      REQUIRE(tm.tau_ff == tm.ff_model + tm.ff_rotor + tm.ff_friction);
      if (tm.dq_ref > 0.1) {
        // past the blend (tanh(5) = 0.99991): about the level itself
        REQUIRE(tm.ff_friction > 0.999 * level);
        if (is_up) {
          ++lifting;
        } else {
          ++lowering;
        }
      }
    }
  }
  CHECK(up.pd.trackState() == TrackState::kDone);
  CHECK(down.pd.trackState() == TrackState::kDone);
  CHECK(lifting > 1000);
  CHECK(lowering > 1000);
}

TEST_CASE("JointPd's track feedforward level: a reference at rest has no "
          "friction term whatever the load",
          "[joint_pd]") {
  // Load shares at 0.6 with the elbow's gravity term over 0.8 Nm: the level
  // is near 0.9 Nm, but on every update whose reference rate is zero (the
  // rest on the first frame, the motion's first update and its end) the
  // friction term is 0, and with the reference's acceleration 0 there the
  // feedforward is 0.
  const MinJerkTrajectory motion = trackMotion();
  TrackFeedforward ff;
  ff.rotor = 0.02;
  ff.friction = 0.2;
  ff.limit = 2.0;
  ff.load_lift = 0.6;
  ff.load_lower = 0.6;
  Fixture f;
  loadTrack(f, motion, ff, kTiltGravityUp);
  int at_rest = 0;
  int moving = 0;
  bool rest_seen = false;
  bool done_seen = false;
  for (int k = 1; k <= kTrkDecideK + 2048 + 300; ++k) {
    followReference(f);
    f.step(k * kBinDt);
    INFO("k " << k);
    const auto& tm = f.pd.telemetry(kElbowJoint);
    const TrackState s = f.pd.trackState();
    REQUIRE(tm.tau_g > 0.8);
    if (s == TrackState::kPending) continue;
    if (tm.dq_ref == 0.0) {
      REQUIRE(tm.ff_friction == 0.0);
      REQUIRE(tm.ddq_ref == 0.0);
      REQUIRE(tm.tau_ff == 0.0);
      REQUIRE_FALSE(tm.ff_clamped);
      ++at_rest;
      if (s == TrackState::kHomeRest) rest_seen = true;
      if (s == TrackState::kDone) done_seen = true;
    } else {
      REQUIRE(tm.ff_friction ==
              ffLevel(ff, tm) * std::tanh(tm.dq_ref / ff.blend));
      ++moving;
    }
  }
  CHECK(rest_seen);
  CHECK(done_seen);
  CHECK(at_rest > 300);
  CHECK(moving > 2000);
  CHECK(f.pd.ffClampedUpdates(kElbowJoint) == 0);
}

TEST_CASE("JointPd's track feedforward level through a reversal: the "
          "friction term changes sign and share while the rotor's term "
          "carries on",
          "[joint_pd]") {
  // The elbow out by 0.25 rad and back (ReversingMotion) with its gravity
  // term positive: out, the reference lifts (load_lift), back it lowers
  // (load_lower). At the reversal the acceleration is at its largest,
  // -1.23 rad/s^2, so the rotor's term (rotor 1 kg m^2) is near -1.23 Nm
  // on both sides while the friction term passes through zero and changes
  // its share.
  const ReversingMotion motion(0.25, kMotionS);
  TrackFeedforward ff;
  ff.rotor = 1.0;
  ff.friction = 0.05;
  ff.limit = 10.0;
  ff.load_lift = 0.4;
  ff.load_lower = 0.27;
  Fixture f;
  loadTrack(f, motion, ff, kTiltGravityUp);
  int lifting = 0;
  int lowering = 0;
  int sign_changes = 0;
  double last_friction = 0.0;
  double rotor_before = 0.0;  // the rotor's term just before the change
  double rotor_after = 0.0;   // ... and just after
  double before = 0.0;        // the friction term just before the change
  double after = 0.0;         // ... and just after
  for (int k = 1; k <= kTrkDecideK + 2048 + 100; ++k) {
    followReference(f);
    f.step(k * kBinDt);
    INFO("k " << k);
    const auto& tm = f.pd.telemetry(kElbowJoint);
    if (f.pd.trackState() != TrackState::kTracking) continue;
    REQUIRE(tm.tau_g > 0.5);
    REQUIRE(tm.ff_rotor == ff.rotor * tm.ddq_ref);
    const bool lift = tm.dq_ref > 0.0;
    const double share = lift ? ff.load_lift : ff.load_lower;
    const double level = ff.friction + share * std::fabs(tm.tau_g);
    REQUIRE(tm.ff_friction == level * std::tanh(tm.dq_ref / ff.blend));
    if (lift) {
      ++lifting;
    } else if (tm.dq_ref < 0.0) {
      ++lowering;
    }
    // the bound far away: the three terms' sum, at full ramp
    REQUIRE_FALSE(tm.ff_clamped);
    REQUIRE(tm.tau_ff == tm.ff_model + tm.ff_rotor + tm.ff_friction);
    if (last_friction > 0.0 && tm.ff_friction < 0.0) {
      ++sign_changes;
      before = last_friction;
      after = tm.ff_friction;
      rotor_after = tm.ff_rotor;
    }
    if (tm.ff_friction != 0.0) {
      last_friction = tm.ff_friction;
      if (sign_changes == 0) rotor_before = tm.ff_rotor;
    }
  }
  CHECK(f.pd.trackState() == TrackState::kDone);
  CHECK(lifting > 900);
  CHECK(lowering > 900);
  CHECK(sign_changes == 1);
  // the rotor's term on both sides of the change: near its peak
  CHECK(rotor_before < -1.2);
  CHECK(rotor_after < -1.2);
  // the friction term is small on both sides (within the blend), of
  // opposite signs
  CHECK(before > 0.0);
  CHECK(after < 0.0);
  CHECK(before < 0.1);
  CHECK(after > -0.1);
}

TEST_CASE("JointPd's track feedforward bound acts on the three terms' sum: "
          "a level at or above it is not a bound by itself",
          "[joint_pd]") {
  // ReversingMotion's first half: the reference's rate is positive and its
  // acceleration turns from positive to negative at s = 0.5 s. A friction
  // level of 0.3 + 0.6 |g| (over 0.93 Nm with the elbow's gravity term
  // above 1.06 Nm) above the 0.8 Nm bound, a rotor of 1 kg m^2 (its term up
  // to +-1.23 Nm): where the rotor's term opposes the friction term, the
  // sum lies inside the bound and nothing is bounded or counted although
  // the friction term alone is beyond it; where it adds to it, or is
  // small, the sum is beyond the bound and is bounded and counted.
  const ReversingMotion motion(0.25, kMotionS);
  TrackFeedforward ff;
  ff.rotor = 1.0;
  ff.friction = 0.3;
  ff.limit = 0.8;
  ff.load_lift = 0.6;
  ff.load_lower = 0.6;
  Fixture f;
  loadTrack(f, motion, ff, kTiltGravityUp);
  std::uint64_t count = 0;
  int inside_over_level = 0;  // friction term beyond the bound, sum inside
  int outside = 0;            // the sum beyond the bound
  for (int k = 1; k <= kTrkDecideK + 2048 + 100; ++k) {
    followReference(f);
    f.step(k * kBinDt);
    INFO("k " << k);
    const auto& tm = f.pd.telemetry(kElbowJoint);
    const TrackState s = f.pd.trackState();
    if (s != TrackState::kPending) {
      const double raw = tm.ff_model + tm.ff_rotor + tm.ff_friction;
      const double bounded = std::clamp(raw, -ff.limit, ff.limit);
      REQUIRE(tm.tau_ff == bounded);
      REQUIRE(tm.ff_clamped == (bounded != raw));
      REQUIRE(tm.ff_friction ==
              ffLevel(ff, tm) * std::tanh(tm.dq_ref / ff.blend));
      if (tm.ff_clamped) ++count;
      if (s == TrackState::kTracking && tm.dq_ref > 0.0) {
        REQUIRE(ffLevel(ff, tm) >= ff.limit);
        if (!tm.ff_clamped && tm.ff_friction > ff.limit) {
          REQUIRE(tm.ff_rotor < 0.0);
          ++inside_over_level;
        }
        if (tm.ff_clamped) ++outside;
      }
    }
    REQUIRE(f.pd.ffClampedUpdates(kElbowJoint) == count);
  }
  CHECK(f.pd.trackState() == TrackState::kDone);
  CHECK(inside_over_level > 100);
  CHECK(outside > 100);
}

TEST_CASE("JointPd refuses an invalid load share of the track feedforward",
          "[joint_pd]") {
  const double nan = std::nan("");
  const double inf = std::numeric_limits<double>::infinity();
  TrackFeedforward ok;
  ok.rotor = 0.02;
  ok.friction = 0.05;
  ok.limit = 1.0;
  ok.load_lift = 0.4;
  ok.load_lower = 0.27;
  Fixture f;
  f.pd.setJoint(kElbowJoint, 2.0, 0.1, 0.5);
  for (const double bad : {-1e-12, -1.0, nan, inf, -inf}) {
    INFO("bad " << bad);
    TrackFeedforward ff = ok;
    ff.load_lift = bad;
    CHECK_THROWS_AS(f.pd.setTrackFeedforward(kElbowJoint, ff),
                    std::invalid_argument);
    ff = ok;
    ff.load_lower = bad;
    CHECK_THROWS_AS(f.pd.setTrackFeedforward(kElbowJoint, ff),
                    std::invalid_argument);
  }
  // valid: zero, these values, and a share above 1 (the law has no upper
  // bound; x7_pd's option has one)
  TrackFeedforward zero = ok;
  zero.load_lift = 0.0;
  zero.load_lower = 0.0;
  CHECK_NOTHROW(f.pd.setTrackFeedforward(kElbowJoint, zero));
  CHECK_NOTHROW(f.pd.setTrackFeedforward(kElbowJoint, ok));
  TrackFeedforward large = ok;
  large.load_lift = 2.0;
  CHECK_NOTHROW(f.pd.setTrackFeedforward(kElbowJoint, large));
  // the defaults are zero
  CHECK(TrackFeedforward{}.load_lift == 0.0);
  CHECK(TrackFeedforward{}.load_lower == 0.0);
  // not after the start
  f.step(0.0);
  CHECK_THROWS_AS(f.pd.setTrackFeedforward(kElbowJoint, ok),
                  std::logic_error);
}

TEST_CASE("JointPd refuses a track with an invalid loss watch",
          "[joint_pd]") {
  const MinJerkTrajectory motion = trackMotion();
  const double nan = std::nan("");
  const double inf = std::numeric_limits<double>::infinity();
  for (double bad : {0.0, -0.1, nan, inf}) {
    Fixture f;
    trackJoints(f);
    f.step(0.0);
    TrackOptions o = lossOptions();
    o.loss_error = bad;
    CHECK_FALSE(f.pd.startTrack(motion, kTrkStart, o));
    CHECK(f.pd.trackState() == TrackState::kNone);
  }
  for (double bad : {-0.001, nan, inf}) {
    Fixture f;
    trackJoints(f);
    f.step(0.0);
    TrackOptions o = lossOptions();
    o.loss_time_s = bad;
    CHECK_FALSE(f.pd.startTrack(motion, kTrkStart, o));
  }
  Fixture f;
  trackJoints(f);
  f.step(0.0);
  TrackOptions o = lossOptions();
  o.loss_time_s = 0.0;
  CHECK(f.pd.startTrack(motion, kTrkStart, o));
  CHECK(f.pd.trackLoss().joint == -1);
}

TEST_CASE("JointPd's track: a joint that stays behind the home move ends "
          "the track in a hold on the readings",
          "[joint_pd]") {
  // the elbow never leaves its anchor (stalled); the wrist follows. The
  // elbow's reference moves 0.375 rad away from it.
  Fixture f;
  trackJoints(f);
  TrackFeedforward ff;
  ff.friction = 0.3;
  ff.limit = 1.0;
  for (int i : kTrkJoints) f.pd.setTrackFeedforward(i, ff);
  const MinJerkTrajectory motion = trackMotion();
  f.step(0.0);
  REQUIRE(f.pd.startTrack(motion, kTrkStart, lossOptions()));
  int k_beyond = -1, k_held = -1;
  double wrist_at_hold = 0.0;
  for (int k = 1; k <= 6000; ++k) {
    const double t = k * kBinDt;
    f.state.q[kWrist] = f.pd.telemetry(kWrist).q_ref;
    const double wrist_reading = f.state.q[kWrist];
    f.step(t);
    const JointPd::Telemetry& e = f.pd.telemetry(kElbowJoint);
    if (k_held < 0 && f.pd.trackState() == TrackState::kHeld) {
      k_held = k;
      wrist_at_hold = wrist_reading;
    }
    if (k_held < 0) {
      REQUIRE(f.pd.trackLoss().joint == -1);
      if (k_beyond < 0 && std::fabs(kElbowAnchor - e.q_ref) > kLossError) {
        k_beyond = k;
      }
    } else {
      // for good: the readings of the update that decided, at rest, and no
      // feedforward (the reference rests)
      REQUIRE(f.pd.trackState() == TrackState::kHeld);
      REQUIRE(e.q_ref == kElbowAnchor);
      REQUIRE(e.dq_ref == 0.0);
      REQUIRE(e.ddq_ref == 0.0);
      REQUIRE(e.tau_ff == 0.0);
      REQUIRE(e.tau_pd == 0.0);
      REQUIRE(f.pd.telemetry(kWrist).q_ref == wrist_at_hold);
      REQUIRE(f.pd.telemetry(kWrist).dq_ref == 0.0);
      REQUIRE(f.pd.telemetry(kWrist).tau_ff == 0.0);
    }
  }
  REQUIRE(k_beyond > kTrkStartK);
  REQUIRE(k_beyond < kTrkHomeEndK);
  // decided in the first update at which the error had lasted kLossTime
  CHECK(k_held == k_beyond + 256);
  const JointPd::TrackLoss loss = f.pd.trackLoss();
  CHECK(loss.joint == kElbowJoint);
  CHECK(loss.since == k_beyond * kBinDt);
  CHECK(loss.t == k_held * kBinDt);
  // the reading is behind a reference that moved up from the anchor
  CHECK(loss.error < -kLossError);
  // the wrist was stopped part-way through its own home move
  CHECK(std::fabs(wrist_at_hold - kWristAnchor) > 0.01);
  CHECK(std::fabs(wrist_at_hold - kWristFirst) > 0.01);
  CHECK(f.pd.trackMotionStart() < 0.0);
}

TEST_CASE("JointPd's track: an error shorter than the loss time loses "
          "nothing; each joint has its own watch",
          "[joint_pd]") {
  const MinJerkTrajectory motion = trackMotion();
  // `off(k, joint)` is added to the reading that would follow the
  // reference
  const auto run = [&](const std::function<double(int, int)>& off) {
    Fixture f;
    trackJoints(f);
    f.step(0.0);
    REQUIRE(f.pd.startTrack(motion, kTrkStart, lossOptions()));
    for (int k = 1; k <= 6000; ++k) {
      for (int i : kTrkJoints) {
        f.state.q[i] = f.pd.telemetry(i).q_ref + off(k, i);
      }
      f.step(k * kBinDt);
      if (f.pd.trackState() == TrackState::kHeld) return k;
    }
    CHECK(f.pd.trackState() == TrackState::kDone);
    return -1;
  };
  // the reference of update k is not known when the reading is set, so
  // the offsets leave a margin for one update of the reference's travel
  // (at most 0.5 rad/s / 1024)
  const double far = 2.0 * kLossError;
  const int k0 = kTrkStartK + 400;  // inside the home move
  // 255 updates beyond: one short of the loss time
  CHECK(run([&](int k, int i) {
          return i == kElbowJoint && k >= k0 && k < k0 + 256 ? far : 0.0;
        }) == -1);
  // 257 updates beyond: lost in the update the time is reached
  CHECK(run([&](int k, int i) {
          return i == kElbowJoint && k >= k0 && k < k0 + 257 ? far : 0.0;
        }) == k0 + 256);
  // back inside for one update in the middle: the watch starts again
  CHECK(run([&](int k, int i) {
          return i == kElbowJoint && k >= k0 && k < k0 + 600 && k != k0 + 200
                     ? far
                     : 0.0;
        }) == k0 + 201 + 256);
  // two joints beyond in turn, 200 updates each: neither lasts
  CHECK(run([&](int k, int i) {
          if (i == kElbowJoint) return k >= k0 && k < k0 + 200 ? far : 0.0;
          return k >= k0 + 200 && k < k0 + 400 ? -far : 0.0;
        }) == -1);
  // during the motion as during the home move
  const int km = kTrkDecideK + 600;
  CHECK(run([&](int k, int i) {
          return i == kWrist && k >= km ? -far : 0.0;
        }) == km + 256);
}

TEST_CASE("JointPd's track: a reference at rest is not watched for a loss",
          "[joint_pd]") {
  const MinJerkTrajectory motion = trackMotion();
  // pending, resting, not arrived and done: a reading far off the
  // reference loses nothing, with a loss time of zero
  TrackOptions o = lossOptions();
  o.loss_time_s = 0.0;
  {
    Fixture f;
    trackJoints(f);
    f.step(0.0);
    REQUIRE(f.pd.startTrack(motion, kTrkStart, o));
    f.state.q[kElbowJoint] = kElbowAnchor + 1.0;
    for (int k = 1; k <= kTrkStartK; ++k) f.step(k * kBinDt);
    CHECK(f.pd.trackState() == TrackState::kPending);
  }
  {
    Fixture f;
    trackJoints(f);
    f.step(0.0);
    REQUIRE(f.pd.startTrack(motion, kTrkStart, o));
    for (int k = 1; k <= kTrkHomeEndK; ++k) {
      followReference(f);
      f.step(k * kBinDt);
    }
    REQUIRE(f.pd.trackState() == TrackState::kHomeRest);
    f.state.q[kElbowJoint] = kElbowFirst + 1.0;
    for (int k = kTrkHomeEndK + 1; k <= kTrkDecideK + 500; ++k) {
      f.step(k * kBinDt);
    }
    CHECK(f.pd.trackState() == TrackState::kNotArrived);
    CHECK(f.pd.trackLoss().joint == -1);
  }
  {
    Fixture f;
    trackJoints(f);
    f.step(0.0);
    REQUIRE(f.pd.startTrack(motion, kTrkStart, o));
    int k = 1;
    for (; k <= 6000 && f.pd.trackState() != TrackState::kDone; ++k) {
      followReference(f);
      f.step(k * kBinDt);
    }
    REQUIRE(f.pd.trackState() == TrackState::kDone);
    f.state.q[kWrist] += 1.0;
    for (int n = 0; n < 500; ++n, ++k) f.step(k * kBinDt);
    CHECK(f.pd.trackState() == TrackState::kDone);
    CHECK(f.pd.trackLoss().joint == -1);
  }
}

TEST_CASE("JointPd's track: with a loss time of zero the first update "
          "beyond the loss error holds, and exactly at it does not",
          "[joint_pd]") {
  // a motion that does not move, so the reference is exactly the first
  // frame while it is followed
  ZVector q0(kCanonicalDof);
  {
    JointState pose;
    setPose(pose);
    for (int i = 0; i < kCanonicalDof; ++i) q0[i] = pose.q[i];
    q0[kElbowJoint] = kElbowFirst;
    q0[kWrist] = kWristFirst;
  }
  const MinJerkTrajectory still(q0.get(), q0.get(), kMotionS);
  TrackOptions o = lossOptions();
  o.loss_time_s = 0.0;
  for (const bool beyond : {false, true}) {
    Fixture f;
    trackJoints(f);
    f.step(0.0);
    REQUIRE(f.pd.startTrack(still, kTrkStart, o));
    int k = 1;
    for (; k <= kTrkDecideK + 100; ++k) {
      followReference(f);
      f.step(k * kBinDt);
    }
    REQUIRE(f.pd.trackState() == TrackState::kTracking);
    REQUIRE(f.pd.telemetry(kElbowJoint).q_ref == kElbowFirst);
    // 0.125 and -0.625 are binary fractions: the difference is exact
    f.state.q[kElbowJoint] =
        beyond ? std::nextafter(kElbowFirst + kLossError, 10.0)
               : kElbowFirst + kLossError;
    f.step(k * kBinDt);
    if (beyond) {
      CHECK(f.pd.trackState() == TrackState::kHeld);
      CHECK(f.pd.trackLoss().joint == kElbowJoint);
      CHECK(f.pd.trackLoss().since == k * kBinDt);
      CHECK(f.pd.trackLoss().t == k * kBinDt);
      CHECK(f.pd.telemetry(kElbowJoint).q_ref == f.state.q[kElbowJoint]);
    } else {
      CHECK(f.pd.trackState() == TrackState::kTracking);
      CHECK(f.pd.trackLoss().joint == -1);
    }
  }
}

// --- the track's stall watch (TrackOptions::stall_time_s) ------------------

// The stall watch's cases run on the binary grid as the track's above, from
// the same anchors and first frames, on StallMotion: the elbow 1/16 rad up
// from its first frame over 0.25 s (minimum jerk), on that plateau for
// 2.5 s and down again over 0.25 s; the wrist 1/16 rad down and back over
// the whole 3 s (1 - cos), so its reference moves at every time of the
// motion but its ends. The motion starts at the deciding update
// (kTrkDecideK), the elbow's plateau lasts from kStallPlateauK to
// kStallBackK, and the motion is over at kStallEndK. Both joints run at Kp
// 16 Nm/rad without Kd and with a 0.5 Nm cap, so the cap acts exactly when a
// joint is more than kStallReach (1/32 rad) off its reference; an elbow
// that stands on its first frame is 1/16 rad off on the plateau, inside the
// loss watch's 0.125 rad (lossOptions).
namespace {
constexpr double kStallKp = 16.0;        // [Nm/rad]
constexpr double kStallCap = 0.5;        // [Nm]
constexpr double kStallReach = 0.03125;  // [rad] kStallCap / kStallKp
constexpr double kStallAmp = 0.0625;     // [rad]
constexpr double kStallRampS = 0.25;     // [s]
constexpr double kStallMotionS = 3.0;    // [s]
constexpr int kStallPlateauK = kTrkDecideK + 256;
constexpr int kStallBackK = kTrkDecideK + 2816;
constexpr int kStallEndK = kTrkDecideK + 3072;
// The watch of most cases: 0.25 s (256 updates) and 1/512 rad (about a
// tenth of a degree).
constexpr double kStallTime = 0.25;
constexpr int kStallUpdates = 256;
constexpr double kStallProgress = 1.0 / 512.0;
// An elbow that stands on its first frame: its reference is exactly 1/32
// rad up half-way up the ramp (the blend is 1/2 at u = 1/2), which is the
// cap and not beyond it, so its cap acts first in the update after that.
constexpr int kStandCapK = kTrkDecideK + 129;

class StallMotion : public Trajectory {
 public:
  StallMotion() {
    JointState pose;
    setPose(pose);
    for (int i = 0; i < kCanonicalDof; ++i) pose_[i] = pose.q[i];
    pose_[kElbowJoint] = kElbowFirst;
    pose_[kWrist] = kWristFirst;
  }
  int size() const override { return kCanonicalDof; }
  double duration() const override { return kStallMotionS; }
  void sample(double s, zVec q, zVec dq, zVec ddq) const override {
    for (int i = 0; i < kCanonicalDof; ++i) {
      zVecElemNC(q, i) = pose_[i];
      if (dq != nullptr) zVecElemNC(dq, i) = 0.0;
      if (ddq != nullptr) zVecElemNC(ddq, i) = 0.0;
    }
    // the elbow: up, on the plateau, down again
    const double r = kStallRampS;
    double e = kStallAmp, de = 0.0, dde = 0.0;
    if (s < r) {
      const double u = s / r;
      e = kStallAmp * mjPos(u);
      de = kStallAmp * mjRate(u) / r;
      dde = kStallAmp * mjAcc(u) / (r * r);
    } else if (s > kStallMotionS - r) {
      const double u = std::max(0.0, (kStallMotionS - s) / r);
      e = kStallAmp * mjPos(u);
      de = -kStallAmp * mjRate(u) / r;
      dde = kStallAmp * mjAcc(u) / (r * r);
    }
    zVecElemNC(q, kElbowJoint) = kElbowFirst + e;
    // the wrist: down and back
    const double w = 2.0 * M_PI / kStallMotionS;
    zVecElemNC(q, kWrist) =
        kWristFirst - kStallAmp * (1.0 - std::cos(w * s)) / 2.0;
    if (dq != nullptr) {
      zVecElemNC(dq, kElbowJoint) = de;
      zVecElemNC(dq, kWrist) = -kStallAmp * w * std::sin(w * s) / 2.0;
    }
    if (ddq != nullptr) {
      zVecElemNC(ddq, kElbowJoint) = dde;
      zVecElemNC(ddq, kWrist) = -kStallAmp * w * w * std::cos(w * s) / 2.0;
    }
  }

 private:
  double pose_[kCanonicalDof];
};

// The elbow and the wrist under the stall cases' PD, reading their anchors.
void stallJoints(Fixture& f) { trackJoints(f, kStallKp, 0.0, kStallCap); }

// The loss watch's options (kLossError for kLossTime) with a stall watch of
// `time` and `progress`.
TrackOptions stallOptions(double time, double progress) {
  TrackOptions o = lossOptions();
  o.stall_time_s = time;
  o.stall_progress = progress;
  return o;
}

// What stallRun saw.
struct StallRun {
  TrackState state = TrackState::kNone;  // after the last update
  JointPd::TrackStall stall;
  JointPd::TrackLoss loss;
  int k_cap = -1;   // the first update after the deciding one in which
                    // joint j's cap acted; -1: none
  int k_held = -1;  // the update that held (kHeld); -1: none
  std::uint64_t clamped = 0;  // joint j's updates at its cap
};

// One track of StallMotion with options `o`, through kStallEndK + 256: both
// joints read their reference of the update before (on it, one update
// late) up to and including the deciding update, and the joint that is not
// j after it too; after the deciding update joint j reads reading(k, ref),
// `ref` its reference in the update before. Requires the motion to start at
// the deciding update and the state to stay kTracking until a hold or the
// motion's end.
template <typename Reading>
StallRun stallRun(int j, const TrackOptions& o, Reading reading) {
  Fixture f;
  stallJoints(f);
  const StallMotion motion;
  f.step(0.0);
  REQUIRE(f.pd.startTrack(motion, kTrkStart, o));
  StallRun r;
  for (int k = 1; k <= kStallEndK + 256; ++k) {
    for (int i : kTrkJoints) {
      const double ref = f.pd.telemetry(i).q_ref;
      f.state.q[i] = i == j && k > kTrkDecideK ? reading(k, ref) : ref;
    }
    f.step(k * kBinDt);
    INFO("k " << k);
    const TrackState s = f.pd.trackState();
    if (r.k_held < 0 && s == TrackState::kHeld) r.k_held = k;
    if (r.k_held < 0 && k >= kTrkDecideK && k < kStallEndK) {
      REQUIRE(s == TrackState::kTracking);
    }
    if (r.k_cap < 0 && k > kTrkDecideK && f.pd.telemetry(j).clamped) {
      r.k_cap = k;
    }
  }
  r.state = f.pd.trackState();
  r.stall = f.pd.trackStall();
  r.loss = f.pd.trackLoss();
  r.clamped = f.pd.clampedUpdates(j);
  return r;
}

// stallRun's reading of a joint that stands on its first frame.
auto standing(int j) {
  const double first = firstOf(j);
  return [first](int, double) { return first; };
}

// The bits of a double, for comparisons that must be exact.
std::uint64_t bitsOf(double v) {
  std::uint64_t b = 0;
  std::memcpy(&b, &v, sizeof b);
  return b;
}
}  // namespace

TEST_CASE("JointPd refuses a track with an invalid stall watch and has none "
          "with a stall time of zero",
          "[joint_pd]") {
  const StallMotion motion;
  const double nan = std::nan("");
  const double inf = std::numeric_limits<double>::infinity();
  // a stall time that is negative or not finite, with any progress
  for (const double bad : {-1e-12, -0.25, nan, inf, -inf}) {
    for (const double progress : {kStallProgress, 0.0}) {
      INFO("stall_time_s " << bad << " stall_progress " << progress);
      Fixture f;
      stallJoints(f);
      f.step(0.0);
      CHECK_FALSE(
          f.pd.startTrack(motion, kTrkStart, stallOptions(bad, progress)));
      CHECK(f.pd.trackState() == TrackState::kNone);
      CHECK(f.pd.trackHomeDuration() < 0.0);
    }
  }
  // with a stall watch (the least time above 0 too), a progress that is not
  // positive and finite
  for (const double time :
       {kStallTime, std::numeric_limits<double>::denorm_min()}) {
    for (const double bad :
         {0.0, -0.0, -1e-12, -kStallProgress, nan, inf, -inf}) {
      INFO("stall_time_s " << time << " stall_progress " << bad);
      Fixture f;
      stallJoints(f);
      f.step(0.0);
      CHECK_FALSE(f.pd.startTrack(motion, kTrkStart, stallOptions(time, bad)));
      CHECK(f.pd.trackState() == TrackState::kNone);
    }
  }
  {
    Fixture f;
    stallJoints(f);
    f.step(0.0);
    CHECK(f.pd.startTrack(motion, kTrkStart,
                          stallOptions(kStallTime, kStallProgress)));
    CHECK(f.pd.trackState() == TrackState::kPending);
    CHECK(f.pd.trackStall().joint == -1);
  }
  // a stall time of 0 (or -0) takes any progress and watches nothing: an
  // elbow that stands at its cap through the plateau follows to the end
  for (const double time : {0.0, -0.0}) {
    for (const double any : {0.0, -1.0, nan, inf}) {
      INFO("stall_time_s " << time << " stall_progress " << any);
      const StallRun r = stallRun(kElbowJoint, stallOptions(time, any),
                                  standing(kElbowJoint));
      CHECK(r.k_cap == kStandCapK);
      CHECK(r.state == TrackState::kDone);
      CHECK(r.stall.joint == -1);
    }
  }
}

TEST_CASE("JointPd's track without a stall watch: a joint that stands at "
          "its cap inside the loss error follows to the end",
          "[joint_pd]") {
  // The case the stall watch is for, with no watch (the default): the elbow
  // stands on its first frame while its reference goes 1/16 rad up, stays
  // there and comes back. The loss watch (0.125 rad) never sees it; its
  // feedback sits at the cap from the middle of the ramp up to the middle
  // of the ramp down (updates 129 to 2943 of the motion); the motion is
  // DONE.
  REQUIRE(TrackOptions{}.stall_time_s == 0.0);
  REQUIRE(lossOptions().stall_time_s == 0.0);
  const StallRun r =
      stallRun(kElbowJoint, lossOptions(), standing(kElbowJoint));
  CHECK(r.k_cap == kStandCapK);
  CHECK(r.clamped == 2815);
  CHECK(r.state == TrackState::kDone);
  CHECK(r.k_held == -1);
  CHECK(r.stall.joint == -1);
  CHECK(r.loss.joint == -1);
}

TEST_CASE("JointPd's track stall watch: a joint that stands at its cap ends "
          "the track in a hold on the readings",
          "[joint_pd]") {
  // The same standing elbow with the watch: its cap acts first in
  // kStandCapK, the watch runs from the update after it, and the first
  // update at or after that start plus the watch's time holds every
  // enabled joint where it reads: the elbow on its first frame, and the
  // wrist, which follows its reference one update late, part-way down.
  // 0.25 s is 256 updates exactly; 0.2 s is 204.8, so the 205th.
  for (const double time : {kStallTime, 0.2}) {
    INFO("stall_time_s " << time);
    const int k_since = kStandCapK + 1;
    const int k_held = k_since + (time == kStallTime ? 256 : 205);
    Fixture f;
    stallJoints(f);
    const StallMotion motion;
    f.step(0.0);
    REQUIRE(f.pd.startTrack(motion, kTrkStart,
                            stallOptions(time, kStallProgress)));
    double wrist_at_hold = 0.0;
    double wrist_rate_before = 0.0;
    for (int k = 1; k <= k_held + 500; ++k) {
      followReference(f);
      if (k > kTrkDecideK) f.state.q[kElbowJoint] = kElbowFirst;
      f.step(k * kBinDt);
      INFO("k " << k);
      const JointPd::Telemetry& e = f.pd.telemetry(kElbowJoint);
      const JointPd::Telemetry& w = f.pd.telemetry(kWrist);
      if (k < k_held) {
        // one update before the hold included: tracking, no stall, the
        // elbow's cap acting from kStandCapK on and never before
        REQUIRE(f.pd.trackStall().joint == -1);
        if (k >= kTrkDecideK) {
          REQUIRE(f.pd.trackState() == TrackState::kTracking);
        }
        REQUIRE(e.clamped == (k >= kStandCapK));
        REQUIRE_FALSE(w.clamped);
        wrist_rate_before = w.dq_ref;
        continue;
      }
      if (k == k_held) wrist_at_hold = f.state.q[kWrist];
      // for good: each joint's reading of the holding update, at rest; the
      // feedback starts again from zero error
      REQUIRE(f.pd.trackState() == TrackState::kHeld);
      REQUIRE(e.q_ref == kElbowFirst);
      REQUIRE(e.dq_ref == 0.0);
      REQUIRE(e.ddq_ref == 0.0);
      REQUIRE(e.tau_pd == 0.0);
      REQUIRE_FALSE(e.clamped);
      REQUIRE(w.q_ref == wrist_at_hold);
      REQUIRE(w.dq_ref == 0.0);
      REQUIRE(w.ddq_ref == 0.0);
      REQUIRE(f.pd.trackStall().t == k_held * kBinDt);
    }
    const JointPd::TrackStall st = f.pd.trackStall();
    CHECK(st.joint == kElbowJoint);
    CHECK(st.since == k_since * kBinDt);
    CHECK(st.t == k_held * kBinDt);
    CHECK(st.t - st.since >= time);
    CHECK((k_held - 1) * kBinDt - st.since < time);
    // it stood: no progress, less than the watch's
    CHECK(st.progress == 0.0);
    // the reading less the reference of that update, on the plateau
    CHECK(st.error == -kStallAmp);
    CHECK(f.pd.trackLoss().joint == -1);
    CHECK(f.pd.trackMotionStart() == kTrkDecideK * kBinDt);
    // the wrist, still moving down in the update before, stopped part-way
    // down, where it read
    CHECK(wrist_rate_before < -0.01);
    CHECK(wrist_at_hold < kWristFirst - 0.001);
    CHECK(wrist_at_hold > kWristFirst - kStallAmp + 0.001);
  }
}

TEST_CASE("JointPd's track stall watch: coming closer by its progress starts "
          "it again and anything less does not",
          "[joint_pd]") {
  // On either side of the cap: the elbow stands below a reference that
  // goes up (its feedback at +cap: closer is up), the wrist above one that
  // goes down (at -cap: closer is down). `a` is the joint's first update at
  // its cap while it stands; the watch starts in the next.
  struct Side {
    int joint;
    double closer;  // +1 or -1: the way toward the reference
  };
  for (const Side sd : {Side{kElbowJoint, 1.0}, Side{kWrist, -1.0}}) {
    INFO("joint " << sd.joint);
    const double first = firstOf(sd.joint);
    const TrackOptions o = stallOptions(kStallTime, kStallProgress);
    const StallRun stand = stallRun(sd.joint, o, standing(sd.joint));
    const int a = stand.k_cap;
    REQUIRE(a > kTrkDecideK);
    if (sd.joint == kElbowJoint) CHECK(a == kStandCapK);
    CHECK(stand.k_held == a + 1 + kStallUpdates);
    CHECK(stand.stall.joint == sd.joint);
    CHECK(stand.stall.progress == 0.0);
    // the progress exactly, every 250 updates of the watch: started again
    // each time, never held
    const StallRun creep = stallRun(sd.joint, o, [&](int k, double) {
      const int steps = k <= a ? 0 : (k - a - 1) / 250;
      return first + sd.closer * steps * kStallProgress;
    });
    CHECK(creep.k_cap == a);
    CHECK(creep.clamped > 1000);
    CHECK(creep.state == TrackState::kDone);
    CHECK(creep.stall.joint == -1);
    // a little less, in four steps within the watch's time: held when the
    // time is up, with that progress
    const double little = kStallProgress - 0x1p-30;
    const StallRun less = stallRun(sd.joint, o, [&](int k, double) {
      const int steps = k <= a ? 0 : std::min(4, (k - a - 1) / 50);
      return first + sd.closer * steps * (little / 4.0);
    });
    CHECK(less.k_held == a + 1 + kStallUpdates);
    CHECK(less.stall.joint == sd.joint);
    CHECK(less.stall.since == (a + 1) * kBinDt);
    CHECK(less.stall.progress == little);
    // away from the reference by twice the progress, then back to half the
    // progress closer than at the watch's start: measured from that start,
    // half the progress
    const StallRun back = stallRun(sd.joint, o, [&](int k, double) {
      const int n = k - a - 1;
      const double off = n >= 150   ? kStallProgress / 2.0
                         : n >= 50 ? -2.0 * kStallProgress
                                   : 0.0;
      return first + sd.closer * (k <= a ? 0.0 : off);
    });
    CHECK(back.k_held == a + 1 + kStallUpdates);
    CHECK(back.stall.progress == kStallProgress / 2.0);
    // away only: a negative progress, never progress
    const StallRun away = stallRun(sd.joint, o, [&](int k, double) {
      return first - sd.closer * (k - a - 1 >= 100 ? 4.0 * kStallProgress
                                                   : 0.0);
    });
    CHECK(away.k_held == a + 1 + kStallUpdates);
    CHECK(away.stall.progress == -4.0 * kStallProgress);
    for (const StallRun* r : {&stand, &less, &back, &away}) {
      CHECK(r->state == TrackState::kHeld);
      CHECK(r->loss.joint == -1);
    }
  }
}

TEST_CASE("JointPd's track stall watch: an update without the cap ends it",
          "[joint_pd]") {
  // On the elbow's plateau (its reference still) from k0: the elbow 1/32 +
  // 1/256 rad below its reference (at the cap), but in one update of every
  // 257, from the 257th on, 1/32 - 1/1024 rad below: inside the cap, which
  // does not act there. Each stretch at the cap is watched for 255 updates
  // (from the update after its first to that odd one), one short of the
  // watch's time, and the next stretch's watch starts in the update after
  // its first: nothing holds. With the odd update 1/32 + 1/1024 rad below
  // (the cap acting) the first watch goes on and holds when its time is up.
  // Neither move of the odd update is progress (1/128 rad here).
  const int k0 = kStallPlateauK + 64;
  const double at_cap = kStallReach + 1.0 / 256.0;
  const TrackOptions o = stallOptions(kStallTime, 1.0 / 128.0);
  const auto run = [&](double odd) {
    return stallRun(kElbowJoint, o, [&, odd](int k, double ref) {
      if (k < k0 || k >= kStallBackK) return ref;
      return ref - ((k - k0) % 257 == 256 ? odd : at_cap);
    });
  };
  const StallRun off = run(kStallReach - 1.0 / 1024.0);
  CHECK(off.k_cap == k0);
  // at the cap in every update from k0 to the plateau's end but the odd
  // ones
  CHECK(off.clamped == static_cast<std::uint64_t>((kStallBackK - k0) -
                                                  (kStallBackK - k0) / 257));
  CHECK(off.state == TrackState::kDone);
  CHECK(off.stall.joint == -1);
  const StallRun on = run(kStallReach + 1.0 / 1024.0);
  CHECK(on.k_cap == k0);
  CHECK(on.k_held == k0 + 257);
  CHECK(on.stall.joint == kElbowJoint);
  CHECK(on.stall.since == (k0 + 1) * kBinDt);
  CHECK(on.stall.progress == 0.0);
}

TEST_CASE("JointPd's track stall watch: a change of the cap's side starts it "
          "again",
          "[joint_pd]") {
  // On the elbow's plateau from k0: the elbow 1/32 + 1/256 rad below its
  // reference (at +cap) for 200 updates, then as far above it (at -cap).
  // The jump across the reference, 1/16 + 1/128 rad, is less than the
  // progress of 1/8 rad here: only the side starts the watch again, in the
  // first update after the change, and the hold comes 256 updates after
  // that, not 256 after the first stretch's start.
  const int k0 = kStallPlateauK + 64;
  const double c = kStallReach + 1.0 / 256.0;
  const TrackOptions o = stallOptions(kStallTime, 0.125);
  const StallRun once = stallRun(kElbowJoint, o, [&](int k, double ref) {
    if (k < k0 || k >= kStallBackK) return ref;
    return k < k0 + 200 ? ref - c : ref + c;
  });
  CHECK(once.k_cap == k0);
  CHECK(once.k_held == k0 + 201 + kStallUpdates);
  CHECK(once.stall.joint == kElbowJoint);
  CHECK(once.stall.since == (k0 + 201) * kBinDt);
  CHECK(once.stall.error == c);
  CHECK(once.stall.progress == 0.0);
  // the side changing every 200 updates through the plateau: never held
  const StallRun turns = stallRun(kElbowJoint, o, [&](int k, double ref) {
    if (k < k0 || k >= kStallBackK) return ref;
    return ((k - k0) / 200) % 2 == 0 ? ref - c : ref + c;
  });
  CHECK(turns.clamped > 2000);
  CHECK(turns.state == TrackState::kDone);
  CHECK(turns.stall.joint == -1);
}

TEST_CASE("JointPd's track stall watch runs in the home move and holds "
          "before any arrival decision",
          "[joint_pd]") {
  // The elbow stands on its anchor while its home move's reference goes
  // 0.375 rad up: its cap acts from about a quarter of the move, and the
  // watch holds 256 updates after the update after that, in the home move,
  // before the loss watch would (more than 0.125 rad off from about 40% of
  // the move, for 256 updates). The wrist follows its own home move and is
  // held part-way.
  Fixture f;
  stallJoints(f);
  const StallMotion motion;
  f.step(0.0);
  REQUIRE(f.pd.startTrack(motion, kTrkStart,
                          stallOptions(kStallTime, kStallProgress)));
  int k_cap = -1;
  int k_held = -1;
  double wrist_at_hold = 0.0;
  for (int k = 1; k <= kTrkDecideK + 300; ++k) {
    f.state.q[kWrist] = f.pd.telemetry(kWrist).q_ref;
    f.state.q[kElbowJoint] = kElbowAnchor;
    f.step(k * kBinDt);
    INFO("k " << k);
    const TrackState s = f.pd.trackState();
    if (k_held < 0 && s == TrackState::kHeld) {
      k_held = k;
      wrist_at_hold = f.state.q[kWrist];
    }
    if (k_held < 0) {
      REQUIRE(s == (k <= kTrkStartK ? TrackState::kPending
                                    : TrackState::kHome));
      if (k_cap < 0 && f.pd.telemetry(kElbowJoint).clamped) k_cap = k;
      continue;
    }
    REQUIRE(s == TrackState::kHeld);
    for (int i : kTrkJoints) {
      REQUIRE(f.pd.telemetry(i).dq_ref == 0.0);
      REQUIRE(f.pd.telemetry(i).ddq_ref == 0.0);
    }
    REQUIRE(f.pd.telemetry(kElbowJoint).q_ref == kElbowAnchor);
    REQUIRE(f.pd.telemetry(kWrist).q_ref == wrist_at_hold);
  }
  REQUIRE(k_cap > kTrkStartK);
  CHECK(k_held == k_cap + 1 + kStallUpdates);
  CHECK(k_held < kTrkHomeEndK);
  const JointPd::TrackStall st = f.pd.trackStall();
  CHECK(st.joint == kElbowJoint);
  CHECK(st.since == (k_cap + 1) * kBinDt);
  CHECK(st.t == k_held * kBinDt);
  CHECK(st.progress == 0.0);
  // the anchor less the home move's reference of that update
  const double u = (k_held * kBinDt - kTrkStart) / kTrkHomeT;
  CHECK_THAT(st.error,
             WithinAbs(-(kElbowFirst - kElbowAnchor) * mjPos(u), 1e-12));
  CHECK(f.pd.trackLoss().joint == -1);
  CHECK(f.pd.trackArrival().joint == -1);
  CHECK(f.pd.trackMotionStart() < 0.0);
  CHECK(wrist_at_hold < kWristAnchor - 0.01);
  CHECK(wrist_at_hold > kWristFirst + 0.01);
}

TEST_CASE("JointPd's track stall watch does not run while the reference "
          "rests or after the track ended",
          "[joint_pd]") {
  const StallMotion motion;
  const TrackOptions o = stallOptions(kStallTime, kStallProgress);
  // Pending: the elbow 0.1 rad below its anchor from the start, at its cap
  // through the 1024 updates up to t_start. The watch starts in the first
  // update of the home move (the one after a capped update) and holds 256
  // updates later.
  {
    Fixture f;
    stallJoints(f);
    f.step(0.0);
    REQUIRE(f.pd.startTrack(motion, kTrkStart, o));
    int k_held = -1;
    for (int k = 1; k <= kTrkStartK + 400 && k_held < 0; ++k) {
      f.state.q[kWrist] = f.pd.telemetry(kWrist).q_ref;
      f.state.q[kElbowJoint] = kElbowAnchor - 0.1;
      f.step(k * kBinDt);
      INFO("k " << k);
      if (f.pd.trackState() == TrackState::kHeld) {
        k_held = k;
        continue;
      }
      REQUIRE(f.pd.telemetry(kElbowJoint).clamped);
      REQUIRE(f.pd.trackState() == (k <= kTrkStartK ? TrackState::kPending
                                                    : TrackState::kHome));
    }
    CHECK(k_held == kTrkStartK + 1 + kStallUpdates);
    CHECK(f.pd.trackStall().joint == kElbowJoint);
    CHECK(f.pd.trackStall().since == (kTrkStartK + 1) * kBinDt);
    CHECK(f.pd.trackLoss().joint == -1);
  }
  // Resting on the first frame, with a rest of 0.5 s (512 updates, the
  // deciding update kRestDecideK) and Kp 64 (the cap acts beyond 1/128
  // rad): after following its home move the elbow reads 1/16 rad below its
  // first frame through the rest, at its cap: NOT ARRIVED, no stall. NOT
  // ARRIVED itself is not watched either: 1/16 rad below its hold, at its
  // cap for 512 more updates, nothing changes.
  TrackOptions rest = o;
  rest.home_rest_s = 0.5;
  constexpr int kRestDecideK = kTrkHomeEndK + 512;
  {
    Fixture f;
    trackJoints(f, 64.0, 0.0, kStallCap);
    f.step(0.0);
    REQUIRE(f.pd.startTrack(motion, kTrkStart, rest));
    for (int k = 1; k <= kRestDecideK; ++k) {
      followReference(f);
      if (k >= kTrkHomeEndK) f.state.q[kElbowJoint] = kElbowFirst - 0.0625;
      f.step(k * kBinDt);
      INFO("k " << k);
      // (the deciding update holds the elbow where it reads: no error)
      REQUIRE(f.pd.telemetry(kElbowJoint).clamped ==
              (k >= kTrkHomeEndK && k < kRestDecideK));
      if (k < kRestDecideK) {
        const TrackState want = k <= kTrkStartK    ? TrackState::kPending
                                : k < kTrkHomeEndK ? TrackState::kHome
                                                   : TrackState::kHomeRest;
        REQUIRE(f.pd.trackState() == want);
      }
    }
    CHECK(f.pd.trackState() == TrackState::kNotArrived);
    CHECK(f.pd.trackArrival().joint == kElbowJoint);
    CHECK(f.pd.trackStall().joint == -1);
    for (int k = kRestDecideK + 1; k <= kRestDecideK + 512; ++k) {
      followReference(f);
      f.state.q[kElbowJoint] = kElbowFirst - 0.125;
      f.step(k * kBinDt);
      INFO("k " << k);
      REQUIRE(f.pd.telemetry(kElbowJoint).clamped);
    }
    CHECK(f.pd.trackState() == TrackState::kNotArrived);
    CHECK(f.pd.trackStall().joint == -1);
  }
  // The same with the elbow 1/64 rad below its first frame through the
  // rest: at its cap, but within the arrival's 1/32 rad, so the motion
  // starts. The watch starts with it (the deciding update follows a capped
  // update), not with the rest: an elbow that stays there through the 254
  // updates after the deciding one and then follows is not held; one that
  // stays there is, 256 updates after the deciding update.
  for (const int stay : {255, 300}) {
    INFO("stay " << stay);
    Fixture f;
    trackJoints(f, 64.0, 0.0, kStallCap);
    f.step(0.0);
    REQUIRE(f.pd.startTrack(motion, kTrkStart, rest));
    int k_held = -1;
    for (int k = 1; k <= kRestDecideK + 3072 + 100; ++k) {
      followReference(f);
      if (k >= kTrkHomeEndK && k < kRestDecideK + stay) {
        f.state.q[kElbowJoint] = kElbowFirst - 1.0 / 64.0;
      }
      f.step(k * kBinDt);
      INFO("k " << k);
      if (k_held < 0 && f.pd.trackState() == TrackState::kHeld) k_held = k;
      if (k_held < 0 && k >= kTrkHomeEndK && k < kRestDecideK + stay) {
        REQUIRE(f.pd.telemetry(kElbowJoint).clamped);
      }
      if (k == kRestDecideK) {
        REQUIRE(f.pd.trackState() == TrackState::kTracking);
      }
    }
    if (stay == 255) {
      CHECK(f.pd.trackState() == TrackState::kDone);
      CHECK(f.pd.trackStall().joint == -1);
    } else {
      CHECK(k_held == kRestDecideK + kStallUpdates);
      CHECK(f.pd.trackStall().joint == kElbowJoint);
      CHECK(f.pd.trackStall().since == kRestDecideK * kBinDt);
    }
  }
  // Done: both joints followed to the end; then the elbow 1/8 rad below its
  // last frame, at its cap for 512 updates: DONE, no stall.
  {
    Fixture f;
    stallJoints(f);
    f.step(0.0);
    REQUIRE(f.pd.startTrack(motion, kTrkStart, o));
    int k = 1;
    for (; k <= kStallEndK; ++k) {
      followReference(f);
      f.step(k * kBinDt);
    }
    REQUIRE(f.pd.trackState() == TrackState::kDone);
    for (int n = 0; n < 512; ++n, ++k) {
      followReference(f);
      f.state.q[kElbowJoint] = kElbowFirst - 0.125;
      f.step(k * kBinDt);
      INFO("k " << k);
      REQUIRE(f.pd.telemetry(kElbowJoint).clamped);
    }
    CHECK(f.pd.trackState() == TrackState::kDone);
    CHECK(f.pd.trackStall().joint == -1);
  }
  // Held, by a loss (the elbow 0.25 rad below its moving reference from
  // the motion's start: lost 256 updates later, one update before the
  // stall watch would hold) or by a stall (the elbow standing): then the
  // elbow 1/8 rad below its hold, at its cap for 512 updates. Still held,
  // with the record that ended the track and no other.
  for (const bool by_loss : {true, false}) {
    INFO("by_loss " << by_loss);
    Fixture f;
    stallJoints(f);
    f.step(0.0);
    REQUIRE(f.pd.startTrack(motion, kTrkStart, o));
    int k = 1;
    for (; f.pd.trackState() != TrackState::kHeld; ++k) {
      REQUIRE(k < kStallEndK);
      followReference(f);
      if (k > kTrkDecideK) {
        f.state.q[kElbowJoint] = by_loss ? kElbowFirst - 0.25 : kElbowFirst;
      }
      f.step(k * kBinDt);
    }
    CHECK(k - 1 == (by_loss ? kTrkDecideK + 1 + 256 : kStandCapK + 257));
    const JointPd::TrackStall st = f.pd.trackStall();
    const JointPd::TrackLoss ls = f.pd.trackLoss();
    CHECK((by_loss ? ls.joint : st.joint) == kElbowJoint);
    CHECK((by_loss ? st.joint : ls.joint) == -1);
    const double hold = f.pd.telemetry(kElbowJoint).q_ref;
    for (int n = 0; n < 512; ++n, ++k) {
      followReference(f);
      f.state.q[kElbowJoint] = hold - 0.125;
      f.step(k * kBinDt);
      INFO("k " << k);
      REQUIRE(f.pd.telemetry(kElbowJoint).clamped);
    }
    CHECK(f.pd.trackState() == TrackState::kHeld);
    CHECK(f.pd.trackStall().joint == st.joint);
    CHECK(f.pd.trackStall().since == st.since);
    CHECK(f.pd.trackStall().t == st.t);
    CHECK(f.pd.trackStall().progress == st.progress);
    CHECK(f.pd.trackStall().error == st.error);
    CHECK(f.pd.trackLoss().joint == ls.joint);
    CHECK(f.pd.trackLoss().t == ls.t);
  }
}

TEST_CASE("JointPd's track stall watch is not carried over the rest into the "
          "motion",
          "[joint_pd]") {
  // The cap acts over the end of the home move and again in the rest (in
  // every update of it, or in its last one only) and in the deciding
  // update, on a joint that stays inside the arrival tolerance without
  // coming closer: the watch of the home move must not go on counting
  // through the rest and fire as the motion starts.
  const StallMotion motion;
  TrackOptions rest = stallOptions(kStallTime, kStallProgress);
  rest.home_rest_s = 0.5;
  constexpr int kRestDecideK = kTrkHomeEndK + 512;
  for (const bool capped_rest : {true, false}) {
    INFO("the cap acts through the whole rest: " << capped_rest);
    Fixture f;
    trackJoints(f, 64.0, 0.0, kStallCap);
    f.step(0.0);
    REQUIRE(f.pd.startTrack(motion, kTrkStart, rest));
    int capped_home = 0, capped_in_rest = 0;
    for (int k = 1; k <= kRestDecideK + 600; ++k) {
      followReference(f);
      const bool home_end = k >= kTrkHomeEndK - 150 && k < kTrkHomeEndK;
      const bool in_rest = k >= kTrkHomeEndK && k < kRestDecideK;
      if (home_end || (in_rest && (capped_rest || k == kRestDecideK - 1)) ||
          k == kRestDecideK) {
        f.state.q[kElbowJoint] = kElbowFirst - 1.0 / 64.0;
      }
      f.step(k * kBinDt);
      if (f.pd.telemetry(kElbowJoint).clamped) {
        if (k < kTrkHomeEndK) {
          ++capped_home;
        } else if (k < kRestDecideK) {
          ++capped_in_rest;
        }
      }
      REQUIRE(f.pd.trackState() != TrackState::kHeld);
    }
    // the case is the one meant: at the cap long enough over the two
    // together for a watch that was carried over to have fired
    CHECK(capped_home > 0);
    CHECK(capped_in_rest > 0);
    CHECK(f.pd.trackStall().joint == -1);
    CHECK(f.pd.trackArrival().joint == -1);
    CHECK(f.pd.trackState() == TrackState::kTracking);
  }
}

TEST_CASE("JointPd's track stall watch: the feedback of an update whose "
          "reading is not finite is no push",
          "[joint_pd]") {
  // Such an update's feedback is not finite and is flagged as capped; the
  // next update must not take it for the cap acting on one side: the watch
  // starts with the cap's first finite update, as without the bad reading.
  const TrackOptions o = stallOptions(kStallTime, kStallProgress);
  const double inf = std::numeric_limits<double>::infinity();
  for (const int j : {kElbowJoint, kWrist}) {
    const StallRun stand = stallRun(j, o, standing(j));
    const int a = stand.k_cap;
    REQUIRE(stand.stall.joint == j);
    for (const double bad : {std::nan(""), inf, -inf}) {
      INFO("joint " << j << ", reading " << bad << " in the cap's first "
                    << "update");
      const double first = firstOf(j);
      const StallRun r =
          stallRun(j, o, [&](int k, double) { return k == a ? bad : first; });
      if (r.stall.joint >= 0) CHECK(r.stall.since >= (a + 2) * kBinDt);
    }
  }
}

TEST_CASE("JointPd's track: the loss watch is decided before the stall "
          "watch in the same update",
          "[joint_pd]") {
  // The standing elbow with a loss error of 1/32 rad, the cap's reach: the
  // cap and the loss watch start in the same update (kStandCapK) and the
  // stall watch in the next. With a loss time of 257 updates both end the
  // track in kStandCapK + 257: the loss is kept, and there is no stall.
  // With one update more, the stall alone.
  for (const bool same : {true, false}) {
    INFO("same update " << same);
    TrackOptions o = stallOptions(kStallTime, kStallProgress);
    o.loss_error = kStallReach;
    o.loss_time_s = (same ? 257 : 258) * kBinDt;
    const StallRun r = stallRun(kElbowJoint, o, standing(kElbowJoint));
    CHECK(r.k_cap == kStandCapK);
    CHECK(r.k_held == kStandCapK + 257);
    CHECK(r.state == TrackState::kHeld);
    if (same) {
      CHECK(r.loss.joint == kElbowJoint);
      CHECK(r.loss.since == kStandCapK * kBinDt);
      CHECK(r.loss.t == (kStandCapK + 257) * kBinDt);
      CHECK(r.stall.joint == -1);
    } else {
      CHECK(r.stall.joint == kElbowJoint);
      CHECK(r.stall.t == (kStandCapK + 257) * kBinDt);
      CHECK(r.loss.joint == -1);
    }
  }
}

TEST_CASE("JointPd's track stall watch: a reading that is not finite neither "
          "starts nor advances it",
          "[joint_pd]") {
  const double nan = std::nan("");
  const double inf = std::numeric_limits<double>::infinity();
  const TrackOptions o = stallOptions(kStallTime, kStallProgress);
  // the standing elbow's hold, without anything that is not finite
  const int k_fire = kStandCapK + 1 + kStallUpdates;
  for (const double bad : {nan, inf, -inf}) {
    INFO("reading " << bad);
    // In the update that would hold: no hold there; the watch starts again
    // after it, from a finite reading at the cap, and holds 256 updates
    // after that start. The loss watch sees one update beyond its error.
    const StallRun at_fire = stallRun(kElbowJoint, o, [&](int k, double) {
      return k == k_fire ? bad : kElbowFirst;
    });
    // In the update in which the cap would act first: no watch starts
    // there (it starts after it, and holds 256 updates after its start).
    const StallRun at_cap = stallRun(kElbowJoint, o, [&](int k, double) {
      return k == kStandCapK ? bad : kElbowFirst;
    });
    CHECK(at_fire.loss.joint == -1);
    CHECK(at_cap.loss.joint == -1);
    if (std::isinf(bad)) {
      // An infinite reading leaves the velocity estimate, and with it the
      // feedback, not finite for good (the estimator's, older than the
      // watch; a reading comes from an integer count, so the bus cannot
      // give one). Such a feedback is flagged as capped and is no push:
      // no watch runs on it, and the track is not held as stalled.
      CHECK(at_fire.k_held == -1);
      CHECK(at_fire.stall.joint == -1);
      CHECK(at_cap.k_held == -1);
      CHECK(at_cap.stall.joint == -1);
      continue;
    }
    CHECK(at_fire.k_held > k_fire + kStallUpdates);
    CHECK(at_fire.stall.joint == kElbowJoint);
    CHECK(at_fire.stall.since > k_fire * kBinDt);
    CHECK(at_fire.stall.t - at_fire.stall.since == kStallTime);
    CHECK(at_cap.stall.joint == kElbowJoint);
    CHECK(at_cap.stall.since > kStandCapK * kBinDt);
    CHECK(at_cap.stall.t - at_cap.stall.since == kStallTime);
  }
  // Not finite for longer than both watches' times, from inside the
  // stretch at the cap: the loss watch ends the track (a reading that is
  // not finite is beyond any error), and the stall watch does not.
  const int k_from = kStandCapK + 100;
  const StallRun r = stallRun(kElbowJoint, o, [&](int k, double) {
    return k >= k_from ? nan : kElbowFirst;
  });
  CHECK(r.k_held == k_from + 256);
  CHECK(r.loss.joint == kElbowJoint);
  CHECK(r.loss.since == k_from * kBinDt);
  CHECK(r.stall.joint == -1);
}

TEST_CASE("JointPd's track stall watch changes nothing until it holds: the "
          "same commands and telemetry bit for bit",
          "[joint_pd]") {
  // Two controllers on the same readings through a whole track, one with
  // no stall watch and one with a watch too long to hold (1000 s), with
  // every term of the law in play: Kd, the feedforward with the model's
  // term, the effort limit. The elbow stands on its anchor for the first
  // half of its home move (at its cap from about a quarter on), follows,
  // then stands on its first frame through the motion; the wrist follows,
  // then goes to +cap, -cap and back on its reference.
  Fixture a;
  Fixture b;
  TrackFeedforward ff;
  ff.rotor = 0.02;
  ff.friction = 0.3;
  ff.limit = 0.4;
  for (Fixture* f : {&a, &b}) {
    trackJoints(*f, kStallKp, 0.1, kStallCap);
    for (int i : kTrkJoints) {
      f->pd.setTrackFeedforward(i, ff);
      f->pd.setTrackEffortLimit(i, 0.6);
    }
    f->pd.setTrackModelFeedforward(true);
    f->step(0.0);
  }
  const StallMotion motion;
  REQUIRE(a.pd.startTrack(motion, kTrkStart, lossOptions()));
  REQUIRE(b.pd.startTrack(motion, kTrkStart, stallOptions(1000.0, 1e-9)));
  for (int k = 1; k <= kStallEndK + 300; ++k) {
    followReference(a);
    if (k > kTrkStartK && k < kTrkMidK) a.state.q[kElbowJoint] = kElbowAnchor;
    if (k > kTrkDecideK) {
      a.state.q[kElbowJoint] = kElbowFirst;
      const int n = k - kTrkDecideK;
      const double ref = a.pd.telemetry(kWrist).q_ref;
      a.state.q[kWrist] = n > 600 && n <= 1100    ? ref - 0.05
                          : n > 1100 && n <= 1600 ? ref + 0.05
                                                  : ref;
    }
    for (int i = 0; i < kCanonicalDof; ++i) b.state.q[i] = a.state.q[i];
    a.step(k * kBinDt);
    b.step(k * kBinDt);
    INFO("k " << k);
    for (int i = 0; i < kCanonicalDof; ++i) {
      REQUIRE(bitsOf(a.cmd.tau[i]) == bitsOf(b.cmd.tau[i]));
      requireSameTelemetry(a.pd.telemetry(i), b.pd.telemetry(i));
    }
    for (int i : kTrkJoints) {
      REQUIRE(a.pd.clampedUpdates(i) == b.pd.clampedUpdates(i));
      REQUIRE(a.pd.ffClampedUpdates(i) == b.pd.ffClampedUpdates(i));
      REQUIRE(a.pd.effortClampedUpdates(i) == b.pd.effortClampedUpdates(i));
    }
    REQUIRE(a.pd.trackState() == b.pd.trackState());
  }
  CHECK(a.pd.trackState() == TrackState::kDone);
  CHECK(b.pd.trackStall().joint == -1);
  CHECK(b.pd.trackLoss().joint == -1);
  // the watch had work: both joints at their caps, the bounds acting
  CHECK(b.pd.clampedUpdates(kElbowJoint) > 2500);
  CHECK(b.pd.clampedUpdates(kWrist) > 500);
  CHECK(b.pd.ffClampedUpdates(kElbowJoint) > 0);
  CHECK(b.pd.effortClampedUpdates(kElbowJoint) > 0);
}

// --- references at rest on the encoder grid (setReferenceGrid) ------------

namespace arm_pd = rtctrl::arm::tuning::arm_pd;

TEST_CASE("JointPd's reference grid: a hold stays on the anchor and a step "
          "lands a whole number of counts from it",
          "[joint_pd][grid]") {
  const double grid = arm_pd::kReferenceGrid;
  const double kp = arm_pd::kJoints[0].candidate_a.kp;
  const double kd = arm_pd::kJoints[0].candidate_a.kd;
  const double cap = arm_pd::kJoints[0].candidate_a_cap_nm;
  const double step = arm_pd::kSmallStepRad;
  // 5 degrees are 56.889 counts: between two readings without the grid
  REQUIRE_THAT(step / grid, WithinAbs(56.889, 1e-3));
  REQUIRE(kp * (step + grid) < cap);  // the law, never the cap
  const int joint = 0;
  for (const double sign : {1.0, -1.0}) {
    INFO("sign " << sign);
    Fixture f;
    f.pd.setJoint(joint, kp, kd, cap);
    f.pd.setRampTime(0.0);
    f.pd.setReferenceGrid(grid);
    CHECK(f.pd.referenceGrid() == grid);
    f.step(0.0);
    const double anchor = f.state.q[joint];
    const double t_start = 1.0;
    REQUIRE(f.pd.startStep(joint, t_start, sign * step, kRestBand, kRestS));
    const double target = anchor + sign * 57.0 * grid;
    for (int k = 1; k <= 3000; ++k) {
      const double t = k * kDt;
      f.step(t);
      const auto& tm = f.pd.telemetry(joint);
      INFO("t " << t);
      REQUIRE(tm.dq_ref == 0.0);
      if (t <= t_start) {
        // the hold: the anchor itself, to the bit, and no feedback
        REQUIRE(tm.q_ref == anchor);
        REQUIRE(tm.tau_pd == 0.0);
        continue;
      }
      REQUIRE(f.pd.stepState(joint) == StepState::kTaken);
      // 57 counts from the anchor, within half a count of the step asked
      REQUIRE_THAT(tm.q_ref, WithinAbs(target, 1e-12));
      REQUIRE(std::fabs(tm.q_ref - (anchor + sign * step)) <= 0.5 * grid);
      const double counts = (tm.q_ref - anchor) / grid;
      REQUIRE(std::fabs(counts - std::round(counts)) <= 1e-9);
      // the law on the reference in force
      REQUIRE_THAT(tm.tau_pd, WithinAbs(kp * (tm.q_ref - anchor), 1e-12));
      REQUIRE_FALSE(tm.clamped);
    }
  }
}

TEST_CASE("JointPd's reference grid leaves a moving reference alone and is "
          "off by default",
          "[joint_pd][grid]") {
  const double grid = arm_pd::kReferenceGrid;
  const double amp = 0.3;  // 195.6 counts: the turn-round is off the grid
  Fixture with, without;
  for (Fixture* f : {&with, &without}) {
    f->pd.setJoint(kWrist, 1.0, 0.0, 10.0);
    f->pd.setRampTime(0.0);
  }
  with.pd.setReferenceGrid(grid);
  CHECK(without.pd.referenceGrid() == 0.0);
  with.step(0.0);
  without.step(0.0);
  const double anchor = with.state.q[kWrist];
  REQUIRE(with.pd.startMove(kWrist, 1.0, amp, 0.5));
  REQUIRE(without.pd.startMove(kWrist, 1.0, amp, 0.5));
  int moving = 0;
  for (int k = 1; k <= 6000; ++k) {
    const double t = k * kDt;
    with.step(t);
    without.step(t);
    const auto& a = with.pd.telemetry(kWrist);
    const auto& b = without.pd.telemetry(kWrist);
    INFO("t " << t);
    REQUIRE(a.dq_ref == b.dq_ref);
    if (b.dq_ref != 0.0) {
      // moving: the same reference, to the bit
      REQUIRE(a.q_ref == b.q_ref);
      ++moving;
    } else {
      // at rest: on the grid, within half a count of the other
      REQUIRE(std::fabs(a.q_ref - b.q_ref) <= 0.5 * grid + 1e-15);
      const double counts = (a.q_ref - anchor) / grid;
      REQUIRE(std::fabs(counts - std::round(counts)) <= 1e-9);
    }
  }
  CHECK(moving > 1000);
}

TEST_CASE("JointPd's reference grid is set before the start only and "
          "refuses a value that is no resolution",
          "[joint_pd][grid]") {
  Fixture f;
  f.pd.setJoint(kWrist, 1.0, 0.0, 1.0);
  CHECK_THROWS_AS(f.pd.setReferenceGrid(-1e-3), std::invalid_argument);
  CHECK_THROWS_AS(f.pd.setReferenceGrid(std::nan("")), std::invalid_argument);
  CHECK_THROWS_AS(
      f.pd.setReferenceGrid(std::numeric_limits<double>::infinity()),
      std::invalid_argument);
  f.pd.setReferenceGrid(0.0);  // off, as by default
  f.step(0.0);
  CHECK_THROWS_AS(f.pd.setReferenceGrid(arm_pd::kReferenceGrid),
                  std::logic_error);
}

// --- the lift_only step (startStep's lift_only, x7_pd --lift-only) ---------
//
// Reviewer, 2026-12-08: a lift decided at the engagement alone is eight
// seconds too early, so JointPd decides it again in the update that would
// take the step, on that update's reading of the joint and its gravity
// term. The shoulder tilt with candidate A's figures (arm_pd::kJoints[1]),
// deferred engagement as x7_pd runs it, on the binary grid (1/1024 s): the
// engaging update is k = 2, the step asked for right after it for
// t_start = 3.0 s, decided by k = 3073, whose rest window (0.5 s) starts at
// k = 2561. Whole-arm postures in encoder pulses (canonical joints 0..7,
// 2048 is 0 rad); the arm takes the `decide` posture from k = 1024 on (long
// before the window), the `engage` one before.
namespace {
constexpr int kTilt = 1;
using Pulses = int[kCanonicalDof];
// Sitting 15's release postures: forward (tilt -28.8 degrees: a positive
// step lifts the arm) and backward (tilt +43.7 degrees, gravity term
// -0.51 Nm: a positive step went with gravity on the arm).
constexpr Pulses kForward = {1990, 1720, 2126, 1040, 2024, 2021, 2130, 2027};
constexpr Pulses kBackward = {2007, 2545, 2058, 892, 2035, 2044, 2193, 2029};
constexpr int kLiftDecide = 3073;
constexpr int kLiftMoved = 1024;
constexpr int kLiftWindowFirst = 2561;

void place(JointState& s, const Pulses& p) {
  for (int i = 0; i < kCanonicalDof; ++i) {
    s.q[i] = rtctrl::dxl::pulseToRad(p[i]);
  }
}

// GravityComp's gravity term on the tilt at the posture.
double tiltGravity(const Pulses& p) {
  Fixture g;
  place(g.state, p);
  g.gravity.update(g.state, g.ref, 0.0);
  return g.ref.tau[kTilt];
}

struct LiftResult {
  StepState state = StepState::kNone;
  double anchor = 0.0;
  double tau_g_engage = 0.0;  // the engaging update's gravity term
  double q_decide = 0.0;      // the deciding update's reading ...
  double tau_g_decide = 0.0;  // ... and gravity term (Telemetry::tau_g)
  bool checked = false;       // stepLiftChecked after the run, and what
  double lift_q = 0.0;        // stepLiftQ and stepLiftTauG say
  double lift_tau_g = 0.0;
};

// One run: the step of `sign` x the tilt's step size, lift_only or not;
// with out_k > 0 the tilt reads 2 counts off its anchor on that update (in
// the rest window: not at rest). Checks every update: kPending, the anchor
// and nothing recorded through k = 3072; from the deciding update on the
// state stays, the reference is the anchor (not taken) or the anchor plus
// the step (taken) at rest, and a step not taken adds no feedback beyond
// the hold's law on the tilt's reading.
LiftResult liftRun(const Pulses& engage, const Pulses& decide, int sign,
                   bool lift_only, int out_k = -1) {
  const auto& a = arm_pd::kJoints[kTilt];
  const double step = a.step_rad;
  Fixture f;
  f.pd.setJoint(kTilt, a.candidate_a.kp, a.candidate_a.kd,
                a.candidate_a_cap_nm);
  f.pd.setDeferredEngage(true);
  place(f.state, engage);
  f.step(0.0);
  f.step(kBinDt);
  REQUIRE(f.pd.engage());
  f.step(2 * kBinDt);  // the engaging update
  REQUIRE(f.pd.engaged());
  LiftResult r;
  r.anchor = f.pd.anchor(kTilt);
  r.tau_g_engage = f.pd.telemetry(kTilt).tau_g;
  REQUIRE(f.pd.startStep(kTilt, 3.0, sign * step, kRestBand, kRestS,
                         lift_only));
  for (int k = 3; k <= 4096; ++k) {
    const double t = k * kBinDt;
    place(f.state, k >= kLiftMoved ? decide : engage);
    if (k == out_k) {
      f.state.q[kTilt] = r.anchor + 2.0 * kCountRad;
    }
    f.step(t);
    INFO("k " << k);
    const auto& tm = f.pd.telemetry(kTilt);
    REQUIRE(tm.dq_ref == 0.0);
    if (k < kLiftDecide) {
      REQUIRE(f.pd.stepState(kTilt) == StepState::kPending);
      REQUIRE_FALSE(f.pd.stepLiftChecked(kTilt));
      REQUIRE(f.pd.stepLiftQ(kTilt) == 0.0);
      REQUIRE(f.pd.stepLiftTauG(kTilt) == 0.0);
      REQUIRE(tm.q_ref == r.anchor);
      continue;
    }
    if (k == kLiftDecide) {
      r.state = f.pd.stepState(kTilt);
      r.q_decide = f.state.q[kTilt];
      r.tau_g_decide = tm.tau_g;
      // the gravity term JointPd used is the command's, GravityComp's
      REQUIRE(tm.tau_g == f.ref.tau[kTilt]);
    }
    REQUIRE(f.pd.stepState(kTilt) == r.state);
    if (r.state == StepState::kTaken) {
      REQUIRE(tm.q_ref == r.anchor + sign * step);
    } else {
      // dropped: the hold at the anchor, for good, and no step in the
      // feedback (the hold's law on the reading; the estimate has settled)
      REQUIRE(tm.q_ref == r.anchor);
      REQUIRE_THAT(tm.tau_pd, WithinAbs(a.candidate_a.kp *
                                            (r.anchor - f.state.q[kTilt]) -
                                            a.candidate_a.kd * tm.v,
                                        1e-12));
      REQUIRE_FALSE(tm.clamped);
      REQUIRE(f.cmd.tau[kTilt] == f.ref.tau[kTilt] + tm.tau_pd);
    }
  }
  r.checked = f.pd.stepLiftChecked(kTilt);
  r.lift_q = f.pd.stepLiftQ(kTilt);
  r.lift_tau_g = f.pd.stepLiftTauG(kTilt);
  // a dropped step uses up the joint's reference change
  CHECK_FALSE(f.pd.startStep(kTilt, 5.0, sign * step, kRestBand, kRestS,
                             lift_only));
  CHECK_FALSE(f.pd.startMove(kTilt, 5.0, 0.2, 0.3));
  return r;
}

// The reviewer's first case: the gravity term changes sign between the
// engagement and the step's time with the tilt at rest. The tilt 6 counts
// forward (-0.53 degrees), the elbow bent 88.6 degrees forward, and the
// upper-arm twist swinging the forearm from 80.4 degrees (in front of the
// tilt's axis: +0.23 Nm) to 100.4 degrees (behind it: -0.21 Nm); and the
// mirror for a negative step, the tilt 6 counts back, the twist from
// 100.4 to 80.4 degrees.
constexpr Pulses kTwistFront = {1990, 2042, 2963, 1040, 2024, 2021, 2130, 2027};
constexpr Pulses kTwistBehind = {1990, 2042, 3191, 1040, 2024, 2021, 2130, 2027};
constexpr Pulses kBackTwistBehind = {1990, 2054, 3191, 1040,
                                     2024, 2021, 2130, 2027};
constexpr Pulses kBackTwistFront = {1990, 2054, 2963, 1040,
                                    2024, 2021, 2130, 2027};
// The reviewer's second case: the tilt anchored one count below zero (the
// forward posture's arm, its gravity term +1.28 Nm) and reading zero at the
// step's time, one count off: in the rest band (1 count), the lift's strict
// reading test fails. Mirrored: one count above zero with the forearm
// behind (the twist at 120 degrees, its gravity term -0.55 Nm).
constexpr Pulses kMinusOne = {1990, 2047, 2126, 1040, 2024, 2021, 2130, 2027};
constexpr Pulses kZero = {1990, 2048, 2126, 1040, 2024, 2021, 2130, 2027};
constexpr Pulses kPlusOneBehind = {1990, 2049, 3413, 1040,
                                   2024, 2021, 2130, 2027};
constexpr Pulses kZeroBehind = {1990, 2048, 3413, 1040, 2024, 2021, 2130, 2027};
}  // namespace

TEST_CASE("JointPd's lift_only step: a lift in the update that takes it is "
          "taken and what it was decided on is recorded",
          "[joint_pd][lift]") {
  const double g = tiltGravity(kForward);
  REQUIRE(g > 0.0);
  REQUIRE(rtctrl::arm::stepIsLift(rtctrl::dxl::pulseToRad(1720), g, 1));
  const LiftResult r = liftRun(kForward, kForward, 1, true);
  CHECK(r.state == StepState::kTaken);
  CHECK(r.checked);
  CHECK(r.lift_q == r.q_decide);
  CHECK(r.lift_q == rtctrl::dxl::pulseToRad(1720));
  CHECK(r.lift_tau_g == r.tau_g_decide);
  CHECK(r.lift_tau_g == g);
}

TEST_CASE("JointPd's lift_only step: a gravity term that changed sign "
          "before the step's time drops the step and the tilt holds",
          "[joint_pd][lift]") {
  const double g_engage = tiltGravity(kTwistFront);
  const double g_decide = tiltGravity(kTwistBehind);
  INFO("gravity term " << g_engage << " Nm at the engagement, " << g_decide
                       << " Nm at the step's time");
  REQUIRE(g_engage > 0.0);
  REQUIRE(g_decide < 0.0);
  const LiftResult r = liftRun(kTwistFront, kTwistBehind, 1, true);
  // the engagement's test passed: x7_pd sets the step
  CHECK(rtctrl::arm::stepIsLift(r.anchor, r.tau_g_engage, 1));
  CHECK(r.tau_g_engage == g_engage);
  // the tilt at rest on its anchor at the step's time, the gravity term
  // negative: not a lift
  CHECK(r.q_decide == r.anchor);
  CHECK(r.state == StepState::kNotALift);
  CHECK(r.checked);
  CHECK(r.lift_q == r.anchor);
  CHECK(r.lift_tau_g == g_decide);
  CHECK(r.tau_g_decide == g_decide);
}

TEST_CASE("JointPd's lift_only step: anchored one count below zero and "
          "reading zero at its time is at rest but not a lift",
          "[joint_pd][lift]") {
  REQUIRE(rtctrl::dxl::pulseToRad(2048) == 0.0);
  REQUIRE(rtctrl::dxl::pulseToRad(2047) == -kCountRad);
  REQUIRE(kCountRad < kRestBand);  // one count is inside the rest band
  const double g_engage = tiltGravity(kMinusOne);
  const double g_decide = tiltGravity(kZero);
  REQUIRE(g_engage > 0.0);
  REQUIRE(g_decide > 0.0);  // positive throughout
  const LiftResult r = liftRun(kMinusOne, kZero, 1, true);
  CHECK(r.anchor == -kCountRad);
  CHECK(rtctrl::arm::stepIsLift(r.anchor, r.tau_g_engage, 1));
  CHECK(r.state == StepState::kNotALift);
  CHECK(r.checked);
  CHECK(r.lift_q == 0.0);
  CHECK(r.lift_tau_g == g_decide);
}

TEST_CASE("JointPd's lift_only step: not at rest takes precedence and the "
          "lift is not evaluated",
          "[joint_pd][lift]") {
  // the first case's postures (not a lift at the step's time), and the
  // tilt 2 counts off its anchor on one update inside the rest window
  for (const int out_k : {kLiftWindowFirst, 2900, kLiftDecide}) {
    INFO("off on update " << out_k);
    const LiftResult r = liftRun(kTwistFront, kTwistBehind, 1, true, out_k);
    CHECK(r.state == StepState::kNotAtRest);
    CHECK_FALSE(r.checked);
    CHECK(r.lift_q == 0.0);
    CHECK(r.lift_tau_g == 0.0);
  }
  // and a lift at the step's time, not at rest: the same
  const LiftResult r = liftRun(kForward, kForward, 1, true, 2900);
  CHECK(r.state == StepState::kNotAtRest);
  CHECK_FALSE(r.checked);
}

TEST_CASE("JointPd's step without lift_only is taken from the same inputs "
          "as before",
          "[joint_pd][lift]") {
  for (const bool sign_change : {true, false}) {
    INFO((sign_change ? "the gravity term changing sign"
                      : "one count below zero, then zero"));
    const LiftResult r = sign_change
                             ? liftRun(kTwistFront, kTwistBehind, 1, false)
                             : liftRun(kMinusOne, kZero, 1, false);
    CHECK(r.state == StepState::kTaken);
    CHECK_FALSE(r.checked);
    CHECK(r.lift_q == 0.0);
    CHECK(r.lift_tau_g == 0.0);
  }
}

TEST_CASE("JointPd's lift_only step mirrored for a negative step",
          "[joint_pd][lift]") {
  // taken: the backward posture, a negative step lifts it
  {
    const double g = tiltGravity(kBackward);
    REQUIRE(g < 0.0);
    const LiftResult r = liftRun(kBackward, kBackward, -1, true);
    CHECK(r.state == StepState::kTaken);
    CHECK(r.checked);
    CHECK(r.lift_q == rtctrl::dxl::pulseToRad(2545));
    CHECK(r.lift_tau_g == g);
  }
  // the gravity term changing sign (negative, then positive)
  {
    const double g_engage = tiltGravity(kBackTwistBehind);
    const double g_decide = tiltGravity(kBackTwistFront);
    INFO("gravity term " << g_engage << " Nm, then " << g_decide << " Nm");
    REQUIRE(g_engage < 0.0);
    REQUIRE(g_decide > 0.0);
    const LiftResult r = liftRun(kBackTwistBehind, kBackTwistFront, -1, true);
    CHECK(rtctrl::arm::stepIsLift(r.anchor, r.tau_g_engage, -1));
    CHECK(r.state == StepState::kNotALift);
    CHECK(r.checked);
    CHECK(r.lift_q == r.anchor);
    CHECK(r.lift_tau_g == g_decide);
  }
  // one count above zero, then zero, the gravity term negative throughout
  {
    REQUIRE(tiltGravity(kPlusOneBehind) < 0.0);
    REQUIRE(tiltGravity(kZeroBehind) < 0.0);
    const LiftResult r = liftRun(kPlusOneBehind, kZeroBehind, -1, true);
    CHECK(r.anchor == kCountRad);
    CHECK(rtctrl::arm::stepIsLift(r.anchor, r.tau_g_engage, -1));
    CHECK(r.state == StepState::kNotALift);
    CHECK(r.checked);
    CHECK(r.lift_q == 0.0);
    CHECK(r.lift_tau_g == tiltGravity(kZeroBehind));
  }
  // without lift_only both are taken
  CHECK(liftRun(kBackTwistBehind, kBackTwistFront, -1, false).state ==
        StepState::kTaken);
  CHECK(liftRun(kPlusOneBehind, kZeroBehind, -1, false).state ==
        StepState::kTaken);
}
