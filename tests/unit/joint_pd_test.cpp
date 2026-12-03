// arm::JointPd: joint PD with gravity feedforward (the first feedback
// controller of the reply-paced 1 kHz loop). Pure logic on the kinematic
// model; the closed loop is tests/integration/joint_pd_1khz_sim_test.cpp.
#include <catch2/catch_test_macros.hpp>
#include <catch2/matchers/catch_matchers_floating_point.hpp>

#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>

#include "rtctrl/arm/crane_x7_tuning.hpp"
#include "rtctrl/arm/gravity_comp.hpp"
#include "rtctrl/arm/joint_pd.hpp"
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
// elbow with candidate A's gains, cap and step (crane_x7_tuning.hpp).
namespace {
namespace elbow_pd = rtctrl::arm::tuning::elbow_pd;
constexpr int kElbowJoint = elbow_pd::kJoint;
}  // namespace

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
    REQUIRE(f.pd.startStep(kElbowJoint, t_start, sign * step));
    CHECK(f.pd.moveEnd(kElbowJoint) < 0.0);  // a step is not a motion
    // The joint stays where it is (nothing moves it here).
    bool first_after = true;
    for (int k = 1; k <= 4000; ++k) {
      const double t = k * kDt;
      f.step(t);
      const auto& tm = f.pd.telemetry(kElbowJoint);
      INFO("t " << t);
      REQUIRE(tm.dq_ref == 0.0);
      if (t <= t_start) {
        // up to and including t_start: the anchor, no feedback
        REQUIRE(tm.q_ref == anchor);
        REQUIRE(tm.tau_pd == 0.0);
        REQUIRE_FALSE(tm.clamped);
        continue;
      }
      // from the first update after t_start on: the whole step, at once,
      // and never back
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
    REQUIRE(f.pd.startStep(kElbowJoint, 0.5, sign * step));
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
    REQUIRE(g.pd.startStep(kElbowJoint, 0.0005, sign * step));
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
    REQUIRE(f.pd.startStep(kElbowJoint, 0.1, step));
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
    REQUIRE(f.pd.startStep(kElbowJoint, 2.0, -step));
    f.step(2.125);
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
  {
    Fixture f;
    f.pd.setJoint(kElbowJoint, 8.0, 0.25, 1.0);
    f.pd.setDeferredEngage(true);
    CHECK_FALSE(f.pd.startStep(kElbowJoint, 5.0, step));  // before the start
    f.step(0.0);
    f.step(0.001);
    CHECK_FALSE(f.pd.startStep(kElbowJoint, 5.0, step));
    REQUIRE(f.pd.engage());
    CHECK_FALSE(f.pd.startStep(kElbowJoint, 5.0, step));  // requested, not yet
    f.step(0.002);
    CHECK(f.pd.startStep(kElbowJoint, 5.0, step));  // engaged: accepted
  }
  // on a joint without PD, and invalid amplitudes and times; none of them
  // uses up the joint's one step
  {
    Fixture f;
    f.pd.setJoint(kElbowJoint, 8.0, 0.25, 1.0);
    f.step(0.0);
    CHECK_FALSE(f.pd.startStep(kWrist, 1.0, step));
    CHECK_FALSE(f.pd.startStep(kElbowJoint, 1.0, 0.0));
    CHECK_FALSE(f.pd.startStep(kElbowJoint, 1.0, -0.0));
    CHECK_FALSE(f.pd.startStep(kElbowJoint, 1.0, nan));
    CHECK_FALSE(f.pd.startStep(kElbowJoint, 1.0, inf));
    CHECK_FALSE(f.pd.startStep(kElbowJoint, 1.0, -inf));
    CHECK_FALSE(f.pd.startStep(kElbowJoint, nan, step));
    CHECK_FALSE(f.pd.startStep(kElbowJoint, inf, step));
    CHECK_FALSE(f.pd.startStep(kElbowJoint, -inf, step));
    CHECK_THROWS_AS(f.pd.startStep(-1, 1.0, step), std::out_of_range);
    CHECK_THROWS_AS(f.pd.startStep(kCanonicalDof, 1.0, step),
                    std::out_of_range);
    // the refused calls left no step: the reference stays at the anchor
    const double anchor = f.state.q[kElbowJoint];
    f.step(1.5);
    CHECK(f.pd.telemetry(kElbowJoint).q_ref == anchor);
    // the first valid one is accepted, a second (either sign) is refused,
    // and the first stays in force
    CHECK(f.pd.startStep(kElbowJoint, 2.0, step));
    CHECK_FALSE(f.pd.startStep(kElbowJoint, 3.0, -step));
    CHECK_FALSE(f.pd.startStep(kElbowJoint, 2.0, step));
    f.step(4.0);
    CHECK(f.pd.telemetry(kElbowJoint).q_ref == anchor + step);
    // and a motion after a step is refused as well
    CHECK_FALSE(f.pd.startMove(kElbowJoint, 5.0, 0.2, 0.3));
    CHECK(f.pd.moveEnd(kElbowJoint) < 0.0);
    f.step(6.0);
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
    CHECK_FALSE(f.pd.startStep(kElbowJoint, 0.5, step));  // pending
    f.step(1.5);
    CHECK_FALSE(f.pd.startStep(kElbowJoint, 2.0, step));  // running
    f.step(f.pd.moveEnd(kElbowJoint) + 0.1);
    CHECK_FALSE(f.pd.startStep(kElbowJoint, 10.0, step));  // over
    f.step(11.0);
    CHECK(f.pd.telemetry(kElbowJoint).q_ref == f.state.q[kElbowJoint]);
  }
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
