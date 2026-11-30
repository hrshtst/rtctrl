// arm::JointPd: joint PD with gravity feedforward (the first feedback
// controller of the reply-paced 1 kHz loop). Pure logic on the kinematic
// model; the closed loop is tests/integration/joint_pd_1khz_sim_test.cpp.
#include <catch2/catch_test_macros.hpp>
#include <catch2/matchers/catch_matchers_floating_point.hpp>

#include <cmath>
#include <stdexcept>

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
