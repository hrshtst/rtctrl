// The configurable parts of arm::MotionEnvelope
// (rtctrl/arm/motion_envelope.hpp) and arm::MotionStopObserver: limits per
// joint, limits switched off, the watched joints, a new posture, and the
// stop as a runner's observer. The defaults and the logic x7_pd runs with
// are pinned by motion_envelope_test.cpp.
#include <catch2/catch_test_macros.hpp>
#include <catch2/matchers/catch_matchers_floating_point.hpp>

#include <array>
#include <cmath>
#include <limits>

#include "rtctrl/arm/motion_envelope.hpp"

using Catch::Matchers::WithinAbs;
namespace arm = rtctrl::arm;
using arm::MotionEnvelope;

namespace {

using Posture = std::array<double, 8>;
constexpr double kInf = std::numeric_limits<double>::infinity();

// Joint j along start[j] + rate * (t - t0) at 1 ms until a stop or t1;
// the stop's time, or -1.
double ramp(MotionEnvelope& env, const Posture& start, int j, double rate,
            double t0, double t1) {
  Posture q = start;
  for (double t = t0 + 0.001; t <= t1 + 1e-12; t += 0.001) {
    q[j] = start[j] + rate * (t - t0);
    if (env.update(t, q.data())) return t;
  }
  return -1.0;
}

}  // namespace

TEST_CASE("a joint can have a speed limit of its own",
          "[motion_envelope][config]") {
  const Posture start{};
  MotionEnvelope env;
  CHECK(env.speedLimit(6) == arm::kMotionStopSpeedRadS);
  REQUIRE(env.setJointSpeedLimit(6, 3.0));
  REQUIRE(env.setJointSpeedLimit(1, 0.5));
  CHECK(env.speedLimit(6) == 3.0);
  CHECK(env.speedLimit(1) == 0.5);
  CHECK(env.speedLimit(2) == arm::kMotionStopSpeedRadS);
  {
    // the wrist at 2.5 rad/s passes its 3 rad/s and ends at 30 degrees
    MotionEnvelope e = env;
    e.arm(0.0, start.data());
    const double stop = ramp(e, start, 6, 2.5, 0.0, 1.0);
    REQUIRE(stop > 0.0);
    CHECK(e.stop().kind == MotionEnvelope::Kind::kDisplacement);
    CHECK(e.stop().joint == 6);
  }
  {
    // the tilt at 0.6 rad/s trips its own 0.5 rad/s after one window
    MotionEnvelope e = env;
    e.arm(0.0, start.data());
    const double stop = ramp(e, start, 1, 0.6, 0.0, 1.0);
    REQUIRE(stop > 0.0);
    CHECK_THAT(stop, WithinAbs(0.05, 0.002));
    CHECK(e.stop().kind == MotionEnvelope::Kind::kSpeed);
    CHECK(e.stop().joint == 1);
    CHECK(e.stop().limit == 0.5);
  }
  // refused: not positive, not finite, a joint that is not watched, armed
  CHECK_FALSE(env.setJointSpeedLimit(6, 0.0));
  CHECK_FALSE(env.setJointSpeedLimit(6, kInf));
  CHECK_FALSE(env.setJointSpeedLimit(7, 1.0));
  env.arm(0.0, start.data());
  CHECK_FALSE(env.setJointSpeedLimit(6, 1.0));
  CHECK_FALSE(env.clearJointSpeedLimit(6));
  CHECK(env.speedLimit(6) == 3.0);
}

TEST_CASE("either limit can be switched off for one joint",
          "[motion_envelope][config]") {
  const Posture start{};
  MotionEnvelope env;
  REQUIRE(env.clearJointDisplacementLimit(3));
  REQUIRE(env.clearJointSpeedLimit(4));
  CHECK(env.displacementLimit(3) == kInf);
  CHECK(env.speedLimit(4) == kInf);
  {
    // the elbow travels 60 degrees at 1 rad/s: no displacement stop
    MotionEnvelope e = env;
    e.arm(0.0, start.data());
    CHECK(ramp(e, start, 3, 1.0, 0.0, 1.05) < 0.0);
    CHECK(e.maxDisplacement(3) > 1.0);
  }
  {
    // its speed limit is still in force
    MotionEnvelope e = env;
    e.arm(0.0, start.data());
    const double stop = ramp(e, start, 3, 2.5, 0.0, 1.0);
    REQUIRE(stop > 0.0);
    CHECK(e.stop().kind == MotionEnvelope::Kind::kSpeed);
  }
  {
    // the forearm twist at 5 rad/s: no speed stop, the displacement one
    MotionEnvelope e = env;
    e.arm(0.0, start.data());
    const double stop = ramp(e, start, 4, 5.0, 0.0, 1.0);
    REQUIRE(stop > 0.0);
    CHECK(e.stop().kind == MotionEnvelope::Kind::kDisplacement);
    CHECK(e.stop().joint == 4);
  }
  {
    // a reading that is not a number still ends the run, limits off or not
    MotionEnvelope e;
    REQUIRE(e.clearJointDisplacementLimit(3));
    REQUIRE(e.clearJointSpeedLimit(3));
    e.arm(0.0, start.data());
    Posture q = start;
    q[3] = std::numeric_limits<double>::quiet_NaN();
    CHECK(e.update(0.001, q.data()));
    CHECK(e.stop().joint == 3);
  }
}

TEST_CASE("the watched joints can be chosen", "[motion_envelope][config]") {
  const Posture start{};
  {
    // the gripper, added
    MotionEnvelope env;
    CHECK_FALSE(env.watched(7));
    REQUIRE(env.watchJoint(7, true));
    CHECK(env.watched(7));
    CHECK(env.displacementLimit(7) == arm::kMotionStopDisplacementRad);
    REQUIRE(env.setJointDisplacementLimit(7, 0.1));
    // watching a joint that is watched keeps the limits it was given
    REQUIRE(env.watchJoint(7, true));
    CHECK(env.displacementLimit(7) == 0.1);
    REQUIRE(env.setJointDisplacementLimit(2, 0.2));
    REQUIRE(env.watchJoint(2, true));
    CHECK(env.displacementLimit(2) == 0.2);
    env.arm(0.0, start.data());
    const double stop = ramp(env, start, 7, 0.5, 0.0, 1.0);
    REQUIRE(stop > 0.0);
    CHECK(env.stop().joint == 7);
    CHECK(env.stop().kind == MotionEnvelope::Kind::kDisplacement);
  }
  {
    // the wrist, left out: neither its travel nor a bad reading stops
    MotionEnvelope env;
    REQUIRE(env.watchJoint(6, false));
    CHECK_FALSE(env.setJointDisplacementLimit(6, 0.1));
    env.arm(0.0, start.data());
    CHECK(ramp(env, start, 6, 5.0, 0.0, 0.5) < 0.0);
    Posture q = start;
    q[6] = std::numeric_limits<double>::quiet_NaN();
    CHECK_FALSE(env.update(0.6, q.data()));
    // the others are watched as before
    q[6] = 0.0;
    q[0] = 1.0;
    CHECK(env.update(0.7, q.data()));
    CHECK(env.stop().joint == 0);
  }
  {
    // refused: outside the range, and after the arming
    MotionEnvelope env;
    CHECK_FALSE(env.watchJoint(8, true));
    CHECK_FALSE(env.watchJoint(-1, true));
    env.arm(0.0, start.data());
    CHECK_FALSE(env.watchJoint(7, true));
    CHECK_FALSE(env.watched(7));
  }
}

TEST_CASE("the common limits can be switched off at construction",
          "[motion_envelope][config]") {
  // a track's envelope: no displacement limit, its own speed stop
  MotionEnvelope::Limits limits;
  limits.displacement_rad = kInf;
  limits.speed_rad_s = 4.0;
  const Posture start{};
  MotionEnvelope env(limits);
  env.arm(0.0, start.data());
  CHECK(ramp(env, start, 2, 3.0, 0.0, 1.0) < 0.0);
  MotionEnvelope fast(limits);
  fast.arm(0.0, start.data());
  const double stop = ramp(fast, start, 2, 4.5, 0.0, 1.0);
  REQUIRE(stop > 0.0);
  CHECK(fast.stop().kind == MotionEnvelope::Kind::kSpeed);
  CHECK(fast.stop().limit == 4.0);
}

TEST_CASE("rearm takes a new posture; a stop stays latched until reset",
          "[motion_envelope][config]") {
  Posture q{};
  MotionEnvelope env;
  CHECK(env.rearm(0.0, q.data()));  // before the first arming: arm()
  CHECK(env.armed());
  // 25 degrees away, slowly: inside
  q[2] = 25.0 * M_PI / 180.0;
  CHECK_FALSE(env.update(10.0, q.data()));
  // a new phase from here: 25 degrees more is inside again
  REQUIRE(env.rearm(10.0, q.data()));
  CHECK(env.anchor(2) == q[2]);
  q[2] = 50.0 * M_PI / 180.0;
  CHECK_FALSE(env.update(20.0, q.data()));
  // the largest values seen are kept across the phases
  CHECK(env.maxDisplacement(2) > 0.43);
  // 35 degrees from the second posture: the stop
  q[2] = 60.0 * M_PI / 180.0;
  REQUIRE(env.update(30.0, q.data()));
  CHECK(env.stop().kind == MotionEnvelope::Kind::kDisplacement);
  // latched: no new posture, and every later sample is a stop
  CHECK_FALSE(env.rearm(31.0, q.data()));
  CHECK(env.update(32.0, q.data()));
  // reset: unarmed, the limits can be set again
  env.reset();
  CHECK_FALSE(env.armed());
  CHECK_FALSE(env.stopped());
  CHECK(env.maxDisplacement(2) == 0.0);
  CHECK_FALSE(env.update(33.0, q.data()));
  REQUIRE(env.setJointDisplacementLimit(2, 0.1));
  env.arm(34.0, q.data());
  q[2] += 0.2;
  CHECK(env.update(40.0, q.data()));
}

TEST_CASE("the speed history starts again at a new posture",
          "[motion_envelope][config]") {
  // a jump between two phases is not a speed
  Posture q{};
  MotionEnvelope env;
  env.arm(0.0, q.data());
  for (int k = 1; k <= 100; ++k) CHECK_FALSE(env.update(0.001 * k, q.data()));
  q[5] = 0.4;  // would be 8 rad/s over the window, were it measured
  REQUIRE(env.rearm(0.101, q.data()));
  for (int k = 2; k <= 100; ++k) {
    CHECK_FALSE(env.update(0.100 + 0.001 * k, q.data()));
  }
}

TEST_CASE("the observer arms on the first cycle and ends the run on a stop",
          "[motion_envelope][config]") {
  struct Counter : arm::CycleObserver {
    bool observe(double, const arm::JointState&, const arm::CommandSnapshot&,
                 const arm::JointCommand&,
                 const arm::CommandReceipt&) override {
      ++calls;
      return !veto;
    }
    int calls = 0;
    bool veto = false;
  } next;
  MotionEnvelope::Limits limits;
  limits.displacement_rad = 0.1;
  arm::MotionStopObserver observer{MotionEnvelope(limits), &next};
  arm::JointState state;
  const arm::CommandSnapshot cmds;
  const arm::JointCommand cmd;
  const arm::CommandReceipt receipt;
  state.q[4] = 0.3;
  CHECK(observer.observe(0.0, state, cmds, cmd, receipt));
  CHECK(observer.envelope().armed());
  CHECK(observer.envelope().anchor(4) == 0.3);
  state.q[4] = 0.35;
  CHECK(observer.observe(1.0, state, cmds, cmd, receipt));
  // the next observer's veto ends the run without a motion stop
  next.veto = true;
  CHECK_FALSE(observer.observe(2.0, state, cmds, cmd, receipt));
  CHECK_FALSE(observer.envelope().stopped());
  next.veto = false;
  // the stop: the next observer still sees that cycle
  state.q[4] = 0.45;
  const int before = next.calls;
  CHECK_FALSE(observer.observe(3.0, state, cmds, cmd, receipt));
  CHECK(next.calls == before + 1);
  CHECK(observer.envelope().stopped());
  CHECK(observer.envelope().stop().joint == 4);
}

TEST_CASE("the observer can wait for the program to arm it",
          "[motion_envelope][config]") {
  MotionEnvelope::Limits limits;
  limits.displacement_rad = 0.1;
  arm::MotionStopObserver observer{MotionEnvelope(limits), nullptr,
                                   /*arm_on_first_sample=*/false};
  arm::JointState state;
  const arm::CommandSnapshot cmds;
  const arm::JointCommand cmd;
  const arm::CommandReceipt receipt;
  // before the arming the joint travels freely
  state.q[0] = 1.0;
  CHECK(observer.observe(0.0, state, cmds, cmd, receipt));
  state.q[0] = 2.0;
  CHECK(observer.observe(5.0, state, cmds, cmd, receipt));
  CHECK_FALSE(observer.envelope().armed());
  observer.armNow();
  CHECK(observer.observe(6.0, state, cmds, cmd, receipt));
  CHECK(observer.envelope().anchor(0) == 2.0);
  state.q[0] = 2.2;
  CHECK_FALSE(observer.observe(7.0, state, cmds, cmd, receipt));
}
