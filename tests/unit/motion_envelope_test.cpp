// x7_pd's motion stop (apps/gravity/motion_envelope.hpp): the displacement
// and speed limits from the release posture, on held and floating joints.
#include <catch2/catch_test_macros.hpp>
#include <catch2/matchers/catch_matchers_floating_point.hpp>

#include <array>
#include <cmath>
#include <cstdint>
#include <limits>

#include "gravity/motion_envelope.hpp"

using Catch::Matchers::WithinAbs;
using x7::gravity::kStopDisplacementRad;
using x7::gravity::kStopJoints;
using x7::gravity::kStopSpeedRadS;
using x7::gravity::kStopSpeedWindowS;
using x7::gravity::MotionEnvelope;

namespace {

constexpr double kCount = 2.0 * M_PI / 4096.0;
using Posture = std::array<double, 8>;

// Runs joint `j` along q(t) from `t0` at period `dt` until the envelope
// stops or `t1` is reached; returns the stop time, or -1 without a stop.
template <typename F>
double drive(MotionEnvelope& env, const Posture& start, int j, F q_of_t,
             double t0, double t1, double dt) {
  Posture q = start;
  for (double t = t0 + dt; t <= t1 + 1e-12; t += dt) {
    q[j] = start[j] + q_of_t(t - t0);
    if (env.update(t, q.data())) return t;
  }
  return -1.0;
}

}  // namespace

TEST_CASE("the motion stop's limits are the owner's: 30 degrees, 2 rad/s "
          "over 50 ms, the seven arm joints",
          "[motion_envelope]") {
  CHECK_THAT(kStopDisplacementRad, WithinAbs(0.5235988, 1e-6));
  CHECK(kStopSpeedRadS == 2.0);
  CHECK(kStopSpeedWindowS == 0.05);
  CHECK(kStopJoints == 7);
}

TEST_CASE("nothing is checked before the release posture is taken",
          "[motion_envelope]") {
  MotionEnvelope env;
  Posture q{};
  q[3] = 2.0;  // far from anything
  CHECK_FALSE(env.armed());
  CHECK_FALSE(env.update(0.001, q.data()));
  q[3] = -2.0;  // 4 rad in one sample
  CHECK_FALSE(env.update(0.002, q.data()));
  CHECK_FALSE(env.stopped());
}

TEST_CASE("a joint within 30 degrees of the release posture and slower than "
          "the limit never stops the run",
          "[motion_envelope]") {
  MotionEnvelope env;
  const Posture start{0.3, 0.6, 0.2, -1.3, 0.4, -0.4, 0.1, 0.2};
  env.arm(1.0, start.data());
  REQUIRE(env.armed());
  // the reference motion's size and speed: 0.3 rad out and back, the speed
  // peaking at 0.5 rad/s, on the held joint
  const double stop = drive(
      env, start, 6,
      [](double s) { return 0.3 * std::sin(0.5 / 0.3 * s); }, 1.0, 12.0,
      0.001);
  CHECK(stop < 0.0);
  CHECK_FALSE(env.stopped());
  CHECK_THAT(env.maxDisplacement(6), WithinAbs(0.3, 1e-3));
  CHECK_THAT(env.maxSpeed(6), WithinAbs(0.5, 0.01));
  CHECK(env.maxDisplacement(3) == 0.0);
}

TEST_CASE("a floating joint that leaves 30 degrees stops the run, with the "
          "joint, the value and the time",
          "[motion_envelope]") {
  for (int j = 0; j < kStopJoints; ++j) {
    for (double sign : {1.0, -1.0}) {
      MotionEnvelope env;
      const Posture start{0.3, 0.6, 0.2, -1.3, 0.4, -0.4, 0.1, 0.2};
      env.arm(2.0, start.data());
      // 0.5 rad/s: a quarter of the speed limit
      const double stop = drive(
          env, start, j, [sign](double s) { return sign * 0.5 * s; }, 2.0,
          10.0, 0.001);
      INFO("joint " << j << " sign " << sign);
      REQUIRE(stop > 0.0);
      CHECK_THAT(stop, WithinAbs(2.0 + kStopDisplacementRad / 0.5, 0.002));
      CHECK(env.stop().kind == MotionEnvelope::Kind::kDisplacement);
      CHECK(env.stop().joint == j);
      CHECK(sign * env.stop().value > kStopDisplacementRad);
      CHECK(env.stop().limit == kStopDisplacementRad);
      CHECK(env.stop().t == stop);
    }
  }
}

TEST_CASE("exactly at the displacement limit is inside; the stop latches",
          "[motion_envelope]") {
  MotionEnvelope::Limits limits;
  limits.displacement_rad = 0.5;
  limits.speed_rad_s = 1e9;
  MotionEnvelope env{limits};
  Posture q{};
  env.arm(0.0, q.data());
  q[2] = 0.5;
  CHECK_FALSE(env.update(1.0, q.data()));
  q[2] = 0.5001;
  CHECK(env.update(2.0, q.data()));
  // back inside: the run has ended all the same, and the record stays
  q[2] = 0.0;
  CHECK(env.update(3.0, q.data()));
  CHECK(env.stop().joint == 2);
  CHECK(env.stop().t == 2.0);
}

TEST_CASE("the gripper is outside the motion stop", "[motion_envelope]") {
  MotionEnvelope env;
  Posture q{};
  env.arm(0.0, q.data());
  q[7] = 1.5;
  CHECK_FALSE(env.update(0.001, q.data()));
  CHECK_FALSE(env.update(0.2, q.data()));
}

TEST_CASE("a joint faster than 2 rad/s over 50 ms stops the run before it "
          "has gone 30 degrees",
          "[motion_envelope]") {
  for (double dt : {0.001, 0.01}) {  // both loops
    MotionEnvelope env;
    const Posture start{0.3, 0.6, 0.2, -1.3, 0.4, -0.4, 0.1, 0.2};
    env.arm(1.0, start.data());
    const double stop = drive(
        env, start, 3, [](double s) { return -3.0 * s; }, 1.0, 5.0, dt);
    INFO("dt " << dt);
    REQUIRE(stop > 0.0);
    // the first sample a full window after the release
    CHECK_THAT(stop, WithinAbs(1.0 + kStopSpeedWindowS, dt + 1e-9));
    CHECK(env.stop().kind == MotionEnvelope::Kind::kSpeed);
    CHECK(env.stop().joint == 3);
    CHECK_THAT(env.stop().value, WithinAbs(-3.0, 1e-6));
    CHECK(env.stop().limit == kStopSpeedRadS);
    CHECK(std::fabs(-3.0 * (stop - 1.0)) < kStopDisplacementRad);
  }
}

TEST_CASE("a speed just under the limit runs on to the displacement limit",
          "[motion_envelope]") {
  MotionEnvelope env;
  Posture start{};
  env.arm(0.0, start.data());
  const double stop = drive(
      env, start, 1, [](double s) { return 1.9 * s; }, 0.0, 5.0, 0.001);
  REQUIRE(stop > 0.0);
  CHECK(env.stop().kind == MotionEnvelope::Kind::kDisplacement);
  CHECK_THAT(env.maxSpeed(1), WithinAbs(1.9, 1e-6));
}

TEST_CASE("an encoder flickering by one count never trips the speed limit",
          "[motion_envelope]") {
  MotionEnvelope env;
  const Posture start{0.3, 0.6, 0.2, -1.3, 0.4, -0.4, 0.1, 0.2};
  env.arm(0.0, start.data());
  Posture q = start;
  std::uint32_t x = 20261130;
  for (int k = 1; k <= 20000; ++k) {
    for (int j = 0; j < 8; ++j) {
      x ^= x << 13;
      x ^= x >> 17;
      x ^= x << 5;
      q[j] = start[j] + ((x & 1u) ? kCount : 0.0);
    }
    REQUIRE_FALSE(env.update(0.001 * k, q.data()));
  }
  for (int j = 0; j < kStopJoints; ++j) {
    // one count over one window: 0.03 rad/s, where a 1 ms difference
    // would read 1.5 rad/s
    CHECK(env.maxSpeed(j) <= kCount / kStopSpeedWindowS + 1e-9);
    CHECK(env.maxDisplacement(j) <= kCount + 1e-12);
  }
}

TEST_CASE("the speed is taken over at least one window, across missed "
          "samples and repeated stamps",
          "[motion_envelope]") {
  MotionEnvelope env;
  Posture q{};
  env.arm(0.0, q.data());
  // a step of 0.08 rad in one sample: 80 rad/s in a 1 ms difference,
  // 1.6 rad/s over the window; no stop
  for (int k = 1; k <= 10; ++k) REQUIRE_FALSE(env.update(0.001 * k, q.data()));
  q[4] = 0.08;
  for (int k = 11; k <= 200; ++k) {
    REQUIRE_FALSE(env.update(0.001 * k, q.data()));
  }
  CHECK(env.maxSpeed(4) <= 0.08 / kStopSpeedWindowS + 1e-9);
  // a 30 ms gap, then a sample 0.15 rad on: the newest sample at least one
  // window old is used (not a shorter interval), 0.15 rad over 60 ms
  q[4] = 0.08;
  REQUIRE_FALSE(env.update(0.230, q.data()));
  q[4] = 0.23;
  CHECK(env.update(0.260, q.data()));
  CHECK(env.stop().kind == MotionEnvelope::Kind::kSpeed);
  CHECK_THAT(env.stop().value, WithinAbs(0.15 / 0.06, 1e-9));

  // a stamp that does not advance adds no history and divides by nothing
  MotionEnvelope again;
  Posture p{};
  again.arm(1.0, p.data());
  p[0] = 0.01;
  CHECK_FALSE(again.update(1.0, p.data()));
  CHECK_FALSE(again.update(0.5, p.data()));
  CHECK_FALSE(again.stopped());
}

TEST_CASE("a non-finite position ends the run", "[motion_envelope]") {
  MotionEnvelope env;
  Posture q{};
  env.arm(0.0, q.data());
  q[5] = std::numeric_limits<double>::quiet_NaN();
  CHECK(env.update(0.001, q.data()));
  CHECK(env.stop().kind == MotionEnvelope::Kind::kDisplacement);
  CHECK(env.stop().joint == 5);
}

TEST_CASE("the release posture is taken once", "[motion_envelope]") {
  MotionEnvelope env;
  Posture q{};
  q[0] = 0.2;
  env.arm(1.0, q.data());
  q[0] = 0.6;
  env.arm(2.0, q.data());  // ignored
  CHECK(env.anchor(0) == 0.2);
  q[0] = 0.75;  // 0.55 rad from the first posture, 0.15 from the second
  CHECK(env.update(3.0, q.data()));
}

TEST_CASE("one joint can have a tighter displacement limit of its own",
          "[motion_envelope]") {
  // x7_pd's breakaway probe: 5 degrees on the joint under a bias torque,
  // 30 degrees on every floating joint.
  const double tight = 5.0 * M_PI / 180.0;
  const Posture start{0.3, 0.6, 0.2, -1.3, 0.4, -0.4, 0.1, 0.2};
  {
    MotionEnvelope env;
    CHECK(env.displacementLimit(3) == kStopDisplacementRad);
    REQUIRE(env.setJointDisplacementLimit(3, tight));
    CHECK(env.displacementLimit(3) == tight);
    CHECK(env.displacementLimit(4) == kStopDisplacementRad);
    env.arm(0.0, start.data());
    // 0.1 rad/s: far below the speed limit
    const double stop = drive(
        env, start, 3, [](double s) { return -0.1 * s; }, 0.0, 5.0, 0.001);
    REQUIRE(stop > 0.0);
    CHECK_THAT(stop, WithinAbs(tight / 0.1, 0.002));
    CHECK(env.stop().kind == MotionEnvelope::Kind::kDisplacement);
    CHECK(env.stop().joint == 3);
    CHECK(env.stop().limit == tight);
    CHECK(std::fabs(env.stop().value) > tight);
  }
  {
    // the other joints keep the common limit
    MotionEnvelope env;
    REQUIRE(env.setJointDisplacementLimit(3, tight));
    env.arm(0.0, start.data());
    const double stop = drive(
        env, start, 4, [](double s) { return 0.1 * s; }, 0.0, 10.0, 0.001);
    REQUIRE(stop > 0.0);
    CHECK_THAT(stop, WithinAbs(kStopDisplacementRad / 0.1, 0.002));
    CHECK(env.stop().limit == kStopDisplacementRad);
  }
  {
    // refused: after arm(), outside the arm, not positive, not finite
    MotionEnvelope env;
    CHECK_FALSE(env.setJointDisplacementLimit(7, tight));
    CHECK_FALSE(env.setJointDisplacementLimit(-1, tight));
    CHECK_FALSE(env.setJointDisplacementLimit(3, 0.0));
    CHECK_FALSE(env.setJointDisplacementLimit(
        3, std::numeric_limits<double>::quiet_NaN()));
    env.arm(0.0, start.data());
    CHECK_FALSE(env.setJointDisplacementLimit(3, tight));
    CHECK(env.displacementLimit(3) == kStopDisplacementRad);
  }
}
