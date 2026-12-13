#include <catch2/catch_test_macros.hpp>

#include <cmath>
#include <limits>
#include <vector>

#include "rtctrl/model/spline_trajectory.hpp"

using rtctrl::model::SplineTrajectory;
using rtctrl::model::ZVector;

namespace {

using Frames = std::vector<std::vector<double>>;

constexpr double kDt = 0.01;

SplineTrajectory::Options plain() {
  SplineTrajectory::Options o;
  o.smooth_passes = 0;
  o.rest_frames = 0;
  return o;
}

// Two joints at rest at both ends: joint 0 a raised cosine of 0.6 rad over
// the whole motion, joint 1 two periods of a smaller one.
double shape0(double t, double total) {
  return 0.3 * (1.0 - std::cos(2.0 * M_PI * t / total));
}
double rate0(double t, double total) {
  return 0.3 * (2.0 * M_PI / total) * std::sin(2.0 * M_PI * t / total);
}
double acc0(double t, double total) {
  const double w = 2.0 * M_PI / total;
  return 0.3 * w * w * std::cos(2.0 * M_PI * t / total);
}
double shape1(double t, double total) {
  return -0.1 * (1.0 - std::cos(4.0 * M_PI * t / total)) + 0.5;
}

Frames smoothFrames(int n) {
  const double total = kDt * (n - 1);
  Frames f;
  for (int k = 0; k < n; ++k) {
    f.push_back({shape0(kDt * k, total), shape1(kDt * k, total)});
  }
  return f;
}

struct Sample {
  double q[2], dq[2], ddq[2];
};

Sample at(const SplineTrajectory& s, double t) {
  ZVector q(2), dq(2), ddq(2);
  s.sample(t, q.get(), dq.get(), ddq.get());
  return {{q[0], q[1]}, {dq[0], dq[1]}, {ddq[0], ddq[1]}};
}

}  // namespace

TEST_CASE("SplineTrajectory passes through its frames and rests at both ends",
          "[spline_trajectory]") {
  const Frames f = smoothFrames(201);
  const SplineTrajectory s(f, kDt, plain());
  CHECK(s.size() == 2);
  CHECK(s.frames() == 201);
  CHECK(std::fabs(s.duration() - 2.0) < 1e-12);
  for (int k = 0; k <= 200; ++k) {
    const Sample v = at(s, kDt * k);
    REQUIRE(std::fabs(v.q[0] - f[k][0]) < 1e-12);
    REQUIRE(std::fabs(v.q[1] - f[k][1]) < 1e-12);
  }
  // at rest at both ends, to rounding (the ends' rate is an equation of
  // the spline, not a stored value)
  CHECK(std::fabs(at(s, 0.0).dq[0]) < 1e-9);
  CHECK(std::fabs(at(s, 0.0).dq[1]) < 1e-9);
  CHECK(std::fabs(at(s, s.duration()).dq[0]) < 1e-9);
  CHECK(std::fabs(at(s, s.duration()).dq[1]) < 1e-9);
}

TEST_CASE("SplineTrajectory's rate and acceleration are the derivatives of "
          "its own position, and both are continuous",
          "[spline_trajectory]") {
  // frames with a rough, count-like content, so that agreement cannot come
  // from the data being smooth
  Frames f = smoothFrames(101);
  const double count = 2.0 * M_PI / 4096.0;
  for (auto& row : f) {
    for (double& v : row) v = std::round(v / count) * count;
  }
  const SplineTrajectory s(f, kDt, plain());
  const double e = 1e-5;
  double worst_rate = 0.0, worst_acc = 0.0;
  for (int k = 0; k < 1000; ++k) {
    // inside the pieces and right at the frames alike
    const double t = 0.0005 + 0.001 * k;
    const Sample lo = at(s, t - e), mid = at(s, t), hi = at(s, t + e);
    for (int j = 0; j < 2; ++j) {
      worst_rate = std::max(
          worst_rate, std::fabs((hi.q[j] - lo.q[j]) / (2 * e) - mid.dq[j]));
      worst_acc = std::max(
          worst_acc, std::fabs((hi.dq[j] - lo.dq[j]) / (2 * e) - mid.ddq[j]));
    }
  }
  // the acceleration is piecewise linear with slopes up to about 1e4
  // rad/s^3 on this data: the central difference is exact inside a piece
  // and off by at most half the slope's change times e across a frame
  CHECK(worst_rate < 1e-6);
  CHECK(worst_acc < 0.2);
  // continuity at every frame: the two sides, 2 ns apart, meet (the
  // position moves by the rate times that, at most 2e-9 rad here)
  for (int k = 1; k < 100; ++k) {
    const double t = kDt * k;
    const Sample lo = at(s, t - 1e-9), hi = at(s, t + 1e-9);
    const Sample mid = at(s, t);
    for (int j = 0; j < 2; ++j) {
      REQUIRE(std::fabs(hi.q[j] - lo.q[j] - 2e-9 * mid.dq[j]) < 1e-12);
      REQUIRE(std::fabs(hi.dq[j] - lo.dq[j]) < 1e-6);
      REQUIRE(std::fabs(hi.ddq[j] - lo.ddq[j]) < 1e-3);
    }
  }
}

TEST_CASE("SplineTrajectory reproduces a smooth motion's rate and "
          "acceleration from its frames",
          "[spline_trajectory]") {
  const int n = 201;
  const double total = kDt * (n - 1);
  const SplineTrajectory s(smoothFrames(n), kDt, plain());
  double worst_q = 0.0, worst_dq = 0.0, worst_ddq = 0.0;
  for (int k = 0; k <= 2000; ++k) {
    const double t = 0.001 * k;
    const Sample v = at(s, t);
    worst_q = std::max(worst_q, std::fabs(v.q[0] - shape0(t, total)));
    worst_dq = std::max(worst_dq, std::fabs(v.dq[0] - rate0(t, total)));
    worst_ddq = std::max(worst_ddq, std::fabs(v.ddq[0] - acc0(t, total)));
  }
  // peaks: 0.6 rad, 0.94 rad/s, 2.96 rad/s^2
  CHECK(worst_q < 1e-7);
  CHECK(worst_dq < 1e-4);
  // the spline rests at both ends with whatever acceleration the frames
  // imply; the motion's own is 2.96 there too
  CHECK(worst_ddq < 0.02);
}

TEST_CASE("SplineTrajectory played faster: the same path, the rate and the "
          "acceleration scaled",
          "[spline_trajectory]") {
  const Frames f = smoothFrames(201);
  const SplineTrajectory once(f, kDt, plain());
  SplineTrajectory::Options o = plain();
  o.speed = 2.5;
  const SplineTrajectory fast(f, kDt, o);
  CHECK(std::fabs(fast.duration() - once.duration() / 2.5) < 1e-12);
  for (int k = 0; k <= 800; ++k) {
    const double t = 0.001 * k;
    const Sample a = at(fast, t), b = at(once, 2.5 * t);
    for (int j = 0; j < 2; ++j) {
      REQUIRE(std::fabs(a.q[j] - b.q[j]) < 1e-12);
      REQUIRE(std::fabs(a.dq[j] - 2.5 * b.dq[j]) < 1e-10);
      REQUIRE(std::fabs(a.ddq[j] - 6.25 * b.ddq[j]) < 1e-9);
    }
  }
}

TEST_CASE("SplineTrajectory outside its duration: the end frames, at rest",
          "[spline_trajectory]") {
  // a motion that ends away from where it starts
  Frames f;
  for (int k = 0; k <= 50; ++k) {
    const double u = k / 50.0;
    const double step = u * u * (3.0 - 2.0 * u);
    f.push_back({0.4 * step, 0.5 - 0.1 * step});
  }
  REQUIRE(f.back()[0] != f.front()[0]);
  const SplineTrajectory s(f, kDt, plain());
  for (double t : {-1.0, -1e-9}) {
    const Sample v = at(s, t);
    CHECK(v.q[0] == f.front()[0]);
    CHECK(v.q[1] == f.front()[1]);
    CHECK(v.dq[0] == 0.0);
    CHECK(v.ddq[0] == 0.0);
  }
  for (double t : {s.duration() + 1e-9, 99.0}) {
    const Sample v = at(s, t);
    CHECK(v.q[0] == f.back()[0]);
    CHECK(v.q[1] == f.back()[1]);
    CHECK(v.dq[1] == 0.0);
    CHECK(v.ddq[1] == 0.0);
  }
  // position alone may be asked for
  ZVector q(2);
  s.sample(0.25, q.get());
  CHECK(q[0] == at(s, 0.25).q[0]);
  // a wrong width is refused
  ZVector wide(3);
  CHECK_THROWS(s.sample(0.25, wide.get()));
  CHECK_THROWS(s.sample(0.25, q.get(), wide.get()));
  CHECK_THROWS(s.sample(0.25, q.get(), nullptr, wide.get()));
}

TEST_CASE("SplineTrajectory's smoothing: rest stays rest, a ramp stays a "
          "ramp, count noise shrinks",
          "[spline_trajectory]") {
  SplineTrajectory::Options o;  // window 5, three passes
  o.rest_frames = 0;
  // at rest: untouched, ends included
  {
    const Frames f(40, std::vector<double>{0.7});
    const SplineTrajectory s(f, kDt, o);
    for (std::size_t k = 0; k < 40; ++k) REQUIRE(s.knot(0, k) == 0.7);
  }
  // a ramp between two rests: unchanged away from its corners
  {
    Frames f;
    for (int k = 0; k < 100; ++k) {
      f.push_back({0.01 * std::clamp(k - 20, 0, 50)});
    }
    const SplineTrajectory s(f, kDt, o);
    for (std::size_t k = 0; k < 100; ++k) {
      const bool near_corner = (k > 13 && k < 27) || (k > 63 && k < 77);
      if (!near_corner) REQUIRE(std::fabs(s.knot(0, k) - f[k][0]) < 1e-12);
    }
    CHECK(s.knot(0, 0) == 0.0);
    CHECK(s.knot(0, 99) == 0.5);
  }
  // a slow motion read in whole counts: the acceleration the spline takes
  // from the smoothed frames is a small fraction of the raw frames'
  {
    const int n = 301;
    const double total = kDt * (n - 1);
    const double count = 2.0 * M_PI / 4096.0;
    Frames f;
    for (int k = 0; k < n; ++k) {
      f.push_back({std::round(shape0(kDt * k, total) / count) * count});
    }
    const SplineTrajectory raw(f, kDt, plain());
    const SplineTrajectory smooth(f, kDt, o);
    double worst_raw = 0.0, worst_smooth = 0.0, worst_q = 0.0;
    for (int k = 100; k <= 2900; ++k) {
      const double t = 0.001 * k;
      ZVector q(1), dq(1), ddq(1);
      raw.sample(t, q.get(), dq.get(), ddq.get());
      worst_raw = std::max(worst_raw, std::fabs(ddq[0] - acc0(t, total)));
      smooth.sample(t, q.get(), dq.get(), ddq.get());
      worst_smooth =
          std::max(worst_smooth, std::fabs(ddq[0] - acc0(t, total)));
      worst_q = std::max(worst_q, std::fabs(q[0] - shape0(t, total)));
    }
    // one count over one frame, twice differentiated, is 15 rad/s^2
    CHECK(worst_raw > 5.0);
    CHECK(worst_smooth < 1.0);
    CHECK(worst_smooth < 0.1 * worst_raw);
    CHECK(worst_q < count);
  }
}

TEST_CASE("SplineTrajectory refuses what it cannot follow",
          "[spline_trajectory]") {
  const Frames good = smoothFrames(10);
  const SplineTrajectory::Options o;
  const double nan = std::nan("");
  const double inf = std::numeric_limits<double>::infinity();
  CHECK_NOTHROW(SplineTrajectory(good, kDt, o));
  CHECK_NOTHROW(SplineTrajectory(Frames(good.begin(), good.begin() + 2), kDt,
                                 o));
  CHECK_THROWS(SplineTrajectory(Frames(good.begin(), good.begin() + 1), kDt,
                                o));
  CHECK_THROWS(SplineTrajectory(Frames{}, kDt, o));
  CHECK_THROWS(SplineTrajectory(Frames{{}, {}}, kDt, o));
  for (double dt : {0.0, -0.01, nan, inf}) {
    CHECK_THROWS(SplineTrajectory(good, dt, o));
  }
  {
    Frames ragged = good;
    ragged[4].push_back(0.0);
    CHECK_THROWS(SplineTrajectory(ragged, kDt, o));
  }
  for (double bad : {nan, inf, -inf}) {
    Frames f = good;
    f[7][1] = bad;
    CHECK_THROWS(SplineTrajectory(f, kDt, o));
  }
  for (double speed : {0.0, -1.0, nan, inf}) {
    SplineTrajectory::Options b = o;
    b.speed = speed;
    CHECK_THROWS(SplineTrajectory(good, kDt, b));
  }
  for (int window : {0, -3, 2, 4}) {
    SplineTrajectory::Options b = o;
    b.smooth_window = window;
    CHECK_THROWS(SplineTrajectory(good, kDt, b));
  }
  {
    SplineTrajectory::Options b = o;
    b.smooth_passes = -1;
    CHECK_THROWS(SplineTrajectory(good, kDt, b));
  }
  {
    SplineTrajectory::Options b = o;
    b.rest_frames = -1;
    CHECK_THROWS(SplineTrajectory(good, kDt, b));
    b.rest_frames = 0;
    CHECK_NOTHROW(SplineTrajectory(good, kDt, b));
  }
}

TEST_CASE("SplineTrajectory wants evenly spaced frames",
          "[spline_trajectory]") {
  CHECK(std::fabs(SplineTrajectory::evenSpacing({0.0, 0.01, 0.02, 0.03}) -
                  0.01) < 1e-15);
  CHECK(std::fabs(SplineTrajectory::evenSpacing({0.0, 0.5}) - 0.5) < 1e-15);
  CHECK_THROWS(SplineTrajectory::evenSpacing({0.0}));
  CHECK_THROWS(SplineTrajectory::evenSpacing({}));
  CHECK_THROWS(SplineTrajectory::evenSpacing({0.0, 0.01, 0.03}));
  CHECK_THROWS(SplineTrajectory::evenSpacing({0.0, 0.02, 0.03, 0.04}));
  CHECK_THROWS(
      SplineTrajectory::evenSpacing({0.0, 0.01, std::nan(""), 0.03}));
  // a first frame held twice as long, as ZvsTrajectory's own test writes
  CHECK_THROWS(SplineTrajectory::evenSpacing({0.0, 0.02, 0.03, 0.04, 0.05}));
}

TEST_CASE("SplineTrajectory's rests: a recording that begins and ends in "
          "motion leaves and reaches its end postures from rest",
          "[spline_trajectory]") {
  // a constant-speed ramp, in whole counts, cut off in full motion at both
  // ends: 0.3 rad/s
  const double count = 2.0 * M_PI / 4096.0;
  Frames f;
  for (int k = 0; k <= 200; ++k) {
    f.push_back({std::round(0.003 * k / count) * count, 0.25});
  }
  SplineTrajectory::Options o;  // the defaults: 20 rest frames
  REQUIRE(o.rest_frames == 20);
  const SplineTrajectory s(f, kDt, o);
  CHECK(s.restFrames() == 20);
  CHECK(s.frames() == 201 + 40);
  CHECK(std::fabs(s.duration() - 2.4) < 1e-12);
  // the end postures are the recording's own, and the motion is at rest
  // there with next to no acceleration
  for (const double t : {0.0, s.duration()}) {
    const Sample v = at(s, t);
    CHECK(v.q[0] == (t == 0.0 ? f.front()[0] : f.back()[0]));
    CHECK(std::fabs(v.dq[0]) < 1e-9);
    CHECK(std::fabs(v.ddq[0]) < 1e-6);
    CHECK(v.q[1] == 0.25);
  }
  // nothing moves in the first 0.05 s (the smoothing reaches 6 frames
  // ahead of the onset at 0.2 s, and the spline's ripple before that fades
  // by 0.27 a frame); the onset is spread by the smoothing: the
  // acceleration stays far below the 30 rad/s^2 that reaching 0.3 rad/s
  // within one frame would take
  double worst_acc = 0.0, worst_rate = 0.0;
  for (int k = 0; k <= 2400; ++k) {
    const Sample v = at(s, 0.001 * k);
    if (k <= 50) REQUIRE(std::fabs(v.q[0] - f.front()[0]) < 1e-9);
    worst_acc = std::max(worst_acc, std::fabs(v.ddq[0]));
    worst_rate = std::max(worst_rate, std::fabs(v.dq[0]));
  }
  CHECK(worst_acc < 8.0);
  CHECK(worst_rate < 0.35);
  CHECK(worst_rate > 0.29);
  // away from the ends the motion is the recording's, 0.2 s later
  SplineTrajectory::Options none = o;
  none.rest_frames = 0;
  const SplineTrajectory bare(f, kDt, none);
  for (std::size_t k = 30; k <= 170; ++k) {
    REQUIRE(s.knot(0, k + 20) == bare.knot(0, k));
  }
  // without the rests the spline's end condition (zero rate) meets a
  // recording in motion head-on: that is what the rests are for
  CHECK(std::fabs(at(bare, 0.0).ddq[0]) > 10.0);
}
