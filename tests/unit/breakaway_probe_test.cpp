// x7_pd's breakaway probe (apps/gravity/breakaway_probe.hpp): the entry
// condition, the staircase, the onset and every other end.
#include <catch2/catch_test_macros.hpp>
#include <catch2/matchers/catch_matchers_floating_point.hpp>

#include <array>
#include <cmath>
#include <cstdint>
#include <functional>
#include <limits>

#include "gravity/breakaway_probe.hpp"

using Catch::Matchers::WithinAbs;
using x7::gravity::BreakawayProbe;
using x7::gravity::kEncoderCountRad;
using x7::gravity::kProbeCeilingNm;
using x7::gravity::kProbeJoints;
using x7::gravity::kProbeStepNm;
using x7::gravity::kProbeStepS;
using x7::gravity::kProbeStillDeadlineS;
using x7::gravity::kProbeStillWindowS;
using State = x7::gravity::BreakawayProbe::State;

namespace {

constexpr int kElbow = 3;
constexpr double kDt = 0.001;
constexpr double kCount = kEncoderCountRad;
using Posture = std::array<double, 8>;
const Posture kStart{-0.4, 0.3, 0.0, -1.5, 1.4, -0.4, -0.2, 0.0};

// Feeds the probe one sample per kDt from t0 (exclusive) to t1 with the
// posture `at(t)`; returns the time of the first sample at which the probe
// had finished, or -1. `biases` (optional) receives every returned bias.
double feed(BreakawayProbe& probe, double t0, double t1,
            const std::function<Posture(double)>& at, double dt = kDt,
            double* max_bias = nullptr) {
  const long n = std::lround((t1 - t0) / dt);
  for (long k = 1; k <= n; ++k) {
    const double t = t0 + k * dt;
    const Posture q = at(t);
    const double bias = probe.update(t, q.data());
    if (max_bias != nullptr && std::fabs(bias) > std::fabs(*max_bias)) {
      *max_bias = bias;
    }
    if (probe.finished()) return t;
  }
  return -1.0;
}

Posture still(double) { return kStart; }

// The arm still from t = 0: the staircase begins at kProbeStillWindowS.
void startStill(BreakawayProbe& probe, int sign = 1) {
  probe.start(0.0, kElbow, sign, kStart.data());
  REQUIRE(feed(probe, 0.0, kProbeStillWindowS, still) < 0.0);
  REQUIRE(probe.state() == State::kRamping);
  REQUIRE_THAT(probe.result().t_ramp, WithinAbs(kProbeStillWindowS, 1e-9));
}

}  // namespace

TEST_CASE("the probe's constants: 0.025 Nm every 0.5 s up to 0.6 Nm unless "
          "the run says otherwise, never above 2.0 Nm, after 2 s of an arm "
          "still within 2 counts",
          "[breakaway_probe]") {
  CHECK(kProbeStepNm == 0.025);
  CHECK(kProbeStepS == 0.5);
  CHECK(kProbeCeilingNm == 0.6);
  CHECK(x7::gravity::kProbeMaxCeilingNm == 2.0);
  CHECK(BreakawayProbe().params().ceiling_nm == 0.6);
  CHECK(kProbeStillWindowS == 2.0);
  CHECK(x7::gravity::kProbeStillCounts == 2);
  CHECK(kProbeStillDeadlineS == 8.0);
  CHECK(x7::gravity::kProbeOnsetCounts == 3);
  CHECK(x7::gravity::kProbeOnsetSustainS == 0.005);
  CHECK(x7::gravity::kProbeOtherCounts == 6);
  CHECK_THAT(x7::gravity::kProbeExcursionRad, WithinAbs(0.0872665, 1e-6));
  CHECK(kProbeJoints == 7);
  CHECK_THAT(kEncoderCountRad, WithinAbs(0.00153398, 1e-8));
}

TEST_CASE("an idle probe adds nothing, and a bad start is ignored",
          "[breakaway_probe]") {
  BreakawayProbe probe;
  CHECK(probe.update(0.0, kStart.data()) == 0.0);
  CHECK(probe.state() == State::kIdle);
  CHECK_FALSE(probe.running());
  CHECK_FALSE(probe.finished());
  probe.start(0.0, 7, 1, kStart.data());   // the gripper
  probe.start(0.0, -1, 1, kStart.data());
  probe.start(0.0, kElbow, 0, kStart.data());
  probe.start(0.0, kElbow, 2, kStart.data());
  CHECK(probe.state() == State::kIdle);
  probe.abort(1.0);  // nothing to abort
  CHECK(probe.state() == State::kIdle);
  probe.start(0.0, kElbow, -1, kStart.data());
  CHECK(probe.state() == State::kSettling);
  probe.start(1.0, 2, 1, kStart.data());  // once only
  CHECK(probe.result().joint == kElbow);
  CHECK(probe.result().sign == -1);
}

TEST_CASE("the staircase starts after the still window and climbs one step "
          "per half second",
          "[breakaway_probe]") {
  for (int sign : {1, -1}) {
    BreakawayProbe probe;
    probe.start(0.0, kElbow, sign, kStart.data());
    // no bias while settling
    for (int k = 1; k < 2000; ++k) {
      REQUIRE(probe.update(k * kDt, kStart.data()) == 0.0);
      REQUIRE(probe.state() == State::kSettling);
    }
    // the sample that completes the window starts level 1
    CHECK(probe.update(2.0, kStart.data()) == sign * kProbeStepNm);
    CHECK(probe.state() == State::kRamping);
    CHECK(probe.result().q_still[kElbow] == kStart[kElbow]);
    // level k from (k-1) to k steps after the start of the staircase (24
    // levels to the default ceiling)
    for (int k = 1; k <= 24; ++k) {
      const double t_in = 2.0 + (k - 1) * kProbeStepS + 0.25;
      double bias = 0.0;
      for (double t = t_in - 0.25 + kDt; t <= t_in + 1e-9; t += kDt) {
        bias = probe.update(t, kStart.data());
      }
      INFO("level " << k);
      REQUIRE(probe.level() == k);
      REQUIRE_THAT(bias, WithinAbs(sign * k * kProbeStepNm, 1e-12));
      // on to the end of the level but one sample
      for (double t = t_in + kDt; t < 2.0 + k * kProbeStepS - 1e-9;
           t += kDt) {
        bias = probe.update(t, kStart.data());
      }
      REQUIRE_THAT(bias, WithinAbs(sign * k * kProbeStepNm, 1e-12));
    }
  }
}

TEST_CASE("no motion up to the run's ceiling is a one-sided bound",
          "[breakaway_probe]") {
  struct Run {
    double ceiling;
    int levels;
  };
  // the default, a lower one, and the maximum
  for (const Run& run : {Run{0.6, 24}, Run{0.3, 12}, Run{1.0, 40},
                         Run{2.0, 80}}) {
    BreakawayProbe::Params params;
    params.ceiling_nm = run.ceiling;
    BreakawayProbe probe{params};
    REQUIRE(probe.params().ceiling_nm == run.ceiling);
    startStill(probe);
    double max_bias = 0.0;
    const double end = feed(probe, 2.0, 50.0, still, kDt, &max_bias);
    INFO("ceiling " << run.ceiling);
    // half a second per level after the staircase began at 2 s
    CHECK_THAT(end, WithinAbs(2.0 + run.levels * kProbeStepS, 2 * kDt));
    CHECK(probe.state() == State::kCeiling);
    CHECK(probe.result().steps_held == run.levels);
    CHECK_THAT(probe.result().undetected_nm, WithinAbs(run.ceiling, 1e-12));
    CHECK(probe.result().detected_nm == 0.0);
    CHECK_THAT(max_bias, WithinAbs(run.ceiling, 1e-12));
    // removed, and it stays removed
    CHECK(probe.bias() == 0.0);
    CHECK(probe.update(end + kDt, kStart.data()) == 0.0);
    CHECK(probe.finished());
  }
  // a default-constructed probe runs to the default ceiling
  BreakawayProbe probe;
  startStill(probe);
  double max_bias = 0.0;
  CHECK_THAT(feed(probe, 2.0, 40.0, still, kDt, &max_bias),
             WithinAbs(14.0, 2 * kDt));
  CHECK_THAT(max_bias, WithinAbs(kProbeCeilingNm, 1e-12));
}

TEST_CASE("the bias never exceeds the run's ceiling, at any allowed "
          "ceiling",
          "[breakaway_probe]") {
  // Found by the sim acceptance: 24 * 0.025 is 0.6000000000000001, which a
  // controller limited to 0.6 Nm refuses. Every ceiling from 1 to 80 steps,
  // written as a decimal the way an operator would give it.
  for (int steps = 1; steps <= 80; ++steps) {
    const double ceiling = std::round(steps * 25.0) / 1000.0;
    REQUIRE(x7::gravity::probeCeilingValid(ceiling));
    BreakawayProbe::Params params;
    params.ceiling_nm = ceiling;
    BreakawayProbe probe{params};
    startStill(probe);
    double max_bias = 0.0;
    const double end = feed(probe, 2.0, 2.0 + steps * kProbeStepS + 1.0,
                            still, 0.01, &max_bias);
    INFO("ceiling " << ceiling);
    REQUIRE(end > 0.0);
    CHECK(probe.state() == State::kCeiling);
    CHECK(probe.result().steps_held == steps);
    CHECK(max_bias <= ceiling);                       // exactly, no epsilon
    CHECK_THAT(max_bias, WithinAbs(ceiling, 1e-12));  // and it was reached
    CHECK_THAT(probe.result().undetected_nm, WithinAbs(ceiling, 1e-12));
  }
}

TEST_CASE("a run's ceiling is a whole number of steps up to 2.0 Nm; a "
          "request above that is capped at it",
          "[breakaway_probe]") {
  using x7::gravity::kProbeMaxCeilingNm;
  using x7::gravity::probeCeilingCapped;
  using x7::gravity::probeCeilingValid;
  using x7::gravity::probeCeilingWellFormed;
  // the owner's ladder, and the ends of the range
  for (double ok : {0.025, 0.3, 0.6, 0.8, 1.0, 1.2, 1.4, 1.6, 1.8, 2.0}) {
    INFO("ceiling " << ok);
    CHECK(probeCeilingWellFormed(ok));
    CHECK(probeCeilingValid(ok));
    bool capped = true;
    CHECK(probeCeilingCapped(ok, &capped) == ok);
    CHECK_FALSE(capped);
  }
  // well formed but above the maximum: capped at it, and said so
  for (double over : {2.025, 2.2, 2.5, 3.0, 10.0}) {
    INFO("ceiling " << over);
    CHECK(probeCeilingWellFormed(over));
    CHECK_FALSE(probeCeilingValid(over));
    bool capped = false;
    CHECK(probeCeilingCapped(over, &capped) == kProbeMaxCeilingNm);
    CHECK(capped);
    CHECK(probeCeilingCapped(over, nullptr) == kProbeMaxCeilingNm);
    // a probe handed the uncapped value never climbs past the maximum: it
    // falls back to the default
    BreakawayProbe::Params params;
    params.ceiling_nm = over;
    CHECK(BreakawayProbe{params}.params().ceiling_nm == kProbeCeilingNm);
  }
  const double nan = std::numeric_limits<double>::quiet_NaN();
  const double inf = std::numeric_limits<double>::infinity();
  // not well formed: no ceiling at all (the app refuses these)
  for (double bad : {0.0, -0.6, 0.01, 0.61, 0.6125, 2.51, nan, inf, -inf}) {
    INFO("ceiling " << bad);
    CHECK_FALSE(probeCeilingWellFormed(bad));
    CHECK_FALSE(probeCeilingValid(bad));
    BreakawayProbe::Params params;
    params.ceiling_nm = bad;
    CHECK(BreakawayProbe{params}.params().ceiling_nm == kProbeCeilingNm);
  }
}

TEST_CASE("a sustained displacement in the bias direction ends the probe "
          "with the interval it happened in",
          "[breakaway_probe]") {
  for (int sign : {1, -1}) {
    BreakawayProbe probe;
    startStill(probe, sign);
    // level 7 runs from 5.0 to 5.5 s; the joint goes 3 counts at 5.2 s
    const double t_move = 5.2;
    const auto at = [&](double t) {
      Posture q = kStart;
      if (t >= t_move - 1e-9) q[kElbow] += sign * 3 * kCount;
      return q;
    };
    const double end = feed(probe, 2.0, 30.0, at);
    INFO("sign " << sign);
    // sustained for 5 ms from its first sample
    CHECK_THAT(end, WithinAbs(t_move + 0.005, kDt + 1e-9));
    CHECK(probe.state() == State::kOnset);
    CHECK(probe.result().steps_held == 6);
    CHECK_THAT(probe.result().undetected_nm, WithinAbs(0.150, 1e-12));
    CHECK_THAT(probe.result().detected_nm, WithinAbs(0.175, 1e-12));
    CHECK_THAT(probe.result().t_onset, WithinAbs(t_move, kDt + 1e-9));
    CHECK(probe.bias() == 0.0);
    // what the joint does afterwards is recorded along the bias direction
    Posture q = kStart;
    q[kElbow] += sign * 20 * kCount;
    CHECK(probe.update(end + kDt, q.data()) == 0.0);
    q[kElbow] = kStart[kElbow] + sign * 5 * kCount;
    CHECK(probe.update(end + 2 * kDt, q.data()) == 0.0);
    CHECK_THAT(probe.result().peak_after_rad, WithinAbs(20 * kCount, 1e-12));
  }
}

TEST_CASE("one count of flicker neither delays the start nor reads as an "
          "onset, and two counts do not either",
          "[breakaway_probe]") {
  BreakawayProbe probe;
  probe.start(0.0, kElbow, 1, kStart.data());
  std::uint32_t x = 20261201;
  const auto flicker = [&](double) {
    Posture q = kStart;
    for (int j = 0; j < 8; ++j) {
      x ^= x << 13;
      x ^= x >> 17;
      x ^= x << 5;
      q[j] += (x & 1u) ? kCount : 0.0;
    }
    return q;
  };
  CHECK(feed(probe, 0.0, 2.0, flicker) < 0.0);
  CHECK(probe.state() == State::kRamping);
  // the still position is the middle of the band
  CHECK_THAT(probe.result().q_still[kElbow],
             WithinAbs(kStart[kElbow] + 0.5 * kCount, 1e-12));
  // two counts from the start (1.5 from the middle of the band) for good
  const auto two = [&](double) {
    Posture q = kStart;
    q[kElbow] += 2 * kCount;
    return q;
  };
  CHECK(feed(probe, 2.0, 4.0, two) < 0.0);
  CHECK(probe.state() == State::kRamping);
}

TEST_CASE("a displacement shorter than the sustain time is not an onset",
          "[breakaway_probe]") {
  BreakawayProbe probe;
  startStill(probe);
  const auto blip = [&](double t) {
    Posture q = kStart;
    if (t >= 3.0 - 1e-9 && t < 3.004 - 1e-9) q[kElbow] += 4 * kCount;
    return q;
  };
  CHECK(feed(probe, 2.0, 4.0, blip) < 0.0);
  CHECK(probe.state() == State::kRamping);
  // and a second, long one is counted from its own first sample
  const auto step = [&](double t) {
    Posture q = kStart;
    if (t >= 4.1 - 1e-9) q[kElbow] += 4 * kCount;
    return q;
  };
  const double end = feed(probe, 4.0, 6.0, step);
  CHECK_THAT(end, WithinAbs(4.105, kDt + 1e-9));
  CHECK_THAT(probe.result().t_onset, WithinAbs(4.1, kDt + 1e-9));
}

TEST_CASE("an onset that begins at the end of a level belongs to that level",
          "[breakaway_probe]") {
  BreakawayProbe probe;
  startStill(probe);
  // level 3 ends at 3.5 s; the motion's first sample is 2 ms before
  const auto at = [&](double t) {
    Posture q = kStart;
    if (t >= 3.498 - 1e-9) q[kElbow] += 5 * kCount;
    return q;
  };
  const double end = feed(probe, 2.0, 6.0, at);
  CHECK(end > 3.5);
  CHECK(probe.state() == State::kOnset);
  CHECK(probe.result().steps_held == 2);
  CHECK_THAT(probe.result().undetected_nm, WithinAbs(0.050, 1e-12));
  CHECK_THAT(probe.result().detected_nm, WithinAbs(0.075, 1e-12));
}

TEST_CASE("the arm must be still for one unbroken window before the "
          "staircase",
          "[breakaway_probe]") {
  SECTION("a joint settling late restarts the window") {
    BreakawayProbe probe;
    probe.start(0.0, kElbow, 1, kStart.data());
    // the base turns 5 counts at 1.2 s, then stays
    const auto at = [&](double t) {
      Posture q = kStart;
      if (t >= 1.2 - 1e-9) q[0] += 5 * kCount;
      return q;
    };
    CHECK(feed(probe, 0.0, 3.19, at) < 0.0);
    CHECK(probe.state() == State::kSettling);
    CHECK(feed(probe, 3.19, 3.21, at) < 0.0);
    CHECK(probe.state() == State::kRamping);
    CHECK_THAT(probe.result().t_ramp, WithinAbs(3.2, 2 * kDt));
    CHECK_THAT(probe.result().q_still[0],
               WithinAbs(kStart[0] + 5 * kCount, 1e-12));
  }
  SECTION("a forearm that keeps turning: the probe never starts") {
    BreakawayProbe probe;
    probe.start(0.0, kElbow, 1, kStart.data());
    double max_bias = 0.0;
    // 0.01 rad/s: 13 counts in 2 s
    const auto at = [&](double t) {
      Posture q = kStart;
      q[4] += 0.01 * t;
      return q;
    };
    const double end = feed(probe, 0.0, 20.0, at, kDt, &max_bias);
    CHECK_THAT(end, WithinAbs(kProbeStillDeadlineS, 2 * kDt));
    CHECK(probe.state() == State::kNotStill);
    CHECK(max_bias == 0.0);
    CHECK(probe.result().t_ramp == -1.0);
    CHECK(probe.result().steps_held == 0);
    // no still position was taken, so no aftermath is measured from one
    Posture q = kStart;
    q[kElbow] += 0.3;
    CHECK(probe.update(end + kDt, q.data()) == 0.0);
    CHECK(probe.result().peak_after_rad == 0.0);
  }
  SECTION("still just before the deadline is still in time") {
    BreakawayProbe probe;
    probe.start(0.0, kElbow, 1, kStart.data());
    // 0.01 rad/s until 5.9 s, as an encoder reports it: whole counts
    const auto at = [&](double t) {
      Posture q = kStart;
      q[4] += std::round(0.01 * std::min(t, 5.9) / kCount) * kCount;
      return q;
    };
    CHECK(feed(probe, 0.0, 8.5, at) < 0.0);
    CHECK(probe.state() == State::kRamping);
    // The band is whole counts: the window restarts at every third count
    // (a band of 3 is over the 2 allowed), last at count 36 (the joint
    // stops at count 38, 59 mrad), whose first sample is the one at which
    // the motion has passed 35.5 counts.
    const double t_36 = 35.5 * kCount / 0.01;
    CHECK_THAT(probe.result().t_ramp,
               WithinAbs(t_36 + kProbeStillWindowS, kDt + 1e-9));
    CHECK(probe.result().t_ramp < kProbeStillDeadlineS);
    CHECK_THAT(probe.result().q_still[4],
               WithinAbs(kStart[4] + 37 * kCount, 1e-12));
  }
}

TEST_CASE("a displacement against the bias ends the probe without a "
          "measurement",
          "[breakaway_probe]") {
  BreakawayProbe probe;
  startStill(probe, 1);
  const auto at = [&](double t) {
    Posture q = kStart;
    if (t >= 4.3 - 1e-9) q[kElbow] -= 4 * kCount;
    return q;
  };
  const double end = feed(probe, 2.0, 10.0, at);
  CHECK_THAT(end, WithinAbs(4.305, kDt + 1e-9));
  CHECK(probe.state() == State::kReverse);
  CHECK(probe.result().detected_nm == 0.0);
  CHECK(probe.result().steps_held == 4);  // level 5 was running
  CHECK(probe.bias() == 0.0);
}

TEST_CASE("another joint leaving its still position ends the probe without "
          "a measurement",
          "[breakaway_probe]") {
  // (the upper-arm twist, joint 2, has a limit of its own near zero: the
  // [twist] cases below)
  for (int other : {0, 1, 4, 5, 6}) {
    BreakawayProbe probe;
    startStill(probe);
    // six counts are inside, seven are not
    const auto six = [&](double t) {
      Posture q = kStart;
      if (t >= 3.0) q[other] += 6 * kCount;
      return q;
    };
    CHECK(feed(probe, 2.0, 3.6, six) < 0.0);
    const auto seven = [&](double) {
      Posture q = kStart;
      q[other] -= 7 * kCount;
      return q;
    };
    const double end = feed(probe, 3.6, 5.0, seven);
    INFO("joint " << other);
    CHECK_THAT(end, WithinAbs(3.601, 1e-9));
    CHECK(probe.state() == State::kOtherMoved);
    CHECK(probe.result().other_joint == other);
    CHECK(probe.result().detected_nm == 0.0);
    CHECK(probe.bias() == 0.0);
  }
  // the gripper is not an arm joint
  BreakawayProbe probe;
  startStill(probe);
  const auto grip = [&](double) {
    Posture q = kStart;
    q[7] += 1.0;
    return q;
  };
  CHECK(feed(probe, 2.0, 4.0, grip) < 0.0);
  CHECK(probe.state() == State::kRamping);
}

TEST_CASE("abort() removes the bias and is not a measurement",
          "[breakaway_probe]") {
  BreakawayProbe probe;
  startStill(probe);
  CHECK(feed(probe, 2.0, 4.2, still) < 0.0);
  CHECK(probe.level() == 5);
  CHECK(probe.bias() == 5 * kProbeStepNm);
  probe.abort(4.2);
  CHECK(probe.state() == State::kAborted);
  CHECK(probe.bias() == 0.0);
  CHECK(probe.result().steps_held == 4);
  CHECK_THAT(probe.result().t_end, WithinAbs(4.2, 1e-12));
  CHECK(probe.update(4.201, kStart.data()) == 0.0);
  probe.abort(5.0);  // already ended: unchanged
  CHECK_THAT(probe.result().t_end, WithinAbs(4.2, 1e-12));
  // while settling too
  BreakawayProbe early;
  early.start(0.0, kElbow, 1, kStart.data());
  early.abort(0.5);
  CHECK(early.state() == State::kAborted);
  CHECK(early.result().steps_held == 0);
}

TEST_CASE("a position that is not finite never starts or continues a "
          "staircase",
          "[breakaway_probe]") {
  const double nan = std::numeric_limits<double>::quiet_NaN();
  SECTION("while settling: not still") {
    BreakawayProbe probe;
    probe.start(0.0, kElbow, 1, kStart.data());
    const auto at = [&](double t) {
      Posture q = kStart;
      if (t < 1.0) q[2] = nan;
      return q;
    };
    CHECK(feed(probe, 0.0, 2.9, at) < 0.0);
    CHECK(probe.state() == State::kSettling);
    CHECK(feed(probe, 2.9, 3.1, at) < 0.0);
    CHECK(probe.state() == State::kRamping);
    CHECK(std::isfinite(probe.result().q_still[2]));
  }
  SECTION("the probed joint: aborted") {
    BreakawayProbe probe;
    startStill(probe);
    Posture q = kStart;
    q[kElbow] = nan;
    CHECK(probe.update(2.001, q.data()) == 0.0);
    CHECK(probe.state() == State::kAborted);
  }
  SECTION("another joint: it moved") {
    BreakawayProbe probe;
    startStill(probe);
    Posture q = kStart;
    q[5] = nan;
    CHECK(probe.update(2.001, q.data()) == 0.0);
    CHECK(probe.state() == State::kOtherMoved);
    CHECK(probe.result().other_joint == 5);
  }
}

TEST_CASE("the probe's times are measured, so a slower loop sees the same "
          "staircase",
          "[breakaway_probe]") {
  BreakawayProbe probe;
  probe.start(0.0, kElbow, 1, kStart.data());
  const double dt = 0.01;
  CHECK(feed(probe, 0.0, 2.0, still, dt) < 0.0);
  CHECK(probe.state() == State::kRamping);
  const auto at = [&](double t) {
    Posture q = kStart;
    if (t >= 5.2 - 1e-9) q[kElbow] += 3 * kCount;
    return q;
  };
  const double end = feed(probe, 2.0, 10.0, at, dt);
  // the first sample 5 ms or more after the motion's first one
  CHECK_THAT(end, WithinAbs(5.21, 1e-9));
  CHECK(probe.result().steps_held == 6);
  CHECK_THAT(probe.result().detected_nm, WithinAbs(0.175, 1e-12));
}

TEST_CASE("a displacement still unconfirmed when the staircase ends is "
          "kept: the run is inconclusive, not a ceiling",
          "[breakaway_probe]") {
  // Gate-2 follow-up review: a three-count displacement that began 2 ms
  // before the last level's dwell expired ended as "ceiling", the outcome
  // that lets an operator choose a higher ceiling. The default ceiling: 24
  // levels, the staircase ends 12 s after it began at 2 s.
  const double t_last = 2.0 + 24 * kProbeStepS;  // 14.0 s
  for (int way : {1, -1}) {    // along the bias, against it
    for (int sign : {1, -1}) {
      BreakawayProbe probe;
      startStill(probe, sign);
      const auto at = [&](double t) {
        Posture q = kStart;
        if (t >= t_last - 0.002 - 1e-9) q[kElbow] += way * sign * 3 * kCount;
        return q;
      };
      double max_bias = 0.0;
      const double end = feed(probe, 2.0, 20.0, at, kDt, &max_bias);
      INFO("way " << way << " sign " << sign);
      // the bias goes on schedule, not 5 ms later
      CHECK_THAT(end, WithinAbs(t_last, 2 * kDt));
      CHECK(probe.state() == State::kInconclusive);
      CHECK(probe.result().pending == way);
      CHECK_THAT(probe.result().t_pending, WithinAbs(t_last - 0.002, kDt));
      // the last level is not counted as held
      CHECK(probe.result().steps_held == 23);
      CHECK_THAT(probe.result().undetected_nm, WithinAbs(0.575, 1e-12));
      CHECK(probe.result().detected_nm == 0.0);
      CHECK(probe.bias() == 0.0);
      CHECK(probe.update(end + kDt, kStart.data()) == 0.0);
      CHECK(probe.finished());
      CHECK_THAT(std::fabs(max_bias), WithinAbs(kProbeCeilingNm, 1e-12));
    }
  }
}

TEST_CASE("at the staircase's end: confirmed in time is an onset, begun on "
          "the last sample is inconclusive, begun after it is nothing",
          "[breakaway_probe]") {
  const double t_last = 2.0 + 24 * kProbeStepS;
  struct Timing {
    double before_end;  // the displacement's first sample, before t_last
    State expect;
  };
  // 5 ms sustain: 6 ms before the end is confirmed on the last level;
  // anything shorter is still pending when the staircase ends
  for (const Timing& timing :
       {Timing{0.050, State::kOnset}, Timing{0.006, State::kOnset},
        Timing{0.004, State::kInconclusive},
        Timing{0.001, State::kInconclusive}}) {
    BreakawayProbe probe;
    startStill(probe);
    const auto at = [&](double t) {
      Posture q = kStart;
      if (t >= t_last - timing.before_end - 1e-9) q[kElbow] += 3 * kCount;
      return q;
    };
    feed(probe, 2.0, 20.0, at);
    INFO("first sample " << timing.before_end << " s before the end");
    CHECK(probe.state() == timing.expect);
    if (timing.expect == State::kOnset) {
      CHECK(probe.result().steps_held == 23);
      CHECK_THAT(probe.result().detected_nm, WithinAbs(0.600, 1e-12));
      CHECK(probe.result().pending == 0);
    }
  }
  // a displacement that begins only after the bias was removed changes
  // nothing: the staircase had ended as a ceiling
  BreakawayProbe probe;
  startStill(probe);
  const auto late = [&](double t) {
    Posture q = kStart;
    if (t >= t_last + 0.002) q[kElbow] += 5 * kCount;
    return q;
  };
  const double end = feed(probe, 2.0, 20.0, late);
  CHECK_THAT(end, WithinAbs(t_last, 2 * kDt));
  CHECK(probe.state() == State::kCeiling);
  CHECK(probe.result().steps_held == 24);
  CHECK(probe.result().pending == 0);
  CHECK(probe.result().t_pending == -1.0);
  // ... and is recorded as what the joint did afterwards
  Posture q = kStart;
  q[kElbow] += 5 * kCount;
  probe.update(end + 0.01, q.data());
  CHECK_THAT(probe.result().peak_after_rad, WithinAbs(5 * kCount, 1e-12));
}

TEST_CASE("a blip that ended before the staircase did leaves a ceiling",
          "[breakaway_probe]") {
  const double t_last = 2.0 + 24 * kProbeStepS;
  BreakawayProbe probe;
  startStill(probe);
  // three counts for 3 ms, back 4 ms before the end
  const auto at = [&](double t) {
    Posture q = kStart;
    if (t >= t_last - 0.007 - 1e-9 && t < t_last - 0.004 - 1e-9) {
      q[kElbow] += 3 * kCount;
    }
    return q;
  };
  feed(probe, 2.0, 20.0, at);
  CHECK(probe.state() == State::kCeiling);
  CHECK(probe.result().steps_held == 24);
}

// ---------------------------------------------------------------------------
// The comparisons in encoder counts (reviewer, 2026-12-02). A still position
// is the middle of a band of whole counts, so a sample can stand EXACTLY on a
// threshold. Compared in floating-point radians, such a tie fell on either
// side by rounding: over the encoder's positions the 2.5-count onset tie
// read as detected at 1206 of 4089 and the 6.5-count other-joint tie as
// moved at 1901. The cases below fix each tie's side at every position.

namespace {

// A position as the servo layer computes it from a raw pulse
// (dxl/conversions.hpp: pulseToRad).
double pulseRad(int pulse) { return (pulse - 2048) * kCount; }

// The arm at raw pulses: every joint at 2048 + 100 * (joint + 1), the elbow
// at `elbow`, the base (joint 0) at `base`.
Posture pulses(int elbow, int base = 2148) {
  Posture q{};
  for (int j = 0; j < 8; ++j) q[j] = pulseRad(2048 + 100 * (j + 1));
  q[kElbow] = pulseRad(elbow);
  q[0] = pulseRad(base);
  return q;
}

// Starts a probe whose still window sees joint `flicker_joint` alternate
// between its pulse and the next one (a band of one count, so a still
// position on a HALF count), every other joint constant. Returns with the
// staircase begun at 2.0 s.
void startOnHalfCount(BreakawayProbe& probe, int sign, int elbow, int base,
                      int flicker_joint) {
  const auto at = [&](double t) {
    const bool up = std::lround(t / kDt) % 2 == 1;
    Posture q = pulses(elbow + (flicker_joint == kElbow && up ? 1 : 0),
                       base + (flicker_joint == 0 && up ? 1 : 0));
    return q;
  };
  probe.start(0.0, kElbow, sign, at(0.0).data());
  REQUIRE(feed(probe, 0.0, kProbeStillWindowS, at) < 0.0);
  REQUIRE(probe.state() == State::kRamping);
  const int j = flicker_joint;
  const double low = j == kElbow ? pulseRad(elbow) : pulseRad(base);
  REQUIRE_THAT(probe.result().q_still[j],
               WithinAbs(low + 0.5 * kCount, 1e-12));
}

}  // namespace

TEST_CASE("an onset tie is an onset at every encoder position: exactly 2.5 "
          "counts from a half-count still position, sustained",
          "[breakaway_probe][counts]") {
  int detected = 0;
  int cases = 0;
  for (int pulse = 5; pulse < 4090; pulse += 3) {
    for (int sign : {1, -1}) {
      BreakawayProbe probe;
      startOnHalfCount(probe, sign, pulse, 2148, kElbow);
      // the band is {pulse, pulse + 1}: 2.5 counts along the bias is
      // pulse + 3 (positive) or pulse - 2 (negative)
      const int at_tie = sign > 0 ? pulse + 3 : pulse - 2;
      const auto tie = [&](double) { return pulses(at_tie); };
      const double end = feed(probe, 2.0, 2.1, tie);
      ++cases;
      if (probe.state() == State::kOnset) ++detected;
      if (probe.state() != State::kOnset) {
        INFO("pulse " << pulse << " sign " << sign);
        CHECK(probe.state() == State::kOnset);
        continue;
      }
      // from its first sample (2.001 s), confirmed 5 ms later, on level 1
      CHECK_THAT(end, WithinAbs(2.006, kDt + 1e-9));
      CHECK(probe.result().steps_held == 0);
      CHECK_THAT(probe.result().detected_nm, WithinAbs(0.025, 1e-12));
    }
  }
  CHECK(detected == cases);
}

TEST_CASE("half a count short of the onset tie is no onset at any encoder "
          "position",
          "[breakaway_probe][counts]") {
  for (int pulse = 5; pulse < 4090; pulse += 3) {
    for (int sign : {1, -1}) {
      BreakawayProbe probe;
      startOnHalfCount(probe, sign, pulse, 2148, kElbow);
      // 1.5 counts from the middle of the band, along the bias
      const int short_of = sign > 0 ? pulse + 2 : pulse - 1;
      const auto at = [&](double) { return pulses(short_of); };
      const double end = feed(probe, 2.0, 2.1, at);
      if (end >= 0.0 || probe.state() != State::kRamping) {
        INFO("pulse " << pulse << " sign " << sign);
        CHECK(probe.state() == State::kRamping);
      }
    }
  }
}

TEST_CASE("a tie against the bias is a reverse move at every encoder "
          "position",
          "[breakaway_probe][counts]") {
  for (int pulse = 5; pulse < 4090; pulse += 3) {
    for (int sign : {1, -1}) {
      BreakawayProbe probe;
      startOnHalfCount(probe, sign, pulse, 2148, kElbow);
      const int against = sign > 0 ? pulse - 2 : pulse + 3;
      const auto at = [&](double) { return pulses(against); };
      feed(probe, 2.0, 2.1, at);
      if (probe.state() != State::kReverse) {
        INFO("pulse " << pulse << " sign " << sign);
        CHECK(probe.state() == State::kReverse);
      }
    }
  }
}

TEST_CASE("another joint exactly 6.5 counts from a half-count still position "
          "has not left it, at any encoder position; a count more has",
          "[breakaway_probe][counts]") {
  for (int pulse = 10; pulse < 4085; pulse += 3) {
    for (int side : {1, -1}) {
      // the base's band is {pulse, pulse + 1}
      const int at_tie = side > 0 ? pulse + 7 : pulse - 6;
      {
        BreakawayProbe probe;
        startOnHalfCount(probe, 1, 1070, pulse, 0);
        const auto tie = [&](double) { return pulses(1070, at_tie); };
        const double end = feed(probe, 2.0, 2.3, tie);
        if (end >= 0.0 || probe.state() != State::kRamping) {
          INFO("pulse " << pulse << " side " << side);
          CHECK(probe.state() == State::kRamping);
        }
      }
      {
        BreakawayProbe probe;
        startOnHalfCount(probe, 1, 1070, pulse, 0);
        const auto over = [&](double) { return pulses(1070, at_tie + side); };
        const double end = feed(probe, 2.0, 2.3, over);
        if (probe.state() != State::kOtherMoved) {
          INFO("pulse " << pulse << " side " << side);
          CHECK(probe.state() == State::kOtherMoved);
          continue;
        }
        // on its first sample: no sustain time on another joint
        CHECK_THAT(end, WithinAbs(2.001, 1e-9));
        CHECK(probe.result().other_joint == 0);
      }
    }
  }
}

TEST_CASE("the still band is whole counts: two is still, three is not",
          "[breakaway_probe][counts]") {
  for (int pulse : {7, 1047, 2048, 3000, 4000}) {
    for (int band : {2, 3}) {
      BreakawayProbe probe;
      // the elbow alternates between pulse and pulse + band
      const auto at = [&](double t) {
        const bool up = std::lround(t / kDt) % 2 == 1;
        return pulses(pulse + (up ? band : 0));
      };
      probe.start(0.0, kElbow, 1, at(0.0).data());
      const double end = feed(probe, 0.0, 9.0, at);
      INFO("pulse " << pulse << " band " << band);
      if (band == 2) {
        // still: the staircase begins, and the middle is a whole count
        CHECK(probe.result().t_ramp > 0.0);
        CHECK_THAT(probe.result().t_ramp,
                   WithinAbs(kProbeStillWindowS, kDt + 1e-9));
        CHECK_THAT(probe.result().q_still[kElbow],
                   WithinAbs(pulseRad(pulse + 1), 1e-12));
      } else {
        CHECK_THAT(end, WithinAbs(kProbeStillDeadlineS, 2 * kDt));
        CHECK(probe.state() == State::kNotStill);
        CHECK(probe.result().t_ramp == -1.0);
      }
    }
  }
}

TEST_CASE("the sitting of 2026-12-02 (two5-pn-08, first staircase): a step "
          "to exactly 2.5 counts at 0.375 Nm that then stands is detected at "
          "0.375 Nm, not eleven levels later",
          "[breakaway_probe][counts]") {
  // The elbow's still band was one count wide (its middle at -1000.5
  // counts), and at the 0.375 Nm level the elbow went to -998 and stood.
  BreakawayProbe::Params params;
  params.ceiling_nm = 0.8;
  BreakawayProbe probe(params);
  const int low = 2048 - 1001;
  startOnHalfCount(probe, 1, low, 2148, kElbow);
  // level 15 (0.375 Nm) runs from 7.0 to 7.5 s after the staircase began
  const double t_step = 2.0 + 7.2;
  const auto at = [&](double t) {
    return pulses(t >= t_step - 1e-9 ? low + 3 : low + 1);
  };
  const double end = feed(probe, 2.0, 45.0, at);
  CHECK(probe.state() == State::kOnset);
  CHECK_THAT(end, WithinAbs(t_step + 0.005, kDt + 1e-9));
  CHECK(probe.result().steps_held == 14);
  CHECK_THAT(probe.result().undetected_nm, WithinAbs(0.350, 1e-12));
  CHECK_THAT(probe.result().detected_nm, WithinAbs(0.375, 1e-12));
  CHECK_THAT(probe.result().t_onset, WithinAbs(t_step, kDt + 1e-9));
}

TEST_CASE("a floating-point residue on a position does not move a count",
          "[breakaway_probe][counts]") {
  // The same onset tie with each sample off its count by a residue far
  // below a count (1e-9 rad is 7e-7 counts), either way.
  for (double residue : {1e-9, -1e-9, 3e-12, -3e-12}) {
    BreakawayProbe probe;
    startOnHalfCount(probe, 1, 1047, 2148, kElbow);
    const auto tie = [&](double) {
      Posture q = pulses(1050);
      q[kElbow] += residue;
      return q;
    };
    feed(probe, 2.0, 2.1, tie);
    INFO("residue " << residue);
    CHECK(probe.state() == State::kOnset);
  }
}

// ---------------------------------------------------------------------------
// The upper-arm twist's own limit (a trial; reviewer and owner, 2026-12-02):
// 12 counts instead of 6 when its still position is within 10 degrees of
// zero, the tie at 12.5 counts excluded, no hold time; which limit applied
// and the first crossing of the old one are recorded.

namespace {

constexpr int kTwist = 2;

// The arm at raw pulses with the upper-arm twist at `twist` (2048 is zero).
Posture withTwist(int twist) {
  Posture q = pulses(1070);
  q[kTwist] = pulseRad(twist);
  return q;
}

// Starts a probe on the elbow with the twist still at `twist` (flickering
// to the next pulse when `half`: a half-count still position). The
// staircase begins at 2.0 s.
void startWithTwist(BreakawayProbe& probe, int twist, bool half = false) {
  const auto at = [&](double t) {
    const bool up = half && std::lround(t / kDt) % 2 == 1;
    return withTwist(twist + (up ? 1 : 0));
  };
  probe.start(0.0, kElbow, 1, at(0.0).data());
  REQUIRE(feed(probe, 0.0, kProbeStillWindowS, at) < 0.0);
  REQUIRE(probe.state() == State::kRamping);
}

}  // namespace

TEST_CASE("the upper-arm twist's own limit: joint 2, 12 counts, within 10 "
          "degrees of zero",
          "[breakaway_probe][twist]") {
  CHECK(x7::gravity::kProbeTwistJoint == 2);
  CHECK(x7::gravity::kProbeTwistCounts == 12);
  CHECK_THAT(x7::gravity::kProbeTwistRangeRad, WithinAbs(0.1745329, 1e-6));
  const BreakawayProbe::Params params;
  CHECK(params.twist_joint == 2);
  CHECK(params.twist_counts == 12);
  CHECK(params.twist_range_rad == x7::gravity::kProbeTwistRangeRad);
  // not decided before the still window completes
  BreakawayProbe probe;
  CHECK(probe.result().twist_limit_counts == 0);
  probe.start(0.0, kElbow, 1, withTwist(2048).data());
  CHECK(probe.result().twist_limit_counts == 0);
  CHECK(probe.result().t_old_limit == -1.0);
  CHECK(probe.result().old_limit_level == 0);
}

TEST_CASE("near zero the upper-arm twist may be 12 counts from its still "
          "position; 13 end the staircase on the first sample",
          "[breakaway_probe][twist]") {
  for (int twist : {2048, 2048 - 50, 2048 + 50, 2048 - 113, 2048 + 113}) {
    for (int side : {1, -1}) {
      INFO("twist pulse " << twist << " side " << side);
      {
        BreakawayProbe probe;
        startWithTwist(probe, twist);
        CHECK(probe.result().twist_limit_counts == 12);
        const auto twelve = [&](double) { return withTwist(twist + side * 12); };
        CHECK(feed(probe, 2.0, 3.0, twelve) < 0.0);
        CHECK(probe.state() == State::kRamping);
      }
      {
        BreakawayProbe probe;
        startWithTwist(probe, twist);
        const auto thirteen = [&](double) {
          return withTwist(twist + side * 13);
        };
        const double end = feed(probe, 2.0, 3.0, thirteen);
        CHECK_THAT(end, WithinAbs(2.001, 1e-9));
        CHECK(probe.state() == State::kOtherMoved);
        CHECK(probe.result().other_joint == kTwist);
        CHECK(probe.bias() == 0.0);
      }
    }
  }
}

TEST_CASE("the twist's tie: exactly 12.5 counts from a half-count still "
          "position is allowed at every position in the range, a count "
          "more is not",
          "[breakaway_probe][twist][counts]") {
  // the band is {twist, twist + 1}; its middle stays within 10 degrees
  // (113.8 counts) of zero
  for (int twist = 2048 - 113; twist <= 2048 + 112; ++twist) {
    for (int side : {1, -1}) {
      const int at_tie = side > 0 ? twist + 13 : twist - 12;
      {
        BreakawayProbe probe;
        startWithTwist(probe, twist, true);
        const auto tie = [&](double) { return withTwist(at_tie); };
        const double end = feed(probe, 2.0, 2.3, tie);
        if (end >= 0.0 || probe.state() != State::kRamping ||
            probe.result().twist_limit_counts != 12) {
          INFO("twist pulse " << twist << " side " << side);
          CHECK(probe.result().twist_limit_counts == 12);
          CHECK(probe.state() == State::kRamping);
        }
      }
      {
        BreakawayProbe probe;
        startWithTwist(probe, twist, true);
        const auto over = [&](double) { return withTwist(at_tie + side); };
        feed(probe, 2.0, 2.3, over);
        if (probe.state() != State::kOtherMoved) {
          INFO("twist pulse " << twist << " side " << side);
          CHECK(probe.state() == State::kOtherMoved);
        }
      }
    }
  }
}

TEST_CASE("outside 10 degrees of zero the upper-arm twist keeps the limit "
          "of 6 counts",
          "[breakaway_probe][twist]") {
  // 113 counts are 9.93 degrees, 114 are 10.02
  for (int side : {1, -1}) {
    for (int off : {114, 150, 300, 1000}) {
      const int twist = 2048 + side * off;
      INFO("twist pulse " << twist);
      BreakawayProbe probe;
      startWithTwist(probe, twist);
      CHECK(probe.result().twist_limit_counts == 6);
      const auto six = [&](double) { return withTwist(twist + 6); };
      CHECK(feed(probe, 2.0, 2.5, six) < 0.0);
      const auto seven = [&](double) { return withTwist(twist - 7); };
      const double end = feed(probe, 2.5, 3.0, seven);
      CHECK_THAT(end, WithinAbs(2.501, 1e-9));
      CHECK(probe.state() == State::kOtherMoved);
      CHECK(probe.result().other_joint == kTwist);
      // the old limit applied: there is no crossing of it to record
      CHECK(probe.result().t_old_limit == -1.0);
      CHECK(probe.result().old_limit_level == 0);
    }
    // the last still position inside the range
    BreakawayProbe probe;
    startWithTwist(probe, 2048 + side * 113);
    CHECK(probe.result().twist_limit_counts == 12);
  }
  // a half-count still position: 113.5 counts (9.98 degrees) is inside,
  // 114.5 is not
  {
    BreakawayProbe probe;
    startWithTwist(probe, 2048 + 113, true);
    CHECK(probe.result().twist_limit_counts == 12);
  }
  {
    BreakawayProbe probe;
    startWithTwist(probe, 2048 + 114, true);
    CHECK(probe.result().twist_limit_counts == 6);
  }
}

TEST_CASE("under the wider limit the first crossing of the old one is "
          "recorded, once, and the staircase goes on",
          "[breakaway_probe][twist]") {
  SECTION("six counts and the 6.5-count tie are no crossing") {
    BreakawayProbe probe;
    startWithTwist(probe, 2048);
    const auto six = [&](double) { return withTwist(2048 - 6); };
    CHECK(feed(probe, 2.0, 3.0, six) < 0.0);
    CHECK(probe.result().t_old_limit == -1.0);
    BreakawayProbe half;
    startWithTwist(half, 2048, true);  // still position 2048.5
    const auto tie = [&](double) { return withTwist(2048 + 7); };
    CHECK(feed(half, 2.0, 3.0, tie) < 0.0);
    CHECK(half.result().t_old_limit == -1.0);
    CHECK(half.result().old_limit_level == 0);
  }
  SECTION("seven counts are, at their first sample and its level") {
    BreakawayProbe probe;
    startWithTwist(probe, 2048);
    // level 4 runs from 3.5 to 4.0 s; seven counts from 3.7 s, ten from
    // 5.2 s (level 7), back to zero from 6.0 s
    const auto at = [&](double t) {
      int d = 0;
      if (t >= 3.7 - 1e-9) d = 7;
      if (t >= 5.2 - 1e-9) d = 10;
      if (t >= 6.0 - 1e-9) d = 0;
      if (t >= 6.5 - 1e-9) d = -8;
      return withTwist(2048 + d);
    };
    CHECK(feed(probe, 2.0, 8.0, at) < 0.0);
    CHECK(probe.state() == State::kRamping);
    CHECK_THAT(probe.result().t_old_limit, WithinAbs(3.7, kDt + 1e-9));
    CHECK(probe.result().old_limit_level == 4);
    CHECK(probe.result().other_joint == -1);
  }
  SECTION("it is not recorded when the wider limit is turned off") {
    BreakawayProbe::Params params;
    params.twist_joint = -1;
    BreakawayProbe probe(params);
    startWithTwist(probe, 2048);
    CHECK(probe.result().twist_limit_counts == 6);
    const auto seven = [&](double) { return withTwist(2048 + 7); };
    feed(probe, 2.0, 3.0, seven);
    CHECK(probe.state() == State::kOtherMoved);
    CHECK(probe.result().t_old_limit == -1.0);
    BreakawayProbe::Params same;
    same.twist_counts = same.other_counts;
    BreakawayProbe probe2(same);
    startWithTwist(probe2, 2048);
    CHECK(probe2.result().twist_limit_counts == 6);
    feed(probe2, 2.0, 3.0, seven);
    CHECK(probe2.state() == State::kOtherMoved);
  }
}

TEST_CASE("the sitting of 2026-12-02 (rep6-np-08, lifting staircase): a "
          "twist that creeps to 6 counts, reads 7 for one sample and creeps "
          "on to 10 no longer ends the staircase",
          "[breakaway_probe][twist]") {
  BreakawayProbe::Params params;
  params.ceiling_nm = 0.8;
  BreakawayProbe probe(params);
  const int still = 2048 - 23;  // the twist's still position then
  startWithTwist(probe, still);
  CHECK(probe.result().twist_limit_counts == 12);
  // one count more every two levels up to 6 at level 22; one sample at 7
  // in level 23 (11.3 s after the staircase began); then on, to 10
  const double t_blip = 2.0 + 11.342;
  const auto at = [&](double t) {
    const double since = t - 2.0;
    int d = std::min(6, 1 + static_cast<int>(since / 2.0));
    if (std::fabs(t - t_blip) < 0.4 * kDt) d = 7;
    if (since > 12.0) d = std::min(10, 7 + static_cast<int>(since - 12.0));
    return withTwist(still + d);
  };
  const double end = feed(probe, 2.0, 30.0, at);
  CHECK(probe.state() == State::kCeiling);
  CHECK_THAT(end, WithinAbs(2.0 + 16.0, 2 * kDt));
  CHECK(probe.result().steps_held == 32);
  CHECK_THAT(probe.result().t_old_limit, WithinAbs(t_blip, kDt + 1e-9));
  CHECK(probe.result().old_limit_level == 23);
  // with the old limit the same motion ends the staircase at that sample
  BreakawayProbe::Params old = params;
  old.twist_joint = -1;
  BreakawayProbe before(old);
  startWithTwist(before, still);
  const double end_before = feed(before, 2.0, 30.0, at);
  CHECK(before.state() == State::kOtherMoved);
  CHECK_THAT(end_before, WithinAbs(t_blip, kDt + 1e-9));
  CHECK(before.result().steps_held == 22);
}

// Reviewer, 2026-12-03: a twist that goes from within the old limit to
// beyond the wider one in a single sample ended the staircase with no
// crossing recorded, and the report then said it never exceeded 6.5 counts.
TEST_CASE("a twist that jumps beyond the wider limit in one sample ends the "
          "staircase and records the crossing of the old limit on that "
          "sample",
          "[breakaway_probe][twist]") {
  SECTION("from the still position, either side, whole and half count") {
    for (bool half : {false, true}) {
      for (int side : {1, -1}) {
        INFO("half " << half << " side " << side);
        BreakawayProbe probe;
        startWithTwist(probe, 2048, half);
        CHECK(probe.result().twist_limit_counts == 12);
        // level 4 runs from 3.5 to 4.0 s; the jump is its sample at 3.7 s
        const auto at = [&](double t) {
          if (t >= 3.7 - 1e-9) return withTwist(2048 + side * 14);
          const bool up = half && std::lround(t / kDt) % 2 == 1;
          return withTwist(2048 + (up ? 1 : 0));
        };
        const double end = feed(probe, 2.0, 8.0, at);
        CHECK_THAT(end, WithinAbs(3.7, kDt + 1e-9));
        // the stop and its reason are as before
        CHECK(probe.state() == State::kOtherMoved);
        CHECK(probe.result().other_joint == kTwist);
        CHECK(probe.result().steps_held == 3);
        CHECK(probe.bias() == 0.0);
        // and the old limit's crossing is that sample, in its level
        CHECK(probe.result().t_old_limit == end);
        CHECK(probe.result().old_limit_level == 4);
      }
    }
  }
  SECTION("on the staircase's first sample") {
    BreakawayProbe probe;
    startWithTwist(probe, 2048);
    const auto thirteen = [&](double) { return withTwist(2048 + 13); };
    const double end = feed(probe, 2.0, 3.0, thirteen);
    CHECK_THAT(end, WithinAbs(2.001, 1e-9));
    CHECK(probe.state() == State::kOtherMoved);
    CHECK(probe.result().t_old_limit == end);
    CHECK(probe.result().old_limit_level == 1);
  }
  SECTION("an earlier crossing stays the recorded one") {
    BreakawayProbe probe;
    startWithTwist(probe, 2048);
    const auto at = [&](double t) {
      int d = 0;
      if (t >= 3.2 - 1e-9) d = 8;    // level 3
      if (t >= 4.7 - 1e-9) d = 20;   // level 6
      return withTwist(2048 - d);
    };
    const double end = feed(probe, 2.0, 8.0, at);
    CHECK_THAT(end, WithinAbs(4.7, kDt + 1e-9));
    CHECK(probe.state() == State::kOtherMoved);
    CHECK_THAT(probe.result().t_old_limit, WithinAbs(3.2, kDt + 1e-9));
    CHECK(probe.result().old_limit_level == 3);
  }
  SECTION("a sample that is not a number ends the staircase and is no "
          "crossing") {
    BreakawayProbe probe;
    startWithTwist(probe, 2048);
    const auto at = [&](double t) {
      Posture q = withTwist(2048);
      if (t >= 3.7 - 1e-9) q[kTwist] = std::nan("");
      return q;
    };
    feed(probe, 2.0, 8.0, at);
    CHECK(probe.state() == State::kOtherMoved);
    CHECK(probe.result().other_joint == kTwist);
    CHECK(probe.result().t_old_limit == -1.0);
    CHECK(probe.result().old_limit_level == 0);
  }
  SECTION("under the limit of 6 a jump records nothing, as before") {
    BreakawayProbe probe;
    startWithTwist(probe, 2048 + 300);
    CHECK(probe.result().twist_limit_counts == 6);
    const auto jump = [&](double) { return withTwist(2048 + 300 + 14); };
    feed(probe, 2.0, 3.0, jump);
    CHECK(probe.state() == State::kOtherMoved);
    CHECK(probe.result().t_old_limit == -1.0);
    CHECK(probe.result().old_limit_level == 0);
  }
  SECTION("the crossing does not depend on which joint ends the staircase") {
    // the twist first reads 8 counts on the very sample another joint
    // jumps: joint 1 comes before the twist in the joint order, joint 5
    // after it
    for (int other : {1, 5}) {
      INFO("other joint " << other);
      BreakawayProbe probe;
      startWithTwist(probe, 2048);
      const auto at = [&](double t) {
        if (t < 3.7 - 1e-9) return withTwist(2048);
        Posture q = withTwist(2048 + 8);
        q[other] += 14 * kEncoderCountRad;
        return q;
      };
      const double end = feed(probe, 2.0, 8.0, at);
      CHECK_THAT(end, WithinAbs(3.7, kDt + 1e-9));
      CHECK(probe.state() == State::kOtherMoved);
      CHECK(probe.result().other_joint == other);
      CHECK(probe.result().steps_held == 3);
      CHECK(probe.result().t_old_limit == end);
      CHECK(probe.result().old_limit_level == 4);
    }
  }
  SECTION("another joint's jump is no crossing of the twist's old limit") {
    BreakawayProbe probe;
    startWithTwist(probe, 2048);
    const auto at = [&](double) {
      Posture q = withTwist(2048);
      q[1] += 14 * x7::gravity::kEncoderCountRad;
      return q;
    };
    feed(probe, 2.0, 3.0, at);
    CHECK(probe.state() == State::kOtherMoved);
    CHECK(probe.result().other_joint == 1);
    CHECK(probe.result().t_old_limit == -1.0);
  }
}
