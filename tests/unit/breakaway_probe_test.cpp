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
    const auto at = [&](double t) {
      Posture q = kStart;
      q[4] += 0.01 * std::min(t, 5.9);
      return q;
    };
    CHECK(feed(probe, 0.0, 8.5, at) < 0.0);
    CHECK(probe.state() == State::kRamping);
    // The window last restarted when the band passed 2.5 counts (3.8 mrad,
    // 0.38 s of this motion): at most that long before the joint stopped at
    // 5.9 s, since what was left of the motion fits inside the band.
    CHECK(probe.result().t_ramp >= 5.9 - 0.39 + kProbeStillWindowS);
    CHECK(probe.result().t_ramp <= 5.9 + kProbeStillWindowS + 2 * kDt);
    CHECK(probe.result().t_ramp < kProbeStillDeadlineS);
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
  for (int other : {0, 1, 2, 4, 5, 6}) {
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
