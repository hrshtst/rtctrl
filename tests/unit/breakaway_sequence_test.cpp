// x7_pd's two-direction breakaway sequence
// (apps/gravity/breakaway_sequence.hpp) and the posture gate it puts on its
// second leg (apps/gravity/breakaway_probe.hpp).
#include <catch2/catch_test_macros.hpp>
#include <catch2/matchers/catch_matchers_floating_point.hpp>

#include <algorithm>
#include <array>
#include <cmath>
#include <functional>
#include <limits>
#include <string>

#include "gravity/breakaway_probe.hpp"
#include "gravity/breakaway_sequence.hpp"

using Catch::Matchers::WithinAbs;
using x7::gravity::BreakawayProbe;
using x7::gravity::BreakawaySequence;
using x7::gravity::kEncoderCountRad;
using x7::gravity::kProbeStepNm;
using x7::gravity::kProbeStepS;
using x7::gravity::kProbeStillDeadlineS;
using x7::gravity::kProbeStillWindowS;
using State = x7::gravity::BreakawayProbe::State;

namespace {

constexpr int kElbow = 3;
constexpr int kForearmTwist = 4;
constexpr double kDt = 0.001;
constexpr double kCount = kEncoderCountRad;
constexpr double kGravity = 1.2;
constexpr double kDeg = M_PI / 180.0;
using Posture = std::array<double, 8>;
const Posture kStart{-0.4, 0.3, 0.0, -1.5, 1.4, -0.4, -0.2, 0.0};

BreakawayProbe::Params shortCeiling(double ceiling_nm = 0.1) {
  BreakawayProbe::Params p;
  p.ceiling_nm = ceiling_nm;  // 0.1 Nm: four levels, 2 s
  return p;
}

// What a run of samples showed, leg by leg.
struct Seen {
  double max_bias[3] = {0.0, 0.0, 0.0};  // largest |bias| while leg() was k
  double min_signed[3] = {0.0, 0.0, 0.0};
  double max_signed[3] = {0.0, 0.0, 0.0};
  double t_leg2 = -1.0;  // the first sample that reported leg 2
};

// One sample per kDt from t0 (exclusive) to t1 (inclusive) with the posture
// at(t) and the gravity term gravity(t).
void feed(BreakawaySequence& seq, double t0, double t1,
          const std::function<Posture(double)>& at, Seen* seen = nullptr,
          const std::function<double(double)>& gravity = nullptr) {
  const long n = std::lround((t1 - t0) / kDt);
  for (long k = 1; k <= n; ++k) {
    const double t = t0 + k * kDt;
    const Posture q = at(t);
    const double bias =
        seq.update(t, q.data(), gravity ? gravity(t) : kGravity);
    REQUIRE(bias == seq.bias());
    if (seen == nullptr) continue;
    const int leg = seq.leg();
    seen->max_bias[leg] = std::max(seen->max_bias[leg], std::fabs(bias));
    seen->min_signed[leg] = std::min(seen->min_signed[leg], bias);
    seen->max_signed[leg] = std::max(seen->max_signed[leg], bias);
    if (leg == 2 && seen->t_leg2 < 0.0) seen->t_leg2 = t;
  }
}

Posture still(double) { return kStart; }

// A probe on the still arm, with a gate, fed until its still window is over.
BreakawayProbe gated(const BreakawayProbe::Gate& gate, const Posture& at,
                     double gravity) {
  BreakawayProbe probe;
  probe.setGate(gate);
  probe.start(0.0, kElbow, -1, at.data());
  for (long k = 1; k <= 2100; ++k) {
    (void)probe.update(k * kDt, at.data(), gravity);
  }
  return probe;
}

BreakawayProbe::Gate gateAt(const Posture& ref, double gravity) {
  BreakawayProbe::Gate gate;
  gate.enabled = true;
  for (int j = 0; j < x7::gravity::kProbeJoints; ++j) gate.q_ref[j] = ref[j];
  gate.gravity_ref_nm = gravity;
  return gate;
}

}  // namespace

TEST_CASE("the tolerances for one posture: 3 degrees on joints 1 to 5 and "
          "0.05 Nm on the gravity term",
          "[breakaway_sequence]") {
  CHECK_THAT(x7::gravity::kProbeMatchPostureRad, WithinAbs(3.0 * kDeg, 1e-12));
  CHECK(x7::gravity::kProbeMatchGravityNm == 0.05);
  CHECK(x7::gravity::kProbeMatchJointFirst == 1);
  CHECK(x7::gravity::kProbeMatchJointLast == 5);
  const BreakawayProbe::Gate gate;
  CHECK_FALSE(gate.enabled);
  CHECK(gate.posture_tol_rad == x7::gravity::kProbeMatchPostureRad);
  CHECK(gate.gravity_tol_nm == x7::gravity::kProbeMatchGravityNm);
}

TEST_CASE("a gated probe starts its staircase only at the reference posture "
          "and gravity term",
          "[breakaway_sequence]") {
  const BreakawayProbe::Gate gate = gateAt(kStart, kGravity);
  SECTION("at the reference: the staircase runs") {
    const BreakawayProbe probe = gated(gate, kStart, kGravity);
    CHECK(probe.state() == State::kRamping);
    CHECK_THAT(probe.bias(), WithinAbs(-kProbeStepNm, 1e-12));
    CHECK_THAT(probe.result().gravity_still_nm, WithinAbs(kGravity, 1e-12));
  }
  SECTION("just inside both tolerances: the staircase runs") {
    Posture q = kStart;
    for (int j = 1; j <= 5; ++j) q[j] += (j % 2 ? 2.9 : -2.9) * kDeg;
    const BreakawayProbe probe = gated(gate, q, kGravity - 0.049);
    CHECK(probe.state() == State::kRamping);
  }
  SECTION("a joint outside joints 1 to 5 does not count") {
    Posture q = kStart;
    q[0] += 20.0 * kDeg;  // the base
    q[6] -= 20.0 * kDeg;  // the wrist rotation
    const BreakawayProbe probe = gated(gate, q, kGravity);
    CHECK(probe.state() == State::kRamping);
  }
  for (int j = 1; j <= 5; ++j) {
    DYNAMIC_SECTION("joint " << j << " 3.1 degrees off: no staircase") {
      Posture q = kStart;
      q[j] -= 3.1 * kDeg;
      const BreakawayProbe probe = gated(gate, q, kGravity);
      const BreakawayProbe::Result& r = probe.result();
      CHECK(r.state == State::kPostureChanged);
      CHECK(probe.finished());
      CHECK(probe.bias() == 0.0);
      CHECK(r.gate_joint == j);
      CHECK_THAT(r.gate_diff, WithinAbs(-3.1 * kDeg, 1e-9));
      // no staircase: no ramp time, no level held, but the still posture
      // it was refused at is kept
      CHECK(r.t_ramp == -1.0);
      CHECK(r.steps_held == 0);
      CHECK_THAT(r.q_still[j], WithinAbs(q[j], 1e-12));
      CHECK_THAT(r.t_end, WithinAbs(kProbeStillWindowS, 1e-9));
    }
  }
  SECTION("the gravity term 0.06 Nm off: no staircase") {
    const BreakawayProbe probe = gated(gate, kStart, kGravity + 0.06);
    const BreakawayProbe::Result& r = probe.result();
    CHECK(r.state == State::kPostureChanged);
    CHECK(r.gate_joint == -1);
    CHECK_THAT(r.gate_diff, WithinAbs(0.06, 1e-9));
    CHECK(probe.bias() == 0.0);
  }
  SECTION("no gravity term given: no staircase") {
    BreakawayProbe probe;
    probe.setGate(gate);
    probe.start(0.0, kElbow, 1, kStart.data());
    double max_bias = 0.0;
    for (long k = 1; k <= 2100; ++k) {
      max_bias = std::max(
          max_bias, std::fabs(probe.update(k * kDt, kStart.data())));
    }
    CHECK(probe.state() == State::kPostureChanged);
    CHECK(probe.result().gate_joint == -1);
    CHECK(max_bias == 0.0);
  }
  SECTION("a position of the reference that is not finite: no staircase") {
    BreakawayProbe::Gate bad = gate;
    bad.q_ref[kElbow] = std::numeric_limits<double>::quiet_NaN();
    const BreakawayProbe probe = gated(bad, kStart, kGravity);
    CHECK(probe.state() == State::kPostureChanged);
    CHECK(probe.result().gate_joint == kElbow);
  }
  SECTION("a gate given after the start is ignored; a probe without one "
          "needs no gravity term") {
    BreakawayProbe probe;
    probe.start(0.0, kElbow, 1, kStart.data());
    Posture far = kStart;
    far[kElbow] += 0.5;
    probe.setGate(gateAt(far, kGravity + 1.0));
    CHECK_FALSE(probe.gate().enabled);
    for (long k = 1; k <= 2100; ++k) {
      (void)probe.update(k * kDt, kStart.data());
    }
    CHECK(probe.state() == State::kRamping);
    CHECK(std::isnan(probe.result().gravity_still_nm));
  }
  CHECK(std::string(x7::gravity::probeStateName(State::kPostureChanged)) ==
        "posture_changed");
  CHECK(static_cast<int>(State::kPostureChanged) == 10);
  CHECK(static_cast<int>(State::kInconclusive) == 9);
}

TEST_CASE("one leg is exactly a one-direction probe",
          "[breakaway_sequence]") {
  BreakawaySequence seq(shortCeiling(), 1);
  CHECK(seq.legs() == 1);
  CHECK(seq.leg() == 0);
  CHECK(seq.update(0.0, kStart.data(), kGravity) == 0.0);
  CHECK_FALSE(seq.running());
  CHECK_FALSE(seq.finished());
  seq.start(0.0, kElbow, 1, kStart.data());
  CHECK(seq.leg() == 1);
  Seen seen;
  feed(seq, 0.0, 10.0, still, &seen);
  CHECK(seq.finished());
  CHECK(seq.leg() == 1);
  CHECK_FALSE(seq.secondStarted());
  CHECK(seq.state() == State::kCeiling);
  CHECK(seq.second().state() == State::kIdle);
  CHECK_THAT(seen.max_bias[1], WithinAbs(0.1, 1e-12));
  CHECK(seen.min_signed[1] == 0.0);
  CHECK(seen.t_leg2 == -1.0);
  CHECK(std::isnan(seq.excursion()));
  // anything but 2 legs is one leg
  CHECK(BreakawaySequence(shortCeiling(), 0).legs() == 1);
  CHECK(BreakawaySequence(shortCeiling(), 3).legs() == 1);
  CHECK(BreakawaySequence().legs() == 1);
}

TEST_CASE("two legs on a still arm: one staircase each way, with a fresh "
          "still window between them and no bias across it",
          "[breakaway_sequence]") {
  for (int first_sign : {1, -1}) {
    DYNAMIC_SECTION("first direction " << first_sign) {
      BreakawaySequence seq(shortCeiling(), 2);
      seq.start(0.0, kElbow, first_sign, kStart.data());
      // leg 1: still 2 s, four levels of 0.5 s
      const double t_end1 = kProbeStillWindowS + 4 * kProbeStepS;
      Seen a;
      feed(seq, 0.0, t_end1, still, &a);
      // the sample that ended leg 1 is leg 1's, its bias already gone, and
      // leg 2 exists from it
      CHECK(seq.leg() == 1);
      CHECK(seq.state() == State::kCeiling);
      CHECK(seq.bias() == 0.0);
      CHECK(seq.secondStarted());
      CHECK(seq.running());
      CHECK_FALSE(seq.finished());
      CHECK_THAT(seq.first().result().t_end, WithinAbs(t_end1, 1e-9));
      CHECK_THAT(seq.second().result().t_start, WithinAbs(t_end1, 1e-9));
      CHECK(seq.second().result().sign == -first_sign);
      CHECK(seq.second().gate().enabled);
      CHECK_THAT(a.max_bias[1], WithinAbs(0.1, 1e-12));
      CHECK((first_sign > 0 ? a.min_signed[1] : a.max_signed[1]) == 0.0);
      // leg 2 settles for a full window of its own, with no bias
      Seen b;
      feed(seq, t_end1, t_end1 + kProbeStillWindowS - kDt, still, &b);
      CHECK_THAT(b.t_leg2, WithinAbs(t_end1 + kDt, 1e-9));
      CHECK(seq.leg() == 2);
      CHECK(seq.state() == State::kSettling);
      CHECK(b.max_bias[2] == 0.0);
      // then its staircase, the other way
      Seen c;
      feed(seq, t_end1 + kProbeStillWindowS - kDt, 20.0, still, &c);
      CHECK(seq.finished());
      CHECK(seq.leg() == 2);
      CHECK(seq.state() == State::kCeiling);
      const BreakawayProbe::Result& r2 = seq.second().result();
      CHECK_THAT(r2.t_ramp, WithinAbs(t_end1 + kProbeStillWindowS, 1e-9));
      CHECK_THAT(r2.t_end,
                 WithinAbs(t_end1 + kProbeStillWindowS + 4 * kProbeStepS,
                           1e-9));
      CHECK(r2.steps_held == 4);
      CHECK_THAT(c.max_bias[2], WithinAbs(0.1, 1e-12));
      CHECK((first_sign > 0 ? c.max_signed[2] : c.min_signed[2]) == 0.0);
      CHECK_THAT(r2.gravity_still_nm, WithinAbs(kGravity, 1e-12));
      CHECK_THAT(seq.excursion(), WithinAbs(0.0, 1e-12));
      // leg 1's record is untouched by leg 2
      CHECK(seq.first().state() == State::kCeiling);
      CHECK(seq.first().result().steps_held == 4);
    }
  }
}

TEST_CASE("a detection in leg 1 moves the joint, and leg 2 starts from where "
          "it came to rest",
          "[breakaway_sequence]") {
  BreakawaySequence seq(shortCeiling(0.2), 2);
  seq.start(0.0, kElbow, 1, kStart.data());
  // leg 1: the elbow slips +6 counts in level 2 (t = 2.7 s) and stays; in
  // leg 2 it slips back -4 counts in level 3.
  const double t_slip1 = kProbeStillWindowS + kProbeStepS + 0.2;
  double t_slip2 = 1e9;
  const auto at = [&](double t) {
    Posture q = kStart;
    if (t >= t_slip1) q[kElbow] += 6 * kCount;
    if (t >= t_slip2) q[kElbow] -= 4 * kCount;
    return q;
  };
  Seen a;
  // confirmed 5 ms after its first sample; leg 2 exists from that sample
  double t_end1 = -1.0;
  for (double t = 0.0; t < t_slip1 + 0.02 && t_end1 < 0.0; t += kDt) {
    feed(seq, t, t + kDt, at, &a);
    if (seq.first().finished()) t_end1 = seq.first().result().t_end;
  }
  REQUIRE(t_end1 > 0.0);
  CHECK_THAT(t_end1, WithinAbs(t_slip1 + 0.005, 0.003));
  CHECK(seq.first().state() == State::kOnset);
  CHECK_THAT(seq.first().result().detected_nm, WithinAbs(0.050, 1e-12));
  CHECK_THAT(seq.first().result().undetected_nm, WithinAbs(0.025, 1e-12));
  CHECK(seq.secondStarted());
  CHECK(seq.leg() == 1);
  // leg 2's window: the joint already rests at +6 counts, so it is still
  // from leg 1's end on
  Seen b;
  const double t_b = t_end1 + kProbeStillWindowS + 0.003;
  feed(seq, t_end1, t_b, at, &b);
  CHECK(seq.leg() == 2);
  CHECK(seq.state() == State::kRamping);
  CHECK(b.max_signed[2] == 0.0);
  CHECK_THAT(b.min_signed[2], WithinAbs(-kProbeStepNm, 1e-12));
  CHECK_THAT(seq.excursion(), WithinAbs(6 * kCount, 1e-12));
  // leg 1's travel after its end was followed while leg 2 settled
  CHECK_THAT(seq.first().result().peak_after_rad,
             WithinAbs(6 * kCount, 1e-12));
  const double t_ramp2 = seq.second().result().t_ramp;
  t_slip2 = t_ramp2 + 2 * kProbeStepS + 0.1;
  Seen c;
  feed(seq, t_b, t_ramp2 + 3.0, at, &c);
  CHECK(seq.finished());
  const BreakawayProbe::Result& r2 = seq.second().result();
  CHECK(r2.state == State::kOnset);
  CHECK(r2.sign == -1);
  CHECK_THAT(r2.detected_nm, WithinAbs(0.075, 1e-12));
  CHECK_THAT(r2.undetected_nm, WithinAbs(0.050, 1e-12));
  CHECK_THAT(r2.t_onset, WithinAbs(t_slip2, 1e-9));
  // leg 2 measures from its own still position: 4 counts along its bias
  CHECK_THAT(r2.peak_after_rad, WithinAbs(4 * kCount, 1e-12));
  CHECK_THAT(c.min_signed[2], WithinAbs(-0.075, 1e-12));
  CHECK(c.max_signed[2] == 0.0);
  // leg 2's motion is not leg 1's aftermath
  CHECK_THAT(seq.first().result().peak_after_rad,
             WithinAbs(6 * kCount, 1e-12));
}

TEST_CASE("leg 2 waits for the joint to come to rest, within its own "
          "deadline",
          "[breakaway_sequence]") {
  BreakawaySequence seq(shortCeiling(), 2);
  seq.start(0.0, kElbow, -1, kStart.data());
  const double t_end1 = kProbeStillWindowS + 4 * kProbeStepS;
  SECTION("still again 3 s after leg 1: the staircase starts 2 s later") {
    // the elbow drifts 2.5 degrees (inside the posture tolerance) over the
    // 3 s after leg 1, about 9.5 counts per second: no still window fits
    // while it moves, and the band admits only the drift's last 0.27 s
    const double t_rest = t_end1 + 3.0;
    const auto at = [&](double t) {
      Posture q = kStart;
      const double u = std::clamp((t - t_end1) / 3.0, 0.0, 1.0);
      q[kElbow] += u * 2.5 * kDeg;
      return q;
    };
    feed(seq, 0.0, t_rest + kProbeStillWindowS - 0.35, at);
    CHECK(seq.state() == State::kSettling);
    Seen s;
    feed(seq, t_rest + kProbeStillWindowS - 0.35,
         t_rest + kProbeStillWindowS + 0.01, at, &s);
    CHECK(seq.state() == State::kRamping);
    CHECK_THAT(s.max_signed[2], WithinAbs(kProbeStepNm, 1e-12));
    CHECK_THAT(seq.excursion(), WithinAbs(2.5 * kDeg, 2 * kCount));
  }
  SECTION("never still: no bias, not started") {
    const auto at = [&](double t) {
      Posture q = kStart;
      if (t > t_end1) q[kForearmTwist] += 0.01 * (t - t_end1);
      return q;
    };
    Seen s;
    feed(seq, 0.0, t_end1 + kProbeStillDeadlineS + 1.0, at, &s);
    CHECK(seq.finished());
    CHECK(seq.leg() == 2);
    CHECK(seq.state() == State::kNotStill);
    CHECK(s.max_bias[2] == 0.0);
    CHECK_THAT(seq.second().result().t_end - t_end1,
               WithinAbs(kProbeStillDeadlineS, 0.002));
    CHECK(std::isnan(seq.excursion()));
  }
}

TEST_CASE("leg 2 does not start at another posture or gravity term",
          "[breakaway_sequence]") {
  BreakawaySequence seq(shortCeiling(), 2);
  seq.start(0.0, kElbow, 1, kStart.data());
  const double t_end1 = kProbeStillWindowS + 4 * kProbeStepS;
  SECTION("the forearm twist rolled 4 degrees between the legs") {
    const auto at = [&](double t) {
      Posture q = kStart;
      const double u = std::clamp((t - t_end1) / 0.5, 0.0, 1.0);
      q[kForearmTwist] += u * 4.0 * kDeg;
      return q;
    };
    Seen s;
    feed(seq, 0.0, 30.0, at, &s);
    CHECK(seq.finished());
    CHECK(seq.leg() == 2);
    const BreakawayProbe::Result& r = seq.second().result();
    CHECK(r.state == State::kPostureChanged);
    CHECK(r.gate_joint == kForearmTwist);
    // the still position is the middle of a band that may hold the last
    // counts of the roll
    CHECK_THAT(r.gate_diff, WithinAbs(4.0 * kDeg, 2 * kCount));
    CHECK(s.max_bias[2] == 0.0);
    CHECK(r.t_ramp == -1.0);
    CHECK_THAT(r.t_end, WithinAbs(t_end1 + 0.5 + kProbeStillWindowS, 0.05));
    // the elbow itself had not moved
    CHECK_THAT(seq.excursion(), WithinAbs(0.0, 1e-12));
    CHECK(seq.first().state() == State::kCeiling);
  }
  SECTION("the gravity term 0.06 Nm lower in leg 2") {
    Seen s;
    feed(seq, 0.0, 30.0, still, &s,
         [&](double t) { return t > t_end1 ? kGravity - 0.06 : kGravity; });
    const BreakawayProbe::Result& r = seq.second().result();
    CHECK(r.state == State::kPostureChanged);
    CHECK(r.gate_joint == -1);
    CHECK_THAT(r.gate_diff, WithinAbs(-0.06, 1e-9));
    CHECK(s.max_bias[2] == 0.0);
  }
  SECTION("2.5 degrees on the wrist bend and 0.04 Nm: leg 2 runs") {
    const auto at = [&](double t) {
      Posture q = kStart;
      if (t > t_end1) q[5] += 2.5 * kDeg;
      return q;
    };
    feed(seq, 0.0, 30.0, at, nullptr,
         [&](double t) { return t > t_end1 ? kGravity + 0.04 : kGravity; });
    CHECK(seq.second().state() == State::kCeiling);
  }
}

TEST_CASE("a leg 1 without a completed observation ends the sequence",
          "[breakaway_sequence]") {
  BreakawaySequence seq(shortCeiling(), 2);
  seq.start(0.0, kElbow, 1, kStart.data());
  const double t_ramp = kProbeStillWindowS;
  std::function<Posture(double)> at = still;
  State expect = State::kIdle;
  SECTION("the elbow moved against the bias") {
    at = [&](double t) {
      Posture q = kStart;
      if (t >= t_ramp + 0.7) q[kElbow] -= 6 * kCount;
      return q;
    };
    expect = State::kReverse;
  }
  SECTION("another joint moved") {
    at = [&](double t) {
      Posture q = kStart;
      if (t >= t_ramp + 0.7) q[kForearmTwist] += 10 * kCount;
      return q;
    };
    expect = State::kOtherMoved;
  }
  SECTION("the arm was never still") {
    at = [&](double t) {
      Posture q = kStart;
      q[kForearmTwist] += 0.01 * t;
      return q;
    };
    expect = State::kNotStill;
  }
  SECTION("a displacement pending at the ceiling") {
    // 2 ms before the staircase's end
    at = [&](double t) {
      Posture q = kStart;
      if (t >= t_ramp + 4 * kProbeStepS - 0.002) q[kElbow] += 3 * kCount;
      return q;
    };
    expect = State::kInconclusive;
  }
  Seen s;
  feed(seq, 0.0, 30.0, at, &s);
  CHECK(seq.first().state() == expect);
  CHECK(seq.finished());
  CHECK_FALSE(seq.running());
  CHECK_FALSE(seq.secondStarted());
  CHECK(seq.leg() == 1);
  CHECK(seq.second().state() == State::kIdle);
  CHECK(s.t_leg2 == -1.0);
  CHECK(seq.bias() == 0.0);
  CHECK(std::isnan(seq.excursion()));
}

TEST_CASE("abort() ends the running leg, and the sequence with it",
          "[breakaway_sequence]") {
  BreakawaySequence seq(shortCeiling(), 2);
  seq.start(0.0, kElbow, 1, kStart.data());
  const double t_end1 = kProbeStillWindowS + 4 * kProbeStepS;
  SECTION("in leg 1: no leg 2") {
    feed(seq, 0.0, kProbeStillWindowS + 0.7, still);
    CHECK_THAT(seq.bias(), WithinAbs(2 * kProbeStepNm, 1e-12));
    seq.abort(kProbeStillWindowS + 0.7);
    CHECK(seq.bias() == 0.0);
    CHECK(seq.first().state() == State::kAborted);
    Seen s;
    feed(seq, kProbeStillWindowS + 0.7, 30.0, still, &s);
    CHECK(seq.finished());
    CHECK_FALSE(seq.secondStarted());
    CHECK(s.max_bias[1] == 0.0);
  }
  SECTION("while leg 2 settles") {
    feed(seq, 0.0, t_end1 + 1.0, still);
    CHECK(seq.state() == State::kSettling);
    seq.abort(t_end1 + 1.0);
    CHECK(seq.second().state() == State::kAborted);
    CHECK(seq.first().state() == State::kCeiling);
    Seen s;
    feed(seq, t_end1 + 1.0, 30.0, still, &s);
    CHECK(seq.finished());
    CHECK(s.max_bias[2] == 0.0);
  }
  SECTION("in leg 2's staircase") {
    feed(seq, 0.0, t_end1 + kProbeStillWindowS + 1.2, still);
    CHECK_THAT(seq.bias(), WithinAbs(-3 * kProbeStepNm, 1e-12));
    seq.abort(t_end1 + kProbeStillWindowS + 1.2);
    CHECK(seq.bias() == 0.0);
    CHECK(seq.second().state() == State::kAborted);
    CHECK(seq.second().result().steps_held == 2);
    CHECK(seq.finished());
  }
  SECTION("after the end: nothing") {
    feed(seq, 0.0, 30.0, still);
    CHECK(seq.second().state() == State::kCeiling);
    seq.abort(30.0);
    CHECK(seq.second().state() == State::kCeiling);
    CHECK(seq.first().state() == State::kCeiling);
  }
}

TEST_CASE("leg 1's travel after its end is recorded until leg 2's staircase "
          "begins, and to the end when it never does",
          "[breakaway_sequence]") {
  BreakawaySequence seq(shortCeiling(), 2);
  seq.start(0.0, kElbow, 1, kStart.data());
  const double t_end1 = kProbeStillWindowS + 4 * kProbeStepS;
  feed(seq, 0.0, t_end1 + 1.0, still);
  REQUIRE(seq.first().state() == State::kCeiling);
  REQUIRE(seq.second().state() == State::kSettling);
  const auto moved = [](double counts) {
    Posture q = kStart;
    q[kElbow] += counts * kCount;
    return q;
  };
  SECTION("the sample of an abort while leg 2 settles (the motion stop's "
          "tripping sample), and the samples after it") {
    // the app's order on a trip: abort, then update with that sample
    const double t = t_end1 + 1.0 + kDt;
    seq.abort(t);
    (void)seq.update(t, moved(40).data(), kGravity);
    CHECK(seq.second().state() == State::kAborted);
    CHECK_THAT(seq.first().result().peak_after_rad,
               WithinAbs(40 * kCount, 1e-12));
    CHECK(seq.second().result().peak_after_rad == 0.0);
    (void)seq.update(t + kDt, moved(-55).data(), kGravity);
    CHECK_THAT(seq.first().result().peak_after_rad,
               WithinAbs(-55 * kCount, 1e-12));
    CHECK(seq.bias() == 0.0);
  }
  SECTION("after a leg 2 that was never still") {
    // the elbow keeps moving: no still window, then travel after not_still
    const auto drift = [&](double t) { return moved(20.0 * (t - t_end1)); };
    feed(seq, t_end1 + 1.0, t_end1 + kProbeStillDeadlineS + 2.0, drift);
    CHECK(seq.second().state() == State::kNotStill);
    CHECK_THAT(seq.first().result().peak_after_rad,
               WithinAbs(20.0 * (kProbeStillDeadlineS + 2.0) * kCount,
                         0.5 * kCount));
    CHECK(seq.second().result().peak_after_rad == 0.0);
  }
  SECTION("not once leg 2's staircase has begun: the sample that begins it "
          "is the last") {
    feed(seq, t_end1 + 1.0, t_end1 + kProbeStillWindowS + 0.2, still);
    REQUIRE(seq.second().state() == State::kRamping);
    CHECK(seq.first().result().peak_after_rad == 0.0);
    // leg 2's own detection: the elbow follows its bias (negative)
    feed(seq, t_end1 + kProbeStillWindowS + 0.2,
         t_end1 + kProbeStillWindowS + 0.3,
         [&](double) { return moved(-10); });
    CHECK(seq.second().state() == State::kOnset);
    CHECK(seq.first().result().peak_after_rad == 0.0);
    feed(seq, t_end1 + kProbeStillWindowS + 0.3,
         t_end1 + kProbeStillWindowS + 0.5,
         [&](double) { return moved(-25); });
    CHECK(seq.first().result().peak_after_rad == 0.0);
    CHECK_THAT(seq.second().result().peak_after_rad,
               WithinAbs(25 * kCount, 1e-12));
  }
}

TEST_CASE("in leg 2 a further move along leg 1's direction is a move "
          "against the bias",
          "[breakaway_sequence]") {
  BreakawaySequence seq(shortCeiling(), 2);
  seq.start(0.0, kElbow, 1, kStart.data());
  const double t_end1 = kProbeStillWindowS + 4 * kProbeStepS;
  const double t_move = t_end1 + kProbeStillWindowS + 0.7;
  const auto at = [&](double t) {
    Posture q = kStart;
    if (t >= t_move) q[kElbow] += 6 * kCount;
    return q;
  };
  feed(seq, 0.0, 30.0, at);
  CHECK(seq.second().state() == State::kReverse);
  CHECK(seq.second().result().steps_held == 1);
  CHECK(seq.finished());
  CHECK(seq.bias() == 0.0);
}

TEST_CASE("each leg decides the upper-arm twist's limit from its own still "
          "position, and records its own crossing of the old limit",
          "[breakaway_sequence][twist]") {
  constexpr int kTwist = 2;
  // Leg 1 stands with the twist at 9.5 degrees (inside the 10 degrees of
  // the wider limit), leg 2 at 10.5 (outside; 1 degree is within the
  // posture gate's 3). Whole counts: 108 and 119 counts from zero.
  const double in_range = 108 * kCount;
  const double out_of_range = 119 * kCount;
  BreakawaySequence seq(shortCeiling(), 2);
  Posture first = kStart;
  first[kTwist] = in_range;
  seq.start(0.0, kElbow, 1, first.data());
  // leg 1: still for 2 s, then the twist 8 counts away for its staircase
  // (levels of 0.5 s from 2.0 s; the ceiling at 4.0 s), then leg 2's
  // posture
  const auto at = [&](double t) {
    Posture q = kStart;
    q[kTwist] = in_range;
    if (t > 2.6 - 1e-9) q[kTwist] = in_range + 8 * kCount;
    if (t > 4.0 + 1e-9) q[kTwist] = out_of_range;
    return q;
  };
  feed(seq, 0.0, 4.0, at);
  CHECK(seq.first().state() == State::kCeiling);
  CHECK(seq.first().result().twist_limit_counts == 12);
  CHECK_THAT(seq.first().result().t_old_limit, WithinAbs(2.6, kDt + 1e-9));
  CHECK(seq.first().result().old_limit_level == 2);
  REQUIRE(seq.secondStarted());
  CHECK(seq.second().result().twist_limit_counts == 0);
  // leg 2 settles at the new twist and starts its staircase with the old
  // limit: seven counts end it
  feed(seq, 4.0, 6.3, at);
  REQUIRE(seq.second().state() == State::kRamping);
  CHECK(seq.second().result().twist_limit_counts == 6);
  const auto seven = [&](double) {
    Posture q = kStart;
    q[kTwist] = out_of_range + 7 * kCount;
    return q;
  };
  feed(seq, 6.3, 6.4, seven);
  CHECK(seq.second().state() == State::kOtherMoved);
  CHECK(seq.second().result().other_joint == kTwist);
  CHECK(seq.second().result().t_old_limit == -1.0);
  // leg 1's record is its own
  CHECK(seq.first().result().twist_limit_counts == 12);
}
