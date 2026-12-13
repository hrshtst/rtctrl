// GapArm's missed-tick semantics: a gap step advances the inner arm
// 1 + n periods with the last command held, and the next read shows the
// time jump with a sequence one step on.
#include <catch2/catch_test_macros.hpp>
#include <catch2/matchers/catch_matchers_floating_point.hpp>

#include <cmath>
#include <cstdint>
#include <stdexcept>
#include <vector>

#include "rtctrl/arm/gap_arm.hpp"
#include "rtctrl/arm/runner.hpp"

namespace arm = rtctrl::arm;
namespace model = rtctrl::model;
using Catch::Matchers::WithinAbs;

namespace {

constexpr double kDt = 0.001;

// A 1 ms arm whose sequence advances once per step; it records the
// tau[0] of the command in force at every step.
struct TickArm : arm::Arm {
  int dof() const override { return model::kCanonicalDof; }
  double dt() const override { return kDt; }
  bool activate() override { return true; }
  bool deactivate() override { return true; }
  bool setMode(arm::ControlMode) override { return true; }
  bool readState(arm::JointState& state,
                 arm::CommandSnapshot* cmds = nullptr) override {
    state.t = time;
    state.seq = seq;
    if (cmds != nullptr) {
      *cmds = arm::CommandSnapshot{};
      cmds->applied.target_seq = writes;  // marks the pass-through
    }
    return true;
  }
  bool writeCommand(const arm::JointCommand& cmd,
                    arm::CommandReceipt* receipt = nullptr) override {
    tau = zVecElemNC(cmd.tau.get(), 0);
    ++writes;
    if (receipt != nullptr) *receipt = {true, writes, time};
    return true;
  }
  bool step() override {
    if (steps_taken == fail_step_at) return false;
    held.push_back(tau);
    time += kDt;
    ++seq;
    ++steps_taken;
    return true;
  }
  double time = 0.0;
  std::uint64_t seq = 0;
  std::uint64_t writes = 0;
  double tau = -1.0;  // no command yet
  std::vector<double> held;
  std::size_t steps_taken = 0;
  std::size_t fail_step_at = static_cast<std::size_t>(-1);
};

struct Sample {
  double t;
  std::uint64_t seq;
};

// `cycles` cycles of read, write tau[0] = cycle index, step; returns the
// sample read at the top of each cycle plus one final read.
std::vector<Sample> drive(arm::GapArm& gap, int cycles) {
  std::vector<Sample> samples;
  arm::JointState state;
  arm::JointCommand cmd;
  cmd.mode = arm::ControlMode::Current;
  for (int k = 0; k < cycles; ++k) {
    REQUIRE(gap.readState(state));
    samples.push_back({state.t, state.seq});
    zVecElemNC(cmd.tau.get(), 0) = static_cast<double>(k);
    REQUIRE(gap.writeCommand(cmd));
    REQUIRE(gap.step());
  }
  REQUIRE(gap.readState(state));
  samples.push_back({state.t, state.seq});
  return samples;
}

// Periods between consecutive samples, and sequence steps.
std::vector<long> periods(const std::vector<Sample>& samples) {
  std::vector<long> out;
  for (std::size_t i = 1; i < samples.size(); ++i) {
    out.push_back(std::lround((samples[i].t - samples[i - 1].t) / kDt));
  }
  return out;
}

std::vector<std::uint64_t> seqSteps(const std::vector<Sample>& samples) {
  std::vector<std::uint64_t> out;
  for (std::size_t i = 1; i < samples.size(); ++i) {
    out.push_back(samples[i].seq - samples[i - 1].seq);
  }
  return out;
}

struct HoldController : arm::Controller {
  void update(const arm::JointState&, arm::JointCommand& cmd,
              double) override {
    cmd.mode = arm::ControlMode::Current;
  }
};

}  // namespace

TEST_CASE("a gap step advances 1 + n periods with the command held",
          "[gap_arm]") {
  TickArm inner;
  arm::GapArm gap(inner, std::vector<arm::ScheduledGap>{{2, 2}});
  const auto samples = drive(gap, 5);
  // the read after cycle 2 jumps 3 periods, its sequence by one
  CHECK(periods(samples) == std::vector<long>{1, 1, 3, 1, 1});
  CHECK(seqSteps(samples) == std::vector<std::uint64_t>{1, 1, 1, 1, 1});
  REQUIRE_THAT(samples[3].t, WithinAbs(0.005, 1e-12));
  CHECK(samples[3].seq == 3);
  // cycle 2's command stays applied over all three inner steps, and
  // nothing was written in between
  CHECK(inner.held == std::vector<double>{0, 1, 2, 2, 2, 3, 4});
  CHECK(inner.writes == 5);
  CHECK(gap.gaps() == 1);
  REQUIRE(gap.injected().size() == 1);
  CHECK(gap.injected()[0].cycle == 2);
  CHECK(gap.injected()[0].extra_periods == 2);
  CHECK(gap.cycles() == 5);
}

TEST_CASE("the schedule is honoured in any order and nowhere else",
          "[gap_arm]") {
  TickArm inner;
  arm::GapArm gap(inner,
                  std::vector<arm::ScheduledGap>{{5, 3}, {1, 1}, {6, 1}});
  const auto samples = drive(gap, 9);
  CHECK(periods(samples) ==
        std::vector<long>{1, 2, 1, 1, 1, 4, 2, 1, 1});
  for (const auto step : seqSteps(samples)) CHECK(step == 1);
  CHECK(gap.gaps() == 3);
  CHECK(gap.injected()[0].cycle == 1);
  CHECK(gap.injected()[1].cycle == 5);
  CHECK(gap.injected()[2].cycle == 6);
  CHECK(inner.steps_taken == 9 + 1 + 3 + 1);
}

TEST_CASE("an empty schedule forwards everything unchanged",
          "[gap_arm]") {
  TickArm inner;
  arm::GapArm gap(inner, std::vector<arm::ScheduledGap>{});
  CHECK(gap.dof() == inner.dof());
  CHECK(gap.dt() == kDt);
  const auto samples = drive(gap, 4);
  CHECK(periods(samples) == std::vector<long>{1, 1, 1, 1});
  CHECK(samples.back().seq == 4);
  CHECK(gap.gaps() == 0);
  // the command snapshot and the receipt come from the inner arm
  arm::JointState state;
  arm::CommandSnapshot snap;
  REQUIRE(gap.readState(state, &snap));
  CHECK(snap.applied.target_seq == inner.writes);
  arm::JointCommand cmd;
  arm::CommandReceipt receipt;
  REQUIRE(gap.writeCommand(cmd, &receipt));
  CHECK(receipt.submitted_seq == inner.writes);
}

TEST_CASE("a failed inner step inside a gap fails the step",
          "[gap_arm]") {
  TickArm inner;
  inner.fail_step_at = 4;  // the second extra step of cycle 2's gap
  arm::GapArm gap(inner, std::vector<arm::ScheduledGap>{{2, 3}});
  arm::JointState state;
  arm::JointCommand cmd;
  for (int k = 0; k < 2; ++k) {
    REQUIRE(gap.readState(state));
    REQUIRE(gap.writeCommand(cmd));
    REQUIRE(gap.step());
  }
  CHECK_FALSE(gap.step());
  CHECK(gap.gaps() == 0);  // only completed gaps count
}

TEST_CASE("invalid gap parameters are rejected", "[gap_arm]") {
  TickArm inner;
  using Schedule = std::vector<arm::ScheduledGap>;
  CHECK_THROWS_AS(arm::GapArm(inner, Schedule{{3, 0}}),
                  std::invalid_argument);
  CHECK_THROWS_AS(arm::GapArm(inner, Schedule{{-1, 1}}),
                  std::invalid_argument);
  CHECK_THROWS_AS(arm::GapArm(inner, Schedule{{4, 1}, {4, 2}}),
                  std::invalid_argument);
  CHECK_THROWS_AS(arm::GapArm(inner, arm::RandomGaps{1, 0.5, 1, 3}),
                  std::invalid_argument);
  CHECK_THROWS_AS(arm::GapArm(inner, arm::RandomGaps{1, 100.0, 0, 3}),
                  std::invalid_argument);
  CHECK_THROWS_AS(arm::GapArm(inner, arm::RandomGaps{1, 100.0, 3, 2}),
                  std::invalid_argument);
}

TEST_CASE("seeded gaps are deterministic and within their bounds",
          "[gap_arm]") {
  const arm::RandomGaps spec{7, 10.0, 1, 3};
  const auto runOnce = [](const arm::RandomGaps& random,
                          std::vector<Sample>* samples) {
    TickArm inner;
    arm::GapArm gap(inner, random);
    *samples = drive(gap, 2000);
    return gap.injected();
  };
  std::vector<Sample> a_samples, b_samples, c_samples;
  const auto a = runOnce(spec, &a_samples);
  const auto b = runOnce(spec, &b_samples);
  arm::RandomGaps other = spec;
  other.seed = 8;
  const auto c = runOnce(other, &c_samples);

  // same seed, same gaps (and the same feedback)
  REQUIRE(a.size() == b.size());
  for (std::size_t i = 0; i < a.size(); ++i) {
    CHECK(a[i].cycle == b[i].cycle);
    CHECK(a[i].extra_periods == b[i].extra_periods);
  }
  CHECK(periods(a_samples) == periods(b_samples));
  // another seed, other gaps
  bool differs = a.size() != c.size();
  for (std::size_t i = 0; !differs && i < a.size(); ++i) {
    differs = a[i].cycle != c[i].cycle ||
              a[i].extra_periods != c[i].extra_periods;
  }
  CHECK(differs);
  // about one gap per 10 cycles, each extra in [1, 3], all three seen
  CHECK(a.size() > 150);
  CHECK(a.size() < 250);
  int seen[4] = {};
  for (const auto& g : a) {
    REQUIRE(g.extra_periods >= 1);
    REQUIRE(g.extra_periods <= 3);
    ++seen[g.extra_periods];
  }
  CHECK(seen[1] > 0);
  CHECK(seen[2] > 0);
  CHECK(seen[3] > 0);
  // every injected gap shows as its own period count, sequence + 1
  for (const auto step : seqSteps(a_samples)) REQUIRE(step == 1);
  const auto p = periods(a_samples);
  for (const auto& g : a) {
    CHECK(p[static_cast<std::size_t>(g.cycle)] == 1 + g.extra_periods);
  }
}

TEST_CASE("through the runner a gap is a long measured interval, not a "
          "sequence gap",
          "[gap_arm]") {
  const arm::SamplePolicy policy = arm::replyPaced1kHzPolicy();
  HoldController ctl;
  {
    // 3 extra periods: a 4 ms interval, accepted and not long
    TickArm inner;
    arm::GapArm gap(inner, std::vector<arm::ScheduledGap>{{10, 3}});
    arm::RunReport report;
    CHECK(arm::run(gap, ctl, 0.05, nullptr, &report, policy));
    CHECK(report.long_intervals == 0);
    CHECK_THAT(report.max_interval, WithinAbs(0.004, 1e-9));
    CHECK(gap.gaps() == 1);
  }
  {
    // 6 extra periods: a 7 ms interval, counted as long
    TickArm inner;
    arm::GapArm gap(inner, std::vector<arm::ScheduledGap>{{10, 6}});
    arm::RunReport report;
    CHECK(arm::run(gap, ctl, 0.05, nullptr, &report, policy));
    CHECK(report.long_intervals == 1);
    CHECK_THAT(report.max_interval, WithinAbs(0.007, 1e-9));
  }
  {
    // 11 extra periods: a 12 ms interval stops the run in the next cycle
    TickArm inner;
    arm::GapArm gap(inner, std::vector<arm::ScheduledGap>{{10, 11}});
    arm::RunReport report;
    CHECK_FALSE(arm::run(gap, ctl, 0.05, nullptr, &report, policy));
    CHECK(report.end == arm::RunEnd::kSampleInterval);
    CHECK(report.cycle == 11);
  }
}
