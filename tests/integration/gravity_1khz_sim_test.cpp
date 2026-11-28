// Sim acceptance of gravity compensation in the reply-paced 1 kHz regime:
// a 1 ms control period, one cycle of command dead time and missed
// feedback ticks, run under replyPaced1kHzPolicy(). The float bound and
// its measurement are those of gravity_sim_test.cpp (100 Hz).
#include <catch2/catch_test_macros.hpp>
#include <catch2/matchers/catch_matchers_floating_point.hpp>

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <vector>

#include "common/gap_arm.hpp"
#include "common/lagged_arm.hpp"
#include "rtctrl/arm/gravity_comp.hpp"
#include "rtctrl/arm/runner.hpp"
#include "rtctrl/arm/sim_arm.hpp"
#include "rtctrl/model/chain_model.hpp"
#include "rtctrl/model/joint_map.hpp"

using Catch::Matchers::WithinAbs;
using rtctrl::arm::ControlMode;
using rtctrl::arm::GravityComp;
using rtctrl::arm::JointState;
using rtctrl::arm::RunEnd;
using rtctrl::arm::RunReport;
using rtctrl::arm::SimArm;
using rtctrl::model::ChainModel;
using rtctrl::model::JointMap;
using rtctrl::model::kCanonicalDof;

namespace {

constexpr double kDriftBound = 0.05;  // [rad] gravity_sim_test.cpp's bound
constexpr double kVelTau = 0.12;      // LaggedArm's usual dq lag [s]

SimArm::Options floatOptions() {
  SimArm::Options opt;
  opt.model_path = "models/crane_x7/crane_x7.ztk";
  // the 100 Hz test's strongly gravity-loaded pose
  opt.initial_q8 = {0.0, 0.8, 0.0, -1.3, 0.0, -0.5, 0.0, 0.2};
  // 1 ms control period. sim_dt stays at the 100 Hz test's 1e-4 s (ten
  // substeps per period): the integrator's stability depends on sim_dt
  // alone, and the numeric damping is scaled by it, so the plant is the
  // one the 100 Hz acceptance floats.
  opt.control_dt = 0.001;
  return opt;
}

x7::LaggedArmOptions lagOptions() {
  x7::LaggedArmOptions lag;
  // The command accepted at cycle k is applied at cycle k + 1, so it
  // acts 1 ms after its sample and holds for 1 ms: about 1.5 ms of
  // effective dead time, as measured on the reply-paced loop. The
  // zero-preloaded queue (first_passthrough = false) gives this
  // pipeline from the first cycle on; the legacy passthrough would apply
  // the first command with no delay at all. The cost is one period of
  // zero current at the start (the preload), which the drift includes.
  lag.delay_cycles = 1;
  lag.first_passthrough = false;
  // Encoder quantization and the servo-style dq estimate stay on, as on
  // the hardware's feedback (GravityComp reads only q).
  return lag;
}

// SimArm -> LaggedArm; the test wraps `lagged` in a GapArm. Drift is
// measured on the SimArm itself, as in the 100 Hz test.
struct Float1kHz {
  Float1kHz() {
    REQUIRE(sim.setMode(ControlMode::Current));
    REQUIRE(sim.activate());
    REQUIRE(sim.readState(initial));
  }

  // Per-joint float checks of the 100 Hz test; returns the largest
  // drift over the joints.
  double checkFloat() {
    JointState final;
    REQUIRE(sim.readState(final));
    double max_drift = 0.0;
    for (int i = 0; i < kCanonicalDof; ++i) {
      INFO("joint " << i);
      const double drift = std::fabs(final.q[i] - initial.q[i]);
      CHECK(drift < kDriftBound);
      CHECK(std::isfinite(final.dq[i]));
      max_drift = std::max(max_drift, drift);
    }
    return max_drift;
  }

  SimArm::Options opt = floatOptions();
  SimArm sim{opt};
  x7::LaggedArm lagged{sim, kVelTau, lagOptions()};
  ChainModel model{opt.model_path};
  JointMap map{model};
  GravityComp controller{model, map};
  JointState initial;
};

// About one gap per 100 cycles, 1 to 3 missed ticks (2 to 4 ms
// intervals): far more often than the hardware shows.
constexpr x7::RandomGaps kFrequentGaps{20261128, 100.0, 1, 3};

}  // namespace

TEST_CASE("gravity compensation floats the arm at 1 kHz with dead time "
          "and 2 to 4 ms feedback gaps",
          "[gravity][sim][1khz]") {
  // Case D (comparison): the same loop without gaps.
  double drift_no_gaps = 0.0;
  {
    Float1kHz f;
    x7::GapArm robot(f.lagged, std::vector<x7::ScheduledGap>{});
    RunReport report;
    REQUIRE(rtctrl::arm::run(robot, f.controller, 10.0, nullptr, &report,
                             rtctrl::arm::replyPaced1kHzPolicy()));
    CHECK(report.end == RunEnd::kCompleted);
    CHECK(report.long_intervals == 0);
    CHECK_THAT(report.max_interval, WithinAbs(0.001, 1e-9));
    CHECK(robot.gaps() == 0);
    drift_no_gaps = f.checkFloat();
  }
  // Case A: frequent pseudo-random gaps.
  double drift_gaps = 0.0;
  {
    Float1kHz f;
    x7::GapArm robot(f.lagged, kFrequentGaps);
    RunReport report;
    REQUIRE(rtctrl::arm::run(robot, f.controller, 10.0, nullptr, &report,
                             rtctrl::arm::replyPaced1kHzPolicy()));
    CHECK(report.end == RunEnd::kCompleted);
    CHECK(report.run_t >= 10.0 - 1e-9);
    CHECK(report.long_intervals == 0);
    // The gaps were really injected, all three sizes, and the runner
    // saw the largest one.
    CHECK(robot.gaps() > 50);
    int largest = 0;
    for (const auto& gap : robot.injected()) {
      largest = std::max(largest, gap.extra_periods);
    }
    CHECK(largest == 3);
    CHECK_THAT(report.max_interval, WithinAbs(0.004, 1e-9));
    drift_gaps = f.checkFloat();
    CAPTURE(robot.gaps());
  }
  CAPTURE(drift_gaps, drift_no_gaps);
  std::printf("gravity 1 kHz float: max drift %.6f rad with gaps (case A), "
              "%.6f rad without (case D), bound %.3f rad\n",
              drift_gaps, drift_no_gaps, kDriftBound);
  CHECK(drift_gaps < kDriftBound);
}

TEST_CASE("one 7 ms feedback gap at 1 kHz is a long interval, not a stop",
          "[gravity][sim][1khz]") {
  Float1kHz f;
  constexpr long kGapCycle = 1000;
  x7::GapArm robot(f.lagged,
                   std::vector<x7::ScheduledGap>{{kGapCycle, 6}});
  RunReport report;
  REQUIRE(rtctrl::arm::run(robot, f.controller, 2.0, nullptr, &report,
                           rtctrl::arm::replyPaced1kHzPolicy()));
  CHECK(report.end == RunEnd::kCompleted);
  CHECK(robot.gaps() == 1);
  CHECK(report.long_intervals == 1);
  CHECK_THAT(report.max_interval, WithinAbs(0.007, 1e-9));
  f.checkFloat();
}

TEST_CASE("one 12 ms feedback gap at 1 kHz stops the run",
          "[gravity][sim][1khz]") {
  Float1kHz f;
  constexpr long kGapCycle = 1000;
  x7::GapArm robot(f.lagged,
                   std::vector<x7::ScheduledGap>{{kGapCycle, 11}});
  RunReport report;
  CHECK_FALSE(rtctrl::arm::run(robot, f.controller, 2.0, nullptr, &report,
                               rtctrl::arm::replyPaced1kHzPolicy()));
  CHECK(report.end == RunEnd::kSampleInterval);
  // the gap step is cycle kGapCycle's; its read is the next cycle's
  CHECK(report.cycle == kGapCycle + 1);
  CHECK(robot.gaps() == 1);
  CHECK_THAT(report.final_sample_t - report.accepted_sample_t,
             WithinAbs(0.012, 1e-9));
  CHECK(report.long_intervals == 0);
}
