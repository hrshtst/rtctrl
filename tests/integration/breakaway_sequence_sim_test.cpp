// x7_pd's breakaway probe in both directions within one launch
// (apps/gravity/breakaway_sequence.hpp) on the simulated elbow with dry
// friction, in the 1 kHz regime, wired as the app wires it: the release
// marker engages the controller, the engaging sample arms the motion stop
// and starts leg 1, every later sample checks the stop and then lets the
// sequence decide the next bias from the measured posture and the elbow's
// gravity term (JointPd's telemetry).
//
// What the simulation says:
//   * the arm keeps floating between the two staircases: no bias reaches
//     the elbow from leg 1's end until leg 2's own still window is over,
//     and leg 2 measures from the position leg 1 left the elbow in;
//   * with a friction F well inside a step and a gravity-model error b,
//     the leg along the error detects at the first level above F - b and
//     the other at the first level above F + b, whichever goes first; in
//     THIS simulation their mean and half difference then give F and b to
//     a step. On the arm two levels are two detections: the friction there
//     is not two constants, and leg 2 starts from a joint leg 1 moved;
//   * a leg 1 that reaches its ceiling is followed by leg 2 just the same;
//   * a forearm twist that rolls between the legs by more than the posture
//     tolerance leaves leg 2 without a staircase and without any bias;
//   * an abrupt release in leg 1 ends the run at the probed joint's own
//     motion stop: no leg 2;
//   * flicker, missed ticks and three cycles of dead time do not change
//     the two levels.
//
// A pass is necessary, never sufficient.
#include <catch2/catch_test_macros.hpp>
#include <catch2/matchers/catch_matchers_floating_point.hpp>

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <vector>

#include "common/gap_arm.hpp"
#include "common/lagged_arm.hpp"
#include "gravity/breakaway_probe.hpp"
#include "gravity/breakaway_sequence.hpp"
#include "gravity/motion_envelope.hpp"
#include "rtctrl/arm/crane_x7_tuning.hpp"
#include "rtctrl/arm/joint_pd.hpp"
#include "rtctrl/arm/runner.hpp"
#include "rtctrl/arm/sim_arm.hpp"
#include "rtctrl/model/chain_model.hpp"
#include "rtctrl/model/joint_map.hpp"

using Catch::Matchers::WithinAbs;
using rtctrl::arm::CommandReceipt;
using rtctrl::arm::CommandSnapshot;
using rtctrl::arm::ControlMode;
using rtctrl::arm::CycleObserver;
using rtctrl::arm::JointCommand;
using rtctrl::arm::JointPd;
using rtctrl::arm::JointState;
using rtctrl::arm::RunReport;
using rtctrl::arm::SimArm;
using rtctrl::model::ChainModel;
using rtctrl::model::JointMap;
using rtctrl::model::kCanonicalDof;
using x7::gravity::BreakawayProbe;
using x7::gravity::BreakawaySequence;
using x7::gravity::kEncoderCountRad;
using x7::gravity::kProbeExcursionRad;
using x7::gravity::kProbeStepNm;
using x7::gravity::MotionEnvelope;
using State = x7::gravity::BreakawayProbe::State;
namespace elbow = rtctrl::arm::tuning::elbow_pd;

namespace {

constexpr double kVelTau = 0.12;
constexpr const char* kModelPath = "models/crane_x7/crane_x7.ztk";
constexpr int kElbow = elbow::kJoint;
constexpr int kForearmTwist = 4;
constexpr double kEngageS = 0.5;  // the "release marker"

const std::vector<double> kPosture{-0.4, 0.3, 0.0, -1.5, 1.4, -0.45,
                                   -0.19, 0.0};

struct Case {
  double fs = 0.5625;      // elbow static friction [Nm]: mid-step with the
  double fk = 0.40;        // errors used below
  int first_sign = 1;
  double ceiling = 1.0;
  double bias_error = 0.0;  // a constant torque on the elbow [Nm]
  int delay_cycles = 1;
  bool gaps = false;
  double flicker = 0.0;
  // a torque pulse on the forearm twist, from leg 1's end on
  double twist_pulse = 0.0;
  double twist_pulse_s = 0.0;
  double duration = 80.0;
};

struct Result {
  bool ran = false;
  BreakawayProbe::Result leg1;
  BreakawayProbe::Result leg2;
  bool second_started = false;
  MotionEnvelope::Stop stop;
  double excursion = 0.0;          // the sequence's own [rad]
  double true_excursion = 0.0;     // the elbow's true travel between the
                                   // two staircases' starts [rad]
  // [Nm] largest |tau_bias| applied from two cycles after leg 1's end until
  // leg 2's staircase began (all of the run after leg 1 when it never did)
  double bias_between = 0.0;
  // [Nm] largest |tau_bias| applied from two cycles after the sequence
  // finished
  double bias_after_end = 0.0;
  double max_bias_leg[3] = {0.0, 0.0, 0.0};  // signed extremes per leg
  double min_bias_leg[3] = {0.0, 0.0, 0.0};
  double twist_roll_deg = 0.0;     // the forearm twist's true travel
  bool ended_early = false;
};

struct Observer : CycleObserver {
  Observer(SimArm& sim, JointPd& pd, const Case& c, Result& r)
      : sim_(sim), pd_(pd), case_(c), result_(r), seq_(params(c), 2) {
    envelope_.setJointDisplacementLimit(kElbow, kProbeExcursionRad);
  }

  static BreakawayProbe::Params params(const Case& c) {
    BreakawayProbe::Params p;
    p.ceiling_nm = c.ceiling;
    return p;
  }

  void record() {
    result_.leg1 = seq_.first().result();
    result_.leg2 = seq_.second().result();
    result_.second_started = seq_.secondStarted();
    result_.excursion = seq_.excursion();
  }

  bool observe(double t, const JointState& state, const CommandSnapshot&,
               const JointCommand&, const CommandReceipt&) override {
    JointState truth;
    if (!sim_.readState(truth)) return false;
    if (!have_twist0_) {
      twist0_ = truth.q[kForearmTwist];
      have_twist0_ = true;
    }
    result_.twist_roll_deg =
        std::max(result_.twist_roll_deg,
                 std::fabs(truth.q[kForearmTwist] - twist0_) * 180.0 / M_PI);
    if (!engage_asked_ && t >= kEngageS) engage_asked_ = pd_.engage();
    if (!pd_.engaged()) return true;
    double measured[kCanonicalDof];
    for (int i = 0; i < kCanonicalDof; ++i) measured[i] = state.q[i];
    if (!envelope_.armed()) {
      envelope_.arm(t, measured);
      seq_.start(t, kElbow, case_.first_sign, measured);
      return true;
    }
    if (envelope_.update(t, measured)) {
      result_.stop = envelope_.stop();
      (void)pd_.setBias(kElbow, 0.0);
      seq_.abort(t);
      record();
      return false;
    }
    const double gravity = pd_.telemetry(kElbow).tau_g;
    const double bias = seq_.update(t, measured, gravity);
    if (!pd_.setBias(kElbow, bias)) seq_.abort(t);
    record();
    const int leg = seq_.leg();
    result_.max_bias_leg[leg] = std::max(result_.max_bias_leg[leg], bias);
    result_.min_bias_leg[leg] = std::min(result_.min_bias_leg[leg], bias);
    const double applied = std::fabs(pd_.telemetry(kElbow).tau_bias);
    // the true positions at the two staircases' starts
    if (result_.leg1.t_ramp >= 0.0 && !have_q1_) {
      q1_ = truth.q[kElbow];
      have_q1_ = true;
    }
    if (result_.leg2.t_ramp >= 0.0 && !have_q2_) {
      q2_ = truth.q[kElbow];
      have_q2_ = true;
      result_.true_excursion = q2_ - q1_;
    }
    if (seq_.first().finished()) {
      // the bias decided at an end reaches the command one cycle later
      if (cycles_after_leg1_ >= 2 && result_.leg2.t_ramp < 0.0) {
        result_.bias_between = std::max(result_.bias_between, applied);
      }
      ++cycles_after_leg1_;
      if (case_.twist_pulse != 0.0) {
        const double since = t - result_.leg1.t_end;
        const bool on = since < case_.twist_pulse_s;
        if (on != pulse_on_) {
          sim_.setDisturbance(kForearmTwist, on ? case_.twist_pulse : 0.0);
          pulse_on_ = on;
        }
      }
    }
    if (seq_.finished()) {
      if (cycles_after_end_ >= 2) {
        result_.bias_after_end = std::max(result_.bias_after_end, applied);
      }
      ++cycles_after_end_;
      const double t_end = result_.second_started ? result_.leg2.t_end
                                                  : result_.leg1.t_end;
      if (t > t_end + 1.5) {
        result_.ended_early = true;
        return false;
      }
    }
    return true;
  }

  SimArm& sim_;
  JointPd& pd_;
  const Case& case_;
  Result& result_;
  MotionEnvelope envelope_;
  BreakawaySequence seq_;
  bool engage_asked_ = false;
  bool pulse_on_ = false;
  bool have_twist0_ = false;
  double twist0_ = 0.0;
  bool have_q1_ = false;
  bool have_q2_ = false;
  double q1_ = 0.0;
  double q2_ = 0.0;
  int cycles_after_leg1_ = 0;
  int cycles_after_end_ = 0;
};

Result runCase(const Case& c) {
  SimArm::Options opt;
  opt.model_path = kModelPath;
  opt.initial_q8 = kPosture;
  opt.control_dt = 0.001;
  opt.reflected_inertia8.assign(kCanonicalDof, 0.05);
  opt.numeric_damping_ratio8.assign(kCanonicalDof,
                                    opt.numeric_damping_ratio);
  opt.numeric_damping_ratio8[kElbow] = 0.0;
  // every arm joint held by its own friction, as on the arm
  opt.static_friction8 = {1.5, 1.5, 0.6, c.fs, 0.05, 0.2, 0.2, 0.0};
  opt.kinetic_friction8 = {1.2, 1.2, 0.5, c.fk, 0.04, 0.15, 0.15, 0.0};
  SimArm sim{opt};
  if (c.bias_error != 0.0) sim.setDisturbance(kElbow, c.bias_error);
  x7::LaggedArmOptions lag;
  lag.delay_cycles = c.delay_cycles;
  lag.first_passthrough = false;
  lag.pos_flicker = c.flicker;
  x7::LaggedArm lagged{sim, kVelTau, lag};
  ChainModel model{opt.model_path};
  JointMap map{model};
  JointPd pd{model, map};
  pd.setJoint(kElbow, 0.0, 0.0, elbow::kTorqueCapNm);  // no feedback
  pd.setBiasLimit(kElbow, c.ceiling);
  pd.setDeferredEngage(true);

  Result r;
  REQUIRE(sim.setMode(ControlMode::Current));
  REQUIRE(sim.activate());
  Observer observer{sim, pd, c, r};
  RunReport report;
  if (c.gaps) {
    const x7::RandomGaps frequent{20261201, 100.0, 1, 3};
    x7::GapArm robot(lagged, frequent);
    r.ran = rtctrl::arm::run(robot, pd, c.duration, &observer, &report,
                             rtctrl::arm::replyPaced1kHzPolicy());
  } else {
    r.ran = rtctrl::arm::run(lagged, pd, c.duration, &observer, &report,
                             rtctrl::arm::replyPaced1kHzPolicy());
  }
  r.ran = r.ran || r.ended_early;
  return r;
}

void print(const char* what, const Case& c, const Result& r) {
  std::printf(
      "sequence sim %-9s Fs %.4f Fk %.3f first %+d ceil %.1f err %+.2f "
      "delay %d gaps %d flicker %.1f | leg 1 %-12s %.3f/%.3f Nm (ramp %.2f, "
      "end %.2f s) | leg 2 %-15s %.3f/%.3f Nm (ramp %.2f, end %.2f s) | "
      "excursion %+.3f deg, twist rolled %.2f deg, bias between %.4f Nm%s\n",
      what, c.fs, c.fk, c.first_sign, c.ceiling, c.bias_error,
      c.delay_cycles, c.gaps ? 1 : 0, c.flicker,
      x7::gravity::probeStateName(r.leg1.state), r.leg1.undetected_nm,
      r.leg1.detected_nm, r.leg1.t_ramp, r.leg1.t_end,
      x7::gravity::probeStateName(r.leg2.state), r.leg2.undetected_nm,
      r.leg2.detected_nm, r.leg2.t_ramp, r.leg2.t_end,
      r.excursion * 180.0 / M_PI, r.twist_roll_deg, r.bias_between,
      r.stop.kind != MotionEnvelope::Kind::kNone ? "  MOTION STOP" : "");
}

// The first level of the staircase above a threshold T [Nm].
double firstLevelAbove(double threshold) {
  return kProbeStepNm * (std::floor(threshold / kProbeStepNm + 1e-9) + 1.0);
}

// What every completed two-leg run must show, whatever its levels.
void checkBetweenLegs(const Case& c, const Result& r) {
  REQUIRE(r.ran);
  REQUIRE(r.second_started);
  CHECK(r.stop.kind == MotionEnvelope::Kind::kNone);
  CHECK(r.leg1.sign == c.first_sign);
  CHECK(r.leg2.sign == -c.first_sign);
  // leg 2 began in the sample that ended leg 1, and its staircase only
  // after a still window of its own
  CHECK_THAT(r.leg2.t_start, WithinAbs(r.leg1.t_end, 1e-9));
  CHECK(r.leg2.t_ramp >= r.leg1.t_end + 2.0 - 1e-6);
  // nothing but gravity support on the elbow in between, and after the end
  CHECK(r.bias_between == 0.0);
  CHECK(r.bias_after_end == 0.0);
  // each leg's bias has its own direction only
  if (c.first_sign > 0) {
    CHECK(r.min_bias_leg[1] == 0.0);
    CHECK(r.max_bias_leg[2] == 0.0);
  } else {
    CHECK(r.max_bias_leg[1] == 0.0);
    CHECK(r.min_bias_leg[2] == 0.0);
  }
  // leg 2 measures from where leg 1 left the elbow
  CHECK_THAT(r.excursion, WithinAbs(r.true_excursion, 1.5 * kEncoderCountRad));
}

}  // namespace

TEST_CASE("breakaway sequence: both directions in one launch detect at the "
          "first levels above F - b and F + b, whichever goes first",
          "[sim][breakaway][breakaway_sequence]") {
  // The sliding friction stays above the gravity error in every case: below
  // it the elbow would not stop by itself once loose (the abrupt release,
  // its own case further down).
  for (const double error : {0.0, 0.1, -0.2}) {
    for (const double ratio : {1.0, 0.5}) {
      for (const int first : {1, -1}) {
        Case c;
        c.fk = ratio * c.fs;
        c.bias_error = error;
        c.first_sign = first;
        const Result r = runCase(c);
        print("pair", c, r);
        INFO("error " << error << " ratio " << ratio << " first " << first);
        checkBetweenLegs(c, r);
        REQUIRE(r.leg1.state == State::kOnset);
        REQUIRE(r.leg2.state == State::kOnset);
        // a positive bias works with a positive error
        const double positive = firstLevelAbove(c.fs - error);
        const double negative = firstLevelAbove(c.fs + error);
        const BreakawayProbe::Result& pos = first > 0 ? r.leg1 : r.leg2;
        const BreakawayProbe::Result& neg = first > 0 ? r.leg2 : r.leg1;
        CHECK_THAT(pos.detected_nm, WithinAbs(positive, 1e-9));
        CHECK_THAT(neg.detected_nm, WithinAbs(negative, 1e-9));
        // in this simulation (two constants, and a friction that is the
        // same after leg 1's slip) the pair gives F and b to a step
        CHECK_THAT(0.5 * (pos.detected_nm + neg.detected_nm),
                   WithinAbs(c.fs, kProbeStepNm));
        CHECK_THAT(0.5 * (neg.detected_nm - pos.detected_nm),
                   WithinAbs(error, kProbeStepNm));
        // leg 1 moved the elbow along its own direction, by less than the
        // posture tolerance, and leg 2 started from there
        CHECK(first * r.excursion > 0.0);
        CHECK(std::fabs(r.excursion) < x7::gravity::kProbeMatchPostureRad);
        // the gate saw leg 1's posture
        CHECK(r.leg2.gate_joint == -1);
        CHECK(r.leg2.gate_diff == 0.0);
        CHECK(std::fabs(r.leg2.gravity_still_nm - r.leg1.gravity_still_nm) <
              x7::gravity::kProbeMatchGravityNm);
      }
    }
  }
}

TEST_CASE("breakaway sequence: a leg 1 that reaches its ceiling is followed "
          "by leg 2",
          "[sim][breakaway][breakaway_sequence]") {
  // F + |b| above the 0.6 Nm ceiling one way, F - |b| below it the other
  for (const int first : {1, -1}) {
    Case c;
    c.ceiling = 0.6;
    c.bias_error = -0.2;  // positive needs 0.7625 Nm, negative 0.3625 Nm
    c.first_sign = first;
    const Result r = runCase(c);
    print("ceiling", c, r);
    INFO("first " << first);
    checkBetweenLegs(c, r);
    const BreakawayProbe::Result& pos = first > 0 ? r.leg1 : r.leg2;
    const BreakawayProbe::Result& neg = first > 0 ? r.leg2 : r.leg1;
    CHECK(pos.state == State::kCeiling);
    CHECK(pos.steps_held == 24);
    CHECK_THAT(pos.undetected_nm, WithinAbs(0.6, 1e-9));
    REQUIRE(neg.state == State::kOnset);
    CHECK_THAT(neg.detected_nm, WithinAbs(0.375, 1e-9));
    if (first > 0) {
      // nothing moved in leg 1: leg 2 starts where leg 1 did
      CHECK(std::fabs(r.excursion) <= 0.5 * kEncoderCountRad);
    }
  }
  SECTION("both legs at their ceiling") {
    Case c;
    c.ceiling = 0.3;
    const Result r = runCase(c);
    print("ceilings", c, r);
    checkBetweenLegs(c, r);
    CHECK(r.leg1.state == State::kCeiling);
    CHECK(r.leg2.state == State::kCeiling);
    CHECK(r.leg2.steps_held == 12);
    CHECK(std::fabs(r.excursion) <= 0.5 * kEncoderCountRad);
  }
}

TEST_CASE("breakaway sequence: a forearm twist that rolls between the legs "
          "leaves leg 2 without a staircase",
          "[sim][breakaway][breakaway_sequence]") {
  Case c;
  c.ceiling = 0.3;         // leg 1 ends at its ceiling, the elbow untouched
  c.twist_pulse = 0.25;    // a push on the forearm twist for 0.15 s
  c.twist_pulse_s = 0.15;
  const Result r = runCase(c);
  print("rolled", c, r);
  REQUIRE(r.ran);
  REQUIRE(r.second_started);
  CHECK(r.stop.kind == MotionEnvelope::Kind::kNone);
  CHECK(r.leg1.state == State::kCeiling);
  // the roll is beyond the 3-degree tolerance and inside the 30-degree stop
  CHECK(r.twist_roll_deg > 3.5);
  CHECK(r.twist_roll_deg < 25.0);
  CHECK(r.leg2.state == State::kPostureChanged);
  CHECK(r.leg2.gate_joint == kForearmTwist);
  CHECK(std::fabs(r.leg2.gate_diff) > x7::gravity::kProbeMatchPostureRad);
  CHECK(r.leg2.t_ramp == -1.0);
  CHECK(r.bias_between == 0.0);
  CHECK(r.bias_after_end == 0.0);
  CHECK(r.max_bias_leg[2] == 0.0);
  CHECK(r.min_bias_leg[2] == 0.0);
}

TEST_CASE("breakaway sequence: an abrupt release in leg 1 ends the run at "
          "the motion stop, with no leg 2",
          "[sim][breakaway][breakaway_sequence]") {
  // the residual gravity error exceeds the sliding friction: once loose the
  // elbow does not stop by itself (the one-direction case, here as leg 1)
  Case c;
  c.fs = 0.56;
  c.fk = 0.06;
  c.bias_error = 0.2;
  const Result r = runCase(c);
  print("abrupt", c, r);
  CHECK(r.leg1.state == State::kOnset);
  CHECK(r.stop.kind == MotionEnvelope::Kind::kDisplacement);
  CHECK(r.stop.joint == kElbow);
  // leg 2 existed (leg 1 had detected) and was ended while it settled
  CHECK(r.second_started);
  CHECK(r.leg2.state == State::kAborted);
  CHECK(r.leg2.t_ramp == -1.0);
  CHECK(r.max_bias_leg[2] == 0.0);
  CHECK(r.min_bias_leg[2] == 0.0);
}

TEST_CASE("breakaway sequence: the two levels survive flicker, missed ticks "
          "and three cycles of dead time",
          "[sim][breakaway][breakaway_sequence]") {
  Case base;
  base.bias_error = 0.1;
  const Result clean = runCase(base);
  REQUIRE(clean.leg1.state == State::kOnset);
  REQUIRE(clean.leg2.state == State::kOnset);
  struct Variant {
    const char* what;
    double flicker;
    bool gaps;
    int delay;
  };
  for (const Variant& v :
       {Variant{"flicker", 1.0, false, 1}, Variant{"gaps", 0.0, true, 1},
        Variant{"delay", 0.0, false, 3}, Variant{"all", 1.0, true, 3}}) {
    Case c = base;
    c.flicker = v.flicker;
    c.gaps = v.gaps;
    c.delay_cycles = v.delay;
    const Result r = runCase(c);
    print(v.what, c, r);
    INFO(v.what);
    REQUIRE(r.ran);
    REQUIRE(r.second_started);
    CHECK(r.leg1.state == State::kOnset);
    CHECK(r.leg2.state == State::kOnset);
    CHECK_THAT(r.leg1.detected_nm, WithinAbs(clean.leg1.detected_nm, 1e-9));
    CHECK_THAT(r.leg2.detected_nm, WithinAbs(clean.leg2.detected_nm, 1e-9));
    CHECK(r.bias_between == 0.0);
    CHECK(r.bias_after_end == 0.0);
  }
}
