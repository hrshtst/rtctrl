// Sim acceptance of x7_pd's breakaway probe (gravity/breakaway_probe.hpp)
// on the elbow, written for review before the probe runs on the arm.
//
// The simulated arm has dry friction with separate sticking and sliding
// (SimArm static_friction8 / kinetic_friction8): a stuck joint stays
// exactly still while the net torque on it is inside the static limit and
// slides against the kinetic torque beyond it. The loop is the reply-paced
// 1 kHz regime as in joint_pd_elbow_sim_test: one cycle of command dead
// time (three in one case), encoder quantization, optional one-count
// flicker and missed feedback ticks, the app's deferred engagement, and the
// app's motion stop with the probe joint's own 5-degree limit. The
// controller is arm::JointPd with ZERO gains on the elbow and the probe's
// bias (setBias), as the app runs it: every joint floats on gravity
// compensation, and the elbow carries the staircase.
//
// What the cases pin:
//   * the probe reports the first COMMANDED level at which it DETECTED a
//     sustained displacement. With a planted static friction well inside a
//     step that is the first level above it, in both directions, for stiff
//     and light rotors and for sliding friction from equal to the static
//     value down to a tenth of it;
//   * it is NOT a bracket of the friction to one step (gate-2 follow-up
//     review): planted a hair below a level, the joint starts sliding on
//     that level too slowly to be detected within its dwell, the detection
//     comes a level late, and the level reported as held has seen motion
//     below the encoder's resolution; planted a hair below the ceiling,
//     the run ends as "ceiling" with the joint having moved. In the cases
//     simulated here the planted friction lies within two steps below the
//     detected level; that describes these cases and is no bound for the
//     arm;
//   * a gravity-model error b on the elbow shifts the two directions'
//     thresholds to F_s - b and F_s + b: their mean recovers F_s and half
//     their difference b, which is why the probe is run both ways from one
//     posture;
//   * how far the elbow travels after the onset, and the case in which it
//     does not stop by itself (the residual gravity error exceeds the
//     sliding friction): the motion stop's 5-degree limit ends that run;
//   * no motion below the ceiling is reported as a one-sided bound, with
//     the elbow exactly still throughout;
//   * the probe does not start on an arm that is not still, and ends
//     without a measurement when another joint moves or the elbow is
//     pushed against the bias.
// Not in this sim: gear flexibility, backlash, stiction that depends on
// dwell time, load or temperature, and presliding displacement.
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
using x7::gravity::kProbeCeilingNm;
using x7::gravity::kProbeExcursionRad;
using x7::gravity::kProbeStepNm;
using x7::gravity::MotionEnvelope;
using State = x7::gravity::BreakawayProbe::State;
namespace elbow = rtctrl::arm::tuning::elbow_pd;

namespace {

constexpr double kVelTau = 0.12;  // LaggedArm's servo-style dq lag [s]
constexpr const char* kModelPath = "models/crane_x7/crane_x7.ztk";
constexpr int kElbow = elbow::kJoint;
constexpr int kForearmTwist = 4;
constexpr double kEngageS = 0.5;  // the "release marker"

// The posture of the 2026-12-01 sitting: the elbow bent by about a right
// angle (1.2 Nm of gravity support on it), the forearm twist at its rest.
const std::vector<double> kPosture{-0.4, 0.3, 0.0, -1.5, 1.4, -0.45,
                                   -0.19, 0.0};

struct Case {
  double fs = 0.56;       // elbow static friction [Nm]
  double fk = 0.40;       // elbow kinetic friction [Nm]
  int sign = 1;
  double ceiling = kProbeCeilingNm;  // the run's ceiling [Nm]
  double rotor = 0.05;    // reflected inertia on the elbow alone [kg m^2]
  double bias_error = 0.0;  // constant torque on the elbow: a gravity-model
                            // error the compensation does not carry [Nm]
  int delay_cycles = 1;
  bool gaps = false;
  double flicker = 0.0;
  // the forearm twist: its friction, and a torque on it from push_start
  double twist_fs = 0.05;
  double twist_fk = 0.04;
  double twist_push = 0.0;
  double twist_push_start = 0.0;
  // a torque on the elbow from push_start (a hand)
  double elbow_push = 0.0;
  double elbow_push_start = 0.0;
  double duration = 30.0;
};

struct Result {
  bool ran = false;
  BreakawayProbe::Result probe;
  MotionEnvelope::Stop stop;
  double max_bias = 0.0;           // [Nm] largest |bias| handed to the PD
  double bias_after_end = 0.0;     // [Nm] largest |bias| applied after the
                                   // probe ended (two cycles later on)
  double peak_true_deg = 0.0;      // elbow's largest true displacement from
                                   // the staircase's start, along the bias
  // [rad] the elbow's largest true displacement while a level that the
  // probe reports as held (below the onset's level) was applied
  double moved_while_held = 0.0;
  bool ended_early = false;        // the harness stopped after the probe
  double final_speed = 0.0;        // [rad/s] true, at the end of the run
  double t_end = 0.0;
};

struct Observer : CycleObserver {
  Observer(SimArm& sim, JointPd& pd, const Case& c, Result& r)
      : sim_(sim), pd_(pd), case_(c), result_(r), probe_(params(c)) {
    envelope_.setJointDisplacementLimit(kElbow, kProbeExcursionRad);
  }

  static BreakawayProbe::Params params(const Case& c) {
    BreakawayProbe::Params p;
    p.ceiling_nm = c.ceiling;
    return p;
  }

  bool observe(double t, const JointState& state, const CommandSnapshot&,
               const JointCommand&, const CommandReceipt&) override {
    JointState truth;
    if (!sim_.readState(truth)) return false;
    result_.t_end = t;
    result_.final_speed = truth.dq[kElbow];
    if (case_.twist_push != 0.0 && !twist_pushed_ &&
        t >= case_.twist_push_start) {
      sim_.setDisturbance(kForearmTwist, case_.twist_push);
      twist_pushed_ = true;
    }
    if (case_.elbow_push != 0.0 && !elbow_pushed_ &&
        t >= case_.elbow_push_start) {
      sim_.setDisturbance(kElbow, case_.bias_error + case_.elbow_push);
      elbow_pushed_ = true;
    }
    // as the app: the marker engages the controller; the engaging sample
    // arms the motion stop and starts the probe; every later sample checks
    // the stop first, then lets the probe decide the next bias
    if (!engage_asked_ && t >= kEngageS) engage_asked_ = pd_.engage();
    if (!pd_.engaged()) return true;
    double measured[kCanonicalDof];
    for (int i = 0; i < kCanonicalDof; ++i) measured[i] = state.q[i];
    if (!envelope_.armed()) {
      envelope_.arm(t, measured);
      probe_.start(t, kElbow, case_.sign, measured);
      return true;
    }
    if (envelope_.update(t, measured)) {
      result_.stop = envelope_.stop();
      (void)pd_.setBias(kElbow, 0.0);
      probe_.abort(t);
      result_.probe = probe_.result();
      return false;
    }
    const bool was_ramping = probe_.state() == State::kRamping;
    const int level_before = probe_.level();
    const double bias = probe_.update(t, measured);
    if (!pd_.setBias(kElbow, bias)) probe_.abort(t);
    result_.probe = probe_.result();
    result_.max_bias = std::max(result_.max_bias, std::fabs(bias));
    const double applied = std::fabs(pd_.telemetry(kElbow).tau_bias);
    if (probe_.state() == State::kRamping && !have_ramp_q_) {
      q_ramp_ = truth.q[kElbow];
      have_ramp_q_ = true;
    }
    if (have_ramp_q_) {
      const double d = case_.sign * (truth.q[kElbow] - q_ramp_);
      // per level: the largest true displacement while it was the level
      if (was_ramping && level_before < kLevels) {
        moved_at_level_[level_before] =
            std::max(moved_at_level_[level_before], std::fabs(d));
      }
      result_.peak_true_deg =
          std::max(result_.peak_true_deg, d * 180.0 / M_PI);
    }
    result_.moved_while_held = 0.0;
    for (int k = 0; k <= result_.probe.steps_held && k < kLevels; ++k) {
      result_.moved_while_held =
          std::max(result_.moved_while_held, moved_at_level_[k]);
    }
    if (probe_.finished()) {
      // the bias decided at the end reaches the command one cycle later
      if (cycles_after_end_ >= 2) {
        result_.bias_after_end = std::max(result_.bias_after_end, applied);
      }
      ++cycles_after_end_;
      // enough of the aftermath: the elbow has stopped or been stopped
      if (t > result_.probe.t_end + 1.5) {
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
  BreakawayProbe probe_;
  bool engage_asked_ = false;
  bool twist_pushed_ = false;
  bool elbow_pushed_ = false;
  bool have_ramp_q_ = false;
  double q_ramp_ = 0.0;
  int cycles_after_end_ = 0;
  static constexpr int kLevels = 64;
  double moved_at_level_[kLevels] = {};
};

Result runCase(const Case& c) {
  SimArm::Options opt;
  opt.model_path = kModelPath;
  opt.initial_q8 = kPosture;
  opt.control_dt = 0.001;
  opt.reflected_inertia8.assign(kCanonicalDof, 0.05);
  opt.reflected_inertia8[kElbow] = c.rotor;
  // the elbow's own simulator damping off: the friction under test is the
  // only thing that holds or brakes it
  opt.numeric_damping_ratio8.assign(kCanonicalDof,
                                    opt.numeric_damping_ratio);
  opt.numeric_damping_ratio8[kElbow] = 0.0;
  // every arm joint is held by its own friction, as on the arm; the
  // forearm twist's is small (it rolled by itself on 2026-11-30)
  opt.static_friction8 = {1.5, 1.5, 0.6, c.fs, c.twist_fs, 0.2, 0.2, 0.0};
  opt.kinetic_friction8 = {1.2, 1.2, 0.5, c.fk, c.twist_fk, 0.15, 0.15, 0.0};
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
  pd.setBiasLimit(kElbow, c.ceiling);  // as the app: the run's ceiling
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
  // the harness's own early end is a completed run
  r.ran = r.ran || r.ended_early;
  return r;
}

void print(const char* what, const Case& c, const Result& r) {
  std::printf(
      "breakaway sim %-10s Fs %.3f Fk %.3f sign %+d ceil %.1f rotor %.3f "
      "err %+.2f delay %d gaps %d flicker %.1f | %-12s undetected %.3f "
      "detected %.3f Nm "
      "(ramp %.2f s, end %.2f s), true peak %.2f deg, moved while held "
      "%.4f mrad, final speed %.3f rad/s%s\n",
      what, c.fs, c.fk, c.sign, c.ceiling, c.rotor, c.bias_error,
      c.delay_cycles,
      c.gaps ? 1 : 0, c.flicker, x7::gravity::probeStateName(r.probe.state),
      r.probe.undetected_nm, r.probe.detected_nm, r.probe.t_ramp, r.probe.t_end,
      r.peak_true_deg, 1e3 * r.moved_while_held, r.final_speed,
      r.stop.kind != MotionEnvelope::Kind::kNone ? "  MOTION STOP" : "");
  if (r.stop.kind != MotionEnvelope::Kind::kNone) {
    std::printf("    motion stop: %s on joint %d at %.3f s, value %.4f, "
                "limit %.4f\n",
                x7::gravity::motionStopKindName(r.stop.kind), r.stop.joint,
                r.stop.t, r.stop.value, r.stop.limit);
  }
}

// The interval a staircase of kProbeStepNm must report for a threshold T:
// the last level at or below T, and the next one.
double lastLevelAtOrBelow(double threshold) {
  return kProbeStepNm * std::floor(threshold / kProbeStepNm + 1e-9);
}

}  // namespace

TEST_CASE("breakaway probe: with the planted friction well inside a step, "
          "the first level above it is the one detected, in both directions",
          "[sim][breakaway]") {
  // off the staircase's grid, so that the bracket is unambiguous
  // (0.56 Nm and the ratios between are the other cases' values)
  for (const double fs : {0.31, 0.81}) {
    for (const double ratio : {1.0, 0.1}) {
      for (const double rotor : {0.005, 0.05}) {
        for (const int sign : {1, -1}) {
          Case c;
          c.fs = fs;
          c.fk = ratio * fs;
          c.rotor = rotor;
          c.sign = sign;
          c.ceiling = 1.0;  // above both planted values
          const Result r = runCase(c);
          print("bracket", c, r);
          INFO("Fs " << fs << " ratio " << ratio << " rotor " << rotor
                     << " sign " << sign);
          REQUIRE(r.ran);
          REQUIRE(r.probe.state == State::kOnset);
          // the staircase began after the 2 s still window
          CHECK_THAT(r.probe.t_ramp, WithinAbs(kEngageS + 2.0, 0.02));
          CHECK_THAT(r.probe.undetected_nm,
                     WithinAbs(lastLevelAtOrBelow(fs), 1e-9));
          CHECK_THAT(r.probe.detected_nm,
                     WithinAbs(lastLevelAtOrBelow(fs) + kProbeStepNm, 1e-9));
          CHECK(r.probe.undetected_nm <= fs);
          CHECK(r.probe.detected_nm > fs);
          // the bias never passed the onset level, and was gone afterwards
          CHECK(r.max_bias <= r.probe.detected_nm + 1e-12);
          CHECK(r.bias_after_end == 0.0);
          // here (the friction 0.010 Nm into a step) the elbow was exactly
          // still at every level reported as held; the boundary case below
          // shows that this is not general
          CHECK(r.moved_while_held == 0.0);
          // with an exact gravity model the sliding friction stops it by
          // itself, inside the probe joint's 5-degree limit
          CHECK(r.stop.kind == MotionEnvelope::Kind::kNone);
          CHECK(r.final_speed == 0.0);
          CHECK(r.peak_true_deg < 5.0);
        }
      }
    }
  }
}

TEST_CASE("breakaway probe: a gravity-model error shifts the two directions "
          "apart, and their mean recovers the friction",
          "[sim][breakaway]") {
  const double fs = 0.56;
  for (const double err : {0.12, -0.2}) {
    double threshold[2] = {};
    for (const int sign : {1, -1}) {
      Case c;
      c.fs = fs;
      c.fk = 0.7 * fs;  // above |err|: the elbow stops after the onset
      c.sign = sign;
      c.bias_error = err;
      c.ceiling = 1.0;  // the thresholds reach 0.76 Nm
      const Result r = runCase(c);
      print("model err", c, r);
      INFO("err " << err << " sign " << sign);
      REQUIRE(r.ran);
      REQUIRE(r.probe.state == State::kOnset);
      // the bias needed in this direction: F_s minus the error's help
      const double expected = fs - sign * err;
      CHECK_THAT(r.probe.undetected_nm,
                 WithinAbs(lastLevelAtOrBelow(expected), 1e-9));
      CHECK(r.stop.kind == MotionEnvelope::Kind::kNone);
      // the middle of the reported interval
      threshold[sign > 0 ? 0 : 1] =
          0.5 * (r.probe.undetected_nm + r.probe.detected_nm);
    }
    // with these planted values (each threshold 0.010 to 0.015 Nm into a
    // step) each direction's detection is the first level above its
    // threshold, so the mean and the half difference are good to half a
    // step; near a level boundary a detection can be a level late (see the
    // boundary case), and they are good to about a step
    CHECK_THAT(0.5 * (threshold[0] + threshold[1]),
               WithinAbs(fs, 0.5 * kProbeStepNm + 1e-9));
    CHECK_THAT(0.5 * (threshold[1] - threshold[0]),
               WithinAbs(err, 0.5 * kProbeStepNm + 1e-9));
  }
}

TEST_CASE("breakaway probe: when the residual gravity error exceeds the "
          "sliding friction the elbow does not stop by itself, and the "
          "motion stop's 5-degree limit ends the run",
          "[sim][breakaway]") {
  // Held at rest by 0.56 Nm of static friction, sliding against 0.06 Nm,
  // with 0.2 Nm of gravity not carried by the compensation: once the probe
  // has broken the joint loose it keeps accelerating under 0.14 Nm with the
  // bias removed.
  for (const double rotor : {0.005, 0.05}) {
    Case c;
    c.fs = 0.56;
    c.fk = 0.06;
    c.sign = 1;
    c.rotor = rotor;
    c.bias_error = 0.2;
    const Result r = runCase(c);
    print("runaway", c, r);
    INFO("rotor " << rotor);
    // the probe had measured before the stop
    CHECK(r.probe.detected_nm > 0.0);
    CHECK_THAT(r.probe.undetected_nm,
               WithinAbs(lastLevelAtOrBelow(0.56 - 0.2), 1e-9));
    REQUIRE(r.stop.kind == MotionEnvelope::Kind::kDisplacement);
    CHECK(r.stop.joint == kElbow);
    CHECK(r.stop.limit == kProbeExcursionRad);
    // the stop came within a second of the onset, with the elbow still
    // slower than the speed limit
    CHECK(r.stop.t - r.probe.t_onset < 1.0);
    CHECK(std::fabs(r.final_speed) < x7::gravity::kStopSpeedRadS);
    CHECK_FALSE(r.ran);
  }
}

TEST_CASE("breakaway probe: no motion up to the run's ceiling is a "
          "one-sided bound, with the elbow exactly still",
          "[sim][breakaway]") {
  struct Run {
    double ceiling;
    double fs;
  };
  // the default ceiling, and the maximum
  for (const Run& run : {Run{kProbeCeilingNm, 1.2}, Run{2.0, 2.6}}) {
    for (const int sign : {1, -1}) {
      Case c;
      c.fs = run.fs;
      c.fk = 0.8 * run.fs;
      c.sign = sign;
      c.ceiling = run.ceiling;
      c.duration = 50.0;
      const Result r = runCase(c);
      print("ceiling", c, r);
      INFO("ceiling " << run.ceiling << " sign " << sign);
      REQUIRE(r.ran);
      CHECK(r.probe.state == State::kCeiling);
      CHECK_THAT(r.probe.undetected_nm, WithinAbs(run.ceiling, 1e-9));
      CHECK(r.probe.detected_nm == 0.0);
      CHECK_THAT(r.max_bias, WithinAbs(run.ceiling, 1e-9));
      CHECK(r.bias_after_end == 0.0);
      CHECK(r.peak_true_deg == 0.0);
      CHECK(r.moved_while_held == 0.0);
      CHECK(r.stop.kind == MotionEnvelope::Kind::kNone);
    }
  }
}

TEST_CASE("breakaway probe: a breakaway just below the 2.0 Nm maximum",
          "[sim][breakaway]") {
  // The largest release the probe can cause: static friction 1.96 Nm,
  // found on the level before the last. What the elbow does afterwards
  // depends on the sliding friction; the motion stop's 5 degrees are the
  // bound either way.
  for (const double ratio : {1.0, 0.3, 0.1}) {
    for (const double rotor : {0.005, 0.05}) {
      Case c;
      c.fs = 1.96;
      c.fk = ratio * c.fs;
      c.rotor = rotor;
      c.ceiling = 2.0;
      c.duration = 50.0;
      const Result r = runCase(c);
      print("maximum", c, r);
      INFO("ratio " << ratio << " rotor " << rotor);
      CHECK_THAT(r.probe.undetected_nm, WithinAbs(1.950, 1e-9));
      CHECK_THAT(r.probe.detected_nm, WithinAbs(1.975, 1e-9));
      CHECK(r.moved_while_held == 0.0);
      CHECK(r.bias_after_end == 0.0);
      // the true travel never passes the stop's limit by more than the
      // samples it takes to act
      CHECK(r.peak_true_deg < 5.5);
      if (r.stop.kind != MotionEnvelope::Kind::kNone) {
        CHECK(r.stop.kind == MotionEnvelope::Kind::kDisplacement);
        CHECK(r.stop.joint == kElbow);
        CHECK(r.stop.limit == kProbeExcursionRad);
      } else {
        CHECK(r.final_speed == 0.0);
      }
    }
  }
}

TEST_CASE("breakaway probe: the measurement survives flicker, missed ticks "
          "and three cycles of dead time",
          "[sim][breakaway]") {
  struct Variant {
    const char* name;
    double flicker;
    bool gaps;
    int delay;
  };
  for (const Variant& v : {Variant{"flicker", 0.5, false, 1},
                           Variant{"gaps", 0.0, true, 1},
                           Variant{"delay 3", 0.0, false, 3},
                           Variant{"all three", 0.5, true, 3}}) {
    for (const int sign : {1, -1}) {
      Case c;
      c.fs = 0.56;
      c.fk = 0.17;  // low sliding friction: the abrupt release
      c.rotor = 0.005;
      c.sign = sign;
      c.flicker = v.flicker;
      c.gaps = v.gaps;
      c.delay_cycles = v.delay;
      const Result r = runCase(c);
      print(v.name, c, r);
      INFO(v.name << " sign " << sign);
      REQUIRE(r.ran);
      REQUIRE(r.probe.state == State::kOnset);
      CHECK_THAT(r.probe.undetected_nm,
                 WithinAbs(lastLevelAtOrBelow(0.56), 1e-9));
      CHECK_THAT(r.probe.detected_nm,
                 WithinAbs(lastLevelAtOrBelow(0.56) + kProbeStepNm, 1e-9));
      CHECK(r.bias_after_end == 0.0);
      CHECK(r.stop.kind == MotionEnvelope::Kind::kNone);
      CHECK(r.peak_true_deg < 5.0);
    }
  }
}

TEST_CASE("breakaway probe: an arm that is not still gets no bias",
          "[sim][breakaway]") {
  // the forearm twist with almost no friction, turning under a small torque
  // from before the marker: no 2 s window is still
  Case c;
  c.twist_fs = 0.002;
  c.twist_fk = 0.001;
  c.twist_push = 0.004;
  c.twist_push_start = 0.2;
  c.duration = 12.0;
  const Result r = runCase(c);
  print("not still", c, r);
  // the forearm may reach the motion stop's 30 degrees first; either way no
  // bias was ever applied
  CHECK(r.max_bias == 0.0);
  CHECK(r.probe.t_ramp == -1.0);
  CHECK((r.probe.state == State::kNotStill ||
         r.probe.state == State::kAborted));
  CHECK(r.peak_true_deg == 0.0);
}

TEST_CASE("breakaway probe: another joint moving, or the elbow pushed "
          "against the bias, ends it without a measurement",
          "[sim][breakaway]") {
  SECTION("the forearm twist is turned during the staircase") {
    Case c;
    c.fs = 0.81;
    c.fk = 0.6;
    c.twist_push = 0.2;         // far above its 0.05 Nm of friction
    c.twist_push_start = 6.0;   // level 8 of the staircase
    c.duration = 12.0;
    const Result r = runCase(c);
    print("other", c, r);
    CHECK(r.probe.state == State::kOtherMoved);
    CHECK(r.probe.other_joint == kForearmTwist);
    CHECK(r.probe.detected_nm == 0.0);
    CHECK_THAT(r.probe.t_end, WithinAbs(6.0, 0.2));
    // the bias was removed there, well below the elbow's friction, and the
    // elbow never moved
    CHECK(r.max_bias < 0.81);
    CHECK(r.bias_after_end == 0.0);
    CHECK(r.peak_true_deg == 0.0);
  }
  SECTION("the elbow is pushed against the bias") {
    Case c;
    c.fs = 0.56;
    c.fk = 0.4;
    c.sign = 1;
    c.elbow_push = -0.9;        // a hand, against a bias of about 0.2 Nm
    c.elbow_push_start = 6.0;
    c.duration = 8.0;
    const Result r = runCase(c);
    print("reverse", c, r);
    // the probe ends as "reverse" unless the push reaches the elbow's 5
    // degrees first; in both cases without a measurement and with the bias
    // removed
    CHECK(r.probe.detected_nm == 0.0);
    CHECK((r.probe.state == State::kReverse ||
           r.stop.kind == MotionEnvelope::Kind::kDisplacement));
    CHECK(r.bias_after_end == 0.0);
  }
}

TEST_CASE("breakaway probe: a friction only just exceeded is detected a "
          "level late, or not before the ceiling",
          "[sim][breakaway]") {
  // The reviewer's two cases (gate-2 follow-up): positive bias, the default
  // 0.6 Nm ceiling, the heavy rotor, sliding friction equal to static.
  SECTION("0.5745 Nm: half a millinewton-metre below the 0.575 level") {
    Case c;
    c.fs = 0.5745;
    c.fk = 0.5745;
    c.rotor = 0.05;
    const Result r = runCase(c);
    print("late", c, r);
    REQUIRE(r.ran);
    REQUIRE(r.probe.state == State::kOnset);
    // the joint breaks away at 0.575 Nm, but 0.0005 Nm of net torque moves
    // it well under a count in half a second: the detection is at 0.600
    CHECK_THAT(r.probe.detected_nm, WithinAbs(0.600, 1e-9));
    CHECK_THAT(r.probe.undetected_nm, WithinAbs(0.575, 1e-9));
    // the level reported as held with nothing detected was NOT motionless
    CHECK(r.moved_while_held > 0.0);
    CHECK(r.moved_while_held < x7::gravity::kEncoderCountRad);
    // in this simulated case the friction is within two steps below the
    // detection (a property of the case, not a bound for the arm)
    CHECK(c.fs < r.probe.detected_nm);
    CHECK(c.fs >= r.probe.detected_nm - 2.0 * kProbeStepNm);
    CHECK(r.stop.kind == MotionEnvelope::Kind::kNone);
  }
  SECTION("0.5995 Nm: half a millinewton-metre below the ceiling") {
    Case c;
    c.fs = 0.5995;
    c.fk = 0.5995;
    c.rotor = 0.05;
    const Result r = runCase(c);
    print("unseen", c, r);
    REQUIRE(r.ran);
    // the joint slid on the last level, by less than the encoder resolves:
    // "ceiling" is no lower bound on the friction
    CHECK(r.probe.state == State::kCeiling);
    CHECK_THAT(r.probe.undetected_nm, WithinAbs(kProbeCeilingNm, 1e-9));
    CHECK(c.fs < r.probe.undetected_nm);
    CHECK(r.moved_while_held > 0.0);
    CHECK(r.moved_while_held < x7::gravity::kEncoderCountRad);
    CHECK(r.stop.kind == MotionEnvelope::Kind::kNone);
  }
}
