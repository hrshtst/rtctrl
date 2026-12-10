// Hidden study: the shoulder pan (canonical joint 0) under arm::JointPd at
// 1 kHz, its encoder skipping codes, in closed loop. Tables only: nothing
// here asserts what the pan does; the cases check that every run completed
// and that every printed figure is finite.
//
// Why: on the arm the pan's servo never reports certain position codes (in
// the log's counts -32, 32, 160, 224 and so on, mostly 64 apart); there the
// reading steps by two counts. Released on one such code the pan swung over
// 4 counts for its whole wait at rest; released 4 to 14 counts away it was
// quiet (sitting 19, docs/hardware/near-1khz.md). The reviewer asked for a
// simulated encoder that skips codes, in closed loop, before any wider
// velocity hysteresis: the release varied around the gap, at rest and with
// a moving reference. What starts the swing is not known, and nothing here
// is tuned to make a swing appear or disappear.
//
// THE ENCODER (SkippedCodeArm, below) is an ASSUMED model of the servo. The
// logs show only that a skipped code never appears and that the reading
// steps by two counts there. The model: a reading is the nearest whole
// count of the position; where that count is a skipped one, the reading is
// the neighbouring count on the side of the skipped code's centre the
// position lies on, so the reading steps by two counts at the centre of the
// missing code and each neighbour covers one and a half counts. Which codes
// are skipped is configurable (SkipSet); the study's set is every 64th
// count, offset to 32 as in the log (..., -32, 32, 96, 160, ...). Noise and
// flicker, when on, act on the position BEFORE that mapping, so they cannot
// produce a skipped code either.
//
// THE PLANT is joint_track_sim_test's single-joint arm: SimArm at 1 kHz with
// dry friction that sticks, one cycle of command dead time (LaggedArm,
// preloaded), whole encoder counts. The arm stands in the upright posture of
// arm_track_sim_test (every joint 0 but the elbow, bent 90 degrees), where
// the pan's axis is vertical and carries no gravity load. Every other joint
// floats on JointPd's gravity term with joint_track_sim_test's friction and
// rotor inertia, which holds it still; the largest travel of any of them is
// printed per run ("others"). In this posture the upper-arm twist is coaxial
// with the pan, so a hard enough push on the pan breaks the twist loose (see
// Case::release_speed). The pan has no numeric damping, its own friction and
// rotor inertia per plant. Feedback gaps are off unless a table says
// otherwise.
//
// THE CONTROLLER is JointPd as x7_pd configures candidate A on the pan in
// the sittings: Kp 8 Nm/rad, Kd 0.375 Nm s/rad, feedback cap 1.0 Nm, the
// 3 ms velocity filter, the residual path's 30 ms, a gain ramp of 0.5 s,
// deferred engagement (the "release" is the engagement, 0.5 s into the
// run), and the velocity hysteresis at the width each table names (0 is
// none, 1.01 counts is what the sittings ran, 2.02 is the proposal).
//
// Run one table per process from the repo root, for example (one line)
//   integration_tests "skipped code study A at rest" -c "plant base"
//       -c "excite noise"
// The sections of each case are listed by its own header comment.

#include <catch2/catch_test_macros.hpp>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <initializer_list>
#include <random>
#include <string>
#include <utility>
#include <vector>

#include "common/gap_arm.hpp"
#include "common/lagged_arm.hpp"
#include "rtctrl/arm/crane_x7_tuning.hpp"
#include "rtctrl/arm/joint_pd.hpp"
#include "rtctrl/arm/runner.hpp"
#include "rtctrl/arm/sim_arm.hpp"
#include "rtctrl/model/chain_model.hpp"
#include "rtctrl/model/joint_map.hpp"
#include "rtctrl/model/trajectory.hpp"
#include "rtctrl/model/zvector.hpp"

using rtctrl::arm::CommandReceipt;
using rtctrl::arm::CommandSnapshot;
using rtctrl::arm::ControlMode;
using rtctrl::arm::CycleObserver;
using rtctrl::arm::JointCommand;
using rtctrl::arm::JointPd;
using rtctrl::arm::JointState;
using rtctrl::arm::RunEnd;
using rtctrl::arm::RunReport;
using rtctrl::arm::SimArm;
using rtctrl::model::ChainModel;
using rtctrl::model::JointMap;
using rtctrl::model::kCanonicalDof;
using rtctrl::model::ZVector;
namespace elbow = rtctrl::arm::tuning::elbow_pd;
namespace arm_pd = rtctrl::arm::tuning::arm_pd;
using State = JointPd::TrackState;

namespace {

constexpr double kCount = 2.0 * M_PI / 4096.0;  // one encoder count [rad]
constexpr double kRadToDeg = 180.0 / M_PI;
constexpr const char* kModelPath = "models/crane_x7/crane_x7.ztk";
constexpr int kPan = 0;
constexpr int kElbow = 3;
constexpr int kArmJoints = 7;
constexpr double kDt = 0.001;     // control period [s]
constexpr double kVelTau = 0.12;  // LaggedArm's servo-style dq lag [s]
                                  // (JointPd does not read dq)
constexpr double kEngageS = 0.5;  // the release marker [s of run time]

// The pan's controller as the sittings ran it (arm_track_sim_test's
// proposedSet): candidate A's stiffness, a damping gain of 0.375 and the
// candidate's cap.
constexpr double kKp = 8.0;
constexpr double kKd = 0.375;
constexpr double kCap = 1.0;
static_assert(kKp == arm_pd::kJoints[kPan].candidate_a.kp,
              "the pan's candidate A stiffness");
static_assert(kCap == arm_pd::kJoints[kPan].candidate_a_cap_nm,
              "the pan's candidate A cap");

// Friction on the joints that float [Nm] and their rotor inertia [kg m^2]:
// joint_track_sim_test's. The pan's entries are each plant's.
const std::vector<double> kOtherStatic{1.5, 1.5, 0.6, 0.48,
                                       0.05, 0.2, 0.2, 0.0};
const std::vector<double> kOtherKinetic{1.2, 1.2, 0.5, 0.19,
                                        0.04, 0.15, 0.15, 0.0};
constexpr double kOtherRotor = 0.05;

using Posture = std::array<double, kCanonicalDof>;

// arm_track_sim_test's upright release posture (the gripper at 0); the pan's
// entry is each run's own.
Posture upright() {
  Posture p{};
  p[kElbow] = -90.0 * M_PI / 180.0;
  return p;
}

// ------------------------------------------------------------- the encoder

// Which codes the encoder never reports: every `period`-th count from
// `offset` on (both directions). A period of 0 skips none. The rule below
// assumes a skipped code's neighbours are never skipped, so a period is at
// least 3 (the study's is 64).
struct SkipSet {
  long period = 0;
  long offset = 0;
  bool skipped(long code) const {
    if (period <= 0) return false;
    long r = (code - offset) % period;
    if (r < 0) r += period;
    return r == 0;
  }
};

// The assumed skipped-code rule (see the file's comment): the nearest whole
// count of x [counts], or, where that count is skipped, its neighbour on
// x's side of the skipped code's centre (x exactly on the centre reads the
// upper neighbour).
long encoderReading(double x, const SkipSet& skip) {
  const long c = std::lround(x);
  if (!skip.skipped(c)) return c;
  return x < static_cast<double>(c) ? c - 1 : c + 1;
}

struct EncoderOptions {
  SkipSet skip;
  // Gaussian noise on the pan's position before quantization, standard
  // deviation in counts (0: none); drawn per reading from std::mt19937's raw
  // output (Box-Muller), so a seed gives the same draws everywhere.
  double noise_counts = 0.0;
  std::uint32_t noise_seed = 20261210;
  // LaggedArm's flicker rule (each reading one count high with this
  // probability, xorshift32 with LaggedArm's default seed), applied here as
  // one count added to the pan's position before the skip mapping (0: none).
  double flicker = 0.0;
  std::uint32_t flicker_seed = 20261130;
};

// Wraps the arm (LaggedArm with its own quantization off) and gives every
// joint's position in whole counts: the pan's through encoderReading with
// its noise and flicker, every other joint's rounded to the nearest count as
// LaggedArm would. Everything else forwards unchanged.
class SkippedCodeArm : public rtctrl::arm::Arm {
 public:
  SkippedCodeArm(rtctrl::arm::Arm& inner, const EncoderOptions& options)
      : inner_(inner),
        opt_(options),
        rng_(options.noise_seed),
        xorshift_(options.flicker_seed != 0 ? options.flicker_seed : 1) {}

  int dof() const override { return inner_.dof(); }
  double dt() const override { return inner_.dt(); }
  bool activate() override { return inner_.activate(); }
  bool deactivate() override { return inner_.deactivate(); }
  bool setMode(ControlMode mode) override { return inner_.setMode(mode); }

  bool readState(JointState& state,
                 CommandSnapshot* cmds = nullptr) override {
    if (!inner_.readState(state, cmds)) return false;
    for (int i = 0; i < kCanonicalDof; ++i) {
      const double x = state.q[i] / kCount;
      long c = 0;
      if (i == kPan) {
        double xn = x;
        if (opt_.noise_counts > 0.0) xn += opt_.noise_counts * gauss();
        if (opt_.flicker > 0.0 && flickerDraw() < opt_.flicker) xn += 1.0;
        c = encoderReading(xn, opt_.skip);
      } else {
        c = std::lround(x);
      }
      state.q[i] = static_cast<double>(c) * kCount;
    }
    return true;
  }

  bool writeCommand(const JointCommand& cmd,
                    CommandReceipt* receipt = nullptr) override {
    return inner_.writeCommand(cmd, receipt);
  }
  bool step() override { return inner_.step(); }

 private:
  double gauss() {
    if (have_spare_) {
      have_spare_ = false;
      return spare_;
    }
    const double u1 = (static_cast<double>(rng_()) + 0.5) / 4294967296.0;
    const double u2 = (static_cast<double>(rng_()) + 0.5) / 4294967296.0;
    const double r = std::sqrt(-2.0 * std::log(u1));
    spare_ = r * std::sin(2.0 * M_PI * u2);
    have_spare_ = true;
    return r * std::cos(2.0 * M_PI * u2);
  }
  double flickerDraw() {
    xorshift_ ^= xorshift_ << 13;
    xorshift_ ^= xorshift_ >> 17;
    xorshift_ ^= xorshift_ << 5;
    return xorshift_ / 4294967296.0;
  }

  rtctrl::arm::Arm& inner_;
  EncoderOptions opt_;
  std::mt19937 rng_;
  std::uint32_t xorshift_;
  bool have_spare_ = false;
  double spare_ = 0.0;
};

// ------------------------------------------- tools/pd_osc.py's reversals

// pd_osc.py's REVERSAL_COUNTS, its one-second windows sampled every 0.1 s,
// and its flag levels.
constexpr double kReversalCounts = 3.0;
constexpr double kWindowS = 1.0;
constexpr double kRollStepS = 0.1;
constexpr double kTimeSlackS = 1e-6;
constexpr int kRestReversals = 2;    // swinging-at-rest
constexpr int kTrackRingReversals = 12;  // rings while the track moves

// pd_osc.py's reversals(): the number of times e turns back by h or more.
int reversals(const std::vector<double>& e, std::size_t a, std::size_t b,
              double h) {
  if (b <= a) return 0;
  int n = 0;
  double lo = e[a], hi = e[a], ext = e[a];
  int d = 0;
  for (std::size_t k = a + 1; k < b; ++k) {
    const double v = e[k];
    if (d == 0) {
      lo = std::min(lo, v);
      hi = std::max(hi, v);
      if (v - lo >= h) {
        d = 1;
        ext = v;
      } else if (hi - v >= h) {
        d = -1;
        ext = v;
      }
    } else if (d == 1) {
      if (v > ext) {
        ext = v;
      } else if (ext - v >= h) {
        ++n;
        d = -1;
        ext = v;
      }
    } else {
      if (v < ext) {
        ext = v;
      } else if (v - ext >= h) {
        ++n;
        d = 1;
        ext = v;
      }
    }
  }
  return n;
}

// pd_osc.py's rolling(): row ranges of the one-second windows through rows
// a..b-1, one every 0.1 s and a last one flush with the end; the rows
// themselves when they span less than a second. t must be sorted.
std::vector<std::pair<std::size_t, std::size_t>> rolling(
    const std::vector<double>& t, std::size_t a, std::size_t b) {
  if (t[b - 1] - t[a] < kWindowS - 0.002) return {{a, b}};
  const auto row_at = [&t](double x) {
    return static_cast<std::size_t>(
        std::lower_bound(t.begin(), t.end(), x - kTimeSlackS) - t.begin());
  };
  const std::size_t last = std::max(
      a, static_cast<std::size_t>(
             std::upper_bound(t.begin() + static_cast<long>(a),
                              t.begin() + static_cast<long>(b),
                              t[b - 1] - kWindowS + kTimeSlackS) -
             t.begin()));
  std::vector<std::pair<std::size_t, std::size_t>> out;
  double start = t[a];
  while (true) {
    const std::size_t i = row_at(start);
    if (i >= last) break;
    out.emplace_back(i, std::min(b, row_at(start + kWindowS)));
    start += kRollStepS;
  }
  out.emplace_back(last, b);
  return out;
}

// The most and the fewest reversals of e by h or more (default: the
// checker's 3 counts) in any sampled window of rows a..b-1.
struct WindowReversals {
  int most = 0;
  int fewest = 0;
};
WindowReversals windowReversals(const std::vector<double>& t,
                                const std::vector<double>& e, std::size_t a,
                                std::size_t b, double h = kReversalCounts) {
  WindowReversals w;
  if (b <= a) return w;
  bool first = true;
  for (const auto& [i, j] : rolling(t, a, b)) {
    const int n = reversals(e, i, j, h);
    w.most = first ? n : std::max(w.most, n);
    w.fewest = first ? n : std::min(w.fewest, n);
    first = false;
  }
  return w;
}

// ------------------------------------------------------------- the plant

// The simulated pan: breakaway and sliding friction [Nm], rotor inertia
// [kg m^2].
struct Plant {
  const char* key;
  double fs, fk, rotor;
};
constexpr Plant kBase{"base", 0.05, 0.03, 0.02};
constexpr Plant kFree{"free", 0.0, 0.0, 0.02};
constexpr Plant kSticky{"sticky", 0.12, 0.08, 0.02};
constexpr Plant kRotorLight{"rotor0.005", 0.05, 0.03, 0.005};
constexpr Plant kRotorHeavy{"rotor0.05", 0.05, 0.03, 0.05};

// The pan's inertia about its axis at the posture [kg m^2]: the model's
// mass-matrix diagonal (the other joints held, as their friction holds
// them) plus the rotor.
double panInertia(const Posture& posture, double rotor) {
  ChainModel model{kModelPath};
  JointMap map{model};
  ZVector q(kCanonicalDof), dq(kCanonicalDof), ddq(kCanonicalDof);
  ZVector tau(kCanonicalDof), g(kCanonicalDof);
  for (int i = 0; i < kCanonicalDof; ++i) {
    q[i] = posture[static_cast<std::size_t>(i)];
  }
  ddq[kPan] = 1.0;
  model.inverseDynamics(map, q.get(), dq.get(), ddq.get(), tau.get());
  model.gravityTorque(map, q.get(), g.get());
  return tau[kPan] - g[kPan] + rotor;
}

// ----------------------------------------------------- the moving references

// The minimum-jerk blend s(u) = 10u^3 - 15u^4 + 6u^5, its derivative, and its
// integral from 0 (S(1) = 1/2).
double blend(double u) { return u * u * u * (10.0 + u * (-15.0 + 6.0 * u)); }
double blendRate(double u) { return 30.0 * u * u * (1.0 - u) * (1.0 - u); }
double blendIntegral(double u) {
  const double u4 = u * u * u * u;
  return u4 * (2.5 + u * (-3.0 + u));
}

// A ramp of the pan at constant speed with smooth ends: from `from` [rad]
// over `travel` [rad] (signed), its rate rising from 0 to `speed` [rad/s]
// along the minimum-jerk blend over blend_s, staying there, and falling the
// same way. Every other joint stays at `posture`.
class PanRamp : public rtctrl::model::Trajectory {
 public:
  PanRamp(const Posture& posture, double from, double travel, double speed,
          double blend_s)
      : posture_(posture),
        from_(from),
        dir_(travel < 0.0 ? -1.0 : 1.0),
        travel_(std::fabs(travel)),
        speed_(speed),
        blend_(blend_s),
        cruise_((std::fabs(travel) - speed * blend_s) / speed),
        total_(2.0 * blend_s + cruise_) {}

  int size() const override { return kCanonicalDof; }
  double duration() const override { return total_; }
  double cruiseStart() const { return blend_; }
  double cruiseEnd() const { return blend_ + cruise_; }
  bool valid() const { return cruise_ >= 0.0 && speed_ > 0.0; }

  void sample(double t, zVec q, zVec dq = nullptr,
              zVec ddq = nullptr) const override {
    const double tc = std::clamp(t, 0.0, total_);
    double p = 0.0, v = 0.0, a = 0.0;
    if (tc < blend_) {
      const double u = tc / blend_;
      p = speed_ * blend_ * blendIntegral(u);
      v = speed_ * blend(u);
      a = speed_ / blend_ * blendRate(u);
    } else if (tc <= blend_ + cruise_) {
      p = 0.5 * speed_ * blend_ + speed_ * (tc - blend_);
      v = speed_;
    } else {
      const double w = (total_ - tc) / blend_;
      p = travel_ - speed_ * blend_ * blendIntegral(w);
      v = speed_ * blend(w);
      a = -speed_ / blend_ * blendRate(w);
    }
    for (int i = 0; i < kCanonicalDof; ++i) {
      zVecElemNC(q, i) = posture_[static_cast<std::size_t>(i)];
      if (dq != nullptr) zVecElemNC(dq, i) = 0.0;
      if (ddq != nullptr) zVecElemNC(ddq, i) = 0.0;
    }
    zVecElemNC(q, kPan) = from_ + dir_ * p;
    if (dq != nullptr) zVecElemNC(dq, kPan) = dir_ * v;
    if (ddq != nullptr) zVecElemNC(ddq, kPan) = dir_ * a;
  }

 private:
  Posture posture_;
  double from_, dir_, travel_, speed_, blend_, cruise_, total_;
};

// ------------------------------------------------------------------ a run

enum class Shape {
  kHold,     // the reference stays on the anchor
  kTrack,    // startTrack on Case::motion (no stall watch)
  kStep,     // startStep: the pan's 5 degree step
  kLoad,     // a torque on the pan for 1 s, then none
};

struct Case {
  Plant plant = kBase;
  double width = 1.01;  // velocity hysteresis [counts]; 0: none
  EncoderOptions enc;
  double release = 0.0;  // the pan's true position at the start [counts]
  // A release speed [rad/s]: a torque on the pan for kImpulseS from the
  // engaging update on, sized J v / kImpulseS plus the sliding friction
  // (0: none). Not shorter: in the upright posture the upper-arm twist is
  // coaxial with the pan, and a one-cycle impulse (2.6 Nm for 0.05 rad/s)
  // broke it loose from its friction, so the pan reached 0.060 rad/s. The
  // rate reached is measured and printed ("vrel").
  double release_speed = 0.0;
  // A torque pulse on the pan [Nm] for pulse_s, pulse_after seconds after
  // the release (0: none).
  double pulse_nm = 0.0;
  double pulse_after = 1.0;
  double pulse_s = 0.010;
  bool gaps = false;  // the wrist test's frequent feedback gaps
  int delay_cycles = 1;
  double kp = kKp, kd = kKd, cap = kCap;
  Shape shape = Shape::kHold;
  double after_s = 5.0;  // how long the run goes on after the release [s]
  const rtctrl::model::Trajectory* motion = nullptr;  // kTrack
  // kTrack: the track feedforward of the proposed set's pan row with this
  // friction level [Nm] and the model's term (negative: the PD alone)
  double ff_friction = -1.0;
  double load_nm = 0.2;  // kLoad: from 1 s to 2 s after the release
};

// The track's start after the release [s]: the app's kTrackStartDelayS is
// 3 s; 1 s is enough for the 0.5 s gain ramp and keeps the runs short.
constexpr double kTrackDelayS = 1.0;
constexpr double kTrackTailS = 1.0;  // watched after the track's end
constexpr double kStepAfterS = 2.0;  // the step after the release
constexpr double kLoadOnS = 1.0, kLoadOffS = 2.0;
constexpr double kImpulseS = 0.010;  // the release speed's impulse

// One row per update from the release on.
struct Row {
  double t = 0.0;       // since the release [s]
  double reading = 0.0; // the pan's reading [counts]
  double ref = 0.0;     // its reference [counts]
  double dq_ref = 0.0;  // [rad/s]
  double tau = 0.0;     // feedback torque after the cap [Nm]
  double truth = 0.0;   // true position [counts]
  double v_true = 0.0;  // true rate [rad/s]
  bool clamped = false;
  State track = State::kNone;
  JointPd::StepState step = JointPd::StepState::kNone;
};

struct Run {
  bool ran = false;
  RunEnd end = RunEnd::kCycleCap;
  double inertia = 0.0;        // the pan's [kg m^2]
  double anchor = 0.0;         // the reading the PD engaged on [counts]
  double v_release = 0.0;      // the true rate after the impulse [rad/s]
  double others_travel = 0.0;  // largest travel of another arm joint
                               // [counts], from the release on
  double motion_start = -1.0;  // the track's time 0, since the release [s]
  State track_end = State::kNone;
  int gaps = 0;
  bool finite = true;
  std::vector<Row> rows;
};

struct Probe : CycleObserver {
  Probe(SimArm& sim, JointPd& pd, const Case& c, Run& r)
      : sim_(sim), pd_(pd), c_(c), r_(r) {}

  bool observe(double t, const JointState& state, const CommandSnapshot&,
               const JointCommand& cmd, const CommandReceipt&) override {
    JointState truth;
    if (!sim_.readState(truth)) return false;
    for (int i = 0; i < kCanonicalDof; ++i) {
      if (!std::isfinite(truth.q[i]) || !std::isfinite(state.q[i]) ||
          !std::isfinite(cmd.tau[i])) {
        r_.finite = false;
      }
    }
    if (!engage_asked_ && t >= kEngageS) engage_asked_ = pd_.engage();
    if (!pd_.engaged()) return true;
    const double since = t - pd_.engageTime();
    if (!released_) {
      released_ = true;
      r_.anchor = pd_.anchor(kPan) / kCount;
      for (int i = 0; i < kArmJoints; ++i) q_release_[i] = truth.q[i];
      if (c_.release_speed != 0.0) {
        const double sign = c_.release_speed > 0.0 ? 1.0 : -1.0;
        sim_.setDisturbance(kPan, r_.inertia * c_.release_speed / kImpulseS +
                                      sign * c_.plant.fk);
        impulse_on_ = true;
      }
      if (c_.shape == Shape::kTrack) {
        JointPd::TrackOptions o;
        o.home_peak_speed = elbow::kTrackHomePeakSpeed;
        o.home_peak_accel = elbow::kTrackHomePeakAccel;
        o.home_rest_s = elbow::kTrackHomeRestS;
        o.arrival_tol = elbow::kTrackArrivalTolRad;
        o.arrival_dwell_s = elbow::kTrackArrivalDwellS;
        o.arrival_speed = elbow::kTrackArrivalSpeed;
        o.loss_error = elbow::kTrackLossErrorRad;
        o.loss_time_s = elbow::kTrackLossTimeS;
        REQUIRE(pd_.startTrack(*c_.motion, t + kTrackDelayS, o));
      } else if (c_.shape == Shape::kStep) {
        REQUIRE(pd_.startStep(
            kPan, t + kStepAfterS, arm_pd::kJoints[kPan].step_rad,
            (elbow::kCandidateAStepRestCounts + 0.5) * kCount,
            elbow::kCandidateAStepRestS));
      }
    } else if (impulse_on_ && since >= kImpulseS - 1e-9) {
      sim_.setDisturbance(kPan, 0.0);
      impulse_on_ = false;
      r_.v_release = truth.dq[kPan];
    }
    // the pulse and the load: a torque on from `on` to `off` after the
    // release
    double torque = 0.0, on = 0.0, off = 0.0;
    if (c_.pulse_nm != 0.0) {
      torque = c_.pulse_nm;
      on = c_.pulse_after;
      off = c_.pulse_after + c_.pulse_s;
    } else if (c_.shape == Shape::kLoad) {
      torque = c_.load_nm;
      on = kLoadOnS;
      off = kLoadOffS;
    }
    if (torque != 0.0) {
      const bool want = since >= on - 1e-9 && since < off - 1e-9;
      if (want != pushing_) {
        sim_.setDisturbance(kPan, want ? torque : 0.0);
        pushing_ = want;
      }
    }
    for (int i = 0; i < kArmJoints; ++i) {
      if (i == kPan) continue;
      r_.others_travel = std::max(
          r_.others_travel, std::fabs(truth.q[i] - q_release_[i]) / kCount);
    }
    const JointPd::Telemetry& tel = pd_.telemetry(kPan);
    Row row;
    row.t = since;
    row.reading = std::round(state.q[kPan] / kCount);
    row.ref = tel.q_ref / kCount;
    row.dq_ref = tel.dq_ref;
    row.tau = tel.tau_pd;
    row.truth = truth.q[kPan] / kCount;
    row.v_true = truth.dq[kPan];
    row.clamped = tel.clamped;
    row.track = pd_.trackState();
    row.step = pd_.stepState(kPan);
    if (!std::isfinite(row.ref) || !std::isfinite(row.tau) ||
        !std::isfinite(tel.v)) {
      r_.finite = false;
    }
    r_.rows.push_back(row);
    if (c_.shape == Shape::kTrack) {
      const State st = pd_.trackState();
      if (r_.motion_start < 0.0 && pd_.trackMotionStart() >= 0.0) {
        r_.motion_start = pd_.trackMotionStart() - pd_.engageTime();
      }
      const bool over = st == State::kDone || st == State::kNotArrived ||
                        st == State::kHeld;
      if (over && t_over_ < 0.0) t_over_ = since;
      if (over && since >= t_over_ + kTrackTailS) {
        r_.track_end = st;
        finished_ = true;
        return false;  // the run is over: ends with kObserverVeto
      }
    }
    return true;
  }

  SimArm& sim_;
  JointPd& pd_;
  const Case& c_;
  Run& r_;
  bool engage_asked_ = false;
  bool released_ = false;
  bool impulse_on_ = false;
  bool pushing_ = false;
  bool finished_ = false;
  double t_over_ = -1.0;
  double q_release_[kCanonicalDof] = {};
};

Run runCase(const Case& c) {
  Posture posture = upright();
  posture[kPan] = c.release * kCount;
  SimArm::Options opt;
  opt.model_path = kModelPath;
  opt.initial_q8.assign(posture.begin(), posture.end());
  opt.control_dt = kDt;
  opt.reflected_inertia8.assign(kCanonicalDof, kOtherRotor);
  opt.reflected_inertia8[kPan] = c.plant.rotor;
  opt.numeric_damping_ratio8.assign(kCanonicalDof,
                                    opt.numeric_damping_ratio);
  opt.numeric_damping_ratio8[kPan] = 0.0;
  opt.static_friction8 = kOtherStatic;
  opt.kinetic_friction8 = kOtherKinetic;
  opt.static_friction8[kPan] = c.plant.fs;
  opt.kinetic_friction8[kPan] = c.plant.fk;
  SimArm sim{opt};
  x7::LaggedArmOptions lag;
  lag.delay_cycles = c.delay_cycles;
  lag.first_passthrough = false;
  lag.quantize_pos = false;  // SkippedCodeArm gives the counts
  x7::LaggedArm lagged{sim, kVelTau, lag};
  SkippedCodeArm encoder{lagged, c.enc};

  ChainModel model{kModelPath};
  JointMap map{model};
  JointPd pd{model, map};
  pd.setJoint(kPan, c.kp, c.kd, c.cap);
  pd.setVelocityFilterTau(elbow::kVelocityFilterTau);
  pd.setVelocityHysteresis(c.width * kCount);
  pd.setVelocityResidualTau(arm_pd::kVelocityResidualTau);
  pd.setRampTime(elbow::kRampS);
  pd.setDeferredEngage(true);
  if (c.shape == Shape::kTrack && c.ff_friction >= 0.0) {
    const arm_pd::Joint& row = arm_pd::kJoints[kPan];
    JointPd::TrackFeedforward ff;
    ff.rotor = row.track_ff_rotor;
    ff.friction = c.ff_friction;
    ff.limit = row.track_ff_limit_nm;
    pd.setTrackFeedforward(kPan, ff);
    pd.setTrackModelFeedforward(true);
    pd.setTrackEffortLimit(kPan, row.track_effort_limit_nm);
  }

  Run r;
  r.inertia = panInertia(posture, c.plant.rotor);
  REQUIRE(sim.setMode(ControlMode::Current));
  REQUIRE(sim.activate());
  Probe probe{sim, pd, c, r};
  RunReport report;
  // the release comes one update after kEngageS; a little margin so that
  // the row at after_s exists
  double duration = kEngageS + 0.003 + c.after_s;
  if (c.shape == Shape::kTrack) {
    duration = kEngageS + kTrackDelayS + 0.2 + elbow::kTrackHomeRestS +
               c.motion->duration() + kTrackTailS + 2.0;
  }
  if (c.gaps) {
    const x7::RandomGaps frequent{20261130, 100.0, 1, 3};
    x7::GapArm robot(encoder, frequent);
    r.ran = rtctrl::arm::run(robot, pd, duration, &probe, &report,
                             rtctrl::arm::replyPaced1kHzPolicy());
    r.gaps = static_cast<int>(robot.gaps());
  } else {
    r.ran = rtctrl::arm::run(encoder, pd, duration, &probe, &report,
                             rtctrl::arm::replyPaced1kHzPolicy());
  }
  r.end = report.end;
  if (probe.finished_ && report.end == RunEnd::kObserverVeto) r.ran = true;
  return r;
}

// Index of the first row at or after `t` since the release.
std::size_t rowAt(const std::vector<Row>& rows, double t) {
  return static_cast<std::size_t>(
      std::lower_bound(rows.begin(), rows.end(), t - kTimeSlackS,
                       [](const Row& row, double x) { return row.t < x; }) -
      rows.begin());
}

// A run's rows as the series the reversal count needs.
struct Series {
  std::vector<double> t;       // time since the release [s]
  std::vector<double> e;       // reading less reference [counts]
  std::vector<double> e_true;  // true position less reference [counts]
};
Series series(const std::vector<Row>& rows) {
  Series s;
  s.t.reserve(rows.size());
  s.e.reserve(rows.size());
  s.e_true.reserve(rows.size());
  for (const Row& row : rows) {
    s.t.push_back(row.t);
    s.e.push_back(row.reading - row.ref);
    s.e_true.push_back(row.truth - row.ref);
  }
  return s;
}

// The joint's own swing, not the reading's: a reversal of the TRUE error
// by one count or more. The checker's three counts are a reading's rule;
// a reading near a skipped code can span three counts with the joint
// standing still, so the tables give both.
constexpr double kTrueReversalCounts = 1.0;

// The reading's steps between consecutive updates in rows a..b-1: by one
// count, by exactly two, and by more.
struct Steps {
  int one = 0, two = 0, more = 0;
};
Steps steps(const std::vector<Row>& rows, std::size_t a, std::size_t b) {
  Steps s;
  for (std::size_t k = a + 1; k < b; ++k) {
    const double d = std::fabs(rows[k].reading - rows[k - 1].reading);
    if (d == 1.0) ++s.one;
    if (d == 2.0) ++s.two;
    if (d > 2.0) ++s.more;
  }
  return s;
}

// Peak to peak, rms (about zero) and mean of the feedback torque [Nm] in
// rows a..b-1, and the updates in which the cap acted.
struct Torque {
  double pp = 0.0, rms = 0.0, mean = 0.0;
  int capped = 0;
};
Torque torque(const std::vector<Row>& rows, std::size_t a, std::size_t b) {
  Torque q;
  if (b <= a) return q;
  double lo = rows[a].tau, hi = rows[a].tau, sum = 0.0, sum2 = 0.0;
  for (std::size_t k = a; k < b; ++k) {
    lo = std::min(lo, rows[k].tau);
    hi = std::max(hi, rows[k].tau);
    sum += rows[k].tau;
    sum2 += rows[k].tau * rows[k].tau;
    if (rows[k].clamped) ++q.capped;
  }
  const double n = static_cast<double>(b - a);
  q.pp = hi - lo;
  q.rms = std::sqrt(sum2 / n);
  q.mean = sum / n;
  return q;
}

// Span (largest less smallest) of a row field in rows a..b-1.
template <typename F>
double span(const std::vector<Row>& rows, std::size_t a, std::size_t b,
            F field) {
  if (b <= a) return 0.0;
  double lo = field(rows[a]), hi = lo;
  for (std::size_t k = a; k < b; ++k) {
    lo = std::min(lo, field(rows[k]));
    hi = std::max(hi, field(rows[k]));
  }
  return hi - lo;
}

bool finite(std::initializer_list<double> values) {
  for (double v : values) {
    if (!std::isfinite(v)) return false;
  }
  return true;
}

// The sanity every run must pass: it completed and stayed finite.
void checkRan(const Run& r) {
  CHECK(r.ran);
  CHECK(r.finite);
  CHECK_FALSE(r.rows.empty());
}

// ================================================================ study A

// Over the last 3 s of the hold, two definitions of a sustained swing:
//  * of the reading (what the checker would see on the arm's log): every
//    sampled one-second window holds at least kRestReversals reversals of
//    the reading's error by the checker's 3 counts (its swinging-at-rest
//    flag needs that in one window only: "flagged");
//  * of the joint: every sampled one-second window holds at least
//    kRestReversals reversals of the TRUE error by one count.
constexpr double kRestFromS = 2.0;  // the last 3 s of the 5 s hold
constexpr double kRestToS = 5.0;
constexpr double kMovingEndCounts = 0.05;  // true p-p over the last 0.5 s

struct RestFigures {
  double span = 0.0;  // the reading's [counts]
  Steps steps;
  WindowReversals rev;
  int rev_total = 0;  // over the last 3 s
  double true_span = 0.0;  // the true position's [counts]
  WindowReversals true_rev;  // the true error's, by one count
  int true_rev_total = 0;
  Torque tau;
  double end_motion = 0.0;  // true p-p over the last 0.5 s [counts]
  bool moving = false;
  bool sustained = false, flagged = false;  // the reading's
  bool joint_swing = false;                 // the joint's
};

RestFigures restFigures(const Run& r) {
  RestFigures f;
  const std::size_t a = rowAt(r.rows, kRestFromS);
  const std::size_t b = rowAt(r.rows, kRestToS + 0.5 * kDt);
  REQUIRE(b > a + 1);
  const Series s = series(r.rows);
  f.span = span(r.rows, a, b, [](const Row& row) { return row.reading; });
  f.steps = steps(r.rows, a, b);
  f.rev = windowReversals(s.t, s.e, a, b);
  f.rev_total = reversals(s.e, a, b, kReversalCounts);
  f.true_span = span(r.rows, a, b, [](const Row& row) { return row.truth; });
  f.true_rev = windowReversals(s.t, s.e_true, a, b, kTrueReversalCounts);
  f.true_rev_total = reversals(s.e_true, a, b, kTrueReversalCounts);
  f.tau = torque(r.rows, a, b);
  const std::size_t e0 = rowAt(r.rows, kRestToS - 0.5);
  f.end_motion = span(r.rows, e0, b, [](const Row& row) { return row.truth; });
  f.moving = f.end_motion > kMovingEndCounts;
  f.sustained = f.rev.fewest >= kRestReversals;
  f.flagged = f.rev.most >= kRestReversals;
  f.joint_swing = f.true_rev.fewest >= kRestReversals;
  return f;
}

// An excitation of study A: what is switched on.
struct Excitation {
  const char* key;
  const char* what;
  double noise = 0.0, flicker = 0.0, speed = 0.0, pulse = 0.0;
  bool gaps = false;
  bool every_plant = true;  // or the base plant only
};

const std::vector<Excitation>& excitations() {
  static const std::vector<Excitation> list{
      {"none", "nothing (released at rest, no noise)", 0.0, 0.0, 0.0, 0.0,
       false, false},
      {"vel0.02", "release speed +0.02 rad/s (10 ms impulse)", 0.0, 0.0,
       0.02, 0.0, false, true},
      {"vel0.05", "release speed +0.05 rad/s (10 ms impulse)", 0.0, 0.0,
       0.05, 0.0, false, true},
      {"noise", "Gaussian position noise sd 0.3 count before quantization",
       0.3, 0.0, 0.0, 0.0, false, true},
      {"flicker",
       "LaggedArm's flicker: +1 count with probability 0.5 before the skip "
       "mapping",
       0.0, 0.5, 0.0, 0.0, false, true},
      {"pulse", "torque pulse +0.1 Nm for 10 ms, 1 s after the release", 0.0,
       0.0, 0.0, 0.1, false, true},
      {"noise-gaps",
       "the noise above plus the wrist test's feedback gaps (one per 100 "
       "cycles, 1 to 3 missed)",
       0.3, 0.0, 0.0, 0.0, true, false},
  };
  return list;
}

// The study's skipped codes: every 64th from 32 (..., -32, 32, 96, ...).
constexpr SkipSet kStudySkips{64, 32};
// Study A's two codes: a skipped one, and an ordinary one 32 counts from the
// nearest skipped code (the control).
constexpr long kSkippedCode = 32;
constexpr long kOrdinaryCode = 0;
constexpr double kWidths[] = {0.0, 1.01, 2.02};

const char* yesNo(bool b) { return b ? "yes" : "no"; }

double median(std::vector<double> v) {
  if (v.empty()) return 0.0;
  std::sort(v.begin(), v.end());
  const std::size_t n = v.size();
  return n % 2 == 1 ? v[n / 2] : 0.5 * (v[n / 2 - 1] + v[n / 2]);
}

void studyA(const Plant& plant, const Excitation& ex) {
  const double inertia = panInertia(upright(), plant.rotor);
  std::printf(
      "STUDY A (rest) | plant %s: pan breakaway %.2f Nm, sliding %.2f Nm, "
      "rotor %.3f kg m^2, inertia about the axis %.4f kg m^2 | excitation "
      "%s: %s\n",
      plant.key, plant.fs, plant.fk, plant.rotor, inertia, ex.key, ex.what);
  std::printf(
      "  PD: kp %.1f Nm/rad, kd %.3f Nm s/rad, cap %.1f Nm, vel tau %.0f ms, "
      "residual tau %.0f ms, ramp %.1f s; 1 kHz, %d cycle of dead time, "
      "gaps %s; skipped codes every %ld from %ld; release = engagement, "
      "held %.0f s, figures over %.0f..%.0f s after it\n",
      kKp, kKd, kCap, 1e3 * elbow::kVelocityFilterTau,
      1e3 * arm_pd::kVelocityResidualTau, elbow::kRampS, 1,
      yesNo(ex.gaps), kStudySkips.period, kStudySkips.offset, kRestToS,
      kRestFromS, kRestToS);
  std::printf(
      "  columns: code (skip = released around skipped code %ld, ctrl = "
      "around ordinary code %ld), width [counts], release offset from the "
      "code [counts], anchor reading [counts] | reading span [counts], "
      "reading steps by 1 / 2 / more | reading-error reversals (3-count "
      "rule) in the worst and the fewest sampled second, total over 3 s | "
      "TRUE position span [counts], true-error reversals (1-count rule) "
      "worst, fewest, total | feedback torque p-p, rms, mean [mNm], capped "
      "updates | true motion over the last 0.5 s [counts], moving | "
      "release rate [rad/s], other joints' travel [counts] | marks: "
      "SUSTAINED / flagged by the reading rule, JOINT-SWING by the true "
      "rule\n",
      kSkippedCode, kOrdinaryCode);

  struct Tally {
    int sustained = 0, flagged = 0, runs = 0, moving = 0, joint = 0;
    std::vector<double> span, hz, pp, rms;  // reading-rule swings
    std::vector<double> jspan, jhz, jpp, jrms;  // joint swings
  };
  for (double width : kWidths) {
    Tally tally[2];
    for (int which = 0; which < 2; ++which) {
      const long code = which == 0 ? kSkippedCode : kOrdinaryCode;
      for (int k = -12; k <= 12; ++k) {
        const double offset = 0.25 * k;
        Case c;
        c.plant = plant;
        c.width = width;
        c.enc.skip = kStudySkips;
        c.enc.noise_counts = ex.noise;
        c.enc.flicker = ex.flicker;
        c.release = static_cast<double>(code) + offset;
        c.release_speed = ex.speed;
        c.pulse_nm = ex.pulse;
        c.gaps = ex.gaps;
        c.after_s = kRestToS;
        const Run r = runCase(c);
        checkRan(r);
        const RestFigures f = restFigures(r);
        CHECK(finite({f.span, f.true_span, f.tau.pp, f.tau.rms, f.tau.mean,
                      f.end_motion, r.v_release, r.others_travel}));
        std::printf(
            "A %-10s %-10s %-4s w %.2f rel %+5.2f anchor %+4.0f | span %2.0f "
            "steps %4d/%4d/%3d | rev worst %2d fewest %2d total %3d | true "
            "span %6.3f rev %2d/%2d/%3d | tau pp %6.1f rms %5.1f mean %+6.1f "
            "capped %3d | end %.3f moving %-3s | vrel %+.4f others %.3f%s%s%s\n",
            plant.key, ex.key, which == 0 ? "skip" : "ctrl", width, offset,
            r.anchor - static_cast<double>(code), f.span, f.steps.one,
            f.steps.two, f.steps.more, f.rev.most, f.rev.fewest, f.rev_total,
            f.true_span, f.true_rev.most, f.true_rev.fewest,
            f.true_rev_total, 1e3 * f.tau.pp, 1e3 * f.tau.rms,
            1e3 * f.tau.mean, f.tau.capped, f.end_motion, yesNo(f.moving),
            r.v_release, r.others_travel,
            f.sustained ? "  SUSTAINED" : f.flagged ? "  flagged" : "",
            f.joint_swing ? "  JOINT-SWING" : "",
            r.ran ? "" : "  NOT RUN TO THE END");
        Tally& t = tally[which];
        ++t.runs;
        if (f.flagged) ++t.flagged;
        if (f.moving) ++t.moving;
        if (f.sustained) {
          ++t.sustained;
          t.span.push_back(f.span);
          t.hz.push_back(f.rev_total / (kRestToS - kRestFromS) / 2.0);
          t.pp.push_back(1e3 * f.tau.pp);
          t.rms.push_back(1e3 * f.tau.rms);
        }
        if (f.joint_swing) {
          ++t.joint;
          t.jspan.push_back(f.true_span);
          t.jhz.push_back(f.true_rev_total / (kRestToS - kRestFromS) / 2.0);
          t.jpp.push_back(1e3 * f.tau.pp);
          t.jrms.push_back(1e3 * f.tau.rms);
        }
      }
    }
    for (int which = 0; which < 2; ++which) {
      const Tally& t = tally[which];
      std::printf(
          "SUMMARY A %s %s w %.2f %s: of %d release positions, reading "
          "sustained %d (flagged %d), JOINT swing %d, moving at the end %d",
          plant.key, ex.key, width, which == 0 ? "skip" : "ctrl", t.runs,
          t.sustained, t.flagged, t.joint, t.moving);
      if (t.sustained > 0) {
        std::printf(
            "; reading-sustained runs: median reading span %.0f counts, "
            "%.1f Hz (reversals / 2), tau p-p %.0f rms %.0f mNm",
            median(t.span), median(t.hz), median(t.pp), median(t.rms));
      }
      if (t.joint > 0) {
        std::printf(
            "; joint-swing runs: median true span %.2f counts, %.1f Hz "
            "(1-count reversals / 2), tau p-p %.0f rms %.0f mNm",
            median(t.jspan), median(t.jhz), median(t.jpp), median(t.jrms));
      }
      std::printf("\n");
    }
  }
}

// ================================================================ study B

struct MotionFigures {
  bool moved = false;
  double err_max = 0.0, err_rms = 0.0, err_mean = 0.0;  // reading [counts]
  double true_max = 0.0;  // true position less reference [counts]
  WindowReversals rev;       // the reading's error, 3-count rule
  WindowReversals true_rev;  // the true error, 1-count rule
  Torque tau;
  Steps steps;
  double end_err = 0.0;  // mean reading error over the tail [counts]
  double true_top = 0.0;  // the true position's largest value [counts]
};

// Over the motion and the second after it: the error's figures on the rows
// whose reference moves, the reversals and torque over the whole stretch.
MotionFigures motionFigures(const Run& r, double motion_s) {
  MotionFigures f;
  if (r.motion_start < 0.0) return f;
  const std::size_t a = rowAt(r.rows, r.motion_start);
  const std::size_t m = rowAt(r.rows, r.motion_start + motion_s);
  const std::size_t b =
      rowAt(r.rows, r.motion_start + motion_s + kTrackTailS);
  if (b <= a + 1) return f;
  f.moved = true;
  const Series s = series(r.rows);
  double sum2 = 0.0, sum = 0.0;
  int n = 0;
  f.true_top = r.rows[a].truth;
  for (std::size_t k = a; k < b; ++k) {
    const Row& row = r.rows[k];
    f.true_top = std::max(f.true_top, row.truth);
    if (row.dq_ref == 0.0) continue;
    const double e = row.reading - row.ref;
    f.err_max = std::max(f.err_max, std::fabs(e));
    f.true_max = std::max(f.true_max, std::fabs(row.truth - row.ref));
    sum2 += e * e;
    sum += e;
    ++n;
  }
  if (n > 0) {
    f.err_rms = std::sqrt(sum2 / n);
    f.err_mean = sum / n;
  }
  f.rev = windowReversals(s.t, s.e, a, b);
  f.true_rev = windowReversals(s.t, s.e_true, a, b, kTrueReversalCounts);
  f.tau = torque(r.rows, a, b);
  f.steps = steps(r.rows, a, b);
  double tail = 0.0;
  for (std::size_t k = m; k < b; ++k) tail += s.e[k];
  if (b > m) f.end_err = tail / static_cast<double>(b - m);
  return f;
}

const char* stateName(State s) {
  switch (s) {
    case State::kDone: return "done";
    case State::kNotArrived: return "NOT-ARRIVED";
    case State::kHeld: return "HELD";
    case State::kTracking: return "tracking";
    default: return "?";
  }
}

void studyB(const Plant& plant, double ff_friction, double noise) {
  const Posture post = upright();
  // every motion starts at -16 counts, an ordinary code 16 counts from the
  // skipped code at -32 and 48 from the one at 32
  constexpr double kFromCounts = -16.0;
  constexpr double kTravelCounts = 224.0;  // to 208: across 32, 96 and 160
  constexpr double kBlendS = 0.5;
  const double from = kFromCounts * kCount;
  struct Motion {
    std::string key;
    const rtctrl::model::Trajectory* traj;
  };
  std::vector<PanRamp> ramps;
  for (double speed : {0.01, 0.03, 0.1, 0.3}) {
    ramps.emplace_back(post, from, kTravelCounts * kCount, speed, kBlendS);
    REQUIRE(ramps.back().valid());
  }
  // Out and back, minimum jerk, at a peak reference speed of 0.1 rad/s (the
  // arm's ring came at 0.08 to 0.13): the reference turns on the skipped
  // code at 32, and 1 to 4 counts past it, since a joint with friction
  // stops short of a reference that turns (it lags by about the sliding
  // friction over Kp) and would otherwise turn before the code. Where the
  // joint itself turned is printed ("top").
  constexpr double kOutBackSpeed = 0.1;
  ZVector qa(kCanonicalDof);
  for (int i = 0; i < kCanonicalDof; ++i) {
    qa[i] = post[static_cast<std::size_t>(i)];
  }
  qa[kPan] = from;
  std::vector<rtctrl::model::RoundTripTrajectory> outbacks;
  std::vector<std::string> outback_keys;
  for (int past = 0; past <= 4; ++past) {
    ZVector qb(qa);
    qb[kPan] = (32.0 + past) * kCount;
    const double leg =
        (15.0 / 8.0) * (qb[kPan] - qa[kPan]) / kOutBackSpeed;
    outbacks.emplace_back(
        rtctrl::model::MinJerkTrajectory(qa.get(), qb.get(), leg),
        rtctrl::model::MinJerkTrajectory(qb.get(), qa.get(), leg));
    outback_keys.push_back("turn " + std::to_string(32 + past));
  }
  std::vector<Motion> motions{
      {"ramp 0.01", &ramps[0]}, {"ramp 0.03", &ramps[1]},
      {"ramp 0.10", &ramps[2]}, {"ramp 0.30", &ramps[3]}};
  for (std::size_t k = 0; k < outbacks.size(); ++k) {
    motions.push_back({outback_keys[k], &outbacks[k]});
  }

  const double inertia = panInertia(post, plant.rotor);
  std::printf(
      "STUDY B (moving reference) | plant %s: pan breakaway %.2f Nm, sliding "
      "%.2f Nm, rotor %.3f kg m^2, inertia about the axis %.4f kg m^2 | "
      "feedforward %s | noise %s\n",
      plant.key, plant.fs, plant.fk, plant.rotor, inertia,
      ff_friction < 0.0
          ? "none (the PD alone)"
          : ("the proposed set's pan row, friction level " +
             std::to_string(ff_friction) + " Nm, rotor 0.02, bound 1.0, "
             "effort limit 1.5, model term on")
                .c_str(),
      noise > 0.0 ? "Gaussian sd 0.3 count before quantization" : "none");
  std::printf(
      "  every motion from %.0f counts on JointPd's track (start %.0f s "
      "after the release, home move 0.2 s, rest %.0f s); ramps over %.0f "
      "counts (to %.0f) with %.1f s minimum-jerk blends of the rate at "
      "either end; turn N: minimum jerk to N counts (32 is the skipped "
      "code's centre) and back, peak %.1f rad/s. Skipped codes (skip): every "
      "64 from 32; none (plain): no code skipped.\n",
      kFromCounts, kTrackDelayS, elbow::kTrackHomeRestS, kTravelCounts,
      kFromCounts + kTravelCounts, kBlendS, kOutBackSpeed);
  std::printf(
      "  columns: motion, encoder, width [counts], track end | reading error "
      "while the reference moves: largest [counts, deg], rms [counts, deg], "
      "mean [counts]; largest true error [counts] | reading-error reversals "
      "(3-count rule) in the worst sampled second over the motion and 1 s "
      "after it (rings at %d); true-error reversals (1-count rule), worst "
      "second | feedback torque rms and p-p [mNm], capped | reading steps by "
      "1 / 2 / more | mean reading error over the last second [counts] | "
      "the true position's largest value [counts] | other joints' travel "
      "[counts]\n",
      kTrackRingReversals);
  for (const Motion& mo : motions) {
    for (int skipped = 1; skipped >= 0; --skipped) {
      for (double width : kWidths) {
        Case c;
        c.plant = plant;
        c.width = width;
        if (skipped == 1) c.enc.skip = kStudySkips;
        c.enc.noise_counts = noise;
        c.release = kFromCounts;
        c.shape = Shape::kTrack;
        c.motion = mo.traj;
        c.ff_friction = ff_friction;
        const Run r = runCase(c);
        checkRan(r);
        const MotionFigures f = motionFigures(r, mo.traj->duration());
        CHECK(f.moved);
        CHECK(finite({f.err_max, f.err_rms, f.err_mean, f.true_max,
                      f.tau.rms, f.tau.pp, f.end_err, r.others_travel}));
        std::printf(
            "B %-7s %-5s %s %-9s %-5s w %.2f %-11s | err max %5.1f cnt %5.3f "
            "deg rms %5.2f cnt %5.3f deg mean %+5.2f | true max %5.1f | rev "
            "worst %2d%s true %2d | tau rms %5.1f pp %6.1f capped %4d | steps "
            "%5d/%4d/%3d | end %+5.2f | top %7.2f | others %.3f\n",
            plant.key, ff_friction < 0.0 ? "pd" : "ff", noise > 0.0 ? "N" : "-",
            mo.key.c_str(), skipped == 1 ? "skip" : "plain", width,
            stateName(r.track_end), f.err_max, f.err_max * kCount * kRadToDeg,
            f.err_rms, f.err_rms * kCount * kRadToDeg, f.err_mean,
            f.true_max, f.rev.most,
            f.rev.most >= kTrackRingReversals ? " RINGS" : "      ",
            f.true_rev.most, 1e3 * f.tau.rms, 1e3 * f.tau.pp, f.tau.capped,
            f.steps.one, f.steps.two, f.steps.more, f.end_err, f.true_top,
            r.others_travel);
      }
    }
  }
}

// ================================================================ study C

struct SettleFigures {
  double deflection = 0.0;    // kLoad: reading less reference before the
                              // load ends [counts]
  double overshoot = 0.0;     // past the reference [counts], true position
  double settle_ref = -1.0;   // [s] from the step or the unload until the
                              // reading stays within 1 count of the
                              // reference; negative: never
  double settle_final = -1.0; // ... within 1 count of its last value
  double final_err = 0.0;     // mean reading error over the last 0.5 s
  double end_span = 0.0;      // the reading's span over the last 1 s
  bool settled = false;       // the reading stays within 1 count of its
                              // last value over the last 1 s
  WindowReversals rev;        // from 2 s after the event on
  Torque tail_tau;            // the last 1 s
  double ripple = 0.0;        // true p-p over the last 0.5 s [counts]
  int capped = 0;             // over the whole run
};

SettleFigures settleFigures(const Run& r, double event_s, int sign) {
  SettleFigures f;
  const std::vector<Row>& rows = r.rows;
  const std::size_t n = rows.size();
  const std::size_t a = rowAt(rows, event_s);
  REQUIRE(a + 1 < n);
  const double end_t = rows[n - 1].t;
  if (a > 0) f.deflection = rows[a - 1].reading - rows[a - 1].ref;
  for (std::size_t k = a; k < n; ++k) {
    f.overshoot =
        std::max(f.overshoot, sign * (rows[k].truth - rows[k].ref));
  }
  const double last = rows[n - 1].reading;
  double off_ref = -1.0, off_final = -1.0;  // last time out of the band
  for (std::size_t k = a; k < n; ++k) {
    if (std::fabs(rows[k].reading - rows[k].ref) > 1.0) off_ref = rows[k].t;
    if (std::fabs(rows[k].reading - last) > 1.0) off_final = rows[k].t;
  }
  f.settle_ref = off_ref >= end_t ? -1.0
                 : off_ref < 0.0  ? 0.0
                                  : off_ref + kDt - event_s;
  f.settle_final = off_final >= end_t ? -1.0
                   : off_final < 0.0  ? 0.0
                                      : off_final + kDt - event_s;
  f.settled = off_final < end_t - 1.0;
  const std::size_t h = rowAt(rows, end_t - 0.5);
  const std::size_t s1 = rowAt(rows, end_t - 1.0);
  double sum = 0.0;
  for (std::size_t k = h; k < n; ++k) sum += rows[k].reading - rows[k].ref;
  f.final_err = sum / static_cast<double>(n - h);
  f.end_span = span(rows, s1, n, [](const Row& row) { return row.reading; });
  const Series s = series(rows);
  f.rev = windowReversals(s.t, s.e, rowAt(rows, event_s + 2.0), n);
  f.tail_tau = torque(rows, s1, n);
  f.ripple = span(rows, h, n, [](const Row& row) { return row.truth; });
  f.capped = torque(rows, 0, n).capped;
  return f;
}

}  // namespace

// The encoder model's rule, on its own: the readings across a skipped code.
// A pure check of the wrapper's arithmetic, not of the servo.
TEST_CASE("skipped code encoder model", "[.][skip_code]") {
  const SkipSet s = kStudySkips;
  CHECK(s.skipped(32));
  CHECK(s.skipped(-32));
  CHECK(s.skipped(96));
  CHECK_FALSE(s.skipped(0));
  CHECK_FALSE(s.skipped(31));
  std::printf("skipped code encoder model: position [counts] -> reading\n");
  long before = encoderReading(28.0, s);
  for (int k = 0; k <= 32; ++k) {
    const double x = 28.0 + 0.25 * k;
    const long c = encoderReading(x, s);
    std::printf("  %6.2f -> %3ld%s\n", x, c,
                c - before == 2 ? "   (steps by two)" : "");
    CHECK_FALSE(s.skipped(c));
    CHECK(c - before >= 0);
    CHECK(c - before <= 2);
    before = c;
  }
  CHECK(encoderReading(31.9, s) == 31);
  CHECK(encoderReading(32.1, s) == 33);
  CHECK(encoderReading(32.6, s) == 33);
  CHECK(encoderReading(31.4, s) == 31);
  CHECK(encoderReading(30.4, s) == 30);
  CHECK(encoderReading(-31.9, s) == -31);
  CHECK(encoderReading(-32.1, s) == -33);
  CHECK(encoderReading(5.4, SkipSet{}) == 5);
}

// Study A: the pan released at rest around a skipped code and around an
// ordinary one, held 5 s. Sections: "plant base" (every excitation), "plant
// free", "plant sticky", "plant rotor0.005", "plant rotor0.05" (every
// excitation but "none" and "noise-gaps"); within each, "excite KEY" for
// the keys of excitations().
TEST_CASE("skipped code study A at rest", "[.][skip_code]") {
  for (const Plant& plant :
       {kBase, kFree, kSticky, kRotorLight, kRotorHeavy}) {
    DYNAMIC_SECTION("plant " << plant.key) {
      for (const Excitation& ex : excitations()) {
        if (!ex.every_plant && std::string(plant.key) != kBase.key) continue;
        DYNAMIC_SECTION("excite " << ex.key) { studyA(plant, ex); }
      }
    }
  }
}

// Study B: moving references through the skipped codes. Sections: "plant
// base", "plant free", "plant sticky"; within each "ff none" (the PD alone)
// and "ff 0.1" (the proposed set's track feedforward); within each "excite
// none" and "excite noise".
TEST_CASE("skipped code study B moving reference", "[.][skip_code]") {
  for (const Plant& plant : {kBase, kFree, kSticky}) {
    DYNAMIC_SECTION("plant " << plant.key) {
      for (double ff : {-1.0, 0.1}) {
        DYNAMIC_SECTION("ff " << (ff < 0.0 ? std::string("none")
                                           : std::string("0.1"))) {
          for (double noise : {0.0, 0.3}) {
            DYNAMIC_SECTION("excite " << (noise > 0.0 ? "noise" : "none")) {
              studyB(plant, ff, noise);
            }
          }
        }
      }
    }
  }
}

// Study C: what a wider band costs, on an encoder that skips no code.
// Sections: "shape step" (the pan's 5 degree reference step, 2 s after the
// release, watched 4 s), "shape load" (0.2 Nm from 1 s to 2 s after the
// release, watched to 6 s), "shape corner" (the load at twice the gains
// with 5 ms of extra dead time, watched to 8 s: the wrist test's margin
// corner); within each "excite none" and "excite noise".
TEST_CASE("skipped code study C band cost", "[.][skip_code]") {
  enum class Which { kStep, kLoad, kCorner };
  for (Which which : {Which::kStep, Which::kLoad, Which::kCorner}) {
    const char* key = which == Which::kStep   ? "step"
                      : which == Which::kLoad ? "load"
                                              : "corner";
    DYNAMIC_SECTION("shape " << key) {
      for (double noise : {0.0, 0.3}) {
        DYNAMIC_SECTION("excite " << (noise > 0.0 ? "noise" : "none")) {
          const bool step = which == Which::kStep;
          const double event_s = step ? kStepAfterS : kLoadOffS;
          std::printf(
              "STUDY C (band cost) | shape %s | noise %s | encoder: no code "
              "skipped | %s\n",
              key, noise > 0.0 ? "Gaussian sd 0.3 count" : "none",
              step ? "the pan's 5 degree step (56.9 counts) 2 s after the "
                     "release; figures from the step row"
                   : "0.2 Nm on the pan from 1 s to 2 s after the release; "
                     "figures from the unload");
          std::printf(
              "  columns: plant, rotor [kg m^2], width [counts], kp, kd, dead "
              "time [cycles] | error before the unload (load) or before the "
              "step (step) [counts] | "
              "overshoot past the reference [counts] | settle to 1 count of "
              "the reference and of the last reading [s] (never = -1) | "
              "settled | final error, last 0.5 s [counts] | reading span, "
              "last 1 s [counts] | reversals worst sampled second from 2 s "
              "after the event | feedback rms, p-p last 1 s [mNm] | true "
              "ripple last 0.5 s [counts] | capped\n");
          std::printf(
              "  the pan's inertia about its axis with rotor 0.005, 0.02, "
              "0.05: %.4f, %.4f, %.4f kg m^2; plants: base = breakaway "
              "%.2f, sliding %.2f Nm; free = no friction\n",
              panInertia(upright(), 0.005), panInertia(upright(), 0.02),
              panInertia(upright(), 0.05), kBase.fs, kBase.fk);
          for (const Plant& base : {kBase, kFree}) {
            for (double rotor : {0.005, 0.02, 0.05}) {
              Plant plant = base;
              plant.rotor = rotor;
              for (double width : kWidths) {
                Case c;
                c.plant = plant;
                c.width = width;
                c.enc.noise_counts = noise;
                c.release = 0.0;
                if (step) {
                  c.shape = Shape::kStep;
                  c.after_s = kStepAfterS + 4.0;
                } else {
                  c.shape = Shape::kLoad;
                  c.after_s = which == Which::kCorner ? 8.0 : 6.0;
                }
                if (which == Which::kCorner) {
                  c.kp = 2.0 * kKp;
                  c.kd = 2.0 * kKd;
                  c.delay_cycles = 6;
                }
                const Run r = runCase(c);
                checkRan(r);
                bool taken = true;
                if (step) {
                  taken = r.rows.back().step == JointPd::StepState::kTaken;
                  CHECK(taken);
                }
                double event = event_s;
                if (step && taken) {
                  for (const Row& row : r.rows) {
                    if (row.step == JointPd::StepState::kTaken) {
                      event = row.t;
                      break;
                    }
                  }
                }
                const SettleFigures f =
                    settleFigures(r, event, step ? 1 : -1);
                CHECK(finite({f.deflection, f.overshoot, f.settle_ref,
                              f.settle_final, f.final_err, f.end_span,
                              f.tail_tau.rms, f.tail_tau.pp, f.ripple}));
                std::printf(
                    "C %-6s %-5s %-4s rotor %.3f w %.2f kp %4.1f kd %.3f delay %d "
                    "| defl %+6.1f | over %5.2f | settle ref %6.3f final "
                    "%6.3f %-3s | final err %+5.2f | span %2.0f | rev %2d | "
                    "tau rms %5.1f pp %6.1f | ripple %5.2f | capped %4d%s\n",
                    key, base.key, noise > 0.0 ? "N" : "-", rotor, width, c.kp,
                    c.kd, c.delay_cycles, f.deflection, f.overshoot,
                    f.settle_ref, f.settle_final, yesNo(f.settled),
                    f.final_err, f.end_span, f.rev.most, 1e3 * f.tail_tau.rms,
                    1e3 * f.tail_tau.pp, f.ripple, f.capped,
                    taken ? "" : "  STEP NOT TAKEN");
              }
            }
          }
        }
      }
    }
  }
}
