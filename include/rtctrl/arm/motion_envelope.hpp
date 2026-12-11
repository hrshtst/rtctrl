// A motion stop for a torque-controlled arm: pure logic, fed one feedback
// sample per cycle, so that it is unit tested and a sim acceptance can run
// the same code as the arm.
//
// A healthy bus and a bounded feedback torque do not bound the motion
// (gate-2 review of x7_pd, blocker 2): a gravity term is not capped, seven
// joints float or hold at once, and a disturbance can exhaust a
// controller's cap while every packet arrives on time. From the posture
// the envelope is armed on (in x7_pd the sample that engages the PD, taken
// after the operator's release marker), every watched joint must stay
// within
//
//   * a displacement from its posture at the arming, and
//   * a mean speed over at least one window,
//
// and the first sample outside either latches a stop. What a stop does is
// the caller's: MotionStopObserver below ends the run, and the program's
// verified shutdown then leaves the arm limp.
//
// The defaults are x7_pd's (owner's decision, 2026-11-30): 30 degrees and
// 2 rad/s over 50 ms on the seven arm joints, wide on purpose. They are a
// backstop behind the operator's power cutoff, and they are not a
// tracking-error stop. Nothing here watches a controller's saturation: a
// nudge by hand saturates a PD by design.
//
// The speed is a displacement over an interval, never a one-sample
// difference: an encoder flickering by one count (1.5 mrad) reads
// 1.5 rad/s in a 1 ms difference and 0.03 rad/s over 50 ms.
//
// What can be configured, all of it before the arming:
//   * the common limits and the window (Limits, at construction);
//   * a displacement limit and a speed limit of its own per joint, and
//     either switched off for a joint (a track switches the displacement
//     limit off: the reference moves the joint);
//   * which joints are watched (the gripper can be added, a joint that a
//     program moves freely can be left out).
// A joint with both limits off is still watched for a reading that is not
// a number. rearm() takes a new posture for a program with several phases;
// reset() returns to the unarmed state, where the limits can be set again.
#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <limits>

#include "rtctrl/arm/runner.hpp"
#include "rtctrl/model/joint_map.hpp"

namespace rtctrl::arm {

// 30 degrees from the posture at the arming.
inline constexpr double kMotionStopDisplacementRad = 30.0 * M_PI / 180.0;
// Mean speed over the window below.
inline constexpr double kMotionStopSpeedRadS = 2.0;
inline constexpr double kMotionStopSpeedWindowS = 0.05;
// The joints watched by default: the seven arm joints (canonical 0..6).
// The gripper (7) carries no link and is left out unless watchJoint adds
// it.
inline constexpr int kMotionStopArmJoints = model::kCanonicalDof - 1;

class MotionEnvelope {
 public:
  enum class Kind { kNone, kDisplacement, kSpeed };

  // The common limits: every watched joint's until a joint gets its own.
  // An infinite displacement_rad or speed_rad_s switches that limit off for
  // every joint. speed_window_s is exact up to the history's reach (255
  // samples: 0.25 s at 1 kHz); with a longer window the speed is taken
  // over a longer interval than the window, never a shorter one.
  struct Limits {
    double displacement_rad = kMotionStopDisplacementRad;
    double speed_rad_s = kMotionStopSpeedRadS;
    double speed_window_s = kMotionStopSpeedWindowS;
  };

  // What ended the run: the joint, the measured value against its limit
  // ([rad] for a displacement, [rad/s] for a speed) and the sample's time.
  struct Stop {
    Kind kind = Kind::kNone;
    int joint = -1;
    double value = 0.0;
    double limit = 0.0;
    double t = 0.0;
  };

  MotionEnvelope() { applyCommonLimits(); }
  explicit MotionEnvelope(const Limits& limits) : limits_(limits) {
    applyCommonLimits();
  }

  const Limits& limits() const { return limits_; }

  // Adds joint j (0..kCanonicalDof-1) to the watched joints or takes it
  // out. A joint that is added gets the common limits; a joint that is
  // already watched keeps its own. Before the arming only (false after
  // it, and for a joint outside the range).
  bool watchJoint(int j, bool watched) {
    if (armed_ || j < 0 || j >= model::kCanonicalDof) return false;
    if (watched_[j] == watched) return true;
    watched_[j] = watched;
    displacement_limit_[j] = limits_.displacement_rad;
    speed_limit_[j] = limits_.speed_rad_s;
    return true;
  }
  bool watched(int j) const {
    return j >= 0 && j < model::kCanonicalDof && watched_[j];
  }

  // A displacement limit of its own for joint j [rad], in place of the
  // common one (x7_pd's breakaway probe: the joint under a bias torque gets
  // a tighter limit than the floating joints). Before the arming only; a
  // call after it, a joint that is not watched or a limit that is not
  // positive and finite is ignored (false).
  bool setJointDisplacementLimit(int j, double displacement_rad) {
    if (armed_ || !watched(j) || !(displacement_rad > 0.0) ||
        !std::isfinite(displacement_rad)) {
      return false;
    }
    displacement_limit_[j] = displacement_rad;
    return true;
  }
  // A speed limit of its own for joint j [rad/s], by the same rules.
  bool setJointSpeedLimit(int j, double speed_rad_s) {
    if (armed_ || !watched(j) || !(speed_rad_s > 0.0) ||
        !std::isfinite(speed_rad_s)) {
      return false;
    }
    speed_limit_[j] = speed_rad_s;
    return true;
  }
  // Switches joint j's displacement limit, or its speed limit, off. Before
  // the arming only, for a watched joint (false otherwise).
  bool clearJointDisplacementLimit(int j) {
    if (armed_ || !watched(j)) return false;
    displacement_limit_[j] = std::numeric_limits<double>::infinity();
    return true;
  }
  bool clearJointSpeedLimit(int j) {
    if (armed_ || !watched(j)) return false;
    speed_limit_[j] = std::numeric_limits<double>::infinity();
    return true;
  }
  // The limit in force for joint j (infinite when it is off).
  double displacementLimit(int j) const { return displacement_limit_[j]; }
  double speedLimit(int j) const { return speed_limit_[j]; }

  // Takes the posture the limits are measured from: q[j] of every watched
  // joint at run time t (q holds kCanonicalDof values, or at least up to
  // the last watched joint). Once; a second call is ignored (the posture
  // never moves; rearm() is the deliberate way to take a new one).
  void arm(double t, const double* q) {
    if (armed_) return;
    armed_ = true;
    takePosture(t, q);
  }
  bool armed() const { return armed_; }
  double anchor(int j) const { return anchor_[j]; }

  // Takes a new posture, for a program whose motion has several phases
  // (the limits stay as they are, the history starts again, the largest
  // values seen are kept). False, and nothing changes, after a stop: a
  // stop stays latched until reset(). Before the first arming it is arm().
  bool rearm(double t, const double* q) {
    if (stopped()) return false;
    armed_ = true;
    takePosture(t, q);
    return true;
  }

  // Back to the unarmed state: the stop, the posture, the history and the
  // largest values seen are cleared; the limits and the watched joints are
  // kept and can be set again.
  void reset() {
    armed_ = false;
    stop_ = Stop{};
    anchor_.fill(0.0);
    max_displacement_.fill(0.0);
    max_speed_.fill(0.0);
    head_ = 0;
    size_ = 0;
  }

  // One feedback sample after the arming: true when the run must end, on
  // this sample or an earlier one (the stop latches; stop() says why).
  // Before the arming nothing is checked. A non-finite position of a
  // watched joint ends the run as a displacement.
  bool update(double t, const double* q) {
    if (!armed_) return false;
    if (stop_.kind != Kind::kNone) return true;
    for (int j = 0; j < model::kCanonicalDof; ++j) {
      if (!watched_[j]) continue;
      const double d = q[j] - anchor_[j];
      if (!std::isfinite(d) || std::fabs(d) > displacement_limit_[j]) {
        stop_ = {Kind::kDisplacement, j, d, displacement_limit_[j], t};
        return true;
      }
      max_displacement_[j] = std::max(max_displacement_[j], std::fabs(d));
    }
    // The newest stored sample that is at least one window old (none while
    // the history is shorter than the window: the displacement limit alone
    // covers that first interval).
    while (size_ > 1 && at(1).t <= t - limits_.speed_window_s) pop();
    if (size_ > 0 && at(0).t <= t - limits_.speed_window_s) {
      const Sample& old = at(0);
      const double dt = t - old.t;
      for (int j = 0; j < model::kCanonicalDof; ++j) {
        if (!watched_[j]) continue;
        const double v = (q[j] - old.q[j]) / dt;
        if (std::fabs(v) > speed_limit_[j]) {
          stop_ = {Kind::kSpeed, j, v, speed_limit_[j], t};
          return true;
        }
        max_speed_[j] = std::max(max_speed_[j], std::fabs(v));
      }
    }
    push(t, q);
    return false;
  }

  bool stopped() const { return stop_.kind != Kind::kNone; }
  const Stop& stop() const { return stop_; }
  // The largest values seen inside the limits, for the run's summary.
  double maxDisplacement(int j) const { return max_displacement_[j]; }
  double maxSpeed(int j) const { return max_speed_[j]; }

 private:
  struct Sample {
    double t = 0.0;
    std::array<double, model::kCanonicalDof> q{};
  };
  // History for the speed: at the 1 kHz loop one 50 ms window is about 50
  // samples. A sample that does not fit (a loop far faster than the window
  // assumes) replaces the newest one, so the oldest stays a full window
  // back and the speed is never taken over a shorter interval.
  static constexpr std::size_t kCapacity = 256;

  void applyCommonLimits() {
    for (int j = 0; j < model::kCanonicalDof; ++j) {
      watched_[j] = j < kMotionStopArmJoints;
    }
    displacement_limit_.fill(limits_.displacement_rad);
    speed_limit_.fill(limits_.speed_rad_s);
  }
  void takePosture(double t, const double* q) {
    for (int j = 0; j < model::kCanonicalDof; ++j) {
      anchor_[j] = watched_[j] ? q[j] : 0.0;
    }
    head_ = 0;
    size_ = 0;
    push(t, q);
  }
  const Sample& at(std::size_t i) const {
    return ring_[(head_ + i) % kCapacity];
  }
  void pop() {
    head_ = (head_ + 1) % kCapacity;
    --size_;
  }
  void push(double t, const double* q) {
    // time must advance: a repeated or earlier stamp adds no history
    if (size_ > 0 && !(t > at(size_ - 1).t)) return;
    if (size_ == kCapacity) --size_;
    Sample& s = ring_[(head_ + size_) % kCapacity];
    s.t = t;
    for (int j = 0; j < model::kCanonicalDof; ++j) {
      s.q[j] = watched_[j] ? q[j] : 0.0;
    }
    ++size_;
  }

  Limits limits_;
  std::array<bool, model::kCanonicalDof> watched_{};
  std::array<double, model::kCanonicalDof> displacement_limit_{};
  std::array<double, model::kCanonicalDof> speed_limit_{};
  bool armed_ = false;
  std::array<double, model::kCanonicalDof> anchor_{};
  std::array<double, model::kCanonicalDof> max_displacement_{};
  std::array<double, model::kCanonicalDof> max_speed_{};
  std::array<Sample, kCapacity> ring_{};
  std::size_t head_ = 0;
  std::size_t size_ = 0;
  Stop stop_;
};

inline const char* motionStopKindName(MotionEnvelope::Kind kind) {
  switch (kind) {
    case MotionEnvelope::Kind::kDisplacement:
      return "displacement";
    case MotionEnvelope::Kind::kSpeed:
      return "speed";
    case MotionEnvelope::Kind::kNone:
      break;
  }
  return "none";
}

// The motion stop as a runner's observer, for any controller: feeds the
// envelope every cycle's measured posture and ends the run on a stop
// (RunEnd::kObserverVeto; envelope().stop() says why). The envelope is
// armed on the first cycle it sees, or, with arm_on_first_sample false,
// when the program calls armNow() on the control thread (after a key, or
// once its controller has engaged).
//
// `next` (optional) is another observer run in every cycle, a log for one:
// it also sees the cycle that trips the stop, and its own veto ends the
// run as well.
class MotionStopObserver : public CycleObserver {
 public:
  explicit MotionStopObserver(const MotionEnvelope& envelope = MotionEnvelope{},
                              CycleObserver* next = nullptr,
                              bool arm_on_first_sample = true)
      : envelope_(envelope), next_(next), arm_pending_(arm_on_first_sample) {}

  // The next observed cycle arms the envelope (or takes a new posture, if
  // it is armed already and has not stopped).
  void armNow() { arm_pending_ = true; }

  bool observe(double t, const JointState& state, const CommandSnapshot& cmds,
               const JointCommand& cmd,
               const CommandReceipt& receipt) override {
    double q[model::kCanonicalDof];
    for (int j = 0; j < model::kCanonicalDof; ++j) q[j] = state.q[j];
    if (arm_pending_) {
      arm_pending_ = false;
      (void)envelope_.rearm(t, q);
    }
    const bool tripped = envelope_.update(t, q);
    const bool next_ok =
        next_ == nullptr || next_->observe(t, state, cmds, cmd, receipt);
    return !tripped && next_ok;
  }

  const MotionEnvelope& envelope() const { return envelope_; }

 private:
  MotionEnvelope envelope_;
  CycleObserver* next_;
  bool arm_pending_;
};

}  // namespace rtctrl::arm
