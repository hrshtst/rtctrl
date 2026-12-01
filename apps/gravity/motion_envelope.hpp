// x7_pd's motion stop: pure logic, kept out of the app so that it is unit
// tested and the sim acceptance can run the same code.
//
// A healthy bus and a bounded feedback torque do not bound the motion
// (gate-2 review, blocker 2): the gravity term is not capped, seven joints
// float or hold at once, and a disturbance can exhaust the PD's cap while
// every packet arrives on time. From the release posture on (the sample
// that engages the PD, taken after the operator's release marker), every
// arm joint, held or floating, must stay within
//
//   * a displacement of kStopDisplacementRad from its release position, and
//   * a mean speed of kStopSpeedRadS over at least kStopSpeedWindowS,
//
// and the first sample outside either ends the run (the app's verified
// shutdown: the arm goes limp, the operator is positioned to take it).
//
// The limits are wide on purpose (owner's decision, 2026-11-30): they are
// a backstop behind the operator's power cutoff, far outside every planned
// motion (the reference moves 0.2 to 0.3 rad at up to 0.5 rad/s), and they
// are not a tracking-error stop. Nothing here watches the PD's saturation:
// a nudge by hand saturates the PD by design.
//
// The speed is a displacement over an interval, never a one-sample
// difference: an encoder flickering by one count (1.5 mrad) reads
// 1.5 rad/s in a 1 ms difference and 0.03 rad/s over 50 ms.
#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>

#include "rtctrl/model/joint_map.hpp"

namespace x7::gravity {

// 30 degrees from the release posture.
inline constexpr double kStopDisplacementRad = 30.0 * M_PI / 180.0;
// Mean speed over the window below.
inline constexpr double kStopSpeedRadS = 2.0;
inline constexpr double kStopSpeedWindowS = 0.05;
// The seven arm joints (canonical 0..6). The gripper (7) carries no link
// and is left out.
inline constexpr int kStopJoints = rtctrl::model::kCanonicalDof - 1;

class MotionEnvelope {
 public:
  enum class Kind { kNone, kDisplacement, kSpeed };

  struct Limits {
    double displacement_rad = kStopDisplacementRad;
    double speed_rad_s = kStopSpeedRadS;
    double speed_window_s = kStopSpeedWindowS;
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

  MotionEnvelope() { displacement_limit_.fill(limits_.displacement_rad); }
  explicit MotionEnvelope(const Limits& limits) : limits_(limits) {
    displacement_limit_.fill(limits_.displacement_rad);
  }

  const Limits& limits() const { return limits_; }

  // A displacement limit of its own for joint j [rad], in place of the
  // common one (x7_pd's breakaway probe: the joint under a bias torque gets
  // a tighter limit than the floating joints). Before arm() only; a call
  // after it, a joint outside the arm or a limit that is not positive and
  // finite is ignored (false).
  bool setJointDisplacementLimit(int j, double displacement_rad) {
    if (armed_ || j < 0 || j >= kStopJoints ||
        !(displacement_rad > 0.0) || !std::isfinite(displacement_rad)) {
      return false;
    }
    displacement_limit_[j] = displacement_rad;
    return true;
  }
  double displacementLimit(int j) const { return displacement_limit_[j]; }

  // Takes the release posture: q[0..kStopJoints) at run time t. Once; a
  // second call is ignored (the posture the limits are measured from never
  // moves).
  void arm(double t, const double* q) {
    if (armed_) return;
    armed_ = true;
    for (int j = 0; j < kStopJoints; ++j) anchor_[j] = q[j];
    head_ = 0;
    size_ = 0;
    push(t, q);
  }
  bool armed() const { return armed_; }
  double anchor(int j) const { return anchor_[j]; }

  // One feedback sample after arm(): true when the run must end, on this
  // sample or an earlier one (the stop latches; stop() says why). Before
  // arm() nothing is checked. A non-finite position ends the run as a
  // displacement.
  bool update(double t, const double* q) {
    if (!armed_) return false;
    if (stop_.kind != Kind::kNone) return true;
    for (int j = 0; j < kStopJoints; ++j) {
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
      for (int j = 0; j < kStopJoints; ++j) {
        const double v = (q[j] - old.q[j]) / dt;
        if (std::fabs(v) > limits_.speed_rad_s) {
          stop_ = {Kind::kSpeed, j, v, limits_.speed_rad_s, t};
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
    std::array<double, kStopJoints> q{};
  };
  // History for the speed: at the 1 kHz loop one window is about 50
  // samples. A sample that does not fit (a loop far faster than the window
  // assumes) replaces the newest one, so the oldest stays a full window
  // back and the speed is never taken over a shorter interval.
  static constexpr std::size_t kCapacity = 256;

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
    for (int j = 0; j < kStopJoints; ++j) s.q[j] = q[j];
    ++size_;
  }

  Limits limits_;
  std::array<double, kStopJoints> displacement_limit_{};
  bool armed_ = false;
  std::array<double, kStopJoints> anchor_{};
  std::array<double, kStopJoints> max_displacement_{};
  std::array<double, kStopJoints> max_speed_{};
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

}  // namespace x7::gravity
