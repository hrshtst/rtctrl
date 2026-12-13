// The checks and the preload of a start in current (torque) mode: pure
// logic, used by x7_float, x7_pd and arm::CurrentSession.
//
//   * the torque scale the program expects against the one its config
//     carries (before any bus contact);
//   * the held posture against the soft limits (after the activation in
//     position mode);
//   * the gravity current at the held posture, which the switch to current
//     mode carries so that the arm does not drop.
#pragma once

#include <cmath>
#include <cstddef>
#include <limits>
#include <optional>
#include <utility>
#include <vector>

#include "rtctrl/dxl/control_table.hpp"
#include "rtctrl/dxl/sync_group.hpp"
#include "rtctrl/hw/command_current.hpp"
#include "rtctrl/hw/config.hpp"
#include "rtctrl/model/chain_model.hpp"
#include "rtctrl/model/joint_map.hpp"
#include "rtctrl/model/zvector.hpp"

namespace rtctrl::arm {

// The vendor-derived command torque scales
// (config/crane_x7_vendor_scale.toml; docs/records/history.md, gravity
// calibration): the only scales a float has been accepted with on the arm.
inline constexpr double kVendorTorqueScaleXm430 = 0.810455;
inline constexpr double kVendorTorqueScaleXm540 = 0.669167;
inline constexpr double kTorqueScaleTolerance = 1e-6;
// A start is refused within this distance of a soft limit [rad].
inline constexpr double kStartLimitBufferRad = 0.05;

// The command torque scale a program expects its config to carry
// (hw::JointConfig::command_torque_scale: the torque boundary emits
// i = scale * tau / kt_nominal).
//
// A program states its expectation explicitly; nothing accepts a config
// silently. The reason is the repository's default config: its scale of
// 1.0 on every joint is the configuration of the 2026-07-29 float incident
// (excessive current), and a float must not run on it by accident. The
// three ways to state it:
//
//   TorqueScale::vendor()       the vendor vector by servo model, as
//                               x7_float and x7_pd require;
//   TorqueScale::given(v)       the program's own value per joint, in the
//                               config's joint order (a calibration of its
//                               own);
//   TorqueScale::fromConfig()   whatever the config carries: the program
//                               takes the responsibility for the file it
//                               loads.
//
// hw::Config::load() restricts every scale to [0.5, 1.0] in each case.
class TorqueScale {
 public:
  enum class Kind { kVendor, kGiven, kFromConfig };

  static TorqueScale vendor() { return TorqueScale(Kind::kVendor, {}); }
  static TorqueScale given(std::vector<double> per_joint) {
    return TorqueScale(Kind::kGiven, std::move(per_joint));
  }
  static TorqueScale fromConfig() {
    return TorqueScale(Kind::kFromConfig, {});
  }

  Kind kind() const { return kind_; }
  const std::vector<double>& given() const { return given_; }
  // The comparison's tolerance (kTorqueScaleTolerance unless set).
  double tolerance() const { return tolerance_; }
  TorqueScale& setTolerance(double tolerance) {
    tolerance_ = tolerance;
    return *this;
  }

 private:
  TorqueScale(Kind kind, std::vector<double> given)
      : kind_(kind), given_(std::move(given)) {}

  Kind kind_;
  std::vector<double> given_;
  double tolerance_ = kTorqueScaleTolerance;
};

// The first joint whose scale is not the expected one.
struct TorqueScaleMismatch {
  std::size_t joint = 0;
  double expected = 0.0;
  double actual = 0.0;
};

// Nothing when every joint of `config` carries the scale `expected` states,
// within its tolerance. With TorqueScale::given a vector of another length
// than the config's joints mismatches too: joint is then the number of
// joints, and expected and actual are not numbers. A tolerance that is
// negative or not finite mismatches at joint 0 the same way.
inline std::optional<TorqueScaleMismatch> torqueScaleMismatch(
    const hw::Config& config, const TorqueScale& expected) {
  const double nan = std::numeric_limits<double>::quiet_NaN();
  if (expected.kind() == TorqueScale::Kind::kFromConfig) return std::nullopt;
  if (!(expected.tolerance() >= 0.0) || !std::isfinite(expected.tolerance())) {
    return TorqueScaleMismatch{0, nan, nan};
  }
  if (expected.kind() == TorqueScale::Kind::kGiven &&
      expected.given().size() != config.joints.size()) {
    return TorqueScaleMismatch{config.joints.size(), nan, nan};
  }
  for (std::size_t i = 0; i < config.joints.size(); ++i) {
    const auto& joint = config.joints[i];
    const double want =
        expected.kind() == TorqueScale::Kind::kGiven
            ? expected.given()[i]
            : (joint.model_number == dxl::kModelXm540W270
                   ? kVendorTorqueScaleXm540
                   : kVendorTorqueScaleXm430);
    if (!(std::fabs(joint.command_torque_scale - want) <=
          expected.tolerance())) {
      return TorqueScaleMismatch{i, want, joint.command_torque_scale};
    }
  }
  return std::nullopt;
}

struct LimitViolation {
  std::size_t joint = 0;
  double position = 0.0;
  double lower = 0.0;
  double upper = 0.0;
};

// The first joint within buffer_rad of a soft limit (or outside it):
// the current gate would cut the gravity support in one whole direction
// there. Vectors of unequal length, or a buffer that is negative or not
// finite, are a violation (joint 0, zeros).
inline std::optional<LimitViolation> startLimitViolation(
    const std::vector<dxl::Feedback>& feedback,
    const std::vector<double>& lower, const std::vector<double>& upper,
    double buffer_rad = kStartLimitBufferRad) {
  if (feedback.size() != lower.size() || feedback.size() != upper.size() ||
      !std::isfinite(buffer_rad) || buffer_rad < 0.0) {
    return LimitViolation{};
  }
  for (std::size_t i = 0; i < feedback.size(); ++i) {
    if (feedback[i].position < lower[i] + buffer_rad ||
        feedback[i].position > upper[i] - buffer_rad) {
      return LimitViolation{i, feedback[i].position, lower[i], upper[i]};
    }
  }
  return std::nullopt;
}

// The gravity current [A] of every joint at the posture `feedback` reports,
// through the shared torque boundary (the config's scale applied exactly
// once): the preload of CraneX7::switchToCurrentModeWithPreload. Empty
// when the feedback is not the canonical 8 joints.
inline std::vector<double> gravityPreload(
    const hw::Config& config, model::ChainModel& chain,
    const model::JointMap& map, const std::vector<dxl::Feedback>& feedback) {
  if (feedback.size() != config.joints.size() ||
      feedback.size() != model::kCanonicalDof) {
    return {};
  }
  model::ZVector q(model::kCanonicalDof);
  model::ZVector tau(model::kCanonicalDof);
  for (int i = 0; i < model::kCanonicalDof; ++i) {
    q[i] = feedback[i].position;
  }
  chain.gravityTorque(map, q.get(), tau.get());
  std::vector<double> preload(model::kCanonicalDof);
  for (int i = 0; i < model::kCanonicalDof; ++i) {
    preload[i] = hw::commandCurrentFromTorque(config.joints[i], tau[i]);
  }
  return preload;
}

}  // namespace rtctrl::arm
