// Forwarding header: the checks and the preload of a start in current mode
// are library code (rtctrl/arm/current_start.hpp, where their descriptions
// are). x7_float and x7_pd require the VENDOR torque scale: their gate,
// calibrationMismatch, is the library's comparison with
// arm::TorqueScale::vendor().
#pragma once

#include <cmath>
#include <cstddef>
#include <optional>
#include <vector>

#include "rtctrl/arm/current_start.hpp"
#include "rtctrl/dxl/control_table.hpp"
#include "rtctrl/dxl/sync_group.hpp"
#include "rtctrl/hw/command_current.hpp"
#include "rtctrl/hw/config.hpp"
#include "rtctrl/model/chain_model.hpp"
#include "rtctrl/model/joint_map.hpp"
#include "rtctrl/model/zvector.hpp"

namespace x7::gravity {

namespace dxl = rtctrl::dxl;
namespace hw = rtctrl::hw;
namespace model = rtctrl::model;

inline constexpr double kVendorScaleXm430 =
    rtctrl::arm::kVendorTorqueScaleXm430;
inline constexpr double kVendorScaleXm540 =
    rtctrl::arm::kVendorTorqueScaleXm540;
inline constexpr double kVendorScaleTolerance =
    rtctrl::arm::kTorqueScaleTolerance;
using rtctrl::arm::kStartLimitBufferRad;

using CalibrationMismatch = rtctrl::arm::TorqueScaleMismatch;

// The first joint that does not carry the approved vendor scale for its
// servo model (within 1e-6), or nothing.
inline std::optional<CalibrationMismatch> calibrationMismatch(
    const hw::Config& config) {
  return rtctrl::arm::torqueScaleMismatch(config,
                                          rtctrl::arm::TorqueScale::vendor());
}

using rtctrl::arm::gravityPreload;
using rtctrl::arm::LimitViolation;
using rtctrl::arm::startLimitViolation;

}  // namespace x7::gravity
