// Forwarding header: x7_pd's motion stop is library code,
// rtctrl::arm::MotionEnvelope (rtctrl/arm/motion_envelope.hpp, where its
// full description is). x7_pd runs it with the library's defaults: the
// seven arm joints, 30 degrees from the release posture and 2 rad/s over
// 50 ms (a track switches the displacement limit off and takes
// --speed-stop).
#pragma once

#include "rtctrl/arm/motion_envelope.hpp"

namespace x7::gravity {

inline constexpr double kStopDisplacementRad =
    rtctrl::arm::kMotionStopDisplacementRad;
inline constexpr double kStopSpeedRadS = rtctrl::arm::kMotionStopSpeedRadS;
inline constexpr double kStopSpeedWindowS =
    rtctrl::arm::kMotionStopSpeedWindowS;
// The seven arm joints (canonical 0..6). The gripper (7) carries no link
// and is left out.
inline constexpr int kStopJoints = rtctrl::arm::kMotionStopArmJoints;

using rtctrl::arm::MotionEnvelope;
using rtctrl::arm::motionStopKindName;

}  // namespace x7::gravity
