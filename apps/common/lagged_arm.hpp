// Forwarding header: the sim-loop lag model is library code,
// rtctrl::arm::LaggedArm (rtctrl/arm/lagged_arm.hpp, where its full
// description is). The using-declarations keep the names x7::LaggedArm and
// x7::LaggedArmOptions working for the code that includes this.
#pragma once

#include "rtctrl/arm/lagged_arm.hpp"

namespace x7 {

namespace arm = rtctrl::arm;
namespace model = rtctrl::model;

using rtctrl::arm::LaggedArm;
using rtctrl::arm::LaggedArmOptions;

}  // namespace x7
