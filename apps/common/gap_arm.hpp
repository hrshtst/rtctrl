// Forwarding header: the missed-tick sim wrapper is library code,
// rtctrl::arm::GapArm (rtctrl/arm/gap_arm.hpp, where its full description
// is). The using-declarations keep the names x7::GapArm, x7::ScheduledGap
// and x7::RandomGaps working for the code that includes this.
#pragma once

#include "rtctrl/arm/gap_arm.hpp"

namespace x7 {

namespace arm = rtctrl::arm;

using rtctrl::arm::GapArm;
using rtctrl::arm::RandomGaps;
using rtctrl::arm::ScheduledGap;

}  // namespace x7
