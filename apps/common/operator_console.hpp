// Forwarding header: the operator console is library code,
// rtctrl::util::OperatorConsole (rtctrl/util/operator_console.hpp, where
// its full description is). The using-declaration keeps the name
// x7::OperatorConsole working for the apps and tests that include this.
#pragma once

#include "rtctrl/util/operator_console.hpp"

namespace x7 {

using rtctrl::util::OperatorConsole;

}  // namespace x7
