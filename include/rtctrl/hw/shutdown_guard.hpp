#pragma once

#include <cstdio>

#include "rtctrl/hw/crane_x7.hpp"

namespace rtctrl::hw {

// Verified shutdown for every torque-enabling app: CraneX7 destruction
// deliberately does NOT torque off, so each post-activation exit must
// deactivate and CHECK the result. On an unclean (or throwing)
// deactivation: requestQuiesce() — bus silence makes the armed servo
// Bus Watchdogs halt any still-torqued joint — plus an operator fault
// message; the app must never print ordinary success over it. run() is
// idempotent and never throws; the destructor is the exception net for
// paths that unwind past an explicit call. Templated so tests can
// substitute a fake hardware type.
template <class Hw>
struct ShutdownGuardT {
  explicit ShutdownGuardT(Hw& h) noexcept : hw(h) {}
  ShutdownGuardT(const ShutdownGuardT&) = delete;
  ShutdownGuardT& operator=(const ShutdownGuardT&) = delete;

  Hw& hw;
  bool done = false;
  bool clean = false;

  bool run() {
    if (done) return clean;
    done = true;
    try {
      clean = hw.deactivate();
    } catch (...) {
      clean = false;  // a throw is an unclean shutdown
    }
    if (!clean) {
      hw.requestQuiesce();
      std::fprintf(stderr,
                   "SHUTDOWN FAULT: deactivation incomplete — bus "
                   "silenced, armed servo watchdogs will halt any "
                   "still-torqued joint. Verify the arm is limp "
                   "before approaching; power-cycle before the next "
                   "run.\n");
    }
    return clean;
  }

  ~ShutdownGuardT() {
    if (!done) run();
  }
};

using ShutdownGuard = ShutdownGuardT<CraneX7>;

}  // namespace rtctrl::hw
