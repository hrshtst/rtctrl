// Pure logic of x7_pd (the wrist PD on the float's skeleton), kept out of
// the app so that it is unit tested.
#pragma once

#include <cmath>

namespace x7::gravity {

// The room x7_pd's reference motion keeps from the wrist's soft limits at
// its far end [rad].
inline constexpr double kWristMoveClearanceRad = 0.1;

// The direction of x7_pd's out-and-back wrist motion of `amplitude` [rad]
// from the held position q (the PD's anchor, taken after the release
// marker), given the joint's soft limits [lo, hi]: +1 when
// q + amplitude + clearance <= hi, else -1 when
// q - amplitude - clearance >= lo, else 0: there is no room either way and
// the motion is refused (the wrist holds). Any non-finite input, a negative
// amplitude or a negative clearance is 0 too.
inline int wristMoveDirection(double q, double lo, double hi,
                              double amplitude,
                              double clearance = kWristMoveClearanceRad) {
  if (!std::isfinite(q) || !std::isfinite(lo) || !std::isfinite(hi) ||
      !std::isfinite(amplitude) || !std::isfinite(clearance) ||
      amplitude < 0.0 || clearance < 0.0) {
    return 0;
  }
  if (q + amplitude + clearance <= hi) return 1;
  if (q - amplitude - clearance >= lo) return -1;
  return 0;
}

}  // namespace x7::gravity
