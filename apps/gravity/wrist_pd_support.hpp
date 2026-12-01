// Pure logic of x7_pd (a joint PD on the float's skeleton: the wrist or the
// elbow), kept out of the app so that it is unit tested.
#pragma once

#include <cmath>

namespace x7::gravity {

// The room x7_pd's reference motion keeps from the joint's soft limits at
// its far end [rad] (the same on every joint).
inline constexpr double kMoveClearanceRad = 0.1;
// The name it had when the wrist was the only PD joint.
inline constexpr double kWristMoveClearanceRad = kMoveClearanceRad;

// The direction of x7_pd's out-and-back motion of `amplitude` [rad] from
// the held position q (the PD's anchor, taken after the release marker),
// given the joint's soft limits [lo, hi]: +1 when
// q + amplitude + clearance <= hi, else -1 when
// q - amplitude - clearance >= lo, else 0: there is no room either way and
// the motion is refused (the joint holds). An anchor outside [lo, hi] is 0
// too, whatever the room on the other side: the motion ends where it
// began, so its return leg would take the reference back outside the
// limits (gate-2 review; the startup posture check runs before the
// operator can carry the arm, so the anchor can be outside them). With the
// anchor inside, the far end's clearance check covers the rest of the
// motion. Any non-finite input, a negative amplitude or a negative
// clearance is 0 as well. Nothing here depends on the joint: the caller
// passes that joint's anchor, limits and amplitude.
inline int moveDirection(double q, double lo, double hi, double amplitude,
                         double clearance = kMoveClearanceRad) {
  if (!std::isfinite(q) || !std::isfinite(lo) || !std::isfinite(hi) ||
      !std::isfinite(amplitude) || !std::isfinite(clearance) ||
      amplitude < 0.0 || clearance < 0.0) {
    return 0;
  }
  if (q < lo || q > hi) return 0;
  if (q + amplitude + clearance <= hi) return 1;
  if (q - amplitude - clearance >= lo) return -1;
  return 0;
}

// True when moveDirection refuses because the anchor itself is outside the
// soft limits (the refusal's console line says which case it was).
inline bool anchorOutsideLimits(double q, double lo, double hi) {
  return std::isfinite(q) && std::isfinite(lo) && std::isfinite(hi) &&
         (q < lo || q > hi);
}

// moveDirection under the name it had when the wrist was the only PD joint.
inline int wristMoveDirection(double q, double lo, double hi,
                              double amplitude,
                              double clearance = kWristMoveClearanceRad) {
  return moveDirection(q, lo, hi, amplitude, clearance);
}

}  // namespace x7::gravity
