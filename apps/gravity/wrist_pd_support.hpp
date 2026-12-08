// Pure logic of x7_pd (a joint PD on the float's skeleton: the wrist or the
// elbow), kept out of the app so that it is unit tested: the reference
// motion's direction (--move), the reference step's room (--step) and
// whether the step lifts against gravity (--lift-only).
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

// Whether x7_pd's reference step (--level A --step) of `signed_amplitude`
// [rad] from the held position q (the PD's anchor, taken after the release
// marker) has room within the joint's soft limits [lo, hi]: true when q is
// inside [lo, hi] and q + signed_amplitude, extended by `clearance` further
// in the step's direction, is still inside them (exactly on a limit is
// inside). The step stays where it goes, so only its own side is checked;
// the clearance is room for the joint's overshoot past the new reference.
// The direction is the caller's (the operator's choice), never swapped
// here. An anchor outside [lo, hi] is false whatever the room (the joint
// carried there before the marker; anchorOutsideLimits tells the two
// refusals apart). Any non-finite input, a zero amplitude or a negative
// clearance is false as well.
inline bool stepHasRoom(double q, double lo, double hi,
                        double signed_amplitude, double clearance) {
  if (!std::isfinite(q) || !std::isfinite(lo) || !std::isfinite(hi) ||
      !std::isfinite(signed_amplitude) || !std::isfinite(clearance) ||
      signed_amplitude == 0.0 || clearance < 0.0) {
    return false;
  }
  if (q < lo || q > hi) return false;
  const double far = signed_amplitude > 0.0
                         ? q + signed_amplitude + clearance
                         : q + signed_amplitude - clearance;
  return far >= lo && far <= hi;
}

// x7_pd --lift-only (the shoulder tilt's step; reviewer, 2026-12-08, after
// a positive step taken from a backward lean went WITH gravity and the arm
// dropped): whether a step in the direction `sign` (+1 or -1) from the
// reading q_rad [rad] lifts the arm against gravity, given the joint's
// gravity term tau_gravity_nm [Nm] at that posture. True only when BOTH
// hold, strictly: sign * q_rad < 0 (the reading is on the side of zero the
// step moves toward upright from: a positive step needs a negative reading,
// on the tilt a forward lean) and sign * tau_gravity_nm > 0 (the gravity
// term has the step's sign: the step works against gravity). A zero in
// either, any non-finite input, or a sign other than +1 or -1 is not a lift.
// The caller passes the anchor's reading and the gravity term of the same
// update (the engaging sample's).
inline bool stepIsLift(double q_rad, double tau_gravity_nm, int sign) {
  if (!std::isfinite(q_rad) || !std::isfinite(tau_gravity_nm) ||
      (sign != 1 && sign != -1)) {
    return false;
  }
  return sign * q_rad < 0.0 && sign * tau_gravity_nm > 0.0;
}

// moveDirection under the name it had when the wrist was the only PD joint.
inline int wristMoveDirection(double q, double lo, double hi,
                              double amplitude,
                              double clearance = kWristMoveClearanceRad) {
  return moveDirection(q, lo, hi, amplitude, clearance);
}

}  // namespace x7::gravity
