#include <catch2/catch_test_macros.hpp>

#include <cmath>
#include <limits>

#include "gravity/wrist_pd_support.hpp"
#include "rtctrl/arm/crane_x7_tuning.hpp"

namespace gravity = x7::gravity;
namespace wrist = rtctrl::arm::tuning::wrist_pd;
namespace elbow = rtctrl::arm::tuning::elbow_pd;

// The edge cases use binary-exact amplitudes and clearances (0.25, 0.125),
// so that "exactly at the edge" is exact in floating point.
TEST_CASE("x7_pd's wrist motion goes positive when there is room",
          "[gravity][wrist_pd]") {
  const double a = wrist::kMoveAmplitude;
  CHECK(gravity::wristMoveDirection(0.0, -2.9, 2.9, a) == 1);
  // Positive is preferred whenever both directions fit.
  CHECK(gravity::wristMoveDirection(-1.0, -2.9, 2.9, a) == 1);
  // Exactly at the edge, q + amplitude + clearance == hi, still fits.
  CHECK(gravity::wristMoveDirection(1.0, -2.0, 1.375, 0.25, 0.125) == 1);
  // The default clearance is the documented 0.1 rad.
  CHECK(gravity::kWristMoveClearanceRad == 0.1);
}

TEST_CASE("x7_pd's wrist motion goes negative near the upper limit",
          "[gravity][wrist_pd]") {
  const double a = wrist::kMoveAmplitude;
  // q + 0.4 > hi, and q - 0.4 >= lo.
  CHECK(gravity::wristMoveDirection(2.6, -2.9, 2.9, a) == -1);
  // Just past the positive edge.
  CHECK(gravity::wristMoveDirection(1.0 + 1e-9, -2.0, 1.375, 0.25, 0.125) ==
        -1);
  // Exactly at the negative edge, q - amplitude - clearance == lo.
  CHECK(gravity::wristMoveDirection(-1.0, -1.375, -0.75, 0.25, 0.125) == -1);
}

TEST_CASE("x7_pd refuses the wrist motion with no room either way",
          "[gravity][wrist_pd]") {
  const double a = wrist::kMoveAmplitude;
  // A range narrower than amplitude + clearance on both sides.
  CHECK(gravity::wristMoveDirection(0.0, -0.3, 0.3, a) == 0);
  // Just short of the edge on both sides.
  CHECK(gravity::wristMoveDirection(0.0, -0.375 + 1e-9, 0.375 - 1e-9, 0.25,
                                    0.125) == 0);
  // Exactly enough on one side is enough.
  CHECK(gravity::wristMoveDirection(0.0, -0.25, 0.375, 0.25, 0.125) == 1);
  CHECK(gravity::wristMoveDirection(0.0, -0.375, 0.25, 0.25, 0.125) == -1);
}

TEST_CASE("x7_pd's wrist motion direction refuses invalid input",
          "[gravity][wrist_pd]") {
  const double nan = std::numeric_limits<double>::quiet_NaN();
  const double inf = std::numeric_limits<double>::infinity();
  const double a = wrist::kMoveAmplitude;
  CHECK(gravity::wristMoveDirection(nan, -2.9, 2.9, a) == 0);
  CHECK(gravity::wristMoveDirection(0.0, nan, 2.9, a) == 0);
  CHECK(gravity::wristMoveDirection(0.0, -2.9, nan, a) == 0);
  CHECK(gravity::wristMoveDirection(0.0, -inf, inf, a) == 0);
  CHECK(gravity::wristMoveDirection(0.0, -2.9, 2.9, nan) == 0);
  CHECK(gravity::wristMoveDirection(0.0, -2.9, 2.9, -a) == 0);
  CHECK(gravity::wristMoveDirection(0.0, -2.9, 2.9, a, -0.1) == 0);
  CHECK(gravity::wristMoveDirection(0.0, -2.9, 2.9, a, nan) == 0);
}

TEST_CASE("x7_pd's motion direction is the same rule on the elbow",
          "[gravity][wrist_pd]") {
  // moveDirection is the rule under its joint-neutral name: the old name
  // gives the same answers, and the elbow's smaller amplitude needs less
  // room (0.2 + 0.1 rad against the wrist's 0.3 + 0.1).
  const double a = elbow::kMoveAmplitude;
  CHECK(gravity::kMoveClearanceRad == gravity::kWristMoveClearanceRad);
  CHECK(gravity::moveDirection(0.0, -2.9, 2.9, a) == 1);
  CHECK(gravity::moveDirection(0.0, -2.9, 0.25, a) == -1);
  CHECK(gravity::moveDirection(0.0, -0.25, 0.25, a) == 0);
  CHECK(gravity::moveDirection(0.0, -2.9, 0.35, a) == 1);
  CHECK(gravity::moveDirection(0.0, -2.9, 0.35, wrist::kMoveAmplitude) == -1);
  for (const double q : {-1.0, 0.0, 0.2, 2.6}) {
    CHECK(gravity::moveDirection(q, -2.9, 2.9, a) ==
          gravity::wristMoveDirection(q, -2.9, 2.9, a));
  }
}

TEST_CASE("x7_pd's motion is refused when the anchor is outside the soft "
          "limits, whatever the room on the other side",
          "[gravity][wrist_pd]") {
  // Gate-2 review: limits [-0.25, 0.25], the joint carried to 0.35 rad
  // between the startup posture check and the release marker. The inward
  // direction has room at its far end (0.35 - 0.2 - 0.1 >= -0.25), but the
  // motion ends where it began: the return leg would take the reference
  // back to 0.35, outside the upper limit.
  CHECK(gravity::moveDirection(0.35, -0.25, 0.25, 0.20) == 0);
  CHECK(gravity::moveDirection(-0.35, -0.25, 0.25, 0.20) == 0);
  CHECK(gravity::anchorOutsideLimits(0.35, -0.25, 0.25));
  CHECK(gravity::anchorOutsideLimits(-0.35, -0.25, 0.25));
  // Both joints' amplitudes, wide limits on the far side, a hair outside.
  for (const double a : {wrist::kMoveAmplitude, elbow::kMoveAmplitude}) {
    CHECK(gravity::moveDirection(1.0 + 1e-9, -2.9, 1.0, a) == 0);
    CHECK(gravity::moveDirection(-1.0 - 1e-9, -1.0, 2.9, a) == 0);
    CHECK(gravity::wristMoveDirection(1.0 + 1e-9, -2.9, 1.0, a) == 0);
    // Exactly on a limit is inside: the inward motion stays inside.
    CHECK(gravity::moveDirection(1.0, -2.9, 1.0, a) == -1);
    CHECK(gravity::moveDirection(-1.0, -1.0, 2.9, a) == 1);
    // Zero clearance does not let an outside anchor through either.
    CHECK(gravity::moveDirection(1.5, -2.9, 1.0, a, 0.0) == 0);
  }
  // Inside the limits the refusal is the other kind (no room either way).
  CHECK(gravity::moveDirection(0.0, -0.25, 0.25, 0.20) == 0);
  CHECK_FALSE(gravity::anchorOutsideLimits(0.0, -0.25, 0.25));
  CHECK_FALSE(gravity::anchorOutsideLimits(0.25, -0.25, 0.25));
  const double nan = std::numeric_limits<double>::quiet_NaN();
  CHECK_FALSE(gravity::anchorOutsideLimits(nan, -0.25, 0.25));
}

TEST_CASE("x7_pd's reference step needs its size plus the clearance on its "
          "own side",
          "[gravity][wrist_pd]") {
  // Positive: q + a + c <= hi, exactly at the edge still fits; the lower
  // limit plays no part (it may be right next to the anchor).
  CHECK(gravity::stepHasRoom(1.0, -2.0, 1.375, 0.25, 0.125));
  CHECK(gravity::stepHasRoom(1.0, 1.0, 1.375, 0.25, 0.125));
  CHECK_FALSE(gravity::stepHasRoom(1.0 + 1e-9, -2.0, 1.375, 0.25, 0.125));
  CHECK_FALSE(gravity::stepHasRoom(1.0, -2.0, 1.375 - 1e-9, 0.25, 0.125));
  // Negative: q + a - c >= lo, exactly at the edge still fits; the upper
  // limit plays no part.
  CHECK(gravity::stepHasRoom(-1.0, -1.375, 2.0, -0.25, 0.125));
  CHECK(gravity::stepHasRoom(-1.0, -1.375, -1.0, -0.25, 0.125));
  CHECK_FALSE(gravity::stepHasRoom(-1.0 - 1e-9, -1.375, 2.0, -0.25, 0.125));
  CHECK_FALSE(gravity::stepHasRoom(-1.0, -1.375 + 1e-9, 2.0, -0.25, 0.125));
  // The direction is the caller's: no room on the asked side is a refusal
  // even with all the room on the other (never swapped, unlike the move).
  CHECK_FALSE(gravity::stepHasRoom(1.0, -2.9, 1.25, 0.25, 0.125));
  CHECK(gravity::stepHasRoom(1.0, -2.9, 1.25, -0.25, 0.125));
  // The clearance counts: without it the same step fits.
  CHECK_FALSE(gravity::stepHasRoom(1.0, -2.0, 1.3, 0.25, 0.125));
  CHECK(gravity::stepHasRoom(1.0, -2.0, 1.3, 0.25, 0.0));
}

TEST_CASE("x7_pd's reference step of candidate A on the elbow's limits",
          "[gravity][wrist_pd]") {
  // 10 degrees and 10 more of clearance: 20 degrees of room on the step's
  // side. The arm's elbow travels from about -161 to 0 degrees.
  const double a = elbow::kCandidateAStepRad;
  const double c = elbow::kCandidateAStepClearanceRad;
  const double lo = -161.0 * M_PI / 180.0, hi = 0.0;
  const double deg = M_PI / 180.0;
  CHECK(a == c);
  CHECK(std::fabs(a - 10.0 * deg) < 1e-15);
  // The forearm horizontal (-90 degrees): room both ways.
  CHECK(gravity::stepHasRoom(-90.0 * deg, lo, hi, a, c));
  CHECK(gravity::stepHasRoom(-90.0 * deg, lo, hi, -a, c));
  // 15 degrees from the upper limit: no room for a positive step, room for
  // a negative one.
  CHECK_FALSE(gravity::stepHasRoom(-15.0 * deg, lo, hi, a, c));
  CHECK(gravity::stepHasRoom(-15.0 * deg, lo, hi, -a, c));
  // 15 degrees from the lower limit: the other way round.
  CHECK_FALSE(gravity::stepHasRoom(-146.0 * deg, lo, hi, -a, c));
  CHECK(gravity::stepHasRoom(-146.0 * deg, lo, hi, a, c));
  // 25 degrees from the upper limit: enough.
  CHECK(gravity::stepHasRoom(-25.0 * deg, lo, hi, a, c));
}

TEST_CASE("x7_pd's reference step is refused from an anchor outside the "
          "soft limits, and on invalid input",
          "[gravity][wrist_pd]") {
  // Outside the limits, whatever the room the step itself would have (the
  // inward step's far end is inside).
  CHECK_FALSE(gravity::stepHasRoom(0.35, -0.25, 0.25, -0.25, 0.0));
  CHECK_FALSE(gravity::stepHasRoom(-0.35, -0.25, 0.25, 0.25, 0.0));
  CHECK(gravity::anchorOutsideLimits(0.35, -0.25, 0.25));
  // Exactly on a limit is inside: the inward step fits.
  CHECK(gravity::stepHasRoom(0.25, -0.25, 0.25, -0.25, 0.125));
  CHECK(gravity::stepHasRoom(-0.25, -0.25, 0.25, 0.25, 0.125));
  const double nan = std::numeric_limits<double>::quiet_NaN();
  const double inf = std::numeric_limits<double>::infinity();
  CHECK_FALSE(gravity::stepHasRoom(nan, -2.9, 2.9, 0.25, 0.125));
  CHECK_FALSE(gravity::stepHasRoom(0.0, nan, 2.9, 0.25, 0.125));
  CHECK_FALSE(gravity::stepHasRoom(0.0, -2.9, nan, 0.25, 0.125));
  CHECK_FALSE(gravity::stepHasRoom(0.0, -inf, inf, 0.25, 0.125));
  CHECK_FALSE(gravity::stepHasRoom(0.0, -2.9, 2.9, nan, 0.125));
  CHECK_FALSE(gravity::stepHasRoom(0.0, -2.9, 2.9, inf, 0.125));
  CHECK_FALSE(gravity::stepHasRoom(0.0, -2.9, 2.9, 0.25, nan));
  CHECK_FALSE(gravity::stepHasRoom(0.0, -2.9, 2.9, 0.25, inf));
  // A zero step is no step; a negative clearance is no clearance.
  CHECK_FALSE(gravity::stepHasRoom(0.0, -2.9, 2.9, 0.0, 0.125));
  CHECK_FALSE(gravity::stepHasRoom(0.0, -2.9, 2.9, -0.0, 0.125));
  CHECK_FALSE(gravity::stepHasRoom(0.0, -2.9, 2.9, 0.25, -0.125));
  CHECK_FALSE(gravity::stepHasRoom(0.0, -2.9, 2.9, -0.25, -1e-12));
}
