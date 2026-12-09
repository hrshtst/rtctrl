// x7_pd --track's pure logic (apps/gravity/track_support.hpp): the SHA-256
// the log records of the motion's file, the home move's duration against
// JointPd's own, the motion's column on a 1 ms grid, the refusals before
// any bus contact (naming the run's joint) and the decision at the release
// marker; and the per-joint table of candidate A and the track
// (crane_x7_tuning.hpp, arm_pd::kJoints).
#include <catch2/catch_test_macros.hpp>
#include <catch2/matchers/catch_matchers_floating_point.hpp>
#include <catch2/matchers/catch_matchers_string.hpp>

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <fstream>
#include <iterator>
#include <limits>
#include <string>
#include <vector>

#include "gravity/track_support.hpp"
#include "rtctrl/arm/crane_x7_tuning.hpp"
#include "rtctrl/arm/joint_pd.hpp"
#include "rtctrl/model/chain_model.hpp"
#include "rtctrl/model/joint_map.hpp"
#include "rtctrl/model/spline_trajectory.hpp"
#include "rtctrl/model/trajectory.hpp"
#include "rtctrl/model/zvector.hpp"

using Catch::Matchers::ContainsSubstring;
using Catch::Matchers::WithinAbs;
namespace gravity = x7::gravity;
namespace elbow = rtctrl::arm::tuning::elbow_pd;
using rtctrl::arm::JointCommand;
using rtctrl::arm::JointPd;
using rtctrl::arm::JointState;
using rtctrl::model::kCanonicalDof;
using rtctrl::model::MinJerkTrajectory;
using rtctrl::model::ZVector;

namespace {

std::string sha(const std::string& bytes) {
  return gravity::sha256Hex(bytes.data(), bytes.size());
}

}  // namespace

TEST_CASE("x7_pd --track's SHA-256 matches the FIPS 180-4 examples",
          "[gravity][track]") {
  CHECK(sha("") ==
        "e3b0c44298fc1c149afbf4c8996fb92427ae41e4649b934ca495991b7852b855");
  CHECK(sha("abc") ==
        "ba7816bf8f01cfea414140de5dae2223b00361a396177a9cb410ff61f20015ad");
  // two blocks (the padding spills into the second)
  CHECK(sha("abcdbcdecdefdefgefghfghighijhijkijkljklmklmnlmnomnopnopq") ==
        "248d6a61d20638b8e5c026930c3e6039a33ce45964ff2167f6ecedd419db06c1");
  CHECK(sha(std::string(1000000, 'a')) ==
        "cdc76e5c9914fb9281a1c7e284d73e67f1809a48a497200e046d39ccc7112cd0");
  // 55, 56 and 64 bytes: the length's 8 bytes fit in the block, just miss
  // it, and a whole block of message
  CHECK(sha(std::string(55, 'a')) ==
        "9f4390f8d30c2dd92ec9f095b65e2b9ae9b0a925a5258e241c9f1e910f734318");
  CHECK(sha(std::string(56, 'a')) ==
        "b35439a4ac6f0948b6d6f9e3c6af0f5f590ce20f1bde7090ef7970686ec6738a");
  CHECK(sha(std::string(64, 'a')) ==
        "ffe054fe7ae0cb6dc65c3af9b61d5209f439851db43d0ba5997337df154668eb");
}

TEST_CASE("x7_pd --track's SHA-256 is the same fed in pieces",
          "[gravity][track]") {
  std::string bytes;
  for (int i = 0; i < 1000; ++i) bytes.push_back(static_cast<char>(i * 7));
  const std::string whole = sha(bytes);
  for (std::size_t piece : {1u, 3u, 63u, 64u, 65u, 999u}) {
    gravity::Sha256 s;
    for (std::size_t at = 0; at < bytes.size(); at += piece) {
      s.update(bytes.data() + at, std::min(piece, bytes.size() - at));
    }
    INFO("piece " << piece);
    CHECK(gravity::Sha256::hex(s.finish()) == whole);
  }
}

TEST_CASE("x7_pd --track hashes a file's bytes, and says when it cannot",
          "[gravity][track]") {
  // A tracked file read here both ways (tests run from the repo root).
  const std::string path = "models/crane_x7/crane_x7.ztk";
  std::ifstream in(path, std::ios::binary);
  REQUIRE(in);
  const std::string bytes((std::istreambuf_iterator<char>(in)),
                          std::istreambuf_iterator<char>());
  REQUIRE(bytes.size() > 64);
  std::string hex = "untouched";
  REQUIRE(gravity::sha256OfFile(path, &hex));
  CHECK(hex == sha(bytes));
  std::string missing = "untouched";
  CHECK_FALSE(gravity::sha256OfFile("models/no-such-file.zvs", &missing));
  CHECK(missing == "untouched");
  // a directory opens but cannot be read
  CHECK_FALSE(gravity::sha256OfFile("models", &missing));
  CHECK(missing == "untouched");
}

TEST_CASE("x7_pd --track's shortest text reads back as the same number",
          "[gravity][track]") {
  for (double v : {8.6, 0.1 + 0.2, 3.0 + 0.2 + 1.0 + 3.4 + 1.0, 12.0,
                   1.0 / 3.0, 5.2}) {
    const std::string text = gravity::shortestText(v);
    INFO(text);
    CHECK(std::strtod(text.c_str(), nullptr) == v);
  }
  CHECK(gravity::shortestText(8.6) == "8.6");
  CHECK(gravity::shortestText(12.0) == "12");
}

// The home move's duration repeats JointPd::startTrack's: for the elbow
// enabled alone, anchored at -1 rad, and a motion whose first frame is d
// away, trackHomeDurationS(d) is the very number trackHomeDuration()
// reports, in each regime (the 0.2 s floor, the acceleration deciding, the
// speed deciding) and either way.
TEST_CASE("x7_pd --track's home move lasts what JointPd's lasts",
          "[gravity][track]") {
  rtctrl::model::ChainModel model{"models/crane_x7/crane_x7.ztk"};
  rtctrl::model::JointMap map{model};
  const double anchor = -1.0;
  for (double d : {0.0, 0.001, 0.0069, 0.05, 0.1026, 0.25, 0.5, 1.0, -0.3,
                   -0.05}) {
    JointPd pd{model, map};
    pd.setJoint(elbow::kJoint, elbow::kCandidateA.kp, elbow::kCandidateA.kd,
                elbow::kCandidateATorqueCapNm);
    JointState state;
    for (int i = 0; i < kCanonicalDof; ++i) state.q[i] = 0.1 * i;
    state.q[elbow::kJoint] = anchor;
    JointCommand cmd;
    pd.update(state, cmd, 0.0);  // engages (not deferred) on its anchor
    REQUIRE(pd.anchor(elbow::kJoint) == anchor);
    ZVector q0(kCanonicalDof), qf(kCanonicalDof);
    for (int i = 0; i < kCanonicalDof; ++i) {
      q0[i] = state.q[i];
      qf[i] = state.q[i];
    }
    q0[elbow::kJoint] = anchor + d;
    qf[elbow::kJoint] = anchor + d + 0.2;
    const MinJerkTrajectory motion(q0.get(), qf.get(), 2.0);
    JointPd::TrackOptions o;
    o.home_peak_speed = elbow::kTrackHomePeakSpeed;
    o.home_peak_accel = elbow::kTrackHomePeakAccel;
    o.home_rest_s = elbow::kTrackHomeRestS;
    o.arrival_tol = elbow::kTrackArrivalTolRad;
    o.arrival_dwell_s = elbow::kTrackArrivalDwellS;
    o.arrival_speed = elbow::kTrackArrivalSpeed;
    o.loss_error = elbow::kTrackLossErrorRad;
    o.loss_time_s = elbow::kTrackLossTimeS;
    REQUIRE(pd.startTrack(motion, 1.0, o));
    const double first = q0[elbow::kJoint];
    INFO("distance " << d);
    CHECK(gravity::trackHomeDurationS(first - anchor) ==
          pd.trackHomeDuration());
    const gravity::TrackStartDecision decision = gravity::decideTrackStart(
        anchor, -2.8, 0.0, first, motion.duration(), 50.0);
    CHECK(decision.refused == 0);
    CHECK(decision.distance == first - anchor);
    CHECK(decision.home_s == pd.trackHomeDuration());
  }
  // the regimes, by the formula's own terms
  CHECK(gravity::trackHomeDurationS(0.0) == gravity::kTrackHomeMinS);
  CHECK(gravity::trackHomeDurationS(0.001) == gravity::kTrackHomeMinS);
  CHECK(gravity::trackHomeDurationS(0.05) ==
        std::sqrt((10.0 / std::sqrt(3.0)) * 0.05 / elbow::kTrackHomePeakAccel));
  CHECK(gravity::trackHomeDurationS(0.5) ==
        (15.0 / 8.0) * 0.5 / elbow::kTrackHomePeakSpeed);
  CHECK(gravity::trackHomeDurationS(-0.5) == gravity::trackHomeDurationS(0.5));
}

TEST_CASE("x7_pd --track needs the wait, the home move, the rest, the "
          "motion and the tail in its window",
          "[gravity][track]") {
  CHECK(gravity::trackNeededWindowS(0.2, 3.4) ==
        elbow::kTrackStartDelayS + 0.2 + elbow::kTrackHomeRestS + 3.4 +
            elbow::kTrackTailS);
  CHECK_THAT(gravity::trackNeededWindowS(gravity::kTrackHomeMinS, 3.4),
             WithinAbs(8.6, 1e-12));
}

// The decision at the release marker. The cases use binary-exact numbers
// (anchor, limits, first frame), so that "exactly on the edge" is exact.
TEST_CASE("x7_pd --track is refused at the marker with the anchor outside "
          "the limits",
          "[gravity][track]") {
  const double lo = -2.5, hi = -0.25, first = -1.5, motion = 3.0;
  // outside either way: refused 1, nothing else computed
  for (double anchor : {-2.5078125, -0.2421875, -3.0, 0.5}) {
    INFO("anchor " << anchor);
    const auto d = gravity::decideTrackStart(anchor, lo, hi, first, motion,
                                             50.0);
    CHECK(d.refused == 1);
    CHECK(d.home_s == 0.0);
    CHECK(d.needed_s == 0.0);
  }
  CHECK(gravity::decideTrackStart(std::nan(""), lo, hi, first, motion, 50.0)
            .refused == 1);
  // exactly on a limit is inside
  CHECK(gravity::decideTrackStart(lo, lo, hi, first, motion, 50.0).refused ==
        0);
  CHECK(gravity::decideTrackStart(hi, lo, hi, first, motion, 50.0).refused ==
        0);
}

TEST_CASE("x7_pd --track is refused at the marker when it does not fit in "
          "the window",
          "[gravity][track]") {
  const double lo = -2.5, hi = -0.25, first = -1.5, motion = 3.0;
  // 0.5 rad away: a home move of 15/8 x 0.5 / 0.25 = 3.75 s, a window of
  // 3 + 3.75 + 1 + 3 + 1 = 11.75 s
  const double anchor = -2.0;
  const auto fits = gravity::decideTrackStart(anchor, lo, hi, first, motion,
                                              11.75);
  CHECK(fits.refused == 0);
  CHECK(fits.distance == 0.5);
  CHECK(fits.home_s == 3.75);
  CHECK(fits.needed_s == 11.75);
  const auto short_by_a_bit = gravity::decideTrackStart(
      anchor, lo, hi, first, motion, 11.749999);
  CHECK(short_by_a_bit.refused == 2);
  CHECK(short_by_a_bit.home_s == 3.75);
  CHECK(short_by_a_bit.needed_s == 11.75);
  // on the first frame: the floor, and the CLI's own figure
  const auto on = gravity::decideTrackStart(first, lo, hi, first, motion,
                                            8.2);
  CHECK(on.refused == 0);
  CHECK(on.home_s == gravity::kTrackHomeMinS);
  CHECK(on.needed_s ==
        gravity::trackNeededWindowS(gravity::kTrackHomeMinS, motion));
}

TEST_CASE("x7_pd --track's column of a minimum-jerk motion on the 1 ms grid",
          "[gravity][track]") {
  ZVector q0(kCanonicalDof), qf(kCanonicalDof);
  for (int i = 0; i < kCanonicalDof; ++i) {
    q0[i] = 0.0;
    qf[i] = 0.0;
  }
  q0[elbow::kJoint] = -1.0;
  qf[elbow::kJoint] = -0.5;
  const MinJerkTrajectory motion(q0.get(), qf.get(), 2.0);
  const gravity::TrackColumn c = gravity::trackColumn(motion, elbow::kJoint);
  CHECK(c.finite);
  CHECK(c.duration_s == 2.0);
  CHECK(c.samples == 2001);
  CHECK(c.first_rad == -1.0);
  CHECK_THAT(c.last_rad, WithinAbs(-0.5, 1e-12));
  CHECK(c.min_rad == -1.0);
  CHECK_THAT(c.max_rad, WithinAbs(-0.5, 1e-12));
  // the peak speed 15/8 x 0.5 / 2 at t = 1 s, on the grid
  CHECK_THAT(c.peak_speed_rad_s, WithinAbs(15.0 / 8.0 * 0.5 / 2.0, 1e-12));
  // the peak acceleration 10/sqrt(3) x 0.5 / 4 at u = 0.2113, between two
  // grid points: within the profile's change over half a step there (its
  // slope is zero at the peak; the second derivative of the acceleration,
  // 360 x 0.5 / 2^4 = 11.25 rad/s^4 at most, over (0.5 ms)^2 / 2)
  CHECK_THAT(c.peak_accel_rad_s2,
             WithinAbs(10.0 / std::sqrt(3.0) * 0.5 / 4.0, 11.25 * 0.25e-6));
  CHECK(c.peak_accel_rad_s2 <= 10.0 / std::sqrt(3.0) * 0.5 / 4.0 + 1e-12);
}

TEST_CASE("x7_pd --track's column of a recorded motion at rest",
          "[gravity][track]") {
  std::vector<std::vector<double>> frames(
      30, std::vector<double>(kCanonicalDof, 0.0));
  for (auto& f : frames) f[elbow::kJoint] = -1.25;
  const auto spline =
      rtctrl::model::SplineTrajectory(frames, 0.01, {});
  const gravity::TrackColumn c = gravity::trackColumn(spline, elbow::kJoint);
  CHECK(c.finite);
  // 30 frames and 20 rest frames at each end, 10 ms apart
  CHECK_THAT(c.duration_s, WithinAbs(0.69, 1e-12));
  CHECK(c.samples == 691);
  CHECK(c.first_rad == spline.knot(elbow::kJoint, 0));
  CHECK_THAT(c.min_rad, WithinAbs(-1.25, 1e-12));
  CHECK_THAT(c.max_rad, WithinAbs(-1.25, 1e-12));
  CHECK(c.peak_speed_rad_s < 1e-9);
  CHECK(c.peak_accel_rad_s2 < 1e-6);
}

namespace {

gravity::TrackColumn column(double lo, double hi, double peak_speed = 0.1) {
  gravity::TrackColumn c;
  c.duration_s = 3.0;
  c.first_rad = lo;
  c.last_rad = hi;
  c.min_rad = lo;
  c.max_rad = hi;
  c.peak_speed_rad_s = peak_speed;
  c.samples = 3001;
  return c;
}

}  // namespace

TEST_CASE("x7_pd --track keeps its clearance from the soft limits",
          "[gravity][track]") {
  // limits [-2.5, 0], 0.25 rad of clearance: the column may go from -2.25
  // to -0.25, both included
  const double lo = -2.5, hi = 0.0, clearance = 0.25;
  CHECK(gravity::trackClearanceRefusal(column(-2.25, -0.25), lo, hi,
                                       clearance, "model", "elbow")
            .empty());
  const std::string below = gravity::trackClearanceRefusal(
      column(-2.2578125, -1.0), lo, hi, clearance, "the model's", "elbow");
  CHECK_THAT(below, ContainsSubstring("the motion takes the elbow to -129.36 "
                                      "degrees (-2.2578 rad), below -128.92 "
                                      "degrees (-2.2500 rad): its lower limit "
                                      "of -143.24 degrees (the model's) plus "
                                      "the 14 degrees of clearance"));
  const std::string above = gravity::trackClearanceRefusal(
      column(-2.0, -0.2421875), lo, hi, clearance, "the servo's", "elbow");
  CHECK_THAT(above, ContainsSubstring("the motion takes the elbow to -13.88 "
                                      "degrees (-0.2422 rad), above -14.32 "
                                      "degrees (-0.2500 rad): its upper limit "
                                      "of 0.00 degrees (the servo's) less the "
                                      "14 degrees of clearance"));
  // the elbow's own clearance on its model limits
  CHECK_FALSE(gravity::trackClearanceRefusal(
                  column(-1.0, -0.1), -2.8, 0.0, elbow::kTrackClearanceRad,
                  "model", "elbow")
                  .empty());
  gravity::TrackColumn bad = column(-1.0, -0.5);
  bad.finite = false;
  CHECK_THAT(gravity::trackClearanceRefusal(bad, lo, hi, clearance, "model",
                                            "elbow"),
             ContainsSubstring("the motion gives the elbow a value that is "
                               "not a number"));
}

// The refusals name the run's joint (x7_pd --joint's value), with the same
// figures and bounds whichever it is.
TEST_CASE("x7_pd --track's clearance refusal names the run's joint",
          "[gravity][track]") {
  const double lo = -2.5, hi = 0.0, clearance = 0.25;
  CHECK(gravity::trackClearanceRefusal(column(-2.25, -0.25), lo, hi,
                                       clearance, "model", "pan")
            .empty());
  const std::string below = gravity::trackClearanceRefusal(
      column(-2.2578125, -1.0), lo, hi, clearance, "the model's", "pan");
  CHECK_THAT(below, ContainsSubstring("the motion takes the pan to -129.36 "
                                      "degrees (-2.2578 rad), below -128.92 "
                                      "degrees (-2.2500 rad): its lower limit "
                                      "of -143.24 degrees (the model's) plus "
                                      "the 14 degrees of clearance"));
  CHECK(below.find("elbow") == std::string::npos);
  const std::string above = gravity::trackClearanceRefusal(
      column(-2.0, -0.2421875), lo, hi, clearance, "the servo's", "flex");
  CHECK_THAT(above, ContainsSubstring("the motion takes the flex to -13.88 "
                                      "degrees (-0.2422 rad), above -14.32 "
                                      "degrees (-0.2500 rad): its upper limit "
                                      "of 0.00 degrees (the servo's) less the "
                                      "14 degrees of clearance"));
  gravity::TrackColumn bad = column(-1.0, -0.5);
  bad.finite = false;
  CHECK_THAT(gravity::trackClearanceRefusal(bad, lo, hi, clearance, "model",
                                            "wrist"),
             ContainsSubstring("the motion gives the wrist a value that is "
                               "not a number"));
}

TEST_CASE("x7_pd --track's reference speed stays within half the speed stop",
          "[gravity][track]") {
  CHECK(gravity::trackSpeedRefusal(column(-1.0, -0.5, 2.0), 4.0, "elbow")
            .empty());
  CHECK(gravity::trackSpeedRefusal(column(-1.0, -0.5, 0.25), 0.5, "elbow")
            .empty());
  const std::string fast =
      gravity::trackSpeedRefusal(column(-1.0, -0.5, 1.0000001), 2.0, "elbow");
  CHECK_THAT(fast, ContainsSubstring("the motion's peak elbow speed is 1.0000 "
                                     "rad/s, above 1.0000 rad/s: half the "
                                     "speed stop of 2 rad/s"));
  CHECK_THAT(
      gravity::trackSpeedRefusal(column(-1.0, -0.5, 0.4), 0.75, "elbow"),
      ContainsSubstring("above 0.3750 rad/s: half the speed stop of "
                        "0.75 rad/s"));
  // another joint: its name, the same figures
  CHECK(gravity::trackSpeedRefusal(column(-1.0, -0.5, 2.0), 4.0, "tilt")
            .empty());
  CHECK_THAT(
      gravity::trackSpeedRefusal(column(-1.0, -0.5, 1.0000001), 2.0, "tilt"),
      ContainsSubstring("the motion's peak tilt speed is 1.0000 rad/s, above "
                        "1.0000 rad/s: half the speed stop of 2 rad/s"));
}

// The per-joint table of candidate A and the track (crane_x7_tuning.hpp,
// arm_pd::kJoints): one row per arm joint, in canonical order; the elbow's
// row is elbow_pd's figures; every row within the bounds the elbow's were
// chosen under (Kd <= 0.25: 0.10 Nm per encoder count at most, see
// elbow_pd), with an effort limit that leaves the feedback its whole cap.
TEST_CASE("arm_pd's table has one sane row per arm joint and the elbow's "
          "own figures",
          "[gravity][track][tuning]") {
  namespace arm_pd = rtctrl::arm::tuning::arm_pd;
  REQUIRE(arm_pd::kJointCount == 7);
  static_assert(sizeof arm_pd::kJoints / sizeof arm_pd::kJoints[0] == 7,
                "one row per arm joint");
  // the gripper (canonical 7) has no row
  CHECK(arm_pd::kJointCount == kCanonicalDof - 1);
  // indices 0..6, each once, each row at its own index
  std::vector<int> seen(arm_pd::kJointCount, 0);
  for (int i = 0; i < arm_pd::kJointCount; ++i) {
    const arm_pd::Joint& j = arm_pd::kJoints[i];
    INFO("row " << i << " (joint " << j.joint << ")");
    CHECK(j.joint == i);
    REQUIRE(j.joint >= 0);
    REQUIRE(j.joint < arm_pd::kJointCount);
    ++seen[j.joint];
    CHECK(std::isfinite(j.candidate_a.kp));
    CHECK(std::isfinite(j.candidate_a.kd));
    CHECK(j.candidate_a.kp > 0.0);
    CHECK(j.candidate_a.kd > 0.0);
    CHECK(j.candidate_a.kd <= 0.25);
    CHECK(j.candidate_a_cap_nm > 0.0);
    CHECK(j.track_ff_friction_nm >= 0.0);
    CHECK(j.track_ff_rotor >= 0.0);
    CHECK(j.track_ff_limit_nm > 0.0);
    CHECK(j.track_effort_limit_nm >= j.candidate_a_cap_nm);
    // the reference step: the elbow's 10 degrees on the shoulder tilt and
    // the elbow, 5 on the other five joints (shoulder pan, upper-arm twist,
    // forearm twist, wrist flex, wrist rotation)
    CHECK(j.step_rad == (i == 1 || i == elbow::kJoint
                             ? elbow::kCandidateAStepRad
                             : arm_pd::kSmallStepRad));
  }
  CHECK(arm_pd::kSmallStepRad == 0.5 * elbow::kCandidateAStepRad);
  for (int i = 0; i < arm_pd::kJointCount; ++i) {
    INFO("joint " << i);
    CHECK(seen[i] == 1);
  }
  // the elbow's row is elbow_pd's
  const arm_pd::Joint& e = arm_pd::kJoints[elbow::kJoint];
  CHECK(e.joint == elbow::kJoint);
  CHECK(e.candidate_a.kp == elbow::kCandidateA.kp);
  CHECK(e.candidate_a.kd == elbow::kCandidateA.kd);
  CHECK(e.candidate_a_cap_nm == elbow::kCandidateATorqueCapNm);
  CHECK(e.track_ff_friction_nm == elbow::kTrackFfFrictionNm);
  CHECK(e.track_ff_rotor == elbow::kTrackFfRotor);
  CHECK(e.track_ff_limit_nm == elbow::kTrackFfLimitNm);
  CHECK(e.track_effort_limit_nm == elbow::kTrackEffortLimitNm);
  CHECK(e.step_rad == elbow::kCandidateAStepRad);
  // the wrist's row is the wrist's own canonical joint
  CHECK(arm_pd::kJoints[rtctrl::arm::tuning::wrist_pd::kJoint].joint ==
        rtctrl::arm::tuning::wrist_pd::kJoint);
}

namespace {

constexpr int kArmJoints = rtctrl::arm::tuning::arm_pd::kJointCount;

// Sets of seven distances [rad], one per arm joint, from anchor to first
// frame: in each regime of the common home move (every joint within the
// floor, the acceleration deciding, the speed deciding with the farthest
// joint negative and neither first nor last) and the taught motion's
// release (degrees 96, 16, 13.9, 19.2, 3.8, 23.7 and 17.8).
struct DistanceSet {
  const char* what;
  double d[kArmJoints];
};
const DistanceSet kDistanceSets[] = {
    {"every joint on its first frame",
     {0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0}},
    {"within the floor",
     {0.001, -0.002, 0.0, 0.003, -0.001, 0.0005, 0.0}},
    {"the acceleration deciding",
     {0.05, -0.03, 0.02, 0.04, -0.01, 0.0, 0.025}},
    {"the speed deciding", {-0.5, 0.25, 0.1, -0.75, 0.3, 0.05, -0.2}},
    {"the taught motion's release",
     {96.0 * M_PI / 180.0, 16.0 * M_PI / 180.0, 13.9 * M_PI / 180.0,
      19.2 * M_PI / 180.0, 3.8 * M_PI / 180.0, 23.7 * M_PI / 180.0,
      17.8 * M_PI / 180.0}},
};

// JointPd with the seven arm joints enabled (their candidate A figures),
// engaged on `anchor` (the gripper at 0), started on a track whose first
// frame is each joint's anchor plus its distance, with the app's home
// settings (elbow_pd's). Returns trackHomeDuration(); `seen` gets each
// joint's distance as JointPd takes it (first frame less anchor).
double sevenJointHomeDuration(rtctrl::model::ChainModel& model,
                              const rtctrl::model::JointMap& map,
                              const double* anchor, const double* distance,
                              double* seen) {
  namespace arm_pd = rtctrl::arm::tuning::arm_pd;
  JointPd pd{model, map};
  JointState state;
  for (int i = 0; i < kCanonicalDof; ++i) state.q[i] = 0.0;
  for (int i = 0; i < kArmJoints; ++i) {
    const arm_pd::Joint& row = arm_pd::kJoints[i];
    pd.setJoint(i, row.candidate_a.kp, row.candidate_a.kd,
                row.candidate_a_cap_nm);
    state.q[i] = anchor[i];
  }
  JointCommand cmd;
  pd.update(state, cmd, 0.0);  // engages (not deferred) on its anchors
  ZVector q0(kCanonicalDof), qf(kCanonicalDof);
  for (int i = 0; i < kCanonicalDof; ++i) {
    q0[i] = state.q[i];
    qf[i] = state.q[i];
  }
  for (int i = 0; i < kArmJoints; ++i) {
    REQUIRE(pd.anchor(i) == anchor[i]);
    q0[i] = anchor[i] + distance[i];
    qf[i] = q0[i] + 0.1;
    seen[i] = q0[i] - pd.anchor(i);
  }
  const MinJerkTrajectory motion(q0.get(), qf.get(), 2.0);
  JointPd::TrackOptions o;
  o.home_peak_speed = elbow::kTrackHomePeakSpeed;
  o.home_peak_accel = elbow::kTrackHomePeakAccel;
  o.home_rest_s = elbow::kTrackHomeRestS;
  o.arrival_tol = elbow::kTrackArrivalTolRad;
  o.arrival_dwell_s = elbow::kTrackArrivalDwellS;
  o.arrival_speed = elbow::kTrackArrivalSpeed;
  o.loss_error = elbow::kTrackLossErrorRad;
  o.loss_time_s = elbow::kTrackLossTimeS;
  REQUIRE(pd.startTrack(motion, 1.0, o));
  return pd.trackHomeDuration();
}

}  // namespace

TEST_CASE("x7_pd --track's common home move is the longest of the joints' "
          "own",
          "[gravity][track][track_all]") {
  for (const DistanceSet& set : kDistanceSets) {
    INFO(set.what);
    double longest = 0.0;
    for (int i = 0; i < kArmJoints; ++i) {
      longest = std::max(longest, gravity::trackHomeDurationS(set.d[i]));
    }
    CHECK(gravity::trackCommonHomeDurationS(set.d, kArmJoints) == longest);
    // with other peaks too
    double slow = 0.0;
    for (int i = 0; i < kArmJoints; ++i) {
      slow = std::max(slow, gravity::trackHomeDurationS(set.d[i], 0.125, 0.5));
    }
    CHECK(gravity::trackCommonHomeDurationS(set.d, kArmJoints, 0.125, 0.5) ==
          slow);
  }
  // one joint is the single-joint duration; none is the floor
  for (double d : {0.0, 0.05, -0.5, 1.0}) {
    CHECK(gravity::trackCommonHomeDurationS(&d, 1) ==
          gravity::trackHomeDurationS(d));
  }
  CHECK(gravity::trackCommonHomeDurationS(nullptr, 0) ==
        gravity::kTrackHomeMinS);
  // the regimes, by the formula's own terms
  CHECK(gravity::trackCommonHomeDurationS(kDistanceSets[1].d, kArmJoints) ==
        gravity::kTrackHomeMinS);
  CHECK(gravity::trackCommonHomeDurationS(kDistanceSets[2].d, kArmJoints) ==
        std::sqrt((10.0 / std::sqrt(3.0)) * 0.05 / elbow::kTrackHomePeakAccel));
  CHECK(gravity::trackCommonHomeDurationS(kDistanceSets[3].d, kArmJoints) ==
        (15.0 / 8.0) * 0.75 / elbow::kTrackHomePeakSpeed);
}

// The common home move repeats JointPd::startTrack's for several enabled
// joints: with all seven arm joints under the PD, the very number
// trackHomeDuration() reports, and decideCommonTrackStart's home_s too.
TEST_CASE("x7_pd --track's common home move lasts what JointPd's lasts with "
          "seven joints",
          "[gravity][track][track_all]") {
  rtctrl::model::ChainModel model{"models/crane_x7/crane_x7.ztk"};
  rtctrl::model::JointMap map{model};
  // anchors off zero and different per joint, so that first - anchor is
  // not the distance itself in every bit
  const double anchors[kArmJoints] = {0.3, -0.7, 0.11, -1.3, 0.05, -0.45, 1.7};
  for (const DistanceSet& set : kDistanceSets) {
    INFO(set.what);
    double seen[kArmJoints];
    const double pd_home =
        sevenJointHomeDuration(model, map, anchors, set.d, seen);
    CHECK(gravity::trackCommonHomeDurationS(seen, kArmJoints) == pd_home);
    gravity::TrackJointStart joints[kArmJoints];
    for (int i = 0; i < kArmJoints; ++i) {
      joints[i].anchor = anchors[i];
      joints[i].lo = -3.0;
      joints[i].hi = 3.0;
      joints[i].first = anchors[i] + set.d[i];
    }
    const gravity::TrackStartDecision d =
        gravity::decideCommonTrackStart(joints, kArmJoints, 2.0, 50.0);
    CHECK(d.refused == 0);
    CHECK(d.joint == -1);
    CHECK(d.home_s == pd_home);
    CHECK(d.needed_s == gravity::trackNeededWindowS(pd_home, 2.0));
  }
}

TEST_CASE("x7_pd --track's common home move from the taught motion's "
          "release takes 4 pi s",
          "[gravity][track][track_all]") {
  const double* d = kDistanceSets[4].d;
  const double T = gravity::trackCommonHomeDurationS(d, kArmJoints);
  // The shoulder pan's 96 degrees decide at the peak speed: 15/8 of 96
  // degrees is 180, pi rad at 0.25 rad/s.
  CHECK(T == gravity::trackHomeDurationS(d[0]));
  CHECK(T == (15.0 / 8.0) * d[0] / elbow::kTrackHomePeakSpeed);
  CHECK_THAT(T, WithinAbs(4.0 * M_PI, 1e-12));
  // 12.566 s: 12.56 cut to two decimals, 12.57 as the app's %.2f prints it
  CHECK(T >= 12.56);
  CHECK(T < 12.57);
  char text[32];
  std::snprintf(text, sizeof text, "%.2f", T);
  CHECK(std::string(text) == "12.57");
  // every other joint's own move is shorter
  for (int i = 1; i < kArmJoints; ++i) {
    INFO("joint " << i);
    CHECK(gravity::trackHomeDurationS(d[i]) < T - 7.0);
  }
}

// The decision at the release marker on several joints. Binary-exact
// numbers, as for one joint: limits [-2.5, -0.25] on each; joint 0 0.125
// rad from its first frame (0.9375 s home), joint 1 0.5 rad (3.75 s, the
// longest), joint 2 0.0625 rad back (0.60 s, the acceleration deciding).
namespace {
constexpr double kLo = -2.5, kHi = -0.25, kMotion = 3.0;
gravity::TrackJointStart startOf(double anchor, double first) {
  gravity::TrackJointStart j;
  j.anchor = anchor;
  j.lo = kLo;
  j.hi = kHi;
  j.first = first;
  return j;
}
}  // namespace

TEST_CASE("x7_pd --track on several joints starts when every anchor is "
          "inside and the common move fits",
          "[gravity][track][track_all]") {
  const gravity::TrackJointStart joints[] = {
      startOf(-1.5, -1.375), startOf(-2.0, -1.5), startOf(-1.0, -1.0625)};
  // 3 + 3.75 + 1 + 3 + 1 = 11.75 s, exactly enough
  const gravity::TrackStartDecision d =
      gravity::decideCommonTrackStart(joints, 3, kMotion, 11.75);
  CHECK(d.refused == 0);
  CHECK(d.joint == -1);
  CHECK(d.home_joint == 1);
  CHECK(d.distance == 0.5);
  CHECK(d.home_s == 3.75);
  CHECK(d.needed_s == 11.75);
  // the joints' own moves, the longest of them the common one
  const double dist[] = {0.125, 0.5, -0.0625};
  CHECK(d.home_s == gravity::trackCommonHomeDurationS(dist, 3));
  CHECK(gravity::trackHomeDurationS(0.125) == 0.9375);
  CHECK(gravity::trackHomeDurationS(-0.0625) ==
        std::sqrt((10.0 / std::sqrt(3.0)) * 0.0625));
  // the farthest joint of either sign, wherever it stands; the first of two
  // equally far
  const gravity::TrackJointStart back[] = {
      startOf(-1.5, -1.375), startOf(-1.0, -1.0625), startOf(-1.5, -2.25)};
  const gravity::TrackStartDecision b =
      gravity::decideCommonTrackStart(back, 3, kMotion, 50.0);
  CHECK(b.refused == 0);
  CHECK(b.home_joint == 2);
  CHECK(b.distance == -0.75);
  CHECK(b.home_s == (15.0 / 8.0) * 0.75 / elbow::kTrackHomePeakSpeed);
  const gravity::TrackJointStart tie[] = {startOf(-1.5, -1.25),
                                          startOf(-1.0, -1.25)};
  CHECK(gravity::decideCommonTrackStart(tie, 2, kMotion, 50.0).home_joint ==
        0);
  // every joint on its first frame: the floor, the CLI's own figure
  const gravity::TrackJointStart on[] = {startOf(-1.5, -1.5),
                                         startOf(-2.0, -2.0)};
  const gravity::TrackStartDecision o =
      gravity::decideCommonTrackStart(on, 2, kMotion, 8.2);
  CHECK(o.refused == 0);
  CHECK(o.home_s == gravity::kTrackHomeMinS);
  CHECK(o.needed_s ==
        gravity::trackNeededWindowS(gravity::kTrackHomeMinS, kMotion));
  CHECK(o.home_joint == 0);
  CHECK(o.distance == 0.0);
  // one joint is decideTrackStart's decision, with the joint named
  const gravity::TrackStartDecision one =
      gravity::decideCommonTrackStart(joints + 1, 1, kMotion, 11.75);
  const gravity::TrackStartDecision single =
      gravity::decideTrackStart(-2.0, kLo, kHi, -1.5, kMotion, 11.75);
  CHECK(one.refused == single.refused);
  CHECK(one.distance == single.distance);
  CHECK(one.home_s == single.home_s);
  CHECK(one.needed_s == single.needed_s);
  CHECK(one.home_joint == 0);
  // decideTrackStart itself names no joint
  CHECK(single.joint == -1);
  CHECK(single.home_joint == -1);
}

TEST_CASE("x7_pd --track on several joints is refused naming the joint "
          "whose anchor is outside its limits",
          "[gravity][track][track_all]") {
  // joint 2 just above its upper limit, then below its lower one, then not
  // a number: refused 1 naming it, nothing else computed
  for (double anchor : {-0.2421875, -2.5078125, std::nan("")}) {
    INFO("anchor " << anchor);
    const gravity::TrackJointStart joints[] = {
        startOf(-1.5, -1.375), startOf(-2.0, -1.5), startOf(anchor, -1.0)};
    const gravity::TrackStartDecision d =
        gravity::decideCommonTrackStart(joints, 3, kMotion, 50.0);
    CHECK(d.refused == 1);
    CHECK(d.joint == 2);
    CHECK(d.home_joint == -1);
    CHECK(d.distance == 0.0);
    CHECK(d.home_s == 0.0);
    CHECK(d.needed_s == 0.0);
  }
  // two outside: the first is named; a window too short does not matter
  const gravity::TrackJointStart two[] = {
      startOf(-1.5, -1.375), startOf(-3.0, -1.5), startOf(0.5, -1.0)};
  const gravity::TrackStartDecision d =
      gravity::decideCommonTrackStart(two, 3, kMotion, 1.0);
  CHECK(d.refused == 1);
  CHECK(d.joint == 1);
  // exactly on a limit is inside
  const gravity::TrackJointStart edges[] = {startOf(kLo, -1.5),
                                            startOf(kHi, -1.0)};
  CHECK(gravity::decideCommonTrackStart(edges, 2, kMotion, 50.0).refused == 0);
  // no joint at all: refused 1, no joint named
  const gravity::TrackStartDecision none =
      gravity::decideCommonTrackStart(nullptr, 0, kMotion, 50.0);
  CHECK(none.refused == 1);
  CHECK(none.joint == -1);
  CHECK(none.home_s == 0.0);
}

TEST_CASE("x7_pd --track on several joints is refused when the common home "
          "move does not fit in the window",
          "[gravity][track][track_all]") {
  const gravity::TrackJointStart joints[] = {
      startOf(-1.5, -1.375), startOf(-2.0, -1.5), startOf(-1.0, -1.0625)};
  // short by a bit: refused 2, with the common move and the window it needs
  const gravity::TrackStartDecision d =
      gravity::decideCommonTrackStart(joints, 3, kMotion, 11.749999);
  CHECK(d.refused == 2);
  CHECK(d.joint == -1);
  CHECK(d.home_joint == 1);
  CHECK(d.distance == 0.5);
  CHECK(d.home_s == 3.75);
  CHECK(d.needed_s == 11.75);
  // in a window of 10 s joint 0 alone would fit (8.9375 s) and so would
  // joint 2; together with joint 1 the track does not
  CHECK(gravity::decideTrackStart(-1.5, kLo, kHi, -1.375, kMotion, 10.0)
            .refused == 0);
  CHECK(gravity::decideTrackStart(-1.0, kLo, kHi, -1.0625, kMotion, 10.0)
            .refused == 0);
  const gravity::TrackStartDecision ten =
      gravity::decideCommonTrackStart(joints, 3, kMotion, 10.0);
  CHECK(ten.refused == 2);
  CHECK(ten.home_s == 3.75);
  const gravity::TrackJointStart without_1[] = {joints[0], joints[2]};
  CHECK(gravity::decideCommonTrackStart(without_1, 2, kMotion, 10.0).refused ==
        0);
}
