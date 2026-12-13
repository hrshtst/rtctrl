// arm::configureJointPd and arm::jointPdTrackOptions
// (rtctrl/arm/joint_pd_setup.hpp): a JointPd configured from the tuning
// table's rows is the JointPd the setters configure one by one, as x7_pd
// --joint all does.
#include <catch2/catch_test_macros.hpp>

#include <algorithm>
#include <cmath>
#include <stdexcept>

#include "rtctrl/arm/crane_x7_tuning.hpp"
#include "rtctrl/arm/joint_pd.hpp"
#include "rtctrl/arm/joint_pd_setup.hpp"
#include "rtctrl/model/chain_model.hpp"
#include "rtctrl/model/joint_map.hpp"
#include "rtctrl/model/trajectory.hpp"
#include "rtctrl/model/zvector.hpp"

namespace arm = rtctrl::arm;
namespace model = rtctrl::model;
namespace arm_pd = rtctrl::arm::tuning::arm_pd;
namespace elbow_pd = rtctrl::arm::tuning::elbow_pd;

namespace {

constexpr const char* kModelPath = "models/crane_x7/crane_x7.ztk";
constexpr double kPose[model::kCanonicalDof] = {0.2,  0.6,   -0.3, -1.1,
                                                0.25, -0.45, 0.5,  0.3};

// The setters one by one, in x7_pd --joint all's order.
void configureByHand(arm::JointPd& pd, const arm_pd::Joint* rows,
                     bool deferred, bool hysteresis, bool track) {
  pd.setDeferredEngage(deferred);
  for (int j = 0; j < arm_pd::kJointCount; ++j) {
    pd.setJoint(j, rows[j].candidate_a.kp, rows[j].candidate_a.kd,
                rows[j].candidate_a_cap_nm);
  }
  pd.setVelocityFilterTau(elbow_pd::kVelocityFilterTau);
  if (hysteresis) {
    pd.setVelocityHysteresis(arm_pd::kVelocityHysteresis);
    pd.setVelocityResidualTau(arm_pd::kVelocityResidualTau);
  }
  pd.setRampTime(elbow_pd::kRampS);
  if (track) {
    for (int j = 0; j < arm_pd::kJointCount; ++j) {
      arm::JointPd::TrackFeedforward ff;
      ff.rotor = rows[j].track_ff_rotor;
      ff.friction = rows[j].track_ff_friction_nm;
      ff.limit = rows[j].track_ff_limit_nm;
      pd.setTrackFeedforward(j, ff);
      pd.setTrackEffortLimit(j, rows[j].track_effort_limit_nm);
    }
    pd.setTrackModelFeedforward(true);
  }
}

struct Pair {
  model::ChainModel chain_a{kModelPath}, chain_b{kModelPath};
  model::JointMap map_a{chain_a}, map_b{chain_b};
  arm::JointPd a{chain_a, map_a};
  arm::JointPd b{chain_b, map_b};
  arm::JointState state;
  arm::JointCommand cmd_a, cmd_b;

  Pair() {
    for (int i = 0; i < model::kCanonicalDof; ++i) state.q[i] = kPose[i];
  }
  // One update of both at run time t; true when every torque is the same.
  bool stepSame(double t) {
    a.update(state, cmd_a, t);
    b.update(state, cmd_b, t);
    for (int i = 0; i < model::kCanonicalDof; ++i) {
      if (cmd_a.tau[i] != cmd_b.tau[i]) return false;
    }
    return true;
  }
};

}  // namespace

TEST_CASE("configureJointPd is the setters in x7_pd's order: a track",
          "[joint_pd_setup]") {
  Pair p;
  arm::configureJointPd(p.a, arm_pd::kAllJointTrack, arm_pd::kJointCount);
  configureByHand(p.b, arm_pd::kAllJointTrack, /*deferred=*/false,
                  /*hysteresis=*/true, /*track=*/true);
  // every arm joint is enabled, the gripper is not
  REQUIRE(p.stepSame(0.0));
  REQUIRE(p.stepSame(0.0));
  for (int j = 0; j < arm_pd::kJointCount; ++j) {
    CHECK(p.a.telemetry(j).enabled);
  }
  CHECK_FALSE(p.a.telemetry(7).enabled);

  // a small motion of every arm joint, followed with a constant lag
  model::ZVector q0(model::kCanonicalDof), q1(model::kCanonicalDof);
  for (int i = 0; i < model::kCanonicalDof; ++i) {
    q0[i] = kPose[i];
    q1[i] = kPose[i] + (i < arm_pd::kJointCount ? 0.15 : 0.0);
  }
  const model::MinJerkTrajectory motion(q0.get(), q1.get(), 1.5);
  const arm::JointPd::TrackOptions options = arm::jointPdTrackOptions();
  REQUIRE(p.a.startTrack(motion, 0.2, options));
  REQUIRE(p.b.startTrack(motion, 0.2, options));
  bool same = true;
  double largest_ff = 0.0;
  double largest_pd = 0.0;
  for (int k = 1; k <= 3500; ++k) {
    for (int j = 0; j < arm_pd::kJointCount; ++j) {
      p.state.q[j] = p.a.telemetry(j).q_ref - 0.004;
    }
    same = p.stepSame(0.001 * k) && same;
    for (int j = 0; j < arm_pd::kJointCount; ++j) {
      largest_ff = std::max(largest_ff, std::fabs(p.a.telemetry(j).tau_ff));
      largest_pd = std::max(largest_pd, std::fabs(p.a.telemetry(j).tau_pd));
    }
  }
  CHECK(same);
  // the comparison saw the feedback and the track's feedforward at work
  CHECK(largest_pd > 0.01);
  CHECK(largest_ff > 0.01);
}

TEST_CASE("configureJointPd follows its setup: a deferred hold without the "
          "hysteresis",
          "[joint_pd_setup]") {
  Pair p;
  arm::JointPdSetup setup;
  setup.deferred_engage = true;
  setup.velocity_hysteresis = false;
  setup.track = false;
  arm::configureJointPd(p.a, arm_pd::kJoints, arm_pd::kJointCount, setup);
  configureByHand(p.b, arm_pd::kJoints, /*deferred=*/true,
                  /*hysteresis=*/false, /*track=*/false);
  REQUIRE(p.stepSame(0.0));
  REQUIRE(p.stepSame(0.0));
  CHECK_FALSE(p.a.engaged());
  REQUIRE(p.a.engage());
  REQUIRE(p.b.engage());
  bool same = true;
  for (int k = 1; k <= 1500; ++k) {
    // every joint pushed off its anchor, a little further each cycle
    for (int j = 0; j < arm_pd::kJointCount; ++j) {
      p.state.q[j] = kPose[j] + 1e-5 * k;
    }
    same = p.stepSame(0.001 * k) && same;
  }
  CHECK(same);
  CHECK(p.a.engaged());
  CHECK(std::fabs(p.a.telemetry(3).tau_pd) > 0.01);
}

TEST_CASE("configureJointPd configures only the rows it is given",
          "[joint_pd_setup]") {
  Pair p;
  // the elbow's row alone
  arm::configureJointPd(p.a, &arm_pd::kAllJointTrack[3], 1);
  p.a.update(p.state, p.cmd_a, 0.0);
  for (int j = 0; j < model::kCanonicalDof; ++j) {
    CHECK(p.a.telemetry(j).enabled == (j == 3));
  }
  // after the start nothing can be configured any more
  CHECK_THROWS_AS(
      arm::configureJointPd(p.a, arm_pd::kAllJointTrack, arm_pd::kJointCount),
      std::logic_error);
}

TEST_CASE("jointPdTrackOptions is the track's procedure from the tuning "
          "table",
          "[joint_pd_setup]") {
  const arm::JointPd::TrackOptions with = arm::jointPdTrackOptions();
  CHECK(with.home_peak_speed == elbow_pd::kTrackHomePeakSpeed);
  CHECK(with.home_peak_accel == elbow_pd::kTrackHomePeakAccel);
  CHECK(with.home_rest_s == elbow_pd::kTrackHomeRestS);
  CHECK(with.arrival_tol == elbow_pd::kTrackArrivalTolRad);
  CHECK(with.arrival_dwell_s == elbow_pd::kTrackArrivalDwellS);
  CHECK(with.arrival_speed == elbow_pd::kTrackArrivalSpeed);
  CHECK(with.loss_error == elbow_pd::kTrackLossErrorRad);
  CHECK(with.loss_time_s == elbow_pd::kTrackLossTimeS);
  CHECK(with.stall_time_s == elbow_pd::kTrackStallTimeS);
  CHECK(with.stall_progress == elbow_pd::kTrackStallProgressRad);
  const arm::JointPd::TrackOptions without = arm::jointPdTrackOptions(false);
  CHECK(without.stall_time_s == 0.0);
  CHECK(without.stall_progress == 0.0);
  CHECK(without.loss_error == with.loss_error);
}
