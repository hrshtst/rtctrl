// Configures an arm::JointPd from rows of the tuning table
// (crane_x7_tuning.hpp, arm_pd::Joint), as x7_pd --joint all does: one
// call in place of some forty setter calls whose order and arguments are
// easy to get wrong.
//
//   arm::JointPd pd(chain, map);
//   arm::configureJointPd(pd, arm::tuning::arm_pd::kAllJointTrack,
//                         arm::tuning::arm_pd::kJointCount);
//   ...
//   pd.startTrack(motion, t_start, arm::jointPdTrackOptions());
//
// Each row gives one joint its gains (candidate_a), its bound on the
// feedback torque and, for a track, its feedforward (friction level, rotor
// inertia, bound) and its bound on the whole added torque. The settings
// every joint shares (the velocity estimate, the gain ramp) come from
// JointPdSetup, whose defaults are the ones the all-joint runs on the arm
// used. A joint without a row is not enabled: it gets its gravity term
// only (the gripper, in x7_pd).
#pragma once

#include "rtctrl/arm/crane_x7_tuning.hpp"
#include "rtctrl/arm/joint_pd.hpp"

namespace rtctrl::arm {

struct JointPdSetup {
  // The feedback engages when the program calls JointPd::engage (x7_pd: at
  // the operator's release marker), not at the first cycle. Off, the PD
  // holds the posture of its first update.
  bool deferred_engage = false;
  // The velocity estimate with hysteresis and a residual path
  // (JointPd::setVelocityHysteresis; docs/theory/joint-pd.md). The
  // all-joint runs on the arm had it on.
  bool velocity_hysteresis = tuning::arm_pd::kAllJointTrackVelocityHysteresis;
  double velocity_filter_tau = tuning::elbow_pd::kVelocityFilterTau;  // [s]
  double velocity_hysteresis_rad = tuning::arm_pd::kVelocityHysteresis;
  double velocity_residual_tau = tuning::arm_pd::kVelocityResidualTau;  // [s]
  // Gain ramp after the engaging sample [s].
  double ramp_s = tuning::elbow_pd::kRampS;
  // Sets every row's track feedforward (with the chain model's term) and
  // its effort limit. Off for a hold: neither has an effect without a
  // track.
  bool track = true;
};

// Enables and configures joint rows[i].joint for i in [0, count). Before
// the PD's first update only; throws what JointPd's setters throw (a bad
// joint, a negative or non-finite figure, a call after the start).
inline void configureJointPd(JointPd& pd, const tuning::arm_pd::Joint* rows,
                             int count, const JointPdSetup& setup = {}) {
  pd.setDeferredEngage(setup.deferred_engage);
  for (int i = 0; i < count; ++i) {
    const tuning::arm_pd::Joint& r = rows[i];
    pd.setJoint(r.joint, r.candidate_a.kp, r.candidate_a.kd,
                r.candidate_a_cap_nm);
  }
  pd.setVelocityFilterTau(setup.velocity_filter_tau);
  if (setup.velocity_hysteresis) {
    pd.setVelocityHysteresis(setup.velocity_hysteresis_rad);
    pd.setVelocityResidualTau(setup.velocity_residual_tau);
  }
  pd.setRampTime(setup.ramp_s);
  if (setup.track) {
    for (int i = 0; i < count; ++i) {
      const tuning::arm_pd::Joint& r = rows[i];
      JointPd::TrackFeedforward ff;
      ff.rotor = r.track_ff_rotor;
      ff.friction = r.track_ff_friction_nm;
      ff.limit = r.track_ff_limit_nm;
      ff.load_lift = 0.0;
      ff.load_lower = 0.0;
      pd.setTrackFeedforward(r.joint, ff);
      pd.setTrackEffortLimit(r.joint, r.track_effort_limit_nm);
    }
    pd.setTrackModelFeedforward(true);
  }
}

// The options JointPd::startTrack gets in x7_pd --track: the home move,
// the arrival check and the loss watch, every one from elbow_pd::kTrack*
// (the track's procedure, shared by every joint); with stall_watch the
// stall watch of the all-joint track as well (a joint that pushes at its
// cap without moving the way it is pushed ends the track in a hold).
inline JointPd::TrackOptions jointPdTrackOptions(bool stall_watch = true) {
  namespace e = tuning::elbow_pd;
  JointPd::TrackOptions o;
  o.home_peak_speed = e::kTrackHomePeakSpeed;
  o.home_peak_accel = e::kTrackHomePeakAccel;
  o.home_rest_s = e::kTrackHomeRestS;
  o.arrival_tol = e::kTrackArrivalTolRad;
  o.arrival_dwell_s = e::kTrackArrivalDwellS;
  o.arrival_speed = e::kTrackArrivalSpeed;
  o.loss_error = e::kTrackLossErrorRad;
  o.loss_time_s = e::kTrackLossTimeS;
  if (stall_watch) {
    o.stall_time_s = e::kTrackStallTimeS;
    o.stall_progress = e::kTrackStallProgressRad;
  }
  return o;
}

}  // namespace rtctrl::arm
