#pragma once

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <stdexcept>

#include "rtctrl/arm/runner.hpp"
#include "rtctrl/model/chain_model.hpp"
#include "rtctrl/model/joint_map.hpp"
#include "rtctrl/model/trajectory.hpp"
#include "rtctrl/model/zvector.hpp"

namespace rtctrl::arm {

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
// Each caller passes a reading and the gravity term of the same update: x7_pd
// the anchor's at the engagement (the engaging sample's), and JointPd the
// joint's in the update that would take a lift_only step (startStep).
inline bool stepIsLift(double q_rad, double tau_gravity_nm, int sign) {
  if (!std::isfinite(q_rad) || !std::isfinite(tau_gravity_nm) ||
      (sign != 1 && sign != -1)) {
    return false;
  }
  return sign * q_rad < 0.0 && sign * tau_gravity_nm > 0.0;
}

// Joint PD with gravity feedforward in current (torque) mode, for the
// reply-paced 1 kHz loop (docs/hardware/near-1khz.md):
//
//   tau_i = g_i(q) + clamp(ramp * (Kp_i (q_ref_i - q_i)
//                                  + Kd_i (dq_ref_i - v_i)), +-cap_i)
//
// on the joints enabled with setJoint(); every other joint gets g_i(q)
// alone, exactly what GravityComp emits (a controller with no joint
// enabled is GravityComp). An enabled joint can also carry a bias torque
// outside the cap (setBias, 0 unless a caller sets one; the breakaway
// probe's staircase), and, while a motion is followed (startTrack), a
// bounded feedforward outside the cap, scaled by the ramp
// (setTrackFeedforward):
//
//   + ramp * clamp(model_i + rotor_i ddq_ref_i
//                  + level_i tanh(dq_ref_i / blend_i), +-ff_limit_i)
//
//   level_i = friction_i + (lift ? load_lift_i : load_lower_i) |g_i(q)|
//
// with lift when dq_ref_i g_i(q) > 0 (the reference moves the way the
// gravity term pushes: against gravity); both load shares are 0 unless set,
// and the level is then friction_i alone.
//
// With a track, a joint can also bound the whole torque added to its
// gravity term, the capped feedback, the bias and that ramped feedforward
// together (setTrackEffortLimit):
//
//   tau_i = g_i(q) + clamp(capped_i + bias_i + ff_i, +-effort_limit_i)
//
// with capped_i the clamped feedback above and ff_i the term just above.
//
//  * v_i is estimated on the host from the encoder position: a backward
//    difference over the MEASURED interval, then a first-order low-pass.
//    The servo's own PresentVelocity is not used: it lags the encoder by
//    about 50 ms at 1 kHz as at 100 Hz (measured 2026-11-30), where a
//    damping term drives instead of damps.
//  * An optional hysteresis sits in front of that difference
//    (setVelocityHysteresis): the differentiated position follows the
//    encoder only once it is more than the width away. An encoder resting
//    on a count boundary flickers by one count (a few hundred times per
//    second on this arm), which the difference at 1 ms turns into
//    1.5 rad/s spikes and Kd into torque ripple (measured 2026-11-30).
//    What the hysteresis holds back can be differentiated behind a longer
//    low-pass and added (setVelocityResidualTau), so the estimate is not
//    blind inside the band. The proportional term keeps the raw position.
//    Both are off by default, and both cost phase in the damping: see the
//    margin case of joint_pd_1khz_sim_test.
//  * q_ref_i starts at the joint's position in the sample that engages
//    the feedback (the anchor), so enabling the PD never steps the torque;
//    `ramp` rises from 0 to 1 over the ramp time from that sample for the
//    same reason (the operator may be moving the arm at that moment).
//    By default the first sample engages. With setDeferredEngage(true) the
//    feedback stays off (gravity alone, as in the float) until engage() is
//    called: an operator who supports and repositions the arm after the
//    start would otherwise be let go against a reference left behind
//    (reviewer blocker, gate 2: the elbow moved 22 to 36 degrees between
//    the first sample and the release marker in the wrist sitting).
//  * The cap bounds the FEEDBACK torque alone; the gravity term passes
//    unclamped, as in the float (the track's effort limit, too, leaves
//    gravity out). A clamped cycle is counted.
//  * No integral term: the steady error from friction is tau_f / Kp and is
//    left visible (an integrator hunted against stiction on this arm at
//    100 Hz, docs/theory/computed-torque.md).
//  * One optional reference motion per joint: a minimum-jerk displacement
//    out and back (startMove), or a step that stays (startStep), taken
//    only from rest on the anchor and, when asked (lift_only), only when it
//    lifts against gravity in the update that would take it (stepIsLift).
//    Until then the reference is the anchor.
//  * Or one motion for every enabled joint together (startTrack): a
//    minimum-jerk home move from the anchors to the motion's first frame,
//    within a peak speed and a peak acceleration, a rest there, and the
//    motion itself once every enabled joint has arrived on its first
//    frame and stayed there, slow, through the end of the rest.
//
// Nothing here stops a run: the caller's loop keeps its own stop rules,
// and the telemetry (reference, velocity estimate, feedback torque,
// clamp) is there to be logged.
class JointPd : public Controller {
 public:
  // What the last update() used on one joint, for the log.
  struct Telemetry {
    bool enabled = false;
    double q_ref = 0.0;   // [rad]
    double dq_ref = 0.0;  // [rad/s]
    double v = 0.0;       // [rad/s] host velocity estimate
    double tau_pd = 0.0;  // [Nm] feedback torque AFTER the cap
    bool clamped = false; // the cap acted in this update
    double tau_g = 0.0;     // [Nm] the gravity term of this update
    double tau_bias = 0.0;  // [Nm] the bias added in this update (setBias)
    // [rad/s^2] the reference's acceleration: a track's (startTrack); 0
    // on every other reference
    double ddq_ref = 0.0;
    // [Nm] the feedforward added in this update, after its bound and the
    // ramp (setTrackFeedforward)
    double tau_ff = 0.0;
    bool ff_clamped = false;  // the feedforward's bound acted in this update
    // [Nm] the three terms the feedforward asked for in this update, before
    // its bound and the ramp: model_i, rotor ddq_ref_i and the friction
    // level times tanh(dq_ref_i / blend) (TrackFeedforward); 0 when the
    // joint has no feedforward then
    double ff_model = 0.0;
    double ff_rotor = 0.0;
    double ff_friction = 0.0;
    // [Nm] the torque added to the gravity term in this update, after the
    // track's effort limit (setTrackEffortLimit): tau_pd + tau_bias +
    // tau_ff (the parts before that limit), or that sum clamped; the
    // command is tau_g plus this
    double tau_applied = 0.0;
    bool effort_clamped = false;  // the effort limit acted in this update
  };

  JointPd(model::ChainModel& chain, const model::JointMap& map)
      : chain_(chain), map_(map) {}

  // Enables the PD on canonical joint i. kp [Nm/rad] and kd [Nm s/rad]
  // are non-negative; tau_cap [Nm] is positive and bounds the feedback
  // torque. Before the first update() only.
  void setJoint(int i, double kp, double kd, double tau_cap) {
    if (started()) throw std::logic_error("JointPd: setJoint after start");
    checkJoint(i);
    if (!(kp >= 0.0) || !(kd >= 0.0) || !(tau_cap > 0.0) ||
        !std::isfinite(kp) || !std::isfinite(kd) || !std::isfinite(tau_cap)) {
      throw std::invalid_argument("JointPd: invalid gains or cap");
    }
    joints_[i].enabled = true;
    joints_[i].kp = kp;
    joints_[i].kd = kd;
    joints_[i].cap = tau_cap;
  }

  // The largest bias magnitude setBias() accepts on enabled joint i [Nm];
  // 0 (the default) accepts none. Before the first update() only.
  void setBiasLimit(int i, double limit_nm) {
    if (started()) throw std::logic_error("JointPd: setBiasLimit after start");
    checkJoint(i);
    if (!joints_[i].enabled || !(limit_nm >= 0.0) || !std::isfinite(limit_nm)) {
      throw std::invalid_argument("JointPd: invalid bias limit");
    }
    joints_[i].bias_limit = limit_nm;
  }
  // A bias torque on enabled joint i [Nm]: added to that joint's command
  // on top of the gravity term and the capped feedback, OUTSIDE the cap,
  // from the next update on, and only once the feedback is engaged (before
  // that the joint gets gravity alone, whatever was set). For x7_pd's
  // breakaway probe, whose caller decides the value every cycle and
  // removes it on motion; nothing here ramps, holds or ends it. A value
  // that is not finite or exceeds the joint's bias limit is REFUSED: the
  // bias becomes 0 and the call returns false.
  bool setBias(int i, double tau_nm) {
    checkJoint(i);
    Joint& j = joints_[i];
    if (!j.enabled || !std::isfinite(tau_nm) ||
        std::fabs(tau_nm) > j.bias_limit) {
      j.bias = 0.0;
      return false;
    }
    j.bias = tau_nm;
    return true;
  }

  // Deferred engagement: when set, update() emits gravity alone on every
  // joint until engage() has been called. Before the first update() only.
  void setDeferredEngage(bool deferred) {
    if (started()) {
      throw std::logic_error("JointPd: setDeferredEngage after start");
    }
    deferred_ = deferred;
  }

  // Asks for the feedback to engage: the NEXT update() anchors every
  // enabled joint's reference at that sample's position and starts the
  // gain ramp at that sample's time. Once only; false when it was already
  // requested (or the controller is not deferred and engages by itself).
  bool engage() {
    if (!deferred_ || engage_requested_) return false;
    engage_requested_ = true;
    return true;
  }
  // The feedback has been anchored (see engageTime(), anchor()).
  bool engaged() const { return t_engage_ >= 0.0; }
  // Run time of the engaging sample; negative until then.
  double engageTime() const { return t_engage_; }
  // Joint i's anchor [rad]: its position in the engaging sample.
  // Meaningful once engaged().
  double anchor(int i) const {
    checkJoint(i);
    return joints_[i].anchor;
  }

  // Low-pass time constant of the velocity estimate [s]; 0 leaves the raw
  // backward difference.
  void setVelocityFilterTau(double tau_s) {
    if (!(tau_s >= 0.0) || !std::isfinite(tau_s)) {
      throw std::invalid_argument("JointPd: invalid velocity filter tau");
    }
    vel_tau_ = tau_s;
  }

  // Hysteresis in front of the velocity difference [rad]: the position
  // that is differentiated moves only as far as needed to stay within
  // `width` of the encoder reading, so a reading that flickers by up to
  // `width` gives zero velocity on this path. After a reversal the path
  // reads zero until the joint has moved 2 * width. 0 differentiates the
  // raw reading. Before the first update() only.
  void setVelocityHysteresis(double width_rad) {
    if (started()) {
      throw std::logic_error("JointPd: setVelocityHysteresis after start");
    }
    if (!(width_rad >= 0.0) || !std::isfinite(width_rad)) {
      throw std::invalid_argument("JointPd: invalid velocity hysteresis");
    }
    vel_hyst_ = width_rad;
  }

  // Low-pass time constant [s] for the part of the reading the hysteresis
  // holds back (reading minus held position, never more than the width).
  // Its filtered difference is added to the velocity estimate, so motion
  // inside the band is still damped, slowly, while a flicker is smoothed
  // far more than the main filter would. 0 drops that part: the estimate
  // is then blind inside the band. Without a hysteresis it has no effect.
  void setVelocityResidualTau(double tau_s) {
    if (!(tau_s >= 0.0) || !std::isfinite(tau_s)) {
      throw std::invalid_argument("JointPd: invalid velocity residual tau");
    }
    res_tau_ = tau_s;
  }

  // The encoder's resolution [rad] for references at rest; 0 (the
  // default) leaves every reference as it is. With a grid, a reference
  // whose speed is zero is moved to the nearest reading the encoder can
  // give: the joint's first reading plus a whole number of grid steps (a
  // reading is on the grid, so that first reading is its origin). A
  // moving reference is never changed.
  //
  // Why: a reference between two readings leaves no reading with zero
  // error, so the proportional term cannot reach zero; with the reference
  // on a reading the joint can rest at zero error. Whether that residual
  // is what made the shoulder pan swing after its steps is not shown (on
  // the nearest reading it is below one count of goal current): the
  // option is there to test it (docs/hardware/near-1khz.md). The move is
  // at most half a grid step; it comes and goes as the reference stops
  // and starts, a change of at most kp * grid / 2 in the feedback.
  // Telemetry reports the reference in force. Before the first update()
  // only.
  void setReferenceGrid(double grid_rad) {
    if (started()) {
      throw std::logic_error("JointPd: setReferenceGrid after start");
    }
    if (!(grid_rad >= 0.0) || !std::isfinite(grid_rad)) {
      throw std::invalid_argument("JointPd: invalid reference grid");
    }
    ref_grid_ = grid_rad;
  }
  double referenceGrid() const { return ref_grid_; }

  // Time over which the gains rise from zero after the first sample [s];
  // 0 applies them at once.
  void setRampTime(double ramp_s) {
    if (!(ramp_s >= 0.0) || !std::isfinite(ramp_s)) {
      throw std::invalid_argument("JointPd: invalid ramp time");
    }
    ramp_s_ = ramp_s;
  }

  // Starts joint i's reference motion at run time t_start: a minimum-jerk
  // displacement of `amplitude` [rad] (signed) out and straight back, each
  // way lasting 15/8 |amplitude| / peak_speed, so the reference speed
  // peaks at peak_speed [rad/s]. One motion per joint; a second call while
  // one is pending or running is refused (returns false), and so is one
  // asked for before a deferred controller has engaged (the motion is
  // relative to the anchor, which does not exist yet), and every one after
  // a track was started (startTrack).
  bool startMove(int i, double t_start, double amplitude,
                 double peak_speed) {
    checkJoint(i);
    Joint& j = joints_[i];
    if (!j.enabled || !(peak_speed > 0.0) || !std::isfinite(amplitude) ||
        !std::isfinite(t_start) || !std::isfinite(peak_speed)) {
      return false;
    }
    if (deferred_ && !engaged()) return false;
    if (track_state_ != TrackState::kNone) return false;
    if (j.step_state != StepState::kNone) return false;
    if (j.move_set && !moveOver(j, t_last_)) return false;
    j.move_set = true;
    j.move_t0 = t_start;
    j.move_amp = amplitude;
    j.move_T = std::max(kMinMoveLegS,
                        (15.0 / 8.0) * std::fabs(amplitude) / peak_speed);
    return true;
  }

  // The state of joint i's reference step (startStep).
  enum class StepState {
    kNone,       // no step asked for
    kPending,    // asked for; its time has not come
    kTaken,      // the reference has stepped and stays
    kNotAtRest,  // its time came with the joint not at rest on its anchor:
                 // dropped for good, the reference stays at the anchor
    kNotALift,   // its time came with the joint at rest, but the step would
                 // not lift against gravity (lift_only, stepIsLift): dropped
                 // for good, the reference stays at the anchor
  };

  // Asks for a step of joint i's reference at run time t_start. The update
  // that decides is the first one after t_start: when every reading of the
  // joint in the updates of the rest_s seconds up to and including that
  // one lay within rest_band [rad] of the anchor, the reference is the
  // anchor plus `amplitude` [rad] (signed) from that update on and stays
  // there (kTaken); otherwise the step is dropped for good and the
  // reference stays at the anchor (kNotAtRest). Its rate stays zero either
  // way. Nothing is blended: the feedback sees the whole displacement at
  // once, as it would a joint let go at rest that far from its reference,
  // and answers with up to its cap in that one update.
  //
  // The rest check is the step's starting condition (reviewer, 2026-12-03):
  // a step is a displacement of `amplitude` only when the joint is on its
  // anchor, and a joint that rests elsewhere, or moves, when the time comes
  // would be sent a different one. Readings are watched from the update
  // after this call on; a t_start so early that the rest_s seconds before
  // the deciding update are not all watched counts as not at rest. (Asked
  // for before the controller's first update, the watch begins with that
  // update, and those rest_s seconds must begin after it.)
  //
  // With lift_only (x7_pd --lift-only; reviewer, 2026-12-08: a lift decided
  // at the engagement alone is eight seconds too early, since the floating
  // joints can change the gravity term in between, and even the reading can
  // move by one count within the rest band) the deciding update decides the
  // lift too, after the rest check and only when it passed: the step is
  // taken only when stepIsLift holds on THIS update's reading of the joint
  // and its gravity term (the command's element before any feedback is
  // added, Telemetry::tau_g), with the step's sign; otherwise it is dropped
  // for good and the reference stays at the anchor (kNotALift), as for a
  // joint not at rest. A step not at rest is kNotAtRest and its lift is not
  // evaluated. What the lift was decided on is kept (stepLiftChecked,
  // stepLiftQ, stepLiftTauG). Without lift_only (the default) nothing of
  // this applies.
  //
  // One step per joint and never together with a motion: refused (returns
  // false) when a step or a motion has been set on the joint, when the
  // joint is not enabled, on a non-finite or zero amplitude, a non-finite
  // time, a negative or non-finite rest_band or rest_s, before a deferred
  // controller has engaged (the step is relative to the anchor, which does
  // not exist yet), and after a track was started (startTrack).
  bool startStep(int i, double t_start, double amplitude, double rest_band,
                 double rest_s, bool lift_only = false) {
    checkJoint(i);
    Joint& j = joints_[i];
    if (!j.enabled || !std::isfinite(amplitude) || amplitude == 0.0 ||
        !std::isfinite(t_start) || !(rest_band >= 0.0) ||
        !std::isfinite(rest_band) || !(rest_s >= 0.0) ||
        !std::isfinite(rest_s)) {
      return false;
    }
    if (deferred_ && !engaged()) return false;
    if (track_state_ != TrackState::kNone) return false;
    if (j.step_state != StepState::kNone || j.move_set) return false;
    j.step_state = StepState::kPending;
    j.step_t0 = t_start;
    j.step_amp = amplitude;
    j.step_band = rest_band;
    j.step_rest_s = rest_s;
    j.step_watch_from = t_last_;
    j.step_watch_set = started();
    j.step_out_seen = false;
    j.step_out_t = 0.0;
    j.step_lift_only = lift_only;
    j.step_lift_checked = false;
    j.step_lift_q = 0.0;
    j.step_lift_tau_g = 0.0;
    return true;
  }

  StepState stepState(int i) const {
    checkJoint(i);
    return joints_[i].step_state;
  }
  // A lift_only step (startStep) on joint i whose time came with the joint
  // at rest: its lift was evaluated in the deciding update (kTaken when it
  // held, kNotALift when not). False before that, without a lift_only step,
  // and for a step not at rest (kNotAtRest: the lift is not evaluated).
  bool stepLiftChecked(int i) const {
    checkJoint(i);
    return joints_[i].step_lift_checked;
  }
  // What that evaluation was made on: the joint's reading [rad] and its
  // gravity term [Nm] of the deciding update; 0 until stepLiftChecked.
  double stepLiftQ(int i) const {
    checkJoint(i);
    return joints_[i].step_lift_q;
  }
  double stepLiftTauG(int i) const {
    checkJoint(i);
    return joints_[i].step_lift_tau_g;
  }

  // Run time at which joint i's motion ends (reference back at the
  // anchor); negative when none was started.
  double moveEnd(int i) const {
    checkJoint(i);
    const Joint& j = joints_[i];
    return j.move_set ? j.move_t0 + 2.0 * j.move_T : -1.0;
  }

  // Feedforward of enabled joint i while a motion is followed (startTrack):
  //
  //   ff_i = model_i + rotor ddq_ref_i + level tanh(dq_ref_i / blend)
  //
  //   level = friction + (lift ? load_lift : load_lower) |g_i|
  //
  // bounded to +-limit (an update in which the bound acts is counted,
  // ffClampedUpdates), scaled by the gain ramp and added outside the cap
  // (but within the joint's effort limit, when one is set:
  // setTrackEffortLimit), in every update from the first one after the
  // track's t_start on (none before, and none without a track). Its three
  // terms are in the telemetry (ff_model, ff_rotor, ff_friction), before
  // the bound and the ramp. model_i is the chain model's
  // dynamic term when it is switched on (setTrackModelFeedforward), 0
  // otherwise. A limit of 0 (the default) gives the joint no feedforward.
  //
  // The friction level follows the load when a load share is set: g_i is
  // the joint's gravity term at the MEASURED posture of the update (the
  // command's element before feedback, bias or feedforward is added,
  // Telemetry::tau_g), and lift is dq_ref_i g_i > 0, the reference moving
  // the way the gravity term pushes, that is against gravity (the shoulder
  // tilt's resistance grows with the load it carries, lifting more than
  // lowering: docs/hardware/near-1khz.md). A reference at rest gives no
  // friction term whatever the load (tanh(0) = 0). The bound acts on the
  // three terms' sum, so a level at or above it does not by itself mean a
  // bound acting. With both shares 0 (the default) the level is friction
  // alone, exactly as without them.
  struct TrackFeedforward {
    double rotor = 0.0;     // [kg m^2] times the reference's acceleration
    double friction = 0.0;  // [Nm] the level's constant part
    double blend = 0.02;    // [rad/s]
    double limit = 0.0;     // [Nm] bound on |ff_i|; 0 = no feedforward
    // the level's share of |g_i| [-] when the reference lifts (dq_ref_i
    // g_i > 0), and otherwise (lowering, or g_i = 0)
    double load_lift = 0.0;
    double load_lower = 0.0;
  };
  // Before the first update() only. Throws (as setJoint) on a bad joint,
  // a joint that is not enabled, a negative or non-finite rotor, friction,
  // limit, load_lift or load_lower, and a blend that is not positive and
  // finite.
  void setTrackFeedforward(int i, const TrackFeedforward& ff) {
    if (started()) {
      throw std::logic_error("JointPd: setTrackFeedforward after start");
    }
    checkJoint(i);
    if (!joints_[i].enabled || !(ff.rotor >= 0.0) ||
        !std::isfinite(ff.rotor) || !(ff.friction >= 0.0) ||
        !std::isfinite(ff.friction) || !(ff.limit >= 0.0) ||
        !std::isfinite(ff.limit) || !(ff.blend > 0.0) ||
        !std::isfinite(ff.blend) || !(ff.load_lift >= 0.0) ||
        !std::isfinite(ff.load_lift) || !(ff.load_lower >= 0.0) ||
        !std::isfinite(ff.load_lower)) {
      throw std::invalid_argument("JointPd: invalid track feedforward");
    }
    joints_[i].ff = ff;
  }
  // Adds the chain model's dynamic term to every enabled joint's
  // feedforward: model_i = ID(q_p, dq_p, ddq_p)_i - g(q_p)_i, where the
  // posture q_p has every enabled joint at its reference and every other
  // joint at its reading of the update, and dq_p, ddq_p are the enabled
  // joints' reference rate and acceleration (zero elsewhere). Two model
  // evaluations per update from the first one after the track's t_start
  // on; none before, and none without a track. Before the first update()
  // only.
  void setTrackModelFeedforward(bool on) {
    if (started()) {
      throw std::logic_error("JointPd: setTrackModelFeedforward after start");
    }
    trk_model_ff_ = on;
  }
  // A bound on the whole torque enabled joint i adds to its gravity term
  // while a track exists (any state but kNone, from startTrack on): the
  // capped feedback, the bias and the feedforward (already bounded and
  // ramped) are added up and that sum is clamped to +-limit [Nm]; an
  // update in which it acts is counted (effortClampedUpdates). A limit of
  // 0 (the default) bounds nothing, and without a track it has no effect.
  // Before the first update() only. Throws (as setTrackFeedforward) on a
  // bad joint, a joint that is not enabled, and a negative or non-finite
  // limit.
  void setTrackEffortLimit(int i, double limit) {
    if (started()) {
      throw std::logic_error("JointPd: setTrackEffortLimit after start");
    }
    checkJoint(i);
    if (!joints_[i].enabled || !(limit >= 0.0) || !std::isfinite(limit)) {
      throw std::invalid_argument("JointPd: invalid track effort limit");
    }
    joints_[i].effort_limit = limit;
  }

  // What startTrack's caller asks of the home move and the arrival.
  struct TrackOptions {
    double home_peak_speed = 0.0;  // [rad/s] > 0
    double home_peak_accel = 0.0;  // [rad/s^2] > 0
    double home_rest_s = 0.0;      // [s] >= 0, at rest on the first frame
    double arrival_tol = 0.0;      // [rad] > 0
    double arrival_dwell_s = 0.0;  // [s] >= 0 and <= home_rest_s
    double arrival_speed = 0.0;    // [rad/s] > 0
    double loss_error = 0.0;       // [rad] > 0
    double loss_time_s = 0.0;      // [s] >= 0
    // The stall watch (0: none, the default): see startTrack.
    double stall_time_s = 0.0;     // [s] >= 0
    double stall_progress = 0.0;   // [rad] > 0 with a stall watch
  };
  // The first reading that broke the arrival watch (startTrack): joint
  // `joint` was off its first frame by `value` = q - first [rad], or, with
  // by_speed, its velocity estimate was `value` [rad/s], in the update at
  // run time t. joint -1: none.
  struct TrackArrival {
    int joint = -1;
    bool by_speed = false;
    double value = 0.0;
    double t = 0.0;
  };
  // The state of the track (startTrack).
  enum class TrackState {
    kNone,        // no track started
    kPending,     // started; its time has not come: the anchors, at rest
    kHome,        // the home move from the anchors to the first frame
    kHomeRest,    // on the first frame, at rest, until the deciding update
    kTracking,    // following the motion
    kDone,        // the motion is over: its last frame, at rest, for good
    kNotArrived,  // a joint was off its first frame, or too fast, in the
                  // arrival watch (trackArrival): every enabled joint's
                  // reading of the deciding update, at rest, for good
    kHeld,        // a joint stayed far off its moving reference (trackLoss)
                  // or pushed at its cap without coming closer (trackStall):
                  // every enabled joint's reading of that update, at rest,
                  // for good
  };
  // The loss of tracking that ended the track in a hold (startTrack): joint
  // `joint` read `error` = q - reference [rad] in the update at run time t,
  // having been more than loss_error off since `since`. joint -1: none.
  struct TrackLoss {
    int joint = -1;
    double error = 0.0;
    double since = 0.0;
    double t = 0.0;
  };
  // The stall that ended the track in a hold (startTrack's stall watch):
  // joint `joint`'s feedback was at its cap in every update from the one
  // before `since` (the watch's first update) to the one before run time
  // t, and by the update at t its reading had come `progress` [rad] closer
  // to its reference than it was at `since` (negative: it went the other
  // way), less than stall_progress; `error` = q - reference [rad] in the
  // update at t, whose own feedback starts again from zero error.
  // joint -1: none.
  struct TrackStall {
    int joint = -1;
    double progress = 0.0;
    double error = 0.0;
    double since = 0.0;
    double t = 0.0;
  };

  // Starts following `motion` on every enabled joint (its own component,
  // canonical index) at run time t_start; the joints that are not enabled
  // keep gravity alone. The controller keeps a pointer to `motion` (the
  // caller keeps it alive) and takes its first frame, motion.sample(0),
  // here. Each enabled joint i's reference, with first_i its first frame:
  //  * kPending, up to and including t_start: the anchor, at rest.
  //  * kHome, then: a minimum-jerk move from the anchor to first_i, over
  //    one common duration fixed here (trackHomeDuration), with d_i =
  //    |first_i - anchor_i|,
  //
  //      T = max(0.2 s, max_i max(15/8 d_i / home_peak_speed,
  //                               sqrt(10/sqrt(3) d_i / home_peak_accel)))
  //
  //    so no joint's reference rate exceeds home_peak_speed nor its
  //    acceleration home_peak_accel (the profile's peaks are 15/8 d_i / T
  //    and 10/sqrt(3) d_i / T^2), and, unless the 0.2 s floor decides,
  //    the joint that decides T reaches one of them.
  //  * kHomeRest, from t_start + T: first_i, at rest.
  //  * The arrival watch: every update in kHomeRest at or after t_start +
  //    T + home_rest_s - arrival_dwell_s, up to and including the deciding
  //    one, checks every enabled joint: its reading within arrival_tol of
  //    its first frame, and its velocity estimate of that same update (v_i,
  //    the one the law uses) within arrival_speed in magnitude. The first
  //    reading that fails is kept (trackArrival; a joint's position before
  //    its speed, joints in index order). With a zero dwell the deciding
  //    update alone is watched.
  //  * The first update at or after t_start + T + home_rest_s decides:
  //    when nothing failed in the watch, that update's time is the
  //    motion's time 0 (trackMotionStart) and from it on the reference is
  //    the motion's sample at the time since, with its rate and
  //    acceleration (kTracking), and from the first update at or past the
  //    motion's duration its last frame, at rest, for good (kDone).
  //    Otherwise every enabled joint's reference is its own reading of
  //    the deciding update, at rest, for good (kNotArrived): the arm keeps
  //    holding where it is, what is left of the way to the first frame is
  //    dropped, and nothing here stops a run.
  //  - While the reference moves (kHome and kTracking), a joint whose
  //    reading is more than loss_error off its reference in every update
  //    over loss_time_s has lost the track (trackLoss): from that update
  //    on every enabled joint's reference is its own reading of that
  //    update, at rest, for good (kHeld). The arm keeps holding where it
  //    is; the error that had built up is dropped, not chased.
  //  - The stall watch, with a stall_time_s above 0, in the same two
  //    states (kHome and kTracking, whether the motion's reference moves
  //    in that update or not): a joint that pushes at its cap without
  //    travelling the way it is pushed. It covers what the loss watch cannot
  //    see: a joint that stands while its reference moves less than
  //    loss_error away, or comes back. The watch on a joint runs from the
  //    first update after one in which its feedback's cap acted, and goes
  //    on while the cap acted in every update before the present one, on
  //    the same side; it starts again from the present reading whenever
  //    the reading has travelled stall_progress or more in the direction
  //    the capped feedback pushes since the watch's start (which is not
  //    the error shrinking by that much: the reference moves too). A watch that has run stall_time_s ends the track as
  //    a loss does (trackStall, kHeld): every enabled joint's reference is
  //    its own reading of that update, at rest, for good. The loss watch
  //    is decided first in an update. No watch runs, and none is kept,
  //    while the reference rests (kPending, kHomeRest) or once the track
  //    has ended: a cap that acts through the rest starts a watch in the
  //    motion's first update at the earliest. A reading that is not finite
  //    ends the joint's watch, and so does the feedback of such an update.
  // One track per controller and never together with a motion or a step:
  // refused (returns false, nothing changes) on a motion of another size
  // or with a duration that is not positive and finite, a non-finite
  // t_start, a home_peak_speed, home_peak_accel, arrival_tol or
  // arrival_speed that is not positive and finite, a home_rest_s that is
  // negative or not finite, an arrival_dwell_s that is negative, not
  // finite or longer than home_rest_s, a loss_error that is not positive
  // and finite, a loss_time_s that is negative or not finite, a
  // stall_time_s that is negative or not finite, with a stall watch a
  // stall_progress that is not positive and finite, with no
  // joint enabled, before the
  // controller has engaged (there are no anchors yet: a deferred
  // controller before its engaging update, any controller before its
  // first), when an enabled joint has a step or a motion set,
  // on a t_start before the last update's time (the home move would begin
  // part-way through its profile), on a first frame that is not finite
  // for an enabled joint, and when a track was already started. After it,
  // startMove and startStep are refused on every joint.
  // A value that is not finite from the motion later on, for an enabled
  // joint, ends the track (kDone, trackBadSample) on the references of
  // the update before, at rest: it never reaches the torque.
  bool startTrack(const model::Trajectory& motion, double t_start,
                  const TrackOptions& options) {
    if (track_state_ != TrackState::kNone) return false;
    if (motion.size() != model::kCanonicalDof) return false;
    const double duration = motion.duration();
    if (!std::isfinite(duration) || !(duration > 0.0)) return false;
    if (!std::isfinite(t_start)) return false;
    if (!(options.home_peak_speed > 0.0) ||
        !std::isfinite(options.home_peak_speed) ||
        !(options.home_peak_accel > 0.0) ||
        !std::isfinite(options.home_peak_accel) ||
        !(options.home_rest_s >= 0.0) || !std::isfinite(options.home_rest_s) ||
        !(options.arrival_tol > 0.0) || !std::isfinite(options.arrival_tol) ||
        !(options.arrival_dwell_s >= 0.0) ||
        !std::isfinite(options.arrival_dwell_s) ||
        !(options.arrival_dwell_s <= options.home_rest_s) ||
        !(options.arrival_speed > 0.0) ||
        !std::isfinite(options.arrival_speed) ||
        !(options.loss_error > 0.0) || !std::isfinite(options.loss_error) ||
        !(options.loss_time_s >= 0.0) ||
        !std::isfinite(options.loss_time_s) ||
        !(options.stall_time_s >= 0.0) ||
        !std::isfinite(options.stall_time_s) ||
        (options.stall_time_s > 0.0 &&
         (!(options.stall_progress > 0.0) ||
          !std::isfinite(options.stall_progress)))) {
      return false;
    }
    if (!engaged()) return false;
    bool any = false;
    for (const Joint& j : joints_) {
      if (!j.enabled) continue;
      if (j.step_state != StepState::kNone || j.move_set) return false;
      any = true;
    }
    if (!any) return false;
    // a home move cannot begin in the past: the reference would jump into
    // its profile
    if (t_start < t_last_) return false;
    motion.sample(0.0, trk_first_.get());
    double T = kMinMoveLegS;
    for (int i = 0; i < model::kCanonicalDof; ++i) {
      const Joint& j = joints_[i];
      if (!j.enabled) continue;
      if (!std::isfinite(trk_first_[i])) return false;
      const double d = std::fabs(trk_first_[i] - j.anchor);
      // the duration at which this joint's rate peaks at the peak speed,
      // and the one at which its acceleration peaks at the peak
      // acceleration: the longer of the two keeps both within their peaks
      const double by_speed = (15.0 / 8.0) * d / options.home_peak_speed;
      const double by_accel =
          std::sqrt((10.0 / std::sqrt(3.0)) * d / options.home_peak_accel);
      T = std::max(T, std::max(by_speed, by_accel));
    }
    trk_motion_ = &motion;
    trk_duration_ = duration;
    trk_t_start_ = t_start;
    trk_home_T_ = T;
    trk_home_end_ = t_start + T;
    trk_decide_ = trk_home_end_ + options.home_rest_s;
    trk_watch_from_ = trk_decide_ - options.arrival_dwell_s;
    trk_tol_ = options.arrival_tol;
    trk_arrival_speed_ = options.arrival_speed;
    trk_loss_error_ = options.loss_error;
    trk_loss_time_ = options.loss_time_s;
    trk_stall_time_ = options.stall_time_s;
    trk_stall_progress_ = options.stall_progress;
    track_state_ = TrackState::kPending;
    return true;
  }
  TrackState trackState() const { return track_state_; }
  // The first reading that broke the arrival watch; joint -1 while none
  // has (and always when the motion started).
  TrackArrival trackArrival() const { return trk_arrival_; }
  TrackLoss trackLoss() const { return trk_loss_; }
  // The stall that ended the track in a hold; joint -1 while none has.
  TrackStall trackStall() const { return trk_stall_; }
  // The home move's duration T [s]; negative when no track was started.
  double trackHomeDuration() const { return trk_home_T_; }
  // Run time of the update that started the motion (its time 0); negative
  // until kTracking.
  double trackMotionStart() const { return trk_t0_; }
  // The motion gave a value that is not finite for an enabled joint while
  // it was followed (or as its last frame): the track ended there (kDone)
  // with every reference held where it was in the update before, at rest.
  bool trackBadSample() const { return trk_bad_sample_; }
  // Updates in which the feedforward's bound acted on joint i.
  std::uint64_t ffClampedUpdates(int i) const {
    checkJoint(i);
    return joints_[i].ff_clamped_updates;
  }
  // Updates in which the track's effort limit acted on joint i.
  std::uint64_t effortClampedUpdates(int i) const {
    checkJoint(i);
    return joints_[i].effort_clamped_updates;
  }

  const Telemetry& telemetry(int i) const {
    checkJoint(i);
    return telemetry_[i];
  }
  // Updates in which the cap acted on joint i.
  std::uint64_t clampedUpdates(int i) const {
    checkJoint(i);
    return joints_[i].clamped_updates;
  }
  bool started() const { return t_first_ >= 0.0; }

  void update(const JointState& state, JointCommand& cmd,
              double t) override {
    cmd.mode = ControlMode::Current;
    if (started() && !(t > t_last_)) {
      // Duplicate sample (the runner skips these; defense in depth): hold
      // every state and emit the previous command again.
      for (int i = 0; i < model::kCanonicalDof; ++i) {
        zVecElemNC(cmd.tau.get(), i) = tau_cmd_[i];
      }
      return;
    }
    chain_.gravityTorque(map_, state.q.get(), cmd.tau.get());
    if (!started()) {
      // First sample: anchor the references (unless deferred), emit
      // gravity alone. The velocity estimate starts at zero and is never
      // seeded from the servo's lagged reading.
      t_first_ = t;
      if (!deferred_) t_engage_ = t;
      for (int i = 0; i < model::kCanonicalDof; ++i) {
        Joint& j = joints_[i];
        const double q = zVecElemNC(state.q.get(), i);
        j.anchor = q;
        if (!j.step_watch_set) {
          // a step asked for before this sample: watched from here on, as
          // one asked for right after it (the anchor's own reading)
          j.step_watch_from = t;
          j.step_watch_set = true;
        }
        j.q_held = q;
        j.v = 0.0;
        j.v_fast = 0.0;
        j.v_res = 0.0;
        j.res = 0.0;
        telemetry_[i] = Telemetry{};
        telemetry_[i].enabled = j.enabled;
        telemetry_[i].q_ref = q;
        telemetry_[i].tau_g = zVecElemNC(cmd.tau.get(), i);
      }
    } else {
      const double dt = t - t_last_;  // > 0 here
      const double alpha = vel_tau_ <= 0.0 ? 1.0 : dt / (vel_tau_ + dt);
      // Deferred: this sample engages when engage() was called since the
      // last one. Its own feedback is zero (zero error, zero ramp).
      const bool engaging = !engaged() && engage_requested_;
      if (engaging) t_engage_ = t;
      const double since = engaged() ? t - t_engage_ : 0.0;
      const double ramp =
          !engaged() ? 0.0
                     : ramp_s_ <= 0.0 ? 1.0 : std::min(1.0, since / ramp_s_);
      // First pass: every enabled joint's velocity estimate of this update
      // (each from the joint's own readings alone), so that the track's
      // arrival watch below sees the estimate the law uses.
      for (int i = 0; i < model::kCanonicalDof; ++i) {
        Joint& j = joints_[i];
        if (!j.enabled) continue;
        const double q = zVecElemNC(state.q.get(), i);
        if (engaging) j.anchor = q;
        // the differentiated position: the reading itself, or (with a
        // hysteresis) dragged along only when the reading leaves its band
        const double held =
            std::clamp(j.q_held, q - vel_hyst_, q + vel_hyst_);
        const double raw = (held - j.q_held) / dt;
        j.v_fast += alpha * (raw - j.v_fast);
        j.q_held = held;
        // what the hysteresis held back, differentiated behind its own,
        // longer low-pass
        const double res = q - held;
        if (res_tau_ > 0.0) {
          j.v_res += dt / (res_tau_ + dt) * ((res - j.res) / dt - j.v_res);
        } else {
          j.v_res = 0.0;
        }
        j.res = res;
        j.v = j.v_fast + j.v_res;
      }
      // A track (only an engaged controller has one): its state and every
      // enabled joint's reference for this update, and the model's term
      // when there is a feedforward (from the first update after t_start).
      const bool track = track_state_ != TrackState::kNone;
      if (track) trackUpdate(state, t);
      const bool track_ff = track && track_state_ != TrackState::kPending;
      // Second pass: the law.
      for (int i = 0; i < model::kCanonicalDof; ++i) {
        Joint& j = joints_[i];
        if (!j.enabled) continue;
        const double q = zVecElemNC(state.q.get(), i);
        const double tau_g = zVecElemNC(cmd.tau.get(), i);
        if (!engaged()) {
          // not engaged yet: the estimate keeps running, the reference is
          // the reading itself, and there is no feedback
          telemetry_[i] = {true, q, 0.0, j.v, 0.0, false, tau_g, 0.0};
          continue;
        }
        if (j.step_state == StepState::kPending) {
          // the rest watch, and the decision in the first update after the
          // step's time (startStep)
          if (std::fabs(q - j.anchor) > j.step_band) {
            j.step_out_seen = true;
            j.step_out_t = t;
          }
          if (t > j.step_t0) {
            const double from = t - j.step_rest_s;
            const bool at_rest = j.step_watch_from < from &&
                                 !(j.step_out_seen && j.step_out_t >= from);
            if (!at_rest) {
              j.step_state = StepState::kNotAtRest;
            } else if (j.step_lift_only) {
              // lift_only: the lift again, on this update's reading and
              // gravity term (the command's element, no feedback added yet)
              j.step_lift_checked = true;
              j.step_lift_q = q;
              j.step_lift_tau_g = tau_g;
              j.step_state =
                  stepIsLift(q, tau_g, j.step_amp > 0.0 ? 1 : -1)
                      ? StepState::kTaken
                      : StepState::kNotALift;
            } else {
              j.step_state = StepState::kTaken;
            }
          }
        }
        double q_ref = j.anchor;
        double dq_ref = 0.0;
        double ddq_ref = 0.0;
        if (track) {
          q_ref = trk_q_[i];
          dq_ref = trk_dq_[i];
          ddq_ref = trk_ddq_[i];
        } else {
          reference(j, t, &q_ref, &dq_ref);
        }
        if (ref_grid_ > 0.0 && dq_ref == 0.0) {
          // a reference at rest: onto the encoder's grid (setReferenceGrid)
          q_ref = j.anchor +
                  ref_grid_ * std::round((q_ref - j.anchor) / ref_grid_);
        }
        const double pd =
            ramp * (j.kp * (q_ref - q) + j.kd * (dq_ref - j.v));
        const double capped = std::clamp(pd, -j.cap, j.cap);
        const bool clamped = capped != pd;
        if (clamped) ++j.clamped_updates;
        // with a track and an effort limit, the sum below is bounded and
        // added once; otherwise each part is added as it comes
        const bool effort_bound = track && j.effort_limit > 0.0;
        if (!effort_bound) zVecElemNC(cmd.tau.get(), i) += capped + j.bias;
        // the track's feedforward: bounded, ramped, outside the cap
        double tau_ff = 0.0;
        bool ff_clamped = false;
        double ff_model = 0.0;
        double ff_rotor = 0.0;
        double ff_friction = 0.0;
        if (track_ff && j.ff.limit > 0.0) {
          ff_model = trk_model_[i];
          ff_rotor = j.ff.rotor * ddq_ref;
          // the friction level: its constant part, and with a load share
          // that share of the gravity term of this update's measured
          // posture (tau_g, taken before anything was added to the
          // command), by the direction the reference moves relative to it
          const double load =
              dq_ref * tau_g > 0.0 ? j.ff.load_lift : j.ff.load_lower;
          const double level =
              load > 0.0 ? j.ff.friction + load * std::fabs(tau_g)
                         : j.ff.friction;
          ff_friction = level * std::tanh(dq_ref / j.ff.blend);
          const double ff = ff_model + ff_rotor + ff_friction;
          const double bounded = std::clamp(ff, -j.ff.limit, j.ff.limit);
          ff_clamped = bounded != ff;
          if (ff_clamped) ++j.ff_clamped_updates;
          tau_ff = ramp * bounded;
          if (!effort_bound) zVecElemNC(cmd.tau.get(), i) += tau_ff;
        }
        // the torque added to gravity: the capped feedback, the bias and
        // the feedforward, bounded together by the track's effort limit
        double applied = capped + j.bias + tau_ff;
        bool effort_clamped = false;
        if (effort_bound) {
          const double sum = applied;
          applied = std::clamp(sum, -j.effort_limit, j.effort_limit);
          effort_clamped = applied != sum;
          if (effort_clamped) ++j.effort_clamped_updates;
          zVecElemNC(cmd.tau.get(), i) += applied;
        }
        telemetry_[i] = {true,     q_ref,       dq_ref,     j.v,
                         capped,   clamped,     tau_g,      j.bias,
                         ddq_ref,  tau_ff,      ff_clamped, ff_model,
                         ff_rotor, ff_friction, applied,    effort_clamped};
      }
    }
    t_last_ = t;
    for (int i = 0; i < model::kCanonicalDof; ++i) {
      tau_cmd_[i] = zVecElemNC(cmd.tau.get(), i);
    }
  }

 private:
  // A leg never shorter than this, whatever the amplitude: keeps the
  // profile's time scale finite for a zero or tiny displacement.
  static constexpr double kMinMoveLegS = 0.2;

  struct Joint {
    bool enabled = false;
    double kp = 0.0;
    double kd = 0.0;
    double cap = 0.0;
    double bias_limit = 0.0;  // [Nm] what setBias accepts
    double bias = 0.0;        // [Nm] added outside the cap once engaged
    double anchor = 0.0;
    double q_held = 0.0;  // the position the velocity difference uses
    double v = 0.0;       // the estimate: v_fast + v_res
    double v_fast = 0.0;  // filtered difference of the held position
    double v_res = 0.0;   // filtered difference of the held-back part
    double res = 0.0;     // reading minus held position, last update
    bool move_set = false;
    double move_t0 = 0.0;
    double move_amp = 0.0;
    double move_T = 0.0;
    StepState step_state = StepState::kNone;
    double step_t0 = 0.0;
    double step_amp = 0.0;
    double step_band = 0.0;        // [rad] the rest band about the anchor
    double step_rest_s = 0.0;      // [s] how long before the step it holds
    double step_watch_from = 0.0;  // readings after this time are watched
    bool step_watch_set = false;   // ... known (else: the first sample's)
    bool step_out_seen = false;    // a watched reading left the band ...
    double step_out_t = 0.0;       // ... last at this time
    bool step_lift_only = false;     // taken only when it lifts (stepIsLift)
    bool step_lift_checked = false;  // ... the lift evaluated when deciding,
    double step_lift_q = 0.0;        // ... on this reading [rad]
    double step_lift_tau_g = 0.0;    // ... and this gravity term [Nm]
    std::uint64_t clamped_updates = 0;
    TrackFeedforward ff;  // while a track is followed (setTrackFeedforward)
    std::uint64_t ff_clamped_updates = 0;
    double effort_limit = 0.0;  // [Nm] with a track (setTrackEffortLimit)
    std::uint64_t effort_clamped_updates = 0;
  };

  // The track ends in a hold (kHeld; the loss watch or the stall watch):
  // from this update on every enabled joint's reference is its own reading
  // of this update, at rest: the feedback starts again from zero error and
  // the feedforward's terms are zero.
  void trackHoldHere(const JointState& state) {
    track_state_ = TrackState::kHeld;
    for (int i = 0; i < model::kCanonicalDof; ++i) {
      if (!joints_[i].enabled) continue;
      // (a reading that is not finite counts as lost; its joint keeps the
      // reference it had)
      const double q = zVecElemNC(state.q.get(), i);
      trk_hold_[i] = std::isfinite(q) ? q : trk_q_[i];
      trk_q_[i] = trk_hold_[i];
      trk_dq_[i] = 0.0;
      trk_ddq_[i] = 0.0;
    }
  }

  static void checkJoint(int i) {
    if (i < 0 || i >= model::kCanonicalDof) {
      throw std::out_of_range("JointPd: joint index");
    }
  }
  static bool moveOver(const Joint& j, double t) {
    return t >= j.move_t0 + 2.0 * j.move_T;
  }
  // Minimum-jerk blend s(u) = 10u^3 - 15u^4 + 6u^5 on [0, 1] and its first
  // and second derivatives with respect to u.
  static double blend(double u) {
    return u * u * u * (10.0 + u * (-15.0 + 6.0 * u));
  }
  static double blendRate(double u) {
    return 30.0 * u * u * (1.0 - u) * (1.0 - u);
  }
  static double blendAcc(double u) {
    return 60.0 * u * (1.0 - u) * (1.0 - 2.0 * u);
  }
  // Keeps a reading that broke the track's arrival watch, unless an
  // earlier one was kept.
  void noteArrival(int i, bool by_speed, double value, double t) {
    if (trk_arrival_.joint >= 0) return;
    trk_arrival_.joint = i;
    trk_arrival_.by_speed = by_speed;
    trk_arrival_.value = value;
    trk_arrival_.t = t;
  }
  // The track's update (startTrack): advances its state at run time t on
  // the readings of `state` and the enabled joints' velocity estimates of
  // this update (Joint::v), fills every enabled joint's reference into
  // trk_q_, trk_dq_ and trk_ddq_, and, with the model's feedforward
  // switched on and from the first update after t_start, the model's term
  // into trk_model_. Allocates nothing.
  void trackUpdate(const JointState& state, double t) {
    if (track_state_ == TrackState::kPending && t > trk_t_start_) {
      track_state_ = TrackState::kHome;
    }
    if (track_state_ == TrackState::kHome && t >= trk_home_end_) {
      track_state_ = TrackState::kHomeRest;
    }
    if (track_state_ == TrackState::kHomeRest && t >= trk_watch_from_) {
      // the arrival watch, the deciding update included: every enabled
      // joint on its first frame and slow; the first reading that is not
      // is kept (a joint's position before its speed, in index order)
      for (int i = 0; i < model::kCanonicalDof; ++i) {
        const Joint& j = joints_[i];
        if (!j.enabled) continue;
        const double off = zVecElemNC(state.q.get(), i) - trk_first_[i];
        if (!(std::fabs(off) <= trk_tol_)) noteArrival(i, false, off, t);
        if (!(std::fabs(j.v) <= trk_arrival_speed_)) {
          noteArrival(i, true, j.v, t);
        }
      }
    }
    if (track_state_ == TrackState::kHomeRest && t >= trk_decide_) {
      // the deciding update: nothing broke the watch, or the motion never
      // starts
      const bool arrived = trk_arrival_.joint < 0;
      if (arrived) {
        track_state_ = TrackState::kTracking;
        trk_t0_ = t;
      } else {
        // the arm keeps holding where it is: what is left of the way to
        // the first frame is dropped, not pushed against
        track_state_ = TrackState::kNotArrived;
        for (int i = 0; i < model::kCanonicalDof; ++i) {
          if (!joints_[i].enabled) continue;
          const double q = zVecElemNC(state.q.get(), i);
          trk_hold_[i] = std::isfinite(q) ? q : trk_first_[i];
        }
      }
    }
    // A value that is not finite must never reach the torque: the track
    // ends on the references of the update before (trk_q_ still holds
    // them here), at rest.
    bool bad = false;
    if (track_state_ == TrackState::kTracking &&
        !(t - trk_t0_ < trk_duration_)) {
      track_state_ = TrackState::kDone;
      trk_motion_->sample(trk_duration_, trk_mq_.get());
      for (int i = 0; i < model::kCanonicalDof; ++i) {
        if (joints_[i].enabled && !std::isfinite(trk_mq_[i])) bad = true;
        trk_last_[i] = trk_mq_[i];
      }
    } else if (track_state_ == TrackState::kTracking) {
      trk_motion_->sample(t - trk_t0_, trk_mq_.get(), trk_mdq_.get(),
                          trk_mddq_.get());
      for (int i = 0; i < model::kCanonicalDof; ++i) {
        if (joints_[i].enabled &&
            !(std::isfinite(trk_mq_[i]) && std::isfinite(trk_mdq_[i]) &&
              std::isfinite(trk_mddq_[i]))) {
          bad = true;
        }
      }
    }
    if (bad) {
      track_state_ = TrackState::kDone;
      trk_bad_sample_ = true;
      for (int i = 0; i < model::kCanonicalDof; ++i) trk_last_[i] = trk_q_[i];
    }
    const double u = (t - trk_t_start_) / trk_home_T_;
    const double T = trk_home_T_;
    for (int i = 0; i < model::kCanonicalDof; ++i) {
      const Joint& j = joints_[i];
      if (!j.enabled) continue;
      double q_ref = j.anchor;
      double dq_ref = 0.0;
      double ddq_ref = 0.0;
      switch (track_state_) {
        case TrackState::kNone:
        case TrackState::kPending:
          break;
        case TrackState::kHome: {
          const double d = trk_first_[i] - j.anchor;
          q_ref = j.anchor + d * blend(u);
          dq_ref = d * blendRate(u) / T;
          ddq_ref = d * blendAcc(u) / (T * T);
          break;
        }
        case TrackState::kHomeRest:
          q_ref = trk_first_[i];
          break;
        case TrackState::kNotArrived:
        case TrackState::kHeld:
          q_ref = trk_hold_[i];
          break;
        case TrackState::kTracking:
          q_ref = trk_mq_[i];
          dq_ref = trk_mdq_[i];
          ddq_ref = trk_mddq_[i];
          break;
        case TrackState::kDone:
          q_ref = trk_last_[i];
          break;
      }
      trk_q_[i] = q_ref;
      trk_dq_[i] = dq_ref;
      trk_ddq_[i] = ddq_ref;
    }
    // The loss watch, while the reference moves (the home move and the
    // motion): a joint more than loss_error off its reference in every
    // update over loss_time_s ends the track in a hold. From this update
    // on every enabled joint's reference is its own reading of this
    // update, at rest: the feedback starts again from zero error and the
    // feedforward's terms are zero.
    if (track_state_ == TrackState::kHome ||
        track_state_ == TrackState::kTracking) {
      for (int i = 0; i < model::kCanonicalDof; ++i) {
        if (!joints_[i].enabled) continue;
        const double error = zVecElemNC(state.q.get(), i) - trk_q_[i];
        if (std::fabs(error) <= trk_loss_error_) {
          trk_loss_on_[i] = false;
          continue;
        }
        if (!trk_loss_on_[i]) {
          trk_loss_on_[i] = true;
          trk_loss_since_[i] = t;
        }
        if (trk_loss_.joint < 0 && t - trk_loss_since_[i] >= trk_loss_time_) {
          trk_loss_ = {i, error, trk_loss_since_[i], t};
        }
      }
      if (trk_loss_.joint >= 0) trackHoldHere(state);
    }
    // The stall watch (startTrack), while the reference still moves: the
    // cap's flag and the capped feedback are the update's before (this
    // update's law runs after this), the reading is this update's.
    if (trk_stall_time_ > 0.0 && (track_state_ == TrackState::kHome ||
                                  track_state_ == TrackState::kTracking)) {
      for (int i = 0; i < model::kCanonicalDof; ++i) {
        if (!joints_[i].enabled) continue;
        const Telemetry& last = telemetry_[i];
        const double q = zVecElemNC(state.q.get(), i);
        // (a feedback that is not finite, after a reading that was not, is
        // flagged as capped: it is no push on either side)
        const int push = !last.clamped || !std::isfinite(last.tau_pd)
                             ? 0
                             : last.tau_pd > 0.0 ? 1 : -1;
        if (push == 0 || !std::isfinite(q)) {
          trk_stall_push_[i] = 0;
          continue;
        }
        const double progress = push * (q - trk_stall_q_[i]);
        if (push != trk_stall_push_[i] || progress >= trk_stall_progress_) {
          // a new stretch at the cap, or the joint came closer: the watch
          // starts (again) from this reading
          trk_stall_push_[i] = push;
          trk_stall_since_[i] = t;
          trk_stall_q_[i] = q;
          continue;
        }
        if (trk_stall_.joint < 0 &&
            t - trk_stall_since_[i] >= trk_stall_time_) {
          trk_stall_ = {i, progress, q - trk_q_[i], trk_stall_since_[i], t};
        }
      }
      if (trk_stall_.joint >= 0) trackHoldHere(state);
    } else if (trk_stall_time_ > 0.0) {
      // the reference rests, or the track is over: no watch runs, and none
      // is carried over the rest into the motion (the cap must have acted
      // in every update of a watch, each with a moving reference)
      for (int i = 0; i < model::kCanonicalDof; ++i) trk_stall_push_[i] = 0;
    }
    if (trk_model_ff_ && track_state_ != TrackState::kPending) {
      // the posture: the enabled joints at their reference, every other
      // joint where it reads, at rest
      for (int i = 0; i < model::kCanonicalDof; ++i) {
        const bool on = joints_[i].enabled;
        trk_qp_[i] = on ? trk_q_[i] : zVecElemNC(state.q.get(), i);
        trk_dqp_[i] = on ? trk_dq_[i] : 0.0;
        trk_ddqp_[i] = on ? trk_ddq_[i] : 0.0;
      }
      chain_.inverseDynamics(map_, trk_qp_.get(), trk_dqp_.get(),
                             trk_ddqp_.get(), trk_id_.get());
      chain_.gravityTorque(map_, trk_qp_.get(), trk_gp_.get());
      for (int i = 0; i < model::kCanonicalDof; ++i) {
        trk_model_[i] = trk_id_[i] - trk_gp_[i];
      }
    }
  }
  static void reference(const Joint& j, double t, double* q_ref,
                        double* dq_ref) {
    if (j.step_state != StepState::kNone) {  // never with a motion
      if (j.step_state == StepState::kTaken) *q_ref = j.anchor + j.step_amp;
      return;
    }
    if (!j.move_set || t <= j.move_t0 || moveOver(j, t)) return;
    const double s = t - j.move_t0;
    if (s < j.move_T) {  // out
      const double u = s / j.move_T;
      *q_ref = j.anchor + j.move_amp * blend(u);
      *dq_ref = j.move_amp * blendRate(u) / j.move_T;
    } else {  // back
      const double u = (s - j.move_T) / j.move_T;
      *q_ref = j.anchor + j.move_amp * (1.0 - blend(u));
      *dq_ref = -j.move_amp * blendRate(u) / j.move_T;
    }
  }

  model::ChainModel& chain_;
  const model::JointMap& map_;
  double vel_tau_ = 0.003;  // [s]
  double vel_hyst_ = 0.0;   // [rad]
  double ref_grid_ = 0.0;   // [rad]; 0: references are left as they are
  double res_tau_ = 0.0;    // [s]
  double ramp_s_ = 0.5;     // [s]
  bool deferred_ = false;
  bool engage_requested_ = false;
  double t_first_ = -1.0;
  double t_engage_ = -1.0;  // the engaging sample's time; < 0 until then
  double t_last_ = -1.0;
  Joint joints_[model::kCanonicalDof];
  Telemetry telemetry_[model::kCanonicalDof];
  double tau_cmd_[model::kCanonicalDof] = {};
  // The track (startTrack). Its vectors are allocated here, with the
  // controller: update() allocates nothing.
  TrackState track_state_ = TrackState::kNone;
  const model::Trajectory* trk_motion_ = nullptr;
  bool trk_model_ff_ = false;
  double trk_duration_ = 0.0;   // [s] the motion's
  double trk_t_start_ = 0.0;    // [s] run time the home move starts after
  double trk_home_T_ = -1.0;    // [s] the home move's duration; < 0: none
  double trk_home_end_ = 0.0;   // [s] t_start + T
  double trk_decide_ = 0.0;     // [s] t_start + T + home_rest_s
  double trk_watch_from_ = 0.0;  // [s] trk_decide_ - arrival_dwell_s
  double trk_tol_ = 0.0;        // [rad] the arrival tolerance
  double trk_arrival_speed_ = 0.0;  // [rad/s] the arrival's speed bound
  TrackArrival trk_arrival_;  // the first reading that broke the watch
  double trk_loss_error_ = 0.0;  // [rad] the loss watch's error bound
  double trk_loss_time_ = 0.0;   // [s] ... and how long it must last
  bool trk_loss_on_[model::kCanonicalDof] = {};  // beyond it now
  double trk_loss_since_[model::kCanonicalDof] = {};  // ... since
  // kNotArrived's and kHeld's references: the readings of their update
  double trk_hold_[model::kCanonicalDof] = {};
  TrackLoss trk_loss_;  // the loss that ended the track in a hold
  double trk_stall_time_ = 0.0;      // [s] the stall watch's time; 0: none
  double trk_stall_progress_ = 0.0;  // [rad] ... and the progress that
                                     // starts it again
  int trk_stall_push_[model::kCanonicalDof] = {};  // +1, -1: at the cap on
                                                   // that side; 0: not
  double trk_stall_since_[model::kCanonicalDof] = {};  // ... since
  double trk_stall_q_[model::kCanonicalDof] = {};  // the reading then
  TrackStall trk_stall_;  // the stall that ended the track in a hold
  double trk_t0_ = -1.0;        // [s] the motion's time 0; < 0 until then
  bool trk_bad_sample_ = false;  // the motion gave a non-finite value
  model::ZVector trk_first_{model::kCanonicalDof};  // motion.sample(0)
  model::ZVector trk_last_{model::kCanonicalDof};   // its last frame
  model::ZVector trk_mq_{model::kCanonicalDof};     // the motion's sample
  model::ZVector trk_mdq_{model::kCanonicalDof};
  model::ZVector trk_mddq_{model::kCanonicalDof};
  model::ZVector trk_qp_{model::kCanonicalDof};  // the model's posture ...
  model::ZVector trk_dqp_{model::kCanonicalDof};
  model::ZVector trk_ddqp_{model::kCanonicalDof};
  model::ZVector trk_id_{model::kCanonicalDof};  // ... ID(q_p, dq_p, ddq_p)
  model::ZVector trk_gp_{model::kCanonicalDof};  // ... g(q_p)
  // this update's reference and model term per joint
  double trk_q_[model::kCanonicalDof] = {};
  double trk_dq_[model::kCanonicalDof] = {};
  double trk_ddq_[model::kCanonicalDof] = {};
  double trk_model_[model::kCanonicalDof] = {};
};

}  // namespace rtctrl::arm
