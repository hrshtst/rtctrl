#pragma once

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <stdexcept>

#include "rtctrl/arm/runner.hpp"
#include "rtctrl/model/chain_model.hpp"
#include "rtctrl/model/joint_map.hpp"
#include "rtctrl/model/zvector.hpp"

namespace rtctrl::arm {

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
// probe's staircase).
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
//    unclamped, as in the float. A clamped cycle is counted.
//  * No integral term: the steady error from friction is tau_f / Kp and is
//    left visible (an integrator hunted against stiction on this arm at
//    100 Hz, docs/theory/computed-torque.md).
//  * One optional reference motion per joint: a minimum-jerk displacement
//    out and back (startMove), or a step that stays (startStep), taken
//    only from rest on the anchor. Until then the reference is the anchor.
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
  // relative to the anchor, which does not exist yet).
  bool startMove(int i, double t_start, double amplitude,
                 double peak_speed) {
    checkJoint(i);
    Joint& j = joints_[i];
    if (!j.enabled || !(peak_speed > 0.0) || !std::isfinite(amplitude) ||
        !std::isfinite(t_start) || !std::isfinite(peak_speed)) {
      return false;
    }
    if (deferred_ && !engaged()) return false;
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
  // One step per joint and never together with a motion: refused (returns
  // false) when a step or a motion has been set on the joint, when the
  // joint is not enabled, on a non-finite or zero amplitude, a non-finite
  // time, a negative or non-finite rest_band or rest_s, and before a
  // deferred controller has engaged (the step is relative to the anchor,
  // which does not exist yet).
  bool startStep(int i, double t_start, double amplitude, double rest_band,
                 double rest_s) {
    checkJoint(i);
    Joint& j = joints_[i];
    if (!j.enabled || !std::isfinite(amplitude) || amplitude == 0.0 ||
        !std::isfinite(t_start) || !(rest_band >= 0.0) ||
        !std::isfinite(rest_band) || !(rest_s >= 0.0) ||
        !std::isfinite(rest_s)) {
      return false;
    }
    if (deferred_ && !engaged()) return false;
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
    return true;
  }

  StepState stepState(int i) const {
    checkJoint(i);
    return joints_[i].step_state;
  }

  // Run time at which joint i's motion ends (reference back at the
  // anchor); negative when none was started.
  double moveEnd(int i) const {
    checkJoint(i);
    const Joint& j = joints_[i];
    return j.move_set ? j.move_t0 + 2.0 * j.move_T : -1.0;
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
      for (int i = 0; i < model::kCanonicalDof; ++i) {
        Joint& j = joints_[i];
        if (!j.enabled) continue;
        const double q = zVecElemNC(state.q.get(), i);
        const double tau_g = zVecElemNC(cmd.tau.get(), i);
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
            j.step_state =
                at_rest ? StepState::kTaken : StepState::kNotAtRest;
          }
        }
        double q_ref = j.anchor;
        double dq_ref = 0.0;
        reference(j, t, &q_ref, &dq_ref);
        const double pd =
            ramp * (j.kp * (q_ref - q) + j.kd * (dq_ref - j.v));
        const double capped = std::clamp(pd, -j.cap, j.cap);
        const bool clamped = capped != pd;
        if (clamped) ++j.clamped_updates;
        zVecElemNC(cmd.tau.get(), i) += capped + j.bias;
        telemetry_[i] = {true,   q_ref,   dq_ref, j.v,
                         capped, clamped, tau_g,  j.bias};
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
    std::uint64_t clamped_updates = 0;
  };

  static void checkJoint(int i) {
    if (i < 0 || i >= model::kCanonicalDof) {
      throw std::out_of_range("JointPd: joint index");
    }
  }
  static bool moveOver(const Joint& j, double t) {
    return t >= j.move_t0 + 2.0 * j.move_T;
  }
  // Minimum-jerk blend s(u) = 10u^3 - 15u^4 + 6u^5 on [0, 1] and its
  // derivative with respect to u.
  static double blend(double u) {
    return u * u * u * (10.0 + u * (-15.0 + 6.0 * u));
  }
  static double blendRate(double u) {
    return 30.0 * u * u * (1.0 - u) * (1.0 - u);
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
};

}  // namespace rtctrl::arm
