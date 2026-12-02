// x7_pd's breakaway probe: pure logic, kept out of the app so that it is
// unit tested and the sim acceptance runs the same code.
//
// The elbow sitting of 2026-12-01 established that feedback requests up to
// 0.5 Nm did not start a return, and nothing more: the joint's breakaway
// torque was not measured (gate-2 follow-up review). This probe measures
// it in one direction per run. With the joint floating, hands off and the
// whole arm still, it adds a bias torque to that one joint as a staircase
// (kProbeStepNm every kProbeStepS) and removes it at the first sustained
// displacement in the bias direction.
//
// What a result is, and is not (gate-2 follow-up review, 2026-12-01). The
// probe reports the first COMMANDED bias at which it DETECTED a sustained
// displacement (detected_nm), and the highest level held for its full
// dwell with none detected (undetected_nm). That is an observation of
// detectable directional motion under this dwell and this threshold, not
// a bracket of the joint's static friction: a joint whose friction is only
// just exceeded slides too slowly to reach the threshold within a level,
// so the detection can come a level late, or not at all before the
// ceiling. "ceiling" therefore means no sustained displacement was
// detected through the run's ceiling (Params::ceiling_nm), and is no
// physical lower bound on the friction.
//
// Entry condition: the staircase starts only after every arm joint has
// stayed within kProbeStillCounts encoder counts for kProbeStillWindowS
// (the quietest hands-off record of 2026-12-01 stayed within 2 counts on
// every joint over any 2 s; releases left 3 to 12 counts of settling on the
// base and the upper-arm twist in the first seconds, and a forearm twist
// released while turning moved 220 counts in one second). Without that
// stillness inside kProbeStillDeadlineS the probe does not start: a moving
// forearm changes the load on the joint under test.
//
// The probe ends, bias removed, on the first of:
//   * onset: the joint is kProbeOnsetCounts counts from its still position
//     in the bias direction for kProbeOnsetSustainS (one count is flicker);
//   * the ceiling: every level up to the run's ceiling was held for a
//     step with no sustained displacement detected;
//   * inconclusive: the staircase reached its end with a displacement of
//     the joint (either way) not yet confirmed. The bias is removed on
//     schedule, and the run is NOT a "ceiling": it must not be used to
//     choose a higher ceiling;
//   * reverse: the same displacement against the bias (a hand, or a gravity
//     error larger than the bias): not a measurement;
//   * another arm joint more than kProbeOtherCounts from its still
//     position (the upper-arm twist: kProbeTwistCounts when it is near
//     zero, see below): not a measurement;
//   * abort(): the caller's reason (the current limiter clamped the
//     joint's command, so the bias was not delivered).
// It never ends the run: the app's motion stop (with its own, tighter
// displacement limit on the probed joint) and the operator do that.
//
// Positions are compared in encoder counts, not in radians (reviewer,
// 2026-12-02). A still position is the middle of a band of whole counts, so
// it is a whole or a HALF count, and a sample can stand exactly on a
// threshold: in the sitting of 2026-12-02 the elbow stood exactly 2.5
// counts from a half-count still position for eleven levels, and the
// comparison in floating-point radians fell on either side by rounding.
// Each sample is therefore turned into a whole count (from the joint's
// first finite sample after start(), the anchor), and every comparison is
// made in whole half-counts, where both the samples and the middle of the
// band are exact:
//   * still: the band over the window is at most kProbeStillCounts counts;
//   * onset (and reverse): the joint is AT LEAST kProbeOnsetCounts - 0.5
//     counts from its still position, the tie included. For a still band
//     of one or two counts that is two counts beyond the band's edge; for a
//     band of none, three counts from the position;
//   * another joint: MORE THAN kProbeOtherCounts + 0.5 counts from its
//     still position, the tie excluded (kProbeTwistCounts + 0.5 for the
//     upper-arm twist near zero, below).
// The posture gate and the displacement after the end stay in radians:
// neither has a threshold a count can stand on.
//
// The upper-arm twist's own limit (a trial; reviewer and owner,
// 2026-12-02). In the sitting of 2026-12-02 the upper-arm twist crept 6
// counts during a staircase and one sample at 7 ended it, while the
// elbow's modeled gravity term had moved by under 1 mNm (a step is 25).
// With the twist near zero the elbow's load hardly depends on it: over
// the still postures of that sitting 12 counts of twist change the
// modeled term by at most 0.36 mNm (the repository's full gravity model,
// the reviewer's computation). So for kProbeTwistJoint only, and only
// when its still position is within kProbeTwistRangeRad of zero, the
// limit is kProbeTwistCounts counts instead of kProbeOtherCounts: more
// than kProbeTwistCounts + 0.5 counts ends the staircase, the tie
// excluded, on the first such sample (no hold time: a hold would hide a
// drift, not resolve it). Outside that range, and for every other joint,
// kProbeOtherCounts stays. Each leg decides this from its own still
// position and records which limit applied (twist_limit_counts) and the
// first sample at which the twist was beyond the OLD limit while the
// wider one applied (t_old_limit, old_limit_level): the report compares
// the elbow before and after the point where the old rule would have
// ended the run. The range is a declared one: at 10 degrees of twist
// 12.5 counts change the elbow's gravity term by at most about 5 mNm in
// the worst posture of the other joints (1.31 Nm * sin(10 deg) * 12.5
// counts), less than the 9 mNm that the 6.5 counts allowed on the
// shoulder tilt can.
//
// The posture gate (the second direction of a two-direction launch,
// breakaway_sequence.hpp; reviewer, 2026-12-01). A probe given a gate
// starts its staircase only if, when its own still window completes, the
// still posture and the probed joint's gravity term are those of the
// gate's reference within the tolerances fixed for combining two runs
// (kProbeMatchPostureRad on joints kProbeMatchJointFirst to
// kProbeMatchJointLast, kProbeMatchGravityNm). Otherwise it ends as
// posture_changed with no bias: the two directions would not have been
// observed at one posture.
#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <limits>

#include "rtctrl/model/joint_map.hpp"

namespace x7::gravity {

// One encoder count of the servos' 4096-count position [rad].
inline constexpr double kEncoderCountRad = 2.0 * M_PI / 4096.0;

inline constexpr double kProbeStepNm = 0.025;
inline constexpr double kProbeStepS = 0.5;
// The largest bias of a run [Nm] is the run's own setting (owner's
// decisions, 2026-12-01): 0.6 Nm unless another is given (24 steps, 12 s;
// four steps beyond the 0.5 Nm request the elbow had already held hands
// off), and
// never above 2.0 Nm (80 steps, 40 s). A higher ceiling is a later run's
// choice after a "no motion" result, along the ladder 0.6, 0.8, 1.0, ...
// A request above the maximum is CAPPED at it by the app, with a warning
// (probeCeilingCapped), not refused.
inline constexpr double kProbeCeilingNm = 0.6;
inline constexpr double kProbeMaxCeilingNm = 2.0;
inline constexpr double kProbeStillWindowS = 2.0;
inline constexpr int kProbeStillCounts = 2;
inline constexpr double kProbeStillDeadlineS = 8.0;
inline constexpr int kProbeOnsetCounts = 3;
inline constexpr double kProbeOnsetSustainS = 0.005;
inline constexpr int kProbeOtherCounts = 6;
// The upper-arm twist's own limit (see the top of this file): canonical
// joint 2, 12 counts, when its still position is within 10 degrees of 0.
inline constexpr int kProbeTwistJoint = 2;
inline constexpr int kProbeTwistCounts = 12;
inline constexpr double kProbeTwistRangeRad = 10.0 * M_PI / 180.0;
// The motion stop's displacement limit on the probed joint during a probe
// run [rad]: 5 degrees from the release posture, well inside the 30 degrees
// of every other joint.
inline constexpr double kProbeExcursionRad = 5.0 * M_PI / 180.0;
// The seven arm joints (canonical 0..6); the gripper is left out.
inline constexpr int kProbeJoints = rtctrl::model::kCanonicalDof - 1;
// When two observations count as made at one posture (figures fixed before
// the first sitting and accepted by the reviewer as its criteria; the same
// as tools/breakaway.py's MATCH_POSTURE_DEG and MATCH_GRAVITY_NM): the
// still positions of shoulder tilt, upper-arm twist, elbow, forearm twist
// and wrist bend (canonical joints 1..5) each within 3 degrees, and the
// probed joint's gravity term within 0.05 Nm.
inline constexpr double kProbeMatchPostureRad = 3.0 * M_PI / 180.0;
inline constexpr double kProbeMatchGravityNm = 0.05;
inline constexpr int kProbeMatchJointFirst = 1;
inline constexpr int kProbeMatchJointLast = 5;

// A requested ceiling [Nm] is well formed when it is finite and a whole
// number of steps, at least one.
inline bool probeCeilingWellFormed(double ceiling_nm) {
  if (!std::isfinite(ceiling_nm)) return false;
  const double steps = ceiling_nm / kProbeStepNm;
  const double whole = std::round(steps);
  return whole >= 1.0 && std::fabs(steps - whole) <= 1e-6;
}
// A run's ceiling [Nm] is valid when it is well formed and at most
// kProbeMaxCeilingNm.
inline bool probeCeilingValid(double ceiling_nm) {
  return probeCeilingWellFormed(ceiling_nm) &&
         ceiling_nm <= kProbeMaxCeilingNm + 1e-9;
}
// The ceiling a run uses for a well-formed request: the request itself, or
// the maximum when the request is above it (the caller warns: *capped).
// A request that is not well formed has no ceiling: the caller refuses it.
inline double probeCeilingCapped(double requested_nm, bool* capped) {
  const bool over = requested_nm > kProbeMaxCeilingNm + 1e-9;
  if (capped != nullptr) *capped = over;
  return over ? kProbeMaxCeilingNm : requested_nm;
}

class BreakawayProbe {
 public:
  enum class State {
    kIdle,        // not started
    kSettling,    // waiting for the arm to be still
    kRamping,     // the staircase is running
    kOnset,       // ended: a sustained displacement in the bias direction
                  // was detected (the observation the probe is for)
    kCeiling,     // ended: none detected through the ceiling
    kNotStill,    // ended: the arm was never still (not started)
    kReverse,     // ended: motion against the bias (not a measurement)
    kOtherMoved,  // ended: another joint moved (not a measurement)
    kAborted,     // ended: abort() (not a measurement)
    // ended at the ceiling with a displacement pending (not a measurement,
    // and not a ceiling). After the codes above, which keep theirs.
    kInconclusive,
    // ended when its still window completed: the still posture or the
    // gravity term is not the gate's reference within the tolerance (not
    // started, no bias). Only a probe with a gate. Last, as above.
    kPostureChanged,
  };

  // The posture gate (see the top of this file). Set before start().
  struct Gate {
    bool enabled = false;
    // the reference: a still posture (every arm joint) and the probed
    // joint's gravity term there [Nm]
    std::array<double, kProbeJoints> q_ref{};
    double gravity_ref_nm = 0.0;
    double posture_tol_rad = kProbeMatchPostureRad;
    double gravity_tol_nm = kProbeMatchGravityNm;
  };

  struct Params {
    double step_nm = kProbeStepNm;
    double step_s = kProbeStepS;
    double ceiling_nm = kProbeCeilingNm;
    double still_window_s = kProbeStillWindowS;
    int still_counts = kProbeStillCounts;
    double still_deadline_s = kProbeStillDeadlineS;
    int onset_counts = kProbeOnsetCounts;
    double onset_sustain_s = kProbeOnsetSustainS;
    int other_counts = kProbeOtherCounts;
    // The upper-arm twist's own limit: joint twist_joint may be
    // twist_counts from its still position when that still position is
    // within twist_range_rad of zero. twist_joint < 0, or twist_counts
    // not above other_counts, turns it off (other_counts for every joint).
    int twist_joint = kProbeTwistJoint;
    int twist_counts = kProbeTwistCounts;
    double twist_range_rad = kProbeTwistRangeRad;
  };

  struct Result {
    State state = State::kIdle;
    int joint = -1;
    int sign = 0;  // +1 or -1: the bias direction on the joint
    double t_start = -1.0;       // start() time
    double t_ramp = -1.0;        // the staircase's first step (still since)
    double t_end = -1.0;         // the sample that ended the probe
    // The still position of every arm joint (the middle of its band over
    // the still window); the probed joint's is the onset's reference.
    std::array<double, kProbeJoints> q_still{};
    // levels held for their full dwell with no sustained displacement
    // detected
    int steps_held = 0;
    double undetected_nm = 0.0;    // steps_held * step (unsigned)
    // kOnset: the commanded level at the first sample of the sustained
    // displacement, and that sample's time
    double detected_nm = 0.0;
    double t_onset = -1.0;
    int other_joint = -1;          // kOtherMoved: which joint
    // The limit that applied to Params::twist_joint in this probe [counts]:
    // twist_counts when its still position was within the range,
    // other_counts otherwise; 0 until the still window completed.
    int twist_limit_counts = 0;
    // With the wider limit applied: the first sample at which the twist
    // joint was more than other_counts + 0.5 counts from its still
    // position (where the old limit would have ended the staircase), and
    // the level then; -1 and 0 when it never was.
    double t_old_limit = -1.0;
    int old_limit_level = 0;
    // kInconclusive: the displacement pending when the staircase ended, +1
    // along the bias or -1 against it, and its first sample's time
    int pending = 0;
    double t_pending = -1.0;
    // The probed joint's largest displacement from its still position
    // after the probe ended, signed along the bias direction [rad]; 0 when
    // the staircase never began.
    double peak_after_rad = 0.0;
    // The probed joint's gravity term in the sample that completed the
    // still window [Nm]; NaN when update() was not given one, 0 before.
    double gravity_still_nm = 0.0;
    // kPostureChanged: what was out. gate_joint is the first joint whose
    // still position differs from the reference by more than the
    // tolerance (gate_diff, rad), or -1 when every joint is within it and
    // the gravity term is out (gate_diff, Nm).
    int gate_joint = -1;
    double gate_diff = 0.0;
  };

  BreakawayProbe() = default;
  // A ceiling that is not valid (probeCeilingValid) becomes the default
  // one: the probe never climbs past kProbeMaxCeilingNm.
  explicit BreakawayProbe(const Params& params) : params_(params) {
    if (!probeCeilingValid(params_.ceiling_nm)) {
      params_.ceiling_nm = kProbeCeilingNm;
    }
  }

  const Params& params() const { return params_; }

  // Gives the probe a posture gate. Before start() only (ignored later).
  void setGate(const Gate& gate) {
    if (result_.state == State::kIdle) gate_ = gate;
  }
  const Gate& gate() const { return gate_; }

  // Starts the probe on canonical joint `joint` in direction `sign` (+1 or
  // -1) at run time t, with that sample's positions. Once; a second call,
  // a joint outside the arm or a sign other than +-1 is ignored.
  void start(double t, int joint, int sign, const double* q) {
    if (result_.state != State::kIdle) return;
    if (joint < 0 || joint >= kProbeJoints || (sign != 1 && sign != -1)) {
      return;
    }
    result_.state = State::kSettling;
    result_.joint = joint;
    result_.sign = sign;
    result_.t_start = t;
    anchored_.fill(false);
    restartWindow(t, q);
  }

  // One feedback sample: the bias for the probed joint [Nm, signed], to be
  // applied from the next command on. 0 before start() and after the end.
  // gravity_nm is the probed joint's gravity term for this sample; a gate
  // needs it (a probe with a gate that is not given one does not start).
  double update(double t, const double* q,
                double gravity_nm =
                    std::numeric_limits<double>::quiet_NaN()) {
    gravity_ = gravity_nm;
    switch (result_.state) {
      case State::kSettling:
        settle(t, q);
        break;
      case State::kRamping:
        ramp(t, q);
        break;
      case State::kIdle:
        break;
      default: {
        // after the end: only a probe whose staircase began has a still
        // position to measure the aftermath from
        if (result_.t_ramp < 0.0) break;
        const double d =
            result_.sign * (q[result_.joint] - result_.q_still[result_.joint]);
        if (std::isfinite(d) &&
            std::fabs(d) > std::fabs(result_.peak_after_rad)) {
          result_.peak_after_rad = d;
        }
        break;
      }
    }
    return bias();
  }

  // The caller's end (e.g. the current limiter clamped the joint): the
  // bias is removed; not a measurement. Only while settling or ramping.
  void abort(double t) {
    if (!running()) return;
    result_.steps_held = std::max(level_ - 1, 0);
    end(State::kAborted, t);
  }

  State state() const { return result_.state; }
  bool running() const {
    return result_.state == State::kSettling ||
           result_.state == State::kRamping;
  }
  bool finished() const {
    return result_.state != State::kIdle && !running();
  }
  const Result& result() const { return result_; }
  // The bias the last update() decided [Nm, signed]. Never above the
  // run's ceiling: a level times the step can exceed it by rounding (24
  // steps of 0.025 are 0.6000000000000001), and the controller refuses a
  // bias beyond its limit.
  double bias() const {
    return result_.sign *
           std::min(level_ * params_.step_nm, params_.ceiling_nm);
  }
  // The staircase's current level (0 when not ramping).
  int level() const { return level_; }

 private:
  // The joint's position as a whole encoder count from its anchor (its
  // first finite sample after start()); false when q is not finite. On the
  // arm every position is a whole number of counts from every other, so
  // the rounding only removes the floating-point residue.
  bool toCount(int j, double q, long long* n) {
    if (!std::isfinite(q)) return false;
    if (!anchored_[j]) {
      anchor_[j] = q;
      anchored_[j] = true;
    }
    const double counts = (q - anchor_[j]) / kEncoderCountRad;
    if (!(std::fabs(counts) < 1e15)) return false;
    *n = std::llround(counts);
    return true;
  }

  void restartWindow(double t, const double* q) {
    window_start_ = t;
    for (int j = 0; j < kProbeJoints; ++j) {
      long long n = 0;
      in_window_[j] = toCount(j, q[j], &n);
      lo_[j] = hi_[j] = n;
    }
  }

  void settle(double t, const double* q) {
    bool still = true;
    for (int j = 0; j < kProbeJoints; ++j) {
      long long n = 0;
      if (!toCount(j, q[j], &n) || !in_window_[j]) {
        still = false;  // the window restarts below, from this sample
        continue;
      }
      lo_[j] = std::min(lo_[j], n);
      hi_[j] = std::max(hi_[j], n);
      if (hi_[j] - lo_[j] > params_.still_counts) still = false;
    }
    if (!still) {
      // the band is measured over one unbroken window: start it again here
      restartWindow(t, q);
      if (t - result_.t_start > params_.still_deadline_s) {
        end(State::kNotStill, t);
      }
      return;
    }
    if (t - window_start_ >= params_.still_window_s) {
      for (int j = 0; j < kProbeJoints; ++j) {
        // the middle of the band: a whole or a half count, exact in
        // half-counts
        still2_[j] = lo_[j] + hi_[j];
        result_.q_still[j] =
            anchor_[j] + 0.5 * static_cast<double>(still2_[j]) *
                             kEncoderCountRad;
      }
      result_.gravity_still_nm = gravity_;
      // Which limit applies to the twist joint in this probe: the wider
      // one only from a still position within the declared range.
      result_.twist_limit_counts = params_.other_counts;
      if (twistWide() &&
          std::fabs(result_.q_still[params_.twist_joint]) <=
              params_.twist_range_rad) {
        result_.twist_limit_counts = params_.twist_counts;
      }
      if (gate_.enabled && !gateOpen()) {
        // Not the reference posture: no staircase, no bias.
        end(State::kPostureChanged, t);
        return;
      }
      result_.state = State::kRamping;
      result_.t_ramp = t;
      level_ = 1;
      onset_since_ = reverse_since_ = -1.0;
      return;
    }
    if (t - result_.t_start > params_.still_deadline_s) {
      end(State::kNotStill, t);
    }
  }

  void ramp(double t, const double* q) {
    const int levels = static_cast<int>(
        std::floor(params_.ceiling_nm / params_.step_nm + 1e-9));
    // Another joint left its still position: the load on the probed joint
    // is no longer the one the staircase started against.
    // In half-counts (see the top of this file): more than other_counts +
    // 0.5 counts, the tie excluded.
    // Under the twist's wider limit: where the old one would have ended
    // the staircase (the first such sample, recorded once). Looked at
    // before anything on this sample can end the staircase, so that the
    // record does not depend on what ends it: a twist beyond both limits at
    // once, with no sample between them before it, and a twist that passes
    // the old limit on the very sample another joint ends the staircase are
    // crossings too. A sample that is not a number is none.
    if (result_.twist_limit_counts > params_.other_counts &&
        result_.t_old_limit < 0.0) {
      const int j = params_.twist_joint;
      long long n = 0;
      if (toCount(j, q[j], &n)) {
        const long long d2 = 2 * n - still2_[j];
        const long long a2 = d2 < 0 ? -d2 : d2;
        if (a2 > 2LL * params_.other_counts + 1) {
          result_.t_old_limit = t;
          result_.old_limit_level = level_;
        }
      }
    }
    for (int j = 0; j < kProbeJoints; ++j) {
      if (j == result_.joint) continue;
      long long n = 0;
      const bool finite = toCount(j, q[j], &n);
      const long long d2 = 2 * n - still2_[j];
      const long long a2 = d2 < 0 ? -d2 : d2;
      const int limit = j == params_.twist_joint ? result_.twist_limit_counts
                                                 : params_.other_counts;
      if (!finite || a2 > 2LL * limit + 1) {
        result_.other_joint = j;
        result_.steps_held = level_ - 1;
        end(State::kOtherMoved, t);
        return;
      }
    }
    long long n = 0;
    if (!toCount(result_.joint, q[result_.joint], &n)) {
      result_.steps_held = level_ - 1;
      end(State::kAborted, t);
      return;
    }
    // The probed joint's displacement along the bias and its threshold, in
    // half-counts: at least onset_counts - 0.5 counts, the tie included.
    const long long d = result_.sign * (2 * n - still2_[result_.joint]);
    const long long threshold = 2LL * params_.onset_counts - 1;
    if (d >= threshold) {
      if (onset_since_ < 0.0) {
        onset_since_ = t;
        onset_level_ = level_;
      }
      if (t - onset_since_ >= params_.onset_sustain_s) {
        // First detected at onset_level_: the levels below it were held
        // with none detected.
        result_.steps_held = onset_level_ - 1;
        result_.detected_nm = onset_level_ * params_.step_nm;
        result_.t_onset = onset_since_;
        end(State::kOnset, t);
        return;
      }
    } else {
      onset_since_ = -1.0;
    }
    if (d <= -threshold) {
      if (reverse_since_ < 0.0) reverse_since_ = t;
      if (t - reverse_since_ >= params_.onset_sustain_s) {
        result_.steps_held = level_ - 1;
        end(State::kReverse, t);
        return;
      }
    } else {
      reverse_since_ = -1.0;
    }
    // The level of this sample's time: level k from (k-1) to k steps after
    // the staircase began. Past the last level, every level was held.
    const int k = 1 + static_cast<int>(std::floor(
                          (t - result_.t_ramp) / params_.step_s + 1e-9));
    if (k > levels) {
      // The staircase is over and the bias goes, on schedule. A
      // displacement still waiting for its confirmation is kept: the last
      // level was not held without one, and the run is no "ceiling".
      if (onset_since_ >= 0.0 || reverse_since_ >= 0.0) {
        const bool along = onset_since_ >= 0.0;
        result_.pending = along ? 1 : -1;
        result_.t_pending = along ? onset_since_ : reverse_since_;
        result_.steps_held = levels - 1;
        end(State::kInconclusive, t);
        return;
      }
      result_.steps_held = levels;
      end(State::kCeiling, t);
      return;
    }
    level_ = k;
  }

  // Whether the twist joint has a wider limit at all (not the probed
  // joint, a joint of the arm, and wider than the others').
  bool twistWide() const {
    return params_.twist_joint >= 0 && params_.twist_joint < kProbeJoints &&
           params_.twist_joint != result_.joint &&
           params_.twist_counts > params_.other_counts;
  }

  // The still posture just taken against the gate's reference.
  bool gateOpen() {
    for (int j = kProbeMatchJointFirst; j <= kProbeMatchJointLast; ++j) {
      const double d = result_.q_still[j] - gate_.q_ref[j];
      if (!std::isfinite(d) || std::fabs(d) > gate_.posture_tol_rad) {
        result_.gate_joint = j;
        result_.gate_diff = d;
        return false;
      }
    }
    const double d = result_.gravity_still_nm - gate_.gravity_ref_nm;
    if (!std::isfinite(d) || std::fabs(d) > gate_.gravity_tol_nm) {
      result_.gate_joint = -1;
      result_.gate_diff = d;
      return false;
    }
    return true;
  }

  void end(State state, double t) {
    result_.state = state;
    result_.t_end = t;
    result_.undetected_nm = result_.steps_held * params_.step_nm;
    level_ = 0;
  }

  Params params_;
  Gate gate_;
  Result result_;
  double gravity_ = std::numeric_limits<double>::quiet_NaN();
  double window_start_ = 0.0;
  // Per joint: the anchor of its counts [rad] and whether it is taken; the
  // still window's band [counts from the anchor] and whether the window
  // began on a finite sample; the still position [half-counts from the
  // anchor].
  std::array<double, kProbeJoints> anchor_{};
  std::array<bool, kProbeJoints> anchored_{};
  std::array<long long, kProbeJoints> lo_{};
  std::array<long long, kProbeJoints> hi_{};
  std::array<bool, kProbeJoints> in_window_{};
  std::array<long long, kProbeJoints> still2_{};
  int level_ = 0;
  int onset_level_ = 0;
  double onset_since_ = -1.0;
  double reverse_since_ = -1.0;
};

inline const char* probeStateName(BreakawayProbe::State state) {
  switch (state) {
    case BreakawayProbe::State::kIdle: return "idle";
    case BreakawayProbe::State::kSettling: return "settling";
    case BreakawayProbe::State::kRamping: return "ramping";
    case BreakawayProbe::State::kOnset: return "onset";
    case BreakawayProbe::State::kCeiling: return "ceiling";
    case BreakawayProbe::State::kNotStill: return "not_still";
    case BreakawayProbe::State::kReverse: return "reverse";
    case BreakawayProbe::State::kOtherMoved: return "other_moved";
    case BreakawayProbe::State::kAborted: return "aborted";
    case BreakawayProbe::State::kInconclusive: return "inconclusive";
    case BreakawayProbe::State::kPostureChanged: return "posture_changed";
  }
  return "unknown";
}

}  // namespace x7::gravity
