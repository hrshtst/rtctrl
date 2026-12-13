// x7_pd's breakaway probe in both directions within ONE launch: pure logic
// over BreakawayProbe, unit tested and run by the sim acceptance.
//
// Why. The first probe sitting (2026-12-01) could not compare the two
// directions: after a run the arm goes limp, and the operator cannot bring
// it back to the same posture by hand (the closest two runs differed by
// 9.8 degrees on a joint). Here the arm never goes limp between the two
// staircases: it keeps floating on its gravity term, so the second
// direction starts from where the first one left the joint.
//
// What it does (reviewer, 2026-12-01):
//   * leg 1 is a BreakawayProbe in the first direction, exactly as a
//     one-direction run;
//   * when leg 1 ended with a completed observation (a detection, or none
//     detected through the ceiling), leg 2 starts in the same sample, in
//     the opposite direction, as a BreakawayProbe of its own: a FRESH still
//     window (its own still position, its own deadline counted from leg 1's
//     end), and a posture gate against leg 1's still posture and gravity
//     term (BreakawayProbe::Gate: the tolerances fixed for combining two
//     runs). A leg 2 whose posture is not leg 1's ends as posture_changed
//     with no bias;
//   * every other end of leg 1 (not still, reverse, another joint moved,
//     abort, inconclusive) ends the sequence: there is no leg 2;
//   * abort() ends the leg that is running, and with it the sequence (the
//     caller's reasons: the current limiter, the motion stop).
//
// What a pair is, and is not. Each leg reports what a one-direction run
// reports: the first commanded bias at which a sustained displacement was
// detected under this dwell and threshold. Two such levels at one posture
// are still not a friction and a gravity error by themselves: leg 2 starts
// from a joint that leg 1 may have moved (leg 1's excursion, and the side
// leg 2's still position was approached from, are part of the record), and
// which direction goes first is to be alternated across launches.
#pragma once

#include <limits>

#include "gravity/breakaway_probe.hpp"

namespace x7::gravity {

class BreakawaySequence {
 public:
  using State = BreakawayProbe::State;

  BreakawaySequence() = default;
  // legs: 1 (one direction, exactly a BreakawayProbe) or 2; anything else
  // is 1.
  BreakawaySequence(const BreakawayProbe::Params& params, int legs)
      : params_(params), legs_(legs == 2 ? 2 : 1), first_(params) {}

  int legs() const { return legs_; }

  // Starts leg 1 on canonical joint `joint` in direction `first_sign` (+1
  // or -1). Once, as BreakawayProbe::start.
  void start(double t, int joint, int first_sign, const double* q) {
    first_.start(t, joint, first_sign, q);
  }

  // One feedback sample: the bias for the probed joint [Nm, signed], to be
  // applied from the next command on. gravity_nm is the probed joint's
  // gravity term for this sample (leg 2's gate needs it).
  double update(double t, const double* q, double gravity_nm) {
    // What leg() and probe() report changes one sample after leg 2 started:
    // the sample that ended leg 1 is leg 1's.
    if (second_started_) reported_leg_ = 2;
    if (!second_started_) {
      const bool was_running = first_.running();
      const double bias = first_.update(t, q, gravity_nm);
      if (was_running && first_.finished() && legs_ == 2 &&
          (first_.state() == State::kOnset ||
           first_.state() == State::kCeiling)) {
        // Leg 1's bias is gone with this sample (bias is 0 here); leg 2
        // settles from this same sample on.
        const BreakawayProbe::Result& r = first_.result();
        BreakawayProbe::Gate gate;
        gate.enabled = true;
        gate.q_ref = r.q_still;
        gate.gravity_ref_nm = r.gravity_still_nm;
        second_ = BreakawayProbe(params_);
        second_.setGate(gate);
        second_.start(t, r.joint, -r.sign, q);
        second_started_ = true;
      }
      return bias;
    }
    // Leg 1's aftermath (its travel after the end) is leg 1's until leg 2
    // applies a bias of its own: as long as leg 2's staircase has not
    // begun, also after a leg 2 that ended without one (not still, another
    // posture, or the caller's abort while it settled: the motion stop's
    // tripping sample is then leg 1's travel, review finding 3 again). The
    // sample that begins leg 2's staircase is still taken (leg 2's first
    // bias goes out with the next command).
    if (second_.result().t_ramp < 0.0) {
      (void)first_.update(t, q, gravity_nm);
    }
    return second_.update(t, q, gravity_nm);
  }

  // The caller's end of the leg that is running (not a measurement); the
  // sequence ends with it. Nothing when no leg is running.
  void abort(double t) {
    if (second_started_) {
      second_.abort(t);
    } else {
      first_.abort(t);
    }
  }

  // The leg the last update() reports: 0 before start(), then 1, and 2
  // from the sample after the one that ended leg 1 with a leg 2 to follow.
  int leg() const {
    if (first_.state() == State::kIdle) return 0;
    return reported_leg_;
  }
  // Whether leg 2 was started (it exists from the sample that ended leg 1).
  bool secondStarted() const { return second_started_; }
  const BreakawayProbe& first() const { return first_; }
  // Leg 2: idle until it was started.
  const BreakawayProbe& second() const { return second_; }
  // The probe of leg().
  const BreakawayProbe& current() const {
    return reported_leg_ == 2 ? second_ : first_;
  }

  // The reported leg's state, level and the bias the last update() decided.
  State state() const { return current().state(); }
  int level() const { return current().level(); }
  double bias() const {
    return second_started_ ? second_.bias() : first_.bias();
  }
  // A leg is settling or ramping.
  bool running() const {
    return second_started_ ? second_.running() : first_.running();
  }
  // Started, and no leg is running nor will one start.
  bool finished() const {
    if (first_.state() == State::kIdle) return false;
    return !running();
  }

  // Leg 1's excursion as leg 2 found it: leg 2's still position of the
  // probed joint minus leg 1's [rad]; NaN before leg 2 took a still
  // position (its still window never completed).
  double excursion() const {
    const BreakawayProbe::Result& a = first_.result();
    const BreakawayProbe::Result& b = second_.result();
    const bool has_still = b.t_ramp >= 0.0 ||
                           b.state == State::kPostureChanged;
    if (!second_started_ || !has_still) {
      return std::numeric_limits<double>::quiet_NaN();
    }
    return b.q_still[a.joint] - a.q_still[a.joint];
  }

 private:
  BreakawayProbe::Params params_;
  int legs_ = 1;
  BreakawayProbe first_;
  BreakawayProbe second_;
  bool second_started_ = false;
  int reported_leg_ = 1;
};

}  // namespace x7::gravity
