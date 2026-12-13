#pragma once

#include <cmath>
#include <cstdint>
#include <deque>
#include <stdexcept>

#include "rtctrl/arm/arm.hpp"

namespace rtctrl::arm {

// Reusable sim-loop lag model (extracted from x7_track_sim): wraps an
// ideal Arm with the real control loop's command pipeline latency,
// position readout quantized to the encoder LSB, and a servo-style
// velocity estimate (first-order lag + one-LSB quantization) in
// state.dq.
//
// Three startup semantics, all pinned by tests/unit/lagged_arm_test.cpp:
//  * legacy (default; the x7_track_sim behavior): the FIRST command
//    passes through immediately AND becomes the pending command, so it
//    is applied twice; every later command is applied one cycle after
//    acceptance.
//  * preloaded (first_passthrough = false; the EFL study's
//    preregistered rule): the queue begins FULL of `delay_cycles`
//    zero-current commands, so the command accepted at cycle k is
//    applied at cycle k + delay_cycles from the first cycle on
//    (docs/records/history.md (EFL frozen specification), preregistered constants).
//  * hold-preloaded (first_passthrough = false and hold_preload = true;
//    the follower's servo-like simulation, any mode): the queue begins
//    with `delay_cycles` (>= 0) HOLD slots instead (counted, not stored).
//    A hold slot reaching the actuator writes nothing, so the inner arm
//    keeps its activation goal (SimArm's position modes hold the
//    activated posture) and the command records stay as they were
//    (invalid before the first application); the command accepted at
//    cycle k is applied at cycle k + delay_cycles, and delay_cycles = 0
//    passes every command through.

struct LaggedArmOptions {
  int delay_cycles = 1;           // pipeline depth (>= 1)
  bool first_passthrough = true;  // legacy startup; false = zero-preload
  bool exact_velocity = false;    // pass state.dq through unfiltered
  bool quantize_pos = true;       // round positions to the encoder LSB
  // Hold slots instead of zero-current commands in the preloaded queue
  // (requires first_passthrough = false; delay_cycles >= 0).
  bool hold_preload = false;
  // Encoder flicker: each position reading is one count high with this
  // probability, independently per joint and per reading (0 = none). At
  // 0.5 a resting joint's reading changes about 500 times per second at
  // 1 kHz, the upper end of what the wrist showed on the arm on
  // 2026-11-30 (100 to 500 changes per second, with a zero command).
  // Needs quantize_pos.
  double pos_flicker = 0.0;
  std::uint32_t flicker_seed = 20261130;
};

struct LaggedArm : Arm {
  static constexpr double kVelLsb = 0.229 * 2.0 * M_PI / 60.0;  // [rad/s]
  static constexpr double kPosLsb = 2.0 * M_PI / 4096.0;        // [rad]

  LaggedArm(Arm& inner, double vel_tau, LaggedArmOptions options = {})
      : inner_(inner),
        vel_tau_(vel_tau),
        opt_(options),
        flicker_state_(options.flicker_seed != 0 ? options.flicker_seed : 1) {
    if (opt_.hold_preload) {
      if (opt_.first_passthrough || opt_.delay_cycles < 0) {
        throw std::invalid_argument(
            "LaggedArm: hold_preload needs first_passthrough = false and "
            "delay_cycles >= 0");
      }
      holds_left_ = opt_.delay_cycles;
      return;
    }
    if (!opt_.first_passthrough) {
      JointCommand zero;
      zero.mode = ControlMode::Current;
      for (int k = 0; k < opt_.delay_cycles; ++k) {
        pending_.push_back({zero, 0});  // preload seq 0: never accepted
      }
    }
  }

  int dof() const override { return inner_.dof(); }
  double dt() const override { return inner_.dt(); }
  bool activate() override { return inner_.activate(); }
  bool deactivate() override { return inner_.deactivate(); }
  bool setMode(ControlMode mode) override { return inner_.setMode(mode); }

  bool readState(JointState& state,
                 CommandSnapshot* cmds = nullptr) override {
    if (!inner_.readState(state)) return false;
    last_time_ = state.t;
    const double alpha = dt() / (vel_tau_ + dt());
    for (int i = 0; i < model::kCanonicalDof; ++i) {
      if (!opt_.exact_velocity) {
        dq_filt_[i] +=
            alpha * (zVecElemNC(state.dq.get(), i) - dq_filt_[i]);
        zVecElemNC(state.dq.get(), i) =
            std::round(dq_filt_[i] / kVelLsb) * kVelLsb;
      }
      if (opt_.quantize_pos) {
        double counts = std::round(zVecElemNC(state.q.get(), i) / kPosLsb);
        if (opt_.pos_flicker > 0.0 && flickerDraw() < opt_.pos_flicker) {
          counts += 1.0;
        }
        zVecElemNC(state.q.get(), i) = counts * kPosLsb;
      }
    }
    // The wrapper owns the command records: its lag makes application
    // ASYNCHRONOUS, so the inner sim's synchronous records would
    // misattribute the current request to the previous command's
    // sequence.
    if (cmds != nullptr) {
      cmds->applied = applied_rec_;
      cmds->last_attempt = attempt_rec_;
    }
    return true;
  }

  bool writeCommand(const JointCommand& cmd,
                    CommandReceipt* receipt = nullptr) override {
    if (opt_.hold_preload) return writeAfterHold(cmd, receipt);
    const std::uint64_t this_seq = ++wrapper_seq_;
    const double now = last_time_;
    bool ok = true;
    if (opt_.first_passthrough && !primed_) {
      // first cycle passes through, as activation snaps
      primed_ = true;
      ok = inner_.writeCommand(cmd);
      if (ok) adoptInnerRecords(this_seq, now);
      pending_.clear();
    } else {
      // the queue front (accepted delay_cycles ago) reaches the
      // actuator now — ITS sequence becomes the applied sequence
      ok = inner_.writeCommand(pending_.front().cmd);
      if (ok) adoptInnerRecords(pending_.front().seq, now);
      pending_.pop_front();
    }
    pending_.push_back({cmd, this_seq});
    if (receipt != nullptr) *receipt = {ok, this_seq, now};
    return ok;
  }

  bool step() override { return inner_.step(); }

 private:
  struct Pending {
    JointCommand cmd;
    std::uint64_t seq;
  };

  // Uniform in [0, 1): xorshift32, deterministic per seed.
  double flickerDraw() {
    flicker_state_ ^= flicker_state_ << 13;
    flicker_state_ ^= flicker_state_ >> 17;
    flicker_state_ ^= flicker_state_ << 5;
    return flicker_state_ / 4294967296.0;
  }

  // The hold-preloaded pipeline. The first delay_cycles calls meet the
  // hold slots: their commands only join the queue and nothing is
  // written. Afterwards this command joins the queue first, so the front
  // is the command accepted delay_cycles calls ago (this one when
  // delay_cycles = 0). Between calls the queue holds at most
  // delay_cycles commands.
  bool writeAfterHold(const JointCommand& cmd,
                      CommandReceipt* receipt) {
    const std::uint64_t this_seq = ++wrapper_seq_;
    const double now = last_time_;
    bool ok = true;
    pending_.push_back({cmd, this_seq});
    if (holds_left_ > 0) {
      --holds_left_;
    } else {
      ok = inner_.writeCommand(pending_.front().cmd);
      if (ok) adoptInnerRecords(pending_.front().seq, now);
      pending_.pop_front();
    }
    if (receipt != nullptr) *receipt = {ok, this_seq, now};
    return ok;
  }

  // Take the inner sim's freshly synthesized records (they carry the
  // clamp truth) but stamp them with the WRAPPER's sequence.
  void adoptInnerRecords(std::uint64_t wrapper_seq, double now) {
    JointState dummy;
    CommandSnapshot snap;
    inner_.readState(dummy, &snap);
    applied_rec_ = snap.applied;
    applied_rec_.target_seq = wrapper_seq;
    applied_rec_.first_time = applied_rec_.latest_time = now;
    attempt_rec_ = snap.last_attempt;
    attempt_rec_.target_seq = wrapper_seq;
    attempt_rec_.time = now;
  }

  Arm& inner_;
  double vel_tau_;
  LaggedArmOptions opt_;
  std::deque<Pending> pending_;
  int holds_left_ = 0;  // hold-preload slots not yet reached
  std::uint64_t wrapper_seq_ = 0;
  bool primed_ = false;
  double last_time_ = 0.0;
  AppliedTargetRecord applied_rec_;
  WriteAttemptRecord attempt_rec_;
  double dq_filt_[model::kCanonicalDof] = {};
  std::uint32_t flicker_state_;
};

}  // namespace rtctrl::arm
