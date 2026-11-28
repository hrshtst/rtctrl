// Sim-loop model of missed feedback ticks: wraps an Arm and, at chosen
// cycles, lets one step() advance the inner arm by 1 + n control periods
// with no command in between, as when a reply-paced host misses n
// adapter ticks while the servos keep their last goal. The read after
// such a step shows a time jump of (1 + n) * dt and a sequence that
// advanced by exactly one (a reply-paced arm bumps its sequence once per
// successful read).
//
// A cycle is one step() call, counted from 0. A gap at cycle k shows in
// the readState that follows that step (the runner's cycle k + 1). The
// gaps come either from a fixed schedule or from a seeded generator.
//
// Sequence renumbering: the inner arm must advance its sequence by
// exactly one per step() (SimArm does, and LaggedArm passes it through);
// the wrapper subtracts every extra period it has injected. Everything
// else forwards unchanged: state, command records (their cycle fields
// stay on the inner arm's step count), writes and receipts.
//
// Stacked over a LaggedArm, the command the controller wrote in the gap
// cycle is still in the lag queue during the gap, so the inner sim holds
// the PREVIOUS command for all 1 + n periods: a longer dead time across
// the gap than a loop whose write still lands about 1 ms after its
// sample (the pessimistic side for a sim acceptance).
#pragma once

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <random>
#include <stdexcept>
#include <utility>
#include <vector>

#include "rtctrl/arm/arm.hpp"

namespace x7 {

namespace arm = rtctrl::arm;

// One gap: at step() number `cycle` the inner arm advances 1 +
// extra_periods control periods.
struct ScheduledGap {
  long cycle = 0;         // >= 0, distinct within a schedule
  int extra_periods = 1;  // >= 1
};

// Seeded pseudo-random gaps: each step() carries a gap with probability
// 1 / mean_cycles, with extra_periods uniform in [min_extra, max_extra].
// Both draws use the raw std::mt19937 output (no std:: distribution,
// whose results differ between standard libraries), so a seed gives the
// same gaps everywhere.
struct RandomGaps {
  std::uint32_t seed = 1;
  double mean_cycles = 100.0;  // >= 1: on average one gap per this many
  int min_extra = 1;           // >= 1
  int max_extra = 3;           // >= min_extra
};

class GapArm : public arm::Arm {
 public:
  // A fixed schedule (any order). Throws std::invalid_argument on a
  // negative or repeated cycle or extra_periods < 1.
  GapArm(arm::Arm& inner, std::vector<ScheduledGap> schedule)
      : inner_(inner), schedule_(std::move(schedule)) {
    std::sort(schedule_.begin(), schedule_.end(),
              [](const ScheduledGap& a, const ScheduledGap& b) {
                return a.cycle < b.cycle;
              });
    for (std::size_t i = 0; i < schedule_.size(); ++i) {
      if (schedule_[i].cycle < 0 || schedule_[i].extra_periods < 1 ||
          (i > 0 && schedule_[i].cycle == schedule_[i - 1].cycle)) {
        throw std::invalid_argument("GapArm: invalid gap schedule");
      }
    }
  }

  // Seeded gaps. Throws std::invalid_argument on mean_cycles < 1 (or
  // not finite), min_extra < 1 or max_extra < min_extra.
  GapArm(arm::Arm& inner, RandomGaps random)
      : inner_(inner), random_(true), rng_(random.seed) {
    if (!std::isfinite(random.mean_cycles) || random.mean_cycles < 1.0 ||
        random.min_extra < 1 || random.max_extra < random.min_extra) {
      throw std::invalid_argument("GapArm: invalid random gaps");
    }
    // P(raw < threshold) = threshold / 2^32 = 1 / mean_cycles.
    threshold_ =
        static_cast<std::uint64_t>(4294967296.0 / random.mean_cycles);
    min_extra_ = random.min_extra;
    span_ = static_cast<std::uint64_t>(random.max_extra -
                                       random.min_extra + 1);
  }

  int dof() const override { return inner_.dof(); }
  double dt() const override { return inner_.dt(); }
  bool activate() override { return inner_.activate(); }
  bool deactivate() override { return inner_.deactivate(); }
  bool setMode(arm::ControlMode mode) override {
    return inner_.setMode(mode);
  }

  bool readState(arm::JointState& state,
                 arm::CommandSnapshot* cmds = nullptr) override {
    if (!inner_.readState(state, cmds)) return false;
    state.seq -= seq_offset_;
    return true;
  }

  bool writeCommand(const arm::JointCommand& cmd,
                    arm::CommandReceipt* receipt = nullptr) override {
    return inner_.writeCommand(cmd, receipt);
  }

  bool step() override {
    const int extra = extraAt(cycle_);
    const long cycle = cycle_++;
    if (!inner_.step()) return false;
    for (int k = 0; k < extra; ++k) {
      if (!inner_.step()) return false;
      ++seq_offset_;  // the read after the gap shows one sequence step
    }
    if (extra > 0) injected_.push_back({cycle, extra});
    return true;
  }

  // The gaps completed so far, in cycle order.
  const std::vector<ScheduledGap>& injected() const { return injected_; }
  std::uint64_t gaps() const { return injected_.size(); }
  long cycles() const { return cycle_; }  // step() calls so far

 private:
  // Extra periods for the step() at `cycle` (0: no gap).
  int extraAt(long cycle) {
    if (random_) {
      if (rng_() >= threshold_) return 0;
      return min_extra_ + static_cast<int>(rng_() % span_);
    }
    if (next_ < schedule_.size() && schedule_[next_].cycle == cycle) {
      return schedule_[next_++].extra_periods;
    }
    return 0;
  }

  arm::Arm& inner_;
  std::vector<ScheduledGap> schedule_;
  std::size_t next_ = 0;
  bool random_ = false;
  std::mt19937 rng_;
  std::uint64_t threshold_ = 0;
  int min_extra_ = 1;
  std::uint64_t span_ = 1;
  long cycle_ = 0;
  std::uint64_t seq_offset_ = 0;
  std::vector<ScheduledGap> injected_;
};

}  // namespace x7
