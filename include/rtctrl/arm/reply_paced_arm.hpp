#pragma once

#include <chrono>
#include <cstdint>
#include <vector>

#include "rtctrl/arm/arm.hpp"
#include "rtctrl/dxl/sync_group.hpp"
#include "rtctrl/hw/crane_x7.hpp"

namespace rtctrl::arm {

// The real robot at near 1 kHz: an Arm whose CALLING thread does the bus IO
// itself, through hw::CraneX7's inline cycle IO (no background thread, no
// condition variable, no host timer). Current mode only.
//
// What paces the loop: the bus reply. readState() sends the read request
// and returns when the reply is in; the controller computes; writeCommand()
// sends the limited currents; the caller's next readState() sends the next
// read request straight after. On the arm the USB adapter delivers received
// bytes on its 1 ms tick, so that tick sets the rate (measured 2026-11-28,
// 4 Mbps: 1000.0 Hz). dt() reports the nominal period for statistics and the
// runner's cycle cap only: it is never slept on. A floor (min_period_s)
// between the starts of two reads bounds the rate where nothing else does
// (an emulator answering at once); on the arm it should never bind. The
// cycle path (readState, writeCommand, step) allocates nothing after the
// first cycle; the time from the reply to the next read request must stay
// near 200 us, or the reply misses the next tick and the cycle takes 2 ms
// (Stats shows both parts).
//
// Stop rules (owner-approved limits for the 1 kHz regime): a failed read is
// counted and retried at once, with no write in between, so the servos keep
// the last goal current (the transport's quiet guard spaces the retry).
// readState() gives up (returns false) after max_read_failures consecutive
// failed reads, or when a read fails more than max_feedback_gap_s after the
// last good feedback stamp (before the first good read of an activation:
// after the activation), both on CraneX7's injectable clock; and at once
// when the arm is quiesced or escalated. writeCommand() refuses, sending
// nothing, a command whose feedback is more than max_feedback_gap_s old on
// that clock: a controller stalled that long must not send a command
// computed from stale positions. There is no write retry: a failed or
// refused write makes writeCommand() return false, and arm::run() then ends
// the run (RunEnd::kCommandRejected).
//
// Safety layers stay armed and unchanged: every write goes through the
// shared current limiter (hw::CraneX7::writeCycleCurrents); each successful
// write feeds the host deadman (Options::host_command_timeout_s), which
// step() checks every cycle; the servo-side Bus Watchdog armed by
// activation stops the servos if the bus falls silent; requestQuiesce()
// silences the bus from any thread.
//
// The bounded read busy-polls for the reply, so the caller's thread should
// run under a real-time policy on a dedicated CPU (util/realtime.hpp).
class ReplyPacedArm : public Arm {
 public:
  struct Options {
    // dt(): the adapter tick; statistics and the runner's cycle cap only,
    // never a timer.
    double nominal_period_s = 0.001;
    // Floor between the starts of two reads (bounds the rate when replies
    // return at once, e.g. an emulator); 0 disables. Retries after a failed
    // read do not wait for it.
    double min_period_s = 0.0005;
    // Consecutive failed reads: readState gives up.
    int max_read_failures = 3;
    // No fresh feedback for this long since the last good one: readState
    // gives up, and writeCommand refuses a command computed from it.
    double max_feedback_gap_s = 0.010;
  };

  // Per activation; cheap to maintain, never allocates.
  struct Stats {
    std::uint64_t cycles = 0;          // successful reads
    std::uint64_t full_reads = 0;      // of them, full feedback windows
    std::uint64_t read_failures = 0;   // failed reads (retried or final)
    // The longest run of consecutive failed reads.
    std::uint64_t max_consecutive_read_failures = 0;
    std::uint64_t write_failures = 0;  // writes that returned false
    // Commands refused unsent because their feedback was older than
    // max_feedback_gap_s (not write failures: nothing reached the bus).
    std::uint64_t stale_feedback_refusals = 0;
    std::uint64_t floor_waits = 0;     // read starts the floor delayed
    // The first and the latest successful read's feedback stamp (CraneX7's
    // injectable clock); 0 until the first.
    double first_feedback_time_s = 0.0;
    double last_feedback_time_s = 0.0;
    // Between consecutive successful reads' feedback stamps (CraneX7's
    // injectable clock): the largest, and how many exceeded 1.5 and 5
    // nominal periods (one above 5 counts in both).
    double max_feedback_interval_s = 0.0;
    std::uint64_t intervals_over_1_5_periods = 0;
    std::uint64_t intervals_over_5_periods = 0;
    // Successful read's return to its write's bus_write_start (controller
    // and limiter time), on the steady clock, for writes that reached the
    // bus.
    std::uint64_t reply_to_write_count = 0;
    double max_reply_to_write_s = 0.0;
    double total_reply_to_write_s = 0.0;
    // A write's return to the next readState() call (the caller's work
    // after the write: observer, logging, step), on the steady clock. A
    // floor wait after it is not included (floor_waits counts those).
    double max_write_to_read_s = 0.0;

    double meanReplyToWriteS() const {
      return reply_to_write_count > 0
                 ? total_reply_to_write_s /
                       static_cast<double>(reply_to_write_count)
                 : 0.0;
    }
  };

  // Throws std::invalid_argument for an unusable Options value (periods
  // finite, nominal positive, floor and gap at least zero and positive,
  // at least one read).
  explicit ReplyPacedArm(hw::CraneX7& hw);
  ReplyPacedArm(hw::CraneX7& hw, Options options);

  int dof() const override { return model::kCanonicalDof; }
  double dt() const override { return options_.nominal_period_s; }
  // hw.activate() (true at once when already active: apps activate in
  // position mode, switch with switchToCurrentModeWithPreload, then call
  // this), then hw.beginInlineCycles(). No read of its own: the first
  // readState() reads fresh feedback. Refused with no bus access unless
  // every joint is configured for current mode. A failure or throw after
  // that runs the verified shutdown: hw.deactivate(), and
  // hw.requestQuiesce() when that is unclean or throws.
  bool activate() override;
  bool deactivate() override;
  // Current only, verified against the config; only while deactivated.
  bool setMode(ControlMode mode) override;
  bool readState(JointState& state,
                 CommandSnapshot* cmds = nullptr) override;
  // Current mode only, only when the latest readState() succeeded, and only
  // while that read's feedback is at most max_feedback_gap_s old (on
  // CraneX7's clock): the torque goes through hw::commandCurrentFromTorque
  // and is written against THAT read's feedback. Each call that reaches the
  // hardware is a new target sequence (receipt.submitted_seq), successful
  // or not; a failed write leaves the applied record as it was. A refusal
  // (any condition above) sends nothing and, like every call that does not
  // reach the hardware, takes no sequence and leaves both records as they
  // were.
  bool writeCommand(const JointCommand& cmd,
                    CommandReceipt* receipt = nullptr) override;
  // No waiting: false once escalated or when the deadman expires.
  bool step() override;

  const Options& options() const { return options_; }
  const Stats& stats() const { return stats_; }

 private:
  using Clock = std::chrono::steady_clock;

  void release();  // the verified shutdown of a failed activation

  hw::CraneX7& hw_;
  Options options_;
  Clock::duration min_period_{};
  Stats stats_;
  bool active_ = false;
  // This cycle's feedback (CraneX7::readCycle) and command buffers, sized
  // once so that the cycle path never allocates.
  std::vector<dxl::Feedback> feedback_;
  std::vector<double> amps_;
  hw::CraneX7::WriteOutcome outcome_;
  CommandSnapshot cmds_;
  std::uint64_t target_seq_ = 0;
  // The latest readState() succeeded: feedback_ is this cycle's.
  bool cycle_feedback_ = false;
  // The last good feedback (stamp on CraneX7's clock; activation time
  // before the first) and whether this activation has one.
  bool have_feedback_ = false;
  std::uint64_t feedback_seq_ = 0;
  double feedback_time_ = 0.0;
  int failed_reads_row_ = 0;
  // Steady-clock stamps for the floor and Stats.
  bool have_read_start_ = false;
  Clock::time_point read_start_{};   // the last read attempt's start
  Clock::time_point read_return_{};  // the last successful read's return
  bool wrote_since_read_ = false;
  Clock::time_point write_return_{};
};

}  // namespace rtctrl::arm
