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
// Stop rules (owner-approved limits for the 1 kHz regime). The arm itself
// enforces ONE freshness deadline on CraneX7's injectable clock: fresh
// feedback is stamped at most max_feedback_gap_s after the last good
// feedback stamp (before the first good read of an activation: after
// activate() succeeded). A gap equal to the limit is accepted; a longer
// one stops. readState() gives up (returns false; writeCommand() then has
// no feedback to write against and refuses):
//  * before any transmission, a cycle's first read or a retry, whose
//    earliest moment to leave (now() plus the transport's hold,
//    CraneX7::transmitHoldS: the quiet guard still to run) is already
//    past the deadline: nothing is sent (Stop::kFeedbackGap). Leaving
//    exactly at the deadline is still allowed, as a sample stamped there
//    would be accepted;
//  * after a successful read stamped past the deadline: the sample is
//    refused (Stop::kLateFeedback), though Stats count it, and it does not
//    become the last good feedback, so the deadline stays passed and no
//    later read of this activation is sent;
//  * after max_read_failures consecutive failed reads
//    (Stop::kReadFailures);
//  * at once when the arm is quiesced or escalated.
// A failed read is retried at once, with no write in between, so the
// servos keep the last goal current; the transport's quiet guard spaces
// the retry. writeCommand() refuses, sending nothing, a command whose
// feedback is more than max_feedback_gap_s old: a controller stalled that
// long must not send a command computed from stale positions
// (Stop::kStaleCommand). There is no write retry: a failed or refused
// write makes writeCommand() return false, and arm::run() then ends the
// run (RunEnd::kCommandRejected). These rules do not depend on the runner:
// its interval policy is a second layer, and the first interval it exempts
// (for an arm that starts on cached feedback) is covered here.
//
// The stop latency when no reply comes (a 3 ms read budget and a 2 ms
// guard, as x7_float sets them; times from the last good stamp, the lost
// request leaving just after it): the first read times out at about 3 ms;
// the retry leaves when the guard ends, at about 5 ms, and times out at
// about 8 ms. readState() gives up there, without a third read: the guard
// would hold that request until about 10 ms, past the deadline. The
// release writes the app then sends (deactivate) wait out the same guard
// and leave at about 10 ms. In general the decision comes at most one read
// budget after the deadline: a read that left before it may finish, since
// its reply can still be fresh. The check before a transmission cannot see
// a preemption during the guard's wait; a read it allowed may then leave
// late, and its sample is refused when stamped past the deadline.
// stop() records which rule stopped the arm.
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

  // Why readState(), writeCommand() or step() returned false: the first
  // such condition of this activation, kNone while there is none; reset by
  // activate(), kept by deactivate(). A record, not a gate: after a
  // deadline stop (kFeedbackGap, kLateFeedback, kStaleCommand) every later
  // readState() of the activation gives up as well, since only an accepted
  // sample moves the deadline; after the others a later call is tried as
  // before. describe() names each in a short phrase.
  enum class Stop {
    kNone,
    kNotActive,       // a cycle call while not activated
    kQuiesced,        // the bus is quiesced: no instruction packet
    kEscalated,       // the arm has escalated
    kDeadman,         // step(): the host deadman expired (and escalated)
    kReadFailures,    // max_read_failures failed reads in a row
    kFeedbackGap,     // no read could leave before the feedback deadline
    kLateFeedback,    // a read succeeded, stamped past the deadline
    kNoFeedback,      // writeCommand() without this cycle's feedback
    kNotCurrentMode,  // writeCommand() of a command in another mode
    kStaleCommand,    // writeCommand() after the feedback deadline
    kWriteFailed,     // the goal-current write failed
  };

  // Per activation; cheap to maintain, never allocates.
  struct Stats {
    // Successful reads, a late one (late_feedback_refusals) included.
    std::uint64_t cycles = 0;
    std::uint64_t full_reads = 0;      // of them, full feedback windows
    std::uint64_t read_failures = 0;   // failed reads (retried or final)
    // The longest run of consecutive failed reads.
    std::uint64_t max_consecutive_read_failures = 0;
    std::uint64_t write_failures = 0;  // writes that returned false
    // Commands refused unsent because their feedback was older than
    // max_feedback_gap_s (not write failures: nothing reached the bus).
    std::uint64_t stale_feedback_refusals = 0;
    // Successful reads refused because their stamp came past the feedback
    // deadline (Stop::kLateFeedback); at most one per activation.
    std::uint64_t late_feedback_refusals = 0;
    std::uint64_t floor_waits = 0;     // read starts the floor delayed
    // The first and the latest successful read's feedback stamp (CraneX7's
    // injectable clock), a late one included; 0 until the first.
    double first_feedback_time_s = 0.0;
    double last_feedback_time_s = 0.0;
    // From activate() to the first successful read's stamp (CraneX7's
    // injectable clock), a late one included; 0 until the first.
    double first_feedback_delay_s = 0.0;
    // Between consecutive successful reads' feedback stamps (CraneX7's
    // injectable clock), a late one included: the largest, and how many
    // exceeded 1.5 and 5 nominal periods (one above 5 counts in both).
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
  // readState() reads fresh feedback, within max_feedback_gap_s of this
  // call's success. Refused with no bus access unless every joint is
  // configured for current mode. A failure or throw after that runs the
  // verified shutdown: hw.deactivate(), and hw.requestQuiesce() when that
  // is unclean or throws. Resets Stats and stop().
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
  Stop stop() const { return stop_; }

 private:
  using Clock = std::chrono::steady_clock;

  void release();  // the verified shutdown of a failed activation
  // Records `why` unless a stop is already recorded; returns false.
  bool stopped(Stop why);

  hw::CraneX7& hw_;
  Options options_;
  Clock::duration min_period_{};
  Stats stats_;
  Stop stop_ = Stop::kNone;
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

// A short phrase for a stop, for a console line or a log footer.
const char* describe(ReplyPacedArm::Stop stop);

}  // namespace rtctrl::arm
