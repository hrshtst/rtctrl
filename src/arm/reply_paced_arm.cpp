#include "rtctrl/arm/reply_paced_arm.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <thread>

#include "rtctrl/dxl/conversions.hpp"
#include "rtctrl/hw/command_current.hpp"
#include "rtctrl/hw/reply_pacing.hpp"

namespace rtctrl::arm {

using model::kCanonicalDof;

namespace {

ReplyPacedArm::Options checked(const ReplyPacedArm::Options& o) {
  if (!std::isfinite(o.nominal_period_s) || o.nominal_period_s <= 0.0) {
    throw std::invalid_argument(
        "ReplyPacedArm: the nominal period must be finite and positive");
  }
  if (!std::isfinite(o.min_period_s) || o.min_period_s < 0.0) {
    throw std::invalid_argument(
        "ReplyPacedArm: the floor must be finite and at least zero");
  }
  if (o.max_read_failures < 1) {
    throw std::invalid_argument(
        "ReplyPacedArm: at least one read must be allowed to fail");
  }
  if (!std::isfinite(o.max_feedback_gap_s) || o.max_feedback_gap_s <= 0.0) {
    throw std::invalid_argument(
        "ReplyPacedArm: the feedback gap must be finite and positive");
  }
  return o;
}

}  // namespace

const char* describe(ReplyPacedArm::Stop stop) {
  using Stop = ReplyPacedArm::Stop;
  switch (stop) {
    case Stop::kNone: return "none";
    case Stop::kNotActive: return "arm not active";
    case Stop::kQuiesced: return "bus quiesced";
    case Stop::kEscalated: return "escalated";
    case Stop::kDeadman: return "host deadman expired";
    case Stop::kReadFailures: return "consecutive feedback reads failed";
    case Stop::kFeedbackGap: return "no feedback read within the gap";
    case Stop::kLateFeedback: return "feedback came after the gap";
    case Stop::kNoFeedback: return "command without this cycle's feedback";
    case Stop::kNotCurrentMode: return "command not in current mode";
    case Stop::kStaleCommand: return "command from feedback older than the gap";
    case Stop::kWriteFailed: return "goal-current write failed";
  }
  return "unknown";
}

ReplyPacedArm::ReplyPacedArm(hw::CraneX7& hw)
    : ReplyPacedArm(hw, Options()) {}

ReplyPacedArm::ReplyPacedArm(hw::CraneX7& hw, Options options)
    : hw_(hw),
      options_(checked(options)),
      min_period_(std::chrono::duration_cast<Clock::duration>(
          std::chrono::duration<double>(options_.min_period_s))),
      amps_(kCanonicalDof, 0.0) {
  feedback_.reserve(kCanonicalDof);
  outcome_.values.reserve(kCanonicalDof);
  outcome_.flags.reserve(kCanonicalDof);
}

void ReplyPacedArm::release() {
  // Never leave a torqued arm behind a failure, and VERIFY: an unclean (or
  // throwing) deactivation quiesces the bus, so the armed servo Bus
  // Watchdogs halt the arm (as RealArm::activate).
  try {
    if (!hw_.deactivate()) hw_.requestQuiesce();
  } catch (...) {
    hw_.requestQuiesce();
  }
}

bool ReplyPacedArm::stopped(Stop why) {
  if (stop_ == Stop::kNone) stop_ = why;
  return false;
}

bool ReplyPacedArm::activate() {
  stop_ = Stop::kNone;
  active_ = false;
  cycle_feedback_ = false;
  have_feedback_ = false;
  feedback_seq_ = 0;
  feedback_time_ = 0.0;
  failed_reads_row_ = 0;
  have_read_start_ = false;
  wrote_since_read_ = false;
  target_seq_ = 0;
  cmds_ = CommandSnapshot{};
  stats_ = Stats{};
  // Option-level refusal, before any bus access: nothing to release.
  for (const auto& joint : hw_.config().joints) {
    if (joint.operating_mode != static_cast<std::uint8_t>(
                                    ControlMode::Current)) {
      return false;
    }
  }
  // hw.activate() turns torque on, and the apps' shutdown guards exist only
  // once this has returned: a failure or throw after it must perform the
  // verified shutdown here.
  try {
    if (!hw_.activate()) return false;  // its own rollback released it
    if (!hw_.beginInlineCycles()) {
      release();
      return false;
    }
    // The feedback-gap rule measures from here until the first good read.
    feedback_time_ = hw_.now();
    active_ = true;
    return true;
  } catch (...) {
    release();
    return false;
  }
}

bool ReplyPacedArm::deactivate() {
  active_ = false;
  cycle_feedback_ = false;
  have_feedback_ = false;
  return hw_.deactivate();
}

bool ReplyPacedArm::setMode(ControlMode mode) {
  if (hw_.activated()) return false;
  if (mode != ControlMode::Current) return false;
  // The group's operating mode comes from the deployment config; this only
  // verifies it.
  for (const auto& joint : hw_.config().joints) {
    if (joint.operating_mode != static_cast<std::uint8_t>(mode)) return false;
  }
  return true;
}

bool ReplyPacedArm::readState(JointState& state, CommandSnapshot* cmds) {
  const Clock::time_point entered = Clock::now();
  // Until this read succeeds there is no feedback for this cycle's write.
  cycle_feedback_ = false;
  if (hw_.quiesced()) return stopped(Stop::kQuiesced);
  if (hw_.escalated()) return stopped(Stop::kEscalated);
  if (!active_ || !hw_.activated()) return stopped(Stop::kNotActive);
  if (wrote_since_read_) {
    stats_.max_write_to_read_s = std::max(
        stats_.max_write_to_read_s,
        std::chrono::duration<double>(entered - write_return_).count());
  }
  // The floor between two read starts, when it binds (an emulator answering
  // at once). No write gap: the read request follows the write directly.
  if (have_read_start_ && min_period_ > Clock::duration::zero()) {
    const hw::ReplyPacedStart next = hw::nextReplyPacedStart(
        read_start_, wrote_since_read_ ? write_return_ : read_start_,
        Clock::duration::zero(), min_period_, entered);
    if (next.floor_wait) ++stats_.floor_waits;
    if (next.wait) std::this_thread::sleep_until(next.start);
  }
  wrote_since_read_ = false;

  hw::CraneX7::CycleRead read;
  for (;;) {
    // Once quiesced or escalated, no further instruction packet.
    if (hw_.quiesced()) return stopped(Stop::kQuiesced);
    if (hw_.escalated()) return stopped(Stop::kEscalated);
    // The freshness deadline, before every transmission: a read that
    // cannot leave by then (the transport's quiet guard included) cannot
    // bring fresh feedback, and would only feed the servos' Bus Watchdog.
    // The hold is a duration, added to CraneX7's injectable clock.
    if (hw_.now() + hw_.transmitHoldS() - feedback_time_ >
        options_.max_feedback_gap_s) {
      return stopped(Stop::kFeedbackGap);
    }
    read_start_ = Clock::now();
    have_read_start_ = true;
    read = hw_.readCycle(feedback_);
    if (read.ok) break;
    ++stats_.read_failures;
    ++failed_reads_row_;
    stats_.max_consecutive_read_failures =
        std::max(stats_.max_consecutive_read_failures,
                 static_cast<std::uint64_t>(failed_reads_row_));
    if (failed_reads_row_ >= options_.max_read_failures) {
      return stopped(Stop::kReadFailures);
    }
    // Retried at once with no write in between: the servos keep the last
    // goal current, and the transport's quiet guard spaces the retry.
  }
  read_return_ = Clock::now();
  if (feedback_.size() != static_cast<std::size_t>(kCanonicalDof)) {
    // Unreachable with a validated Config, which has the canonical joints.
    return stopped(Stop::kReadFailures);
  }
  failed_reads_row_ = 0;
  ++stats_.cycles;
  if (read.full) ++stats_.full_reads;
  // From the last good stamp, or from the activation before the first.
  const double gap = read.time - feedback_time_;
  if (stats_.cycles == 1) {
    stats_.first_feedback_time_s = read.time;
    stats_.first_feedback_delay_s = gap;
  }
  stats_.last_feedback_time_s = read.time;
  if (have_feedback_) {
    stats_.max_feedback_interval_s =
        std::max(stats_.max_feedback_interval_s, gap);
    if (gap > 1.5 * options_.nominal_period_s) {
      ++stats_.intervals_over_1_5_periods;
    }
    if (gap > 5.0 * options_.nominal_period_s) {
      ++stats_.intervals_over_5_periods;
    }
  }
  // The freshness deadline, after a successful read: a sample stamped past
  // it is refused (no feedback for this cycle, so no write), and it is not
  // the last good feedback, so the deadline stays passed.
  if (gap > options_.max_feedback_gap_s) {
    ++stats_.late_feedback_refusals;
    return stopped(Stop::kLateFeedback);
  }
  cycle_feedback_ = true;
  have_feedback_ = true;
  feedback_seq_ = read.seq;
  feedback_time_ = read.time;

  const auto& joints = hw_.config().joints;
  for (int i = 0; i < kCanonicalDof; ++i) {
    zVecElemNC(state.q.get(), i) = feedback_[i].position;
    zVecElemNC(state.dq.get(), i) = feedback_[i].velocity;
    zVecElemNC(state.tau.get(), i) =
        feedback_[i].current * dxl::torqueConstant(joints[i].model_number);
  }
  // Absolute acquisition stamp on CraneX7's injectable clock: the runner
  // owns the time origin (types.hpp).
  state.t = read.time;
  state.seq = read.seq;
  if (cmds != nullptr) *cmds = cmds_;
  return true;
}

bool ReplyPacedArm::writeCommand(const JointCommand& cmd,
                                 CommandReceipt* receipt) {
  if (receipt != nullptr) *receipt = {};
  if (!active_) return stopped(Stop::kNotActive);
  if (!cycle_feedback_) return stopped(Stop::kNoFeedback);
  if (cmd.mode != ControlMode::Current) {
    return stopped(Stop::kNotCurrentMode);
  }
  // The feedback-gap rule on the command: positions older than the gap
  // (a controller stalled that long) are not written against. Refused
  // before the bus, so, like the refusals above, no sequence and no record.
  if (hw_.now() - feedback_time_ > options_.max_feedback_gap_s) {
    ++stats_.stale_feedback_refusals;
    return stopped(Stop::kStaleCommand);
  }
  const auto& joints = hw_.config().joints;
  for (int i = 0; i < kCanonicalDof; ++i) {
    // torque command -> current through THE shared calibrated boundary
    // (scale applied exactly once; see rtctrl/hw/command_current.hpp)
    amps_[i] = hw::commandCurrentFromTorque(joints[i],
                                            zVecElemNC(cmd.tau.get(), i));
  }
  outcome_.bus_write_start = {};
  const bool ok = hw_.writeCycleCurrents(amps_, feedback_, &outcome_);
  write_return_ = Clock::now();
  wrote_since_read_ = true;
  const double time = hw_.now();
  if (outcome_.bus_write_start != Clock::time_point{}) {
    const double d =
        std::chrono::duration<double>(outcome_.bus_write_start - read_return_)
            .count();
    ++stats_.reply_to_write_count;
    stats_.max_reply_to_write_s = std::max(stats_.max_reply_to_write_s, d);
    stats_.total_reply_to_write_s += d;
  }
  // The records the background thread keeps, with the same meaning: every
  // attempt lands in last_attempt; only a success touches the applied
  // record. Each write is a new target, so its first and latest
  // application coincide.
  ++target_seq_;
  cmds_.last_attempt = {true, target_seq_, time, ok};
  if (ok) {
    auto& rec = cmds_.applied;
    rec.valid = true;
    rec.target_seq = target_seq_;
    rec.source_feedback_seq = feedback_seq_;
    rec.source_feedback_time = feedback_time_;
    rec.first_cycle = rec.latest_cycle = stats_.cycles;
    rec.first_time = rec.latest_time = time;
    rec.mode = static_cast<std::uint8_t>(ControlMode::Current);
    for (std::size_t i = 0; i < outcome_.values.size() &&
                            i < static_cast<std::size_t>(kCanonicalDof);
         ++i) {
      // the post-limit current in Nm, as the thread records it
      rec.applied[i] = outcome_.values[i] *
                       dxl::torqueConstant(joints[i].model_number);
      rec.effort_limit[i] = 0.0;
      rec.flags[i] = outcome_.flags[i];
    }
  } else {
    ++stats_.write_failures;
    // The writer refuses once quiesced or escalated: say so rather than
    // blame the bus.
    (void)stopped(hw_.quiesced()    ? Stop::kQuiesced
                  : hw_.escalated() ? Stop::kEscalated
                                    : Stop::kWriteFailed);
  }
  if (receipt != nullptr) *receipt = {ok, target_seq_, time};
  return ok;
}

bool ReplyPacedArm::step() {
  if (hw_.escalated()) return stopped(Stop::kEscalated);
  if (!hw_.checkDeadman()) return stopped(Stop::kDeadman);
  return true;
}

}  // namespace rtctrl::arm
