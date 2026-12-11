// One CSV row per control cycle, written off the control thread: a
// runner's observer over util::AsyncWriter, for a program of its own on
// the reply-paced 1 kHz loop (or any other loop).
//
// The control thread only formats the row into memory and queues it; the
// writer's thread does the file I/O (a write to a file can wait for tens
// of milliseconds, which at 1 kHz is a stopped run). Create the
// AsyncWriter BEFORE the real-time policy is applied
// (arm::CurrentSession::open), with a queue that holds the whole session
// (arm::replyPaced1kHz().log_capacity_bytes).
//
// Columns, in SI units and canonical joint order (0..7):
//
//   t                  run time of the row's feedback sample [s]
//   feedback_time      its acquisition time on the arm's clock [s]
//   feedback_seq       its sequence number
//   submitted_seq      the sequence of this cycle's command
//   submission_time    its submission time on the arm's clock [s]
//   accepted           1 when the arm accepted it
//   applied_valid      1 when a command had been applied before this
//                      cycle's feedback (the columns below it are 0
//                      otherwise)
//   applied_seq        that command's sequence
//   applied_time       its latest transmission time [s]
//   q0..q7             measured position [rad]
//   dq0..dq7           measured velocity [rad/s]
//   tau0..tau7         measured torque, estimated from the current [Nm]
//   cmd0..cmd7         this cycle's commanded torque [Nm] (the mode's
//                      native quantity in another mode)
//   applied0..applied7 the applied command after the limiter [Nm]
//   flags0..flags7     its per-joint flags (1 clamped, 2 gated)
//
// followed by the program's own columns, if it gives any. This is the
// library's format; x7_float's log (which check_float_log.py reads) has
// its own columns and header lines.
//
// A row that could not be queued (the queue is full, or the file failed)
// is dropped and counted; the run goes on. ok() says whether every row
// was queued, and AsyncWriter::close() whether every one reached the file.
#pragma once

#include <cstdint>
#include <functional>
#include <string>
#include <utility>

#include "rtctrl/arm/runner.hpp"
#include "rtctrl/util/async_writer.hpp"

namespace rtctrl::arm {

class CycleLog : public CycleObserver {
 public:
  // Appends the program's own fields to the row being formatted: each one
  // as ",value" (a leading comma), with AsyncWriter::appendf.
  using Extra = std::function<void(util::AsyncWriter&, double t,
                                   const JointState&, const JointCommand&)>;

  // Queues the header row. `extra_header` names the program's own columns
  // (",name1,name2": a leading comma each), `extra` writes them. `next`
  // (optional) is another observer run after the row is queued; its veto
  // ends the run.
  explicit CycleLog(util::AsyncWriter& log, std::string extra_header = "",
                    Extra extra = {}, CycleObserver* next = nullptr)
      : log_(log), extra_(std::move(extra)), next_(next) {
    log_.append("t,feedback_time,feedback_seq,submitted_seq,"
                "submission_time,accepted,applied_valid,applied_seq,"
                "applied_time");
    static const char* const kGroups[] = {"q",   "dq",      "tau",
                                          "cmd", "applied", "flags"};
    for (const char* group : kGroups) {
      for (int i = 0; i < model::kCanonicalDof; ++i) {
        log_.appendf(",%s%d", group, i);
      }
    }
    log_.append(extra_header.c_str());
    log_.append("\n");
    if (!log_.commitRow()) ++dropped_;
  }

  bool observe(double t, const JointState& state, const CommandSnapshot& cmds,
               const JointCommand& cmd,
               const CommandReceipt& receipt) override {
    const AppliedTargetRecord& applied = cmds.applied;
    log_.appendf("%.6f,%.6f,%llu,%llu,%.6f,%d,%d,%llu,%.6f", t, state.t,
                 static_cast<unsigned long long>(state.seq),
                 static_cast<unsigned long long>(receipt.submitted_seq),
                 receipt.submission_time, receipt.accepted ? 1 : 0,
                 applied.valid ? 1 : 0,
                 static_cast<unsigned long long>(
                     applied.valid ? applied.target_seq : 0),
                 applied.valid ? applied.latest_time : 0.0);
    for (int i = 0; i < model::kCanonicalDof; ++i) {
      log_.appendf(",%.6f", state.q[i]);
    }
    for (int i = 0; i < model::kCanonicalDof; ++i) {
      log_.appendf(",%.6f", state.dq[i]);
    }
    for (int i = 0; i < model::kCanonicalDof; ++i) {
      log_.appendf(",%.6f", state.tau[i]);
    }
    for (int i = 0; i < model::kCanonicalDof; ++i) {
      const double v = cmd.mode == ControlMode::Current
                           ? cmd.tau[i]
                           : cmd.mode == ControlMode::Velocity ? cmd.dq[i]
                                                               : cmd.q[i];
      log_.appendf(",%.6f", v);
    }
    for (int i = 0; i < model::kCanonicalDof; ++i) {
      log_.appendf(",%.6f", applied.valid ? applied.applied[i] : 0.0);
    }
    for (int i = 0; i < model::kCanonicalDof; ++i) {
      log_.appendf(",%d", applied.valid ? static_cast<int>(applied.flags[i])
                                        : 0);
    }
    if (extra_) extra_(log_, t, state, cmd);
    log_.append("\n");
    if (log_.commitRow()) {
      ++rows_;
    } else {
      ++dropped_;
    }
    return next_ == nullptr || next_->observe(t, state, cmds, cmd, receipt);
  }

  // Rows queued (without the header) and rows dropped.
  std::uint64_t rows() const { return rows_; }
  std::uint64_t dropped() const { return dropped_; }
  bool ok() const { return dropped_ == 0; }

 private:
  util::AsyncWriter& log_;
  Extra extra_;
  CycleObserver* next_;
  std::uint64_t rows_ = 0;
  std::uint64_t dropped_ = 0;
};

}  // namespace rtctrl::arm
