// A runner's observer that ends the run when the process was asked to stop
// (util::StopSignal: Ctrl-C or SIGTERM), so that the program's verified
// shutdown releases the arm instead of the process dying with torque on.
// The run ends as RunEnd::kObserverVeto; stopRequested() tells it apart
// from another observer's veto.
//
// `next` (optional) is another observer run in every cycle (a motion stop,
// a log); it also sees the cycle in which the request is noticed, and its
// own veto ends the run as well.
#pragma once

#include "rtctrl/arm/runner.hpp"
#include "rtctrl/util/stop_signal.hpp"

namespace rtctrl::arm {

class SignalStopObserver : public CycleObserver {
 public:
  explicit SignalStopObserver(CycleObserver* next = nullptr) : next_(next) {}

  bool observe(double t, const JointState& state, const CommandSnapshot& cmds,
               const JointCommand& cmd,
               const CommandReceipt& receipt) override {
    if (!stop_requested_ && util::StopSignal::requested()) {
      stop_requested_ = true;
      t_stop_ = t;
    }
    const bool next_ok =
        next_ == nullptr || next_->observe(t, state, cmds, cmd, receipt);
    return !stop_requested_ && next_ok;
  }

  // The request was seen, and at which run time.
  bool stopRequested() const { return stop_requested_; }
  double stopTime() const { return t_stop_; }

 private:
  CycleObserver* next_;
  bool stop_requested_ = false;
  double t_stop_ = 0.0;
};

}  // namespace rtctrl::arm
