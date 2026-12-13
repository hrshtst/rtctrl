// Ctrl-C as a request to stop, for a program that holds an arm under
// torque.
//
// Without a handler SIGINT kills the process at once: nothing deactivates
// the arm, and the stop is left to the servos' Bus Watchdog (the bus goes
// silent, each servo halts within its 100 ms interval). With a StopSignal
// alive, the first SIGINT or SIGTERM only sets a flag; the control loop
// reads it (arm::SignalStopObserver ends the run), and the program's
// verified shutdown then releases the arm and reports the result.
//
// A second signal, of either kind, restores that signal's default action
// and raises it again: a program that no longer reads the flag can still be killed
// from the keyboard, and the Bus Watchdog is then the stop, as before.
//
// The handler only stores to a sig_atomic_t; it is installed with
// SA_RESTART. The control thread of a reply-paced loop sleeps with
// std::this_thread::sleep_until (restarted after a signal) and reads the
// bus without blocking, so a handler running on it costs that cycle a few
// microseconds at most. One StopSignal per process at a time.
#pragma once

#include <signal.h>

#include <csignal>

namespace rtctrl::util {

namespace detail {
inline volatile std::sig_atomic_t g_stop_signal = 0;

extern "C" inline void rtctrlStopSignalHandler(int sig) {
  if (g_stop_signal != 0) {
    // the second one: back to the default action, taken now
    ::signal(sig, SIG_DFL);
    ::raise(sig);
    return;
  }
  g_stop_signal = sig;
}
}  // namespace detail

class StopSignal {
 public:
  // Installs the handler for SIGINT and SIGTERM and clears the flag.
  StopSignal() {
    detail::g_stop_signal = 0;
    struct sigaction action {};
    action.sa_handler = detail::rtctrlStopSignalHandler;
    sigemptyset(&action.sa_mask);
    action.sa_flags = SA_RESTART;
    installed_int_ = ::sigaction(SIGINT, &action, &old_int_) == 0;
    installed_term_ = ::sigaction(SIGTERM, &action, &old_term_) == 0;
  }
  StopSignal(const StopSignal&) = delete;
  StopSignal& operator=(const StopSignal&) = delete;
  // Restores the actions that were in force before.
  ~StopSignal() {
    if (installed_int_) ::sigaction(SIGINT, &old_int_, nullptr);
    if (installed_term_) ::sigaction(SIGTERM, &old_term_, nullptr);
  }

  // Both handlers are in place.
  bool installed() const { return installed_int_ && installed_term_; }

  // A stop was requested (safe from any thread, no system call).
  static bool requested() { return detail::g_stop_signal != 0; }
  // The signal that requested it (SIGINT, SIGTERM), or 0.
  static int signal() { return static_cast<int>(detail::g_stop_signal); }
  // Forgets a request (between two runs of one program).
  static void clear() { detail::g_stop_signal = 0; }

 private:
  struct sigaction old_int_ {};
  struct sigaction old_term_ {};
  bool installed_int_ = false;
  bool installed_term_ = false;
};

}  // namespace rtctrl::util
