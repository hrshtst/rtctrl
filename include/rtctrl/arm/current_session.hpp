// A hardware session in current (torque) mode, from the config file to the
// verified shutdown: the start and stop that x7_float and x7_pd perform,
// as one class a program of its own can use.
//
// The ORDER of the steps is fixed, because the order is what makes the
// start safe; the values of each step are options.
//
//   open()   1. load the config and compare its command torque scale with
//               the one the program states (TorqueScale); refuse otherwise
//            2. apply the real-time policy to the calling thread (if any)
//            3. open the port and the CraneX7 in POSITION mode, and
//               register the hook that closes the port when the host
//               deadman escalates (bus silence makes the servo Bus
//               Watchdogs halt the arm)
//   hold()   4. activate in position mode: the servos hold the arm
//            5. from here on a verified shutdown guards every exit
//            6. read the held posture; refuse within the buffer of a soft
//               limit (and release the arm)
//   enterCurrentMode()
//            7. switch to current mode in place, every joint carrying a
//               preload current (the gravity current at the held posture
//               unless the program gives its own): the arm does not drop
//   ... the program runs its loop ...
//   shutdown()
//            8. deactivate and CHECK it; if any stop write is unconfirmed,
//               silence the bus so that the armed servo watchdogs halt the
//               joints, and say so. Idempotent; the destructor runs it.
//
// Two rules the caller keeps:
//   * THREADS. Every other thread of the process (a log's
//     util::AsyncWriter above all) is created BEFORE open() when a
//     real-time policy is set: a thread created after it would inherit
//     SCHED_FIFO and the CPU pin and starve behind a busy control loop.
//     open() is called on the control thread.
//   * BUS SILENCE. Nothing talks to the bus between hold() and the switch,
//     and on the reply-paced loop no thread retransmits the preload after
//     it. The servos' Bus Watchdog (100 ms) halts them once no packet
//     arrives, and a halted servo REFUSES goal writes: a switch after a
//     longer silence would carry a preload the servos drop, and the arm
//     would fall under a loop that looks healthy. So:
//       - everything slow comes BEFORE hold(): the model, the controller,
//         the observers, the operator's instructions (printed and
//         flushed), any prompt;
//       - between hold() and enterCurrentMode() only the preload is
//         computed; enterCurrentMode() refuses (kHoldSilence) when more
//         than kHoldSilenceShare of the watchdog time has passed since the
//         activation;
//       - between the switch's return and the first cycle do nothing that
//         can wait (no output, no file I/O). runReplyPaced() below keeps
//         this rule.
//
// deactivate() is not an emergency stop: a hardware session requires an
// independent actuator-power cutoff within reach (docs/hardware/bringup.md).
#pragma once

#include <chrono>
#include <functional>
#include <memory>
#include <optional>
#include <string>
#include <vector>

#include "rtctrl/arm/current_start.hpp"
#include "rtctrl/arm/reply_paced_1khz.hpp"
#include "rtctrl/arm/reply_paced_arm.hpp"
#include "rtctrl/arm/runner.hpp"
#include "rtctrl/dxl/port.hpp"
#include "rtctrl/hw/config.hpp"
#include "rtctrl/hw/crane_x7.hpp"
#include "rtctrl/hw/shutdown_guard.hpp"
#include "rtctrl/model/chain_model.hpp"
#include "rtctrl/model/joint_map.hpp"
#include "rtctrl/util/realtime.hpp"

namespace rtctrl::arm {

class CurrentSession {
 public:
  struct Options {
    // The torque scale is stated, never defaulted (current_start.hpp).
    explicit Options(TorqueScale expected)
        : torque_scale(std::move(expected)) {}

    TorqueScale torque_scale;
    // The CraneX7's options. The default is the 100 Hz session; the 1 kHz
    // loop takes replyPaced1kHz().session.
    hw::CraneX7::Options session;
    // The serial device, in place of the config's ("" keeps the config's).
    std::string port;
    // hold() refuses a posture within this distance of a soft limit [rad].
    double start_limit_buffer_rad = kStartLimitBufferRad;
    // Applied to the thread that calls open(), before any bus contact. The
    // default changes nothing (and the loop's timing is then not
    // representative of the arm's).
    util::RealtimePolicy realtime;
    // Changes the loaded config before the port opens (optional). The
    // result is validated again and compared with the stated torque scale.
    std::function<void(hw::Config&)> customize;
    // Called after the port was closed on a deadman escalation (optional).
    std::function<void()> on_escalate;
  };

  enum class Stage {
    kClosed,   // nothing done yet
    kOpen,     // port and CraneX7 exist, no torque
    kHeld,     // torque on in position mode, the arm held
    kCurrent,  // current mode, the preload on every joint
    kOver,     // shut down, or refused after the port was opened
  };

  // Why a step returned false.
  enum class Refusal {
    kNone,
    kOrder,        // the step was called out of order
    kConfig,       // the config could not be loaded or is not valid
    kTorqueScale,  // the config does not carry the stated torque scale
    kRealtime,     // the real-time policy was not granted
    kPort,         // the port or the CraneX7 could not be opened
    kActivation,   // the activation in position mode failed
    kFeedback,     // the held posture could not be read
    kStartLimit,   // a joint is within the buffer of a soft limit
    kPreload,      // the preload is not one value per joint
    kHoldSilence,  // too long since the activation: the servos' Bus
                   // Watchdog may have halted them
    kModeSwitch,   // the switch to current mode failed
  };

  explicit CurrentSession(Options options);
  // Runs the verified shutdown if torque may be on.
  ~CurrentSession();
  CurrentSession(const CurrentSession&) = delete;
  CurrentSession& operator=(const CurrentSession&) = delete;

  // Steps 1 to 3. False with refusal() and error(); nothing was written to
  // a servo.
  bool open(const std::string& config_path);
  // A step called out of order (kOrder) changes nothing: the session and
  // the arm stay as they were.
  //
  // Steps 4 to 6. False with refusal() and error(). A failed activation
  // (kActivation) has released the servos best effort, unverified
  // (shutdownDone() stays false); after a later refusal the verified
  // shutdown has run (shutdownDone(), shutdownClean()).
  bool hold();
  // Step 7 with the program's own preload currents [A], one per joint in
  // canonical order. False with refusal() and error(); unless the call was
  // out of order the verified shutdown has then run, and error() says
  // which state the arm is in.
  bool enterCurrentMode(const std::vector<double>& preload_amps);
  // Step 7 with the gravity current of `chain` at the held posture.
  bool enterCurrentMode(model::ChainModel& chain, const model::JointMap& map);
  // Step 8. False after a SHUTDOWN FAULT, which it has reported on
  // standard error. True when the deactivation was confirmed, AND when
  // this session never activated the arm (nothing to deactivate: the
  // servos are as they were found): shutdownDone() tells the two apart,
  // and only a true shutdownDone() with a true result says "limp".
  // Idempotent.
  bool shutdown();

  Stage stage() const { return stage_; }
  Refusal refusal() const { return refusal_; }
  const std::string& error() const { return error_; }
  // The verified shutdown has run / has confirmed the arm limp.
  bool shutdownDone() const { return guard_.has_value() && guard_->done; }
  bool shutdownClean() const { return guard_.has_value() && guard_->clean; }

  // The details of a kTorqueScale or kStartLimit refusal.
  const std::optional<TorqueScaleMismatch>& torqueScaleMismatch() const {
    return scale_mismatch_;
  }
  const std::optional<LimitViolation>& limitViolation() const {
    return limit_violation_;
  }

  // After open(). The config is the CraneX7's own (its operating modes
  // follow the switch).
  hw::CraneX7& hw() { return *hw_; }
  dxl::Port& port() { return *port_; }
  const hw::Config& config() const {
    return hw_ != nullptr ? hw_->config() : config_;
  }
  const Options& options() const { return options_; }
  // After hold(): the posture the arm is held at.
  const std::vector<dxl::Feedback>& heldFeedback() const { return held_; }

 private:
  bool refuse(Refusal why, std::string text);

  Options options_;
  Stage stage_ = Stage::kClosed;
  Refusal refusal_ = Refusal::kNone;
  std::string error_;
  std::optional<TorqueScaleMismatch> scale_mismatch_;
  std::optional<LimitViolation> limit_violation_;
  hw::Config config_;
  // Destroyed in reverse order: the guard (which deactivates) first, then
  // the CraneX7, then the port.
  std::unique_ptr<dxl::Port> port_;
  std::unique_ptr<hw::CraneX7> hw_;
  // Stored inline: installing it after the activation allocates nothing
  // and cannot throw, so no activated arm is ever without its guard
  // (reviewer's finding, 2026-12-12).
  std::optional<hw::ShutdownGuard> guard_;
  std::vector<dxl::Feedback> held_;
  std::chrono::steady_clock::time_point activated_at_{};
};

// The share of the Bus Watchdog time that may pass between the activation
// and the switch to current mode. The time is the interval the servos were
// PROGRAMMED with (hw::CraneX7::busWatchdogProgrammedS(): the requested
// bus_watchdog_timeout_s in units of 20 ms, at most 127 of them), not the
// request. Half of it: the last packet of the activation is older than the
// time the session measures from. It is a host-side time check: it catches
// a program that waits there, and certifies nothing about a servo's state.
inline constexpr double kHoldSilenceShare = 0.5;

const char* describe(CurrentSession::Refusal refusal);

// One run of a controller on the reply-paced loop, from a HELD session to
// the released arm: builds the ReplyPacedArm, enters current mode with the
// preload, starts the cycles at once, runs, and shuts down (verified).
// Nothing is printed and no file is touched between the switch and the
// end of the run. The session must have been opened with `loop.session`.
//
// Whenever it returns or throws with a session that had activated the
// arm, the verified shutdown has run: after a refused duration (checked
// before the switch), a refused switch, a session already in current
// mode, the end of the run, and an exception from the controller or an
// observer (which is thrown on after the shutdown).
struct ReplyPacedResult {
  bool entered = false;  // current mode was entered and the loop started
  bool ran = false;      // arm::run's result: the duration was completed
  RunReport report;      // why and where the run ended
  ReplyPacedArm::Stats stats;
  ReplyPacedArm::Stop stop = ReplyPacedArm::Stop::kNone;
  bool clean = false;    // the verified shutdown confirmed the arm limp
  std::string error;     // when entered is false: why
};

ReplyPacedResult runReplyPaced(CurrentSession& session,
                               const std::vector<double>& preload_amps,
                               Controller& controller, double duration_s,
                               CycleObserver* observer = nullptr,
                               const ReplyPaced1kHz& loop = replyPaced1kHz());

}  // namespace rtctrl::arm
