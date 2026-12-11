// A minimal program of one's own on the reply-paced 1 kHz loop: the arm
// floats under gravity compensation in current mode. Everything it uses
// comes from the library (rtctrl/...); copy it and replace the controller.
//
// Usage: x7_float_1khz --port DEV --log FILE [--config FILE] [--model FILE]
//                      [--rt-priority N --rt-cpu C] [seconds]
//
//   --port DEV     the serial device (required: there is no default, so a
//                  run never reaches an arm by accident). dxl_emu's link
//                  for a rehearsal.
//   --log FILE     one CSV row per cycle (required; never overwritten).
//   --config FILE  default config/crane_x7_vendor_scale.toml: the float
//                  requires the vendor torque scale (arm::TorqueScale).
//   --model FILE   default models/crane_x7/crane_x7.ztk.
//   --rt-priority N --rt-cpu C
//                  SCHED_FIFO N on CPU C for the control thread. Without
//                  them the loop runs under normal scheduling and its
//                  timing is not the arm's.
//   seconds        how long the arm floats (default 20, at most 60).
//
// What happens on the arm: the servos hold it in position mode, then
// switch to current mode carrying the gravity current, and the arm floats:
// it stays where it is put and can be moved by hand. At the END of the
// run the arm goes LIMP, so it must be supported before the end. The run
// ends
//   * after `seconds`,
//   * at ENTER (the operator holding the arm),
//   * at Ctrl-C (the same, through the verified shutdown),
//   * when a joint moves faster than 4 rad/s on average over 50 ms (the
//     motion stop), or
//   * when the loop's own limits stop it (failed reads, a late reply).
//
// A hardware session follows docs/hardware/bringup.md: the actuator-power
// cutoff within reach. This example has run on the emulator only.

#include <cerrno>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <exception>
#include <limits>
#include <string>
#include <vector>

#include <fcntl.h>
#include <unistd.h>

#include "rtctrl/arm/current_session.hpp"
#include "rtctrl/arm/cycle_log.hpp"
#include "rtctrl/arm/gravity_comp.hpp"
#include "rtctrl/arm/motion_envelope.hpp"
#include "rtctrl/arm/reply_paced_1khz.hpp"
#include "rtctrl/arm/stop_observer.hpp"
#include "rtctrl/model/chain_model.hpp"
#include "rtctrl/model/joint_map.hpp"
#include "rtctrl/util/async_writer.hpp"
#include "rtctrl/util/key_reader.hpp"
#include "rtctrl/util/realtime.hpp"
#include "rtctrl/util/stop_signal.hpp"

namespace arm = rtctrl::arm;
namespace model = rtctrl::model;
namespace util = rtctrl::util;

namespace {

// The float's motion stop: a hand moves the joints as far as it likes (no
// displacement limit), but no joint may average more than this over 50 ms.
constexpr double kSpeedStopRadS = 4.0;
constexpr double kDefaultSeconds = 20.0;
constexpr double kMaxSeconds = 60.0;  // the log queue holds 60 s of rows

// Ends the run at ENTER. Keys typed before the run is live are discarded
// first: only after standard input was seen empty does a press count.
class EndKeyObserver : public arm::CycleObserver {
 public:
  explicit EndKeyObserver(arm::CycleObserver* next) : next_(next) {}
  bool observe(double t, const arm::JointState& state,
               const arm::CommandSnapshot& cmds, const arm::JointCommand& cmd,
               const arm::CommandReceipt& receipt) override {
    if (!live_) {
      live_ = util::drainStaleKeys();
    } else if (!pressed_ && util::pollEnterKey()) {
      pressed_ = true;
    }
    const bool next_ok = next_->observe(t, state, cmds, cmd, receipt);
    return !pressed_ && next_ok;
  }
  bool pressed() const { return pressed_; }

 private:
  arm::CycleObserver* next_;
  bool live_ = false;
  bool pressed_ = false;
};

void usage(std::FILE* out) {
  std::fprintf(out,
               "usage: x7_float_1khz --port DEV --log FILE [--config FILE] "
               "[--model FILE] [--rt-priority N --rt-cpu C] [seconds]\n");
}

bool parseDouble(const char* text, double* out) {
  char* end = nullptr;
  errno = 0;
  const double v = std::strtod(text, &end);
  if (end == text || *end != '\0' || errno == ERANGE) return false;
  *out = v;
  return true;
}

bool parseInt(const char* text, int* out) {
  char* end = nullptr;
  errno = 0;
  const long v = std::strtol(text, &end, 10);
  if (end == text || *end != '\0' || errno == ERANGE || v < -1 || v > 4096) {
    return false;
  }
  *out = static_cast<int>(v);
  return true;
}

}  // namespace

int main(int argc, char* argv[]) {
  std::string port, log_path;
  std::string config_path = "config/crane_x7_vendor_scale.toml";
  std::string model_path = "models/crane_x7/crane_x7.ztk";
  util::RealtimePolicy realtime;
  double seconds = kDefaultSeconds;
  bool seconds_given = false;
  for (int i = 1; i < argc; ++i) {
    const std::string a = argv[i];
    const bool has_value = i + 1 < argc;
    if (a == "--help" || a == "-h") {
      usage(stdout);
      return 0;
    } else if (a == "--port" && has_value) {
      port = argv[++i];
    } else if (a == "--log" && has_value) {
      log_path = argv[++i];
    } else if (a == "--config" && has_value) {
      config_path = argv[++i];
    } else if (a == "--model" && has_value) {
      model_path = argv[++i];
    } else if (a == "--rt-priority" && has_value &&
               parseInt(argv[i + 1], &realtime.priority)) {
      ++i;
    } else if (a == "--rt-cpu" && has_value &&
               parseInt(argv[i + 1], &realtime.cpu)) {
      ++i;
    } else if (!seconds_given && a.rfind("--", 0) != 0 &&
               parseDouble(argv[i], &seconds)) {
      seconds_given = true;
    } else {
      std::fprintf(stderr, "unexpected argument: %s\n", argv[i]);
      usage(stderr);
      return 2;
    }
  }
  if (port.empty() || log_path.empty()) {
    std::fprintf(stderr, "--port and --log are required\n");
    usage(stderr);
    return 2;
  }
  if (!(seconds > 0.0) || !(seconds <= kMaxSeconds)) {
    std::fprintf(stderr, "seconds must be above 0 and at most %.0f\n",
                 kMaxSeconds);
    return 2;
  }
  if (realtime.priority > 0) realtime.fine_timer_slack = true;

  // Every number of the loop, from the library.
  const arm::ReplyPaced1kHz loop = arm::replyPaced1kHz();

  // The log, created exclusively, and its writer thread: BEFORE the
  // real-time policy (which open() applies), so that the writer keeps the
  // normal one.
  const int log_fd = ::open(log_path.c_str(),
                            O_WRONLY | O_CREAT | O_EXCL | O_CLOEXEC, 0644);
  std::FILE* log_file = log_fd >= 0 ? ::fdopen(log_fd, "w") : nullptr;
  if (log_file == nullptr) {
    std::fprintf(stderr, "cannot create log file %s: %s (a log is never "
                         "overwritten)\n",
                 log_path.c_str(), std::strerror(errno));
    return 1;
  }
  util::AsyncWriter::Options log_options;
  log_options.capacity_bytes = loop.log_capacity_bytes;
  util::AsyncWriter log(log_file, util::AsyncWriter::AdoptStream{},
                        log_options);

  // Ctrl-C asks for a stop from here on; it no longer kills the process.
  const util::StopSignal stop_signal;

  // The session: the vendor torque scale is stated, the 1 kHz read path
  // set, the port named by the operator.
  arm::CurrentSession::Options options(arm::TorqueScale::vendor());
  options.session = loop.session;
  options.port = port;
  options.realtime = realtime;
  arm::CurrentSession session(options);
  if (!session.open(config_path)) {
    std::fprintf(stderr, "refused before any bus contact (%s): %s\n",
                 arm::describe(session.refusal()), session.error().c_str());
    return 1;
  }
  std::printf("bus: %s, loop: reply-paced, nominal %.1f ms\n",
              session.config().port.c_str(),
              1e3 * loop.arm.nominal_period_s);
  if (realtime.priority == 0) {
    std::printf("WARNING: without --rt-priority the loop runs under normal "
                "scheduling: its timing is not the arm's\n");
  }

  try {
    model::ChainModel chain(model_path);
    model::JointMap map(chain);

    // Everything slow comes BEFORE the hold: between the activation and
    // the switch nothing talks to the bus, and the servos' Bus Watchdog
    // (100 ms) allows no long silence (arm/current_session.hpp).
    //
    // The controller and the observers. Every cycle: the log's row, then
    // the ENTER key, the motion stop and Ctrl-C.
    arm::GravityComp controller(chain, map);
    arm::CycleLog cycle_log(log);
    EndKeyObserver end_key(&cycle_log);
    arm::MotionEnvelope::Limits limits;
    limits.displacement_rad = std::numeric_limits<double>::infinity();
    limits.speed_rad_s = kSpeedStopRadS;
    arm::MotionStopObserver motion_stop(arm::MotionEnvelope(limits),
                                        &end_key);
    arm::SignalStopObserver observer(&motion_stop);

    std::printf(
        "The servos will hold the arm, and it will then FLOAT for %.0f s: "
        "it stays where it is put and can be moved by hand.\n"
        "At the end of the run the arm goes LIMP: take hold of it before "
        "the time is up.\n"
        "ENTER or Ctrl-C ends the run at once (hold the arm first).\n"
        "A joint faster than %.0f rad/s ends it too.\n"
        "holding, then switching to current mode in place (gravity "
        "preload)...\n",
        seconds, kSpeedStopRadS);
    // Nothing is printed between here and the end of the run.
    std::fflush(stdout);
    if (util::StopSignal::requested()) {
      std::printf("stopped by a signal before anything was switched on\n");
      return 1;
    }

    // Position mode: the servos hold the arm.
    if (!session.hold()) {
      std::fprintf(stderr, "refused (%s): %s\n",
                   arm::describe(session.refusal()), session.error().c_str());
      if (session.shutdownDone() && session.shutdownClean()) {
        std::printf("RUN OVER: the verified shutdown completed; torque is "
                    "off and the arm is limp\n");
      } else if (session.refusal() ==
                 arm::CurrentSession::Refusal::kActivation) {
        // A failed activation rolls back best effort, unverified.
        std::printf("TORQUE STATE UNKNOWN: the activation failed and its "
                    "rollback is not verified. Stay clear and cut the "
                    "servo power.\n");
      }
      return 1;
    }
    // Only the preload between the hold and the switch.
    const std::vector<double> preload = arm::gravityPreload(
        session.config(), chain, map, session.heldFeedback());

    const arm::ReplyPacedResult result = arm::runReplyPaced(
        session, preload, controller, seconds, &observer, loop);

    // Ordinary output and file I/O again: the arm has been released.
    const bool log_ok = log.close() && cycle_log.ok();
    if (!result.entered) {
      std::fprintf(stderr, "the loop did not start: %s\n",
                   result.error.c_str());
    } else {
      const arm::MotionEnvelope& envelope = motion_stop.envelope();
      const char* why = "the loop's limits or the arm (see below)";
      if (result.ran) {
        why = "the time was up";
      } else if (observer.stopRequested()) {
        why = "stopped by a signal (Ctrl-C)";
      } else if (envelope.stopped()) {
        why = "the motion stop";
      } else if (end_key.pressed()) {
        why = "ENTER";
      }
      std::printf("run ended after %.2f s: %s\n",
                  std::isfinite(result.report.run_t) ? result.report.run_t
                                                     : 0.0,
                  why);
      if (envelope.stopped()) {
        std::printf("MOTION STOP: joint %d at %.2f rad/s (limit %.2f) at "
                    "t=%.3f s\n",
                    envelope.stop().joint, envelope.stop().value,
                    envelope.stop().limit, envelope.stop().t);
      }
      const double span = result.stats.last_feedback_time_s -
                          result.stats.first_feedback_time_s;
      std::printf(
          "reply-paced loop: %llu cycles, %.1f Hz, largest interval %.3f "
          "ms, %llu failed reads, %llu failed writes; runner: %s; loop "
          "stop: %s\n",
          static_cast<unsigned long long>(result.stats.cycles),
          span > 0.0 && result.stats.cycles > 1
              ? static_cast<double>(result.stats.cycles - 1) / span
              : 0.0,
          1e3 * result.stats.max_feedback_interval_s,
          static_cast<unsigned long long>(result.stats.read_failures),
          static_cast<unsigned long long>(result.stats.write_failures),
          arm::describe(result.report.end), arm::describe(result.stop));
    }
    if (!result.clean) {
      std::printf("SHUTDOWN FAULT: the arm's state is not confirmed\n");
      return 1;
    }
    std::printf("RUN OVER: the verified shutdown completed; torque is off "
                "and the arm is limp\n");
    if (!log_ok) {
      std::printf("LOG INCOMPLETE: %s does not hold every row\n",
                  log_path.c_str());
      return 1;
    }
    if (!result.entered) return 1;
    // A completed time, ENTER and Ctrl-C are the operator's ends; the
    // motion stop and the loop's own stops are not a success.
    const bool operator_end =
        result.ran || end_key.pressed() || observer.stopRequested();
    return operator_end && !motion_stop.envelope().stopped() ? 0 : 1;
  } catch (const std::exception& e) {
    std::fprintf(stderr, "error: %s\n", e.what());
    // Whatever was reached: the verified shutdown, and only its result.
    // RUN OVER is said only when a shutdown ran and was confirmed; a
    // program that never activated the arm has nothing to report on it.
    const bool clean = session.shutdown();
    if (session.shutdownDone() && clean) {
      std::printf("RUN OVER: the verified shutdown completed; torque is "
                  "off and the arm is limp\n");
    } else if (!session.shutdownDone()) {
      std::printf("this program switched nothing on: the servos are as "
                  "they were found\n");
    }
    return 1;
  }
}
