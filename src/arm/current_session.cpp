#include "rtctrl/arm/current_session.hpp"

#include <cmath>
#include <cstdarg>
#include <cstdint>
#include <cstdio>
#include <exception>
#include <type_traits>
#include <utility>

namespace rtctrl::arm {

// hold() installs the guard in place right after the activation: that must
// not be able to throw (an activated arm without its guard).
static_assert(
    std::is_nothrow_constructible<hw::ShutdownGuard, hw::CraneX7&>::value,
    "hw::ShutdownGuard must be nothrow-constructible");

namespace {

std::string formatted(const char* format, ...)
    __attribute__((format(printf, 1, 2)));

std::string formatted(const char* format, ...) {
  char buf[512];
  va_list args;
  va_start(args, format);
  std::vsnprintf(buf, sizeof buf, format, args);
  va_end(args);
  return buf;
}

}  // namespace

const char* describe(CurrentSession::Refusal refusal) {
  switch (refusal) {
    case CurrentSession::Refusal::kNone: return "none";
    case CurrentSession::Refusal::kOrder: return "step out of order";
    case CurrentSession::Refusal::kConfig: return "config";
    case CurrentSession::Refusal::kTorqueScale: return "torque scale";
    case CurrentSession::Refusal::kRealtime: return "real-time policy";
    case CurrentSession::Refusal::kPort: return "port";
    case CurrentSession::Refusal::kActivation: return "activation";
    case CurrentSession::Refusal::kFeedback: return "held-posture read";
    case CurrentSession::Refusal::kStartLimit: return "soft-limit buffer";
    case CurrentSession::Refusal::kPreload: return "preload";
    case CurrentSession::Refusal::kHoldSilence: return "bus silence";
    case CurrentSession::Refusal::kModeSwitch: return "mode switch";
  }
  return "unknown";
}

CurrentSession::CurrentSession(Options options)
    : options_(std::move(options)) {}

CurrentSession::~CurrentSession() { (void)shutdown(); }

bool CurrentSession::refuse(Refusal why, std::string text) {
  refusal_ = why;
  error_ = std::move(text);
  return false;
}

bool CurrentSession::open(const std::string& config_path) {
  if (stage_ != Stage::kClosed) {
    return refuse(Refusal::kOrder, "open() was already called");
  }
  // 1. The config and its torque scale, before any bus contact.
  try {
    config_ = hw::Config::load(config_path);
    if (!options_.port.empty()) config_.port = options_.port;
    // POSITION mode on every joint: the activation holds the arm (goals
    // snap to the present posture), with no free-fall instant.
    for (auto& joint : config_.joints) {
      joint.operating_mode = static_cast<std::uint8_t>(ControlMode::Position);
    }
    if (options_.customize) {
      options_.customize(config_);
      config_.validate();
      // The hold needs position mode: a hook must not undo it.
      for (const auto& joint : config_.joints) {
        if (joint.operating_mode !=
            static_cast<std::uint8_t>(ControlMode::Position)) {
          return refuse(Refusal::kConfig,
                        "the customize hook changed the operating mode of "
                        "joint '" + joint.name +
                            "': the arm is held in position mode before "
                            "the switch");
        }
      }
    }
  } catch (const std::exception& e) {
    return refuse(Refusal::kConfig, e.what());
  }
  scale_mismatch_ = arm::torqueScaleMismatch(config_, options_.torque_scale);
  if (scale_mismatch_) {
    if (scale_mismatch_->joint < config_.joints.size() &&
        std::isfinite(scale_mismatch_->expected)) {
      return refuse(
          Refusal::kTorqueScale,
          formatted("joint '%s' carries the command torque scale %.6f, and "
                    "this program states %.6f for it",
                    config_.joints[scale_mismatch_->joint].name.c_str(),
                    scale_mismatch_->actual, scale_mismatch_->expected));
    }
    return refuse(Refusal::kTorqueScale,
                  "the stated torque scale is not one value per joint of "
                  "the config, or its tolerance is not valid");
  }
  // 2. The real-time policy, so that a refusal never reaches the arm.
  if (!options_.realtime.isDefault()) {
    std::string why;
    if (!util::applyRealtimePolicy(options_.realtime, &why)) {
      return refuse(Refusal::kRealtime, why);
    }
  }
  // 3. The port and the CraneX7; a deadman escalation ends with a silent
  // bus, so that the servo-side watchdogs are guaranteed to fire.
  try {
    port_ = std::make_unique<dxl::Port>(config_.port, config_.baudrate);
    hw_ = std::make_unique<hw::CraneX7>(*port_, config_, options_.session);
  } catch (const std::exception& e) {
    hw_.reset();
    port_.reset();
    return refuse(Refusal::kPort, e.what());
  }
  dxl::Port* port = port_.get();
  std::function<void()> user_hook = options_.on_escalate;
  hw_->onEscalate([port, user_hook] {
    std::fprintf(stderr,
                 "DEADMAN: command stream stale — closing the bus; servo "
                 "watchdogs will halt the arm\n");
    port->close();
    if (user_hook) user_hook();
  });
  stage_ = Stage::kOpen;
  return true;
}

bool CurrentSession::hold() {
  if (stage_ != Stage::kOpen) {
    return refuse(Refusal::kOrder, "hold() needs a session that open() has "
                                   "opened and nothing else has used");
  }
  // 4. Position-mode activation. A failure has released, best effort,
  // every servo the sequence may have touched.
  if (!hw_->activate()) {
    stage_ = Stage::kOver;
    return refuse(Refusal::kActivation, hw_->lastError());
  }
  // 5. Every exit from here on deactivates and checks it. Installed in
  // place, first thing after the activation: no allocation, nothing that
  // can throw between a torqued arm and its guard.
  guard_.emplace(*hw_);
  activated_at_ = std::chrono::steady_clock::now();
  stage_ = Stage::kHeld;
  // 6. The held posture, and its distance from the soft limits.
  held_ = hw_->lastFeedback();
  if (static_cast<int>(held_.size()) != model::kCanonicalDof) {
    (void)shutdown();
    return refuse(Refusal::kFeedback, "the held posture could not be read");
  }
  limit_violation_ = arm::startLimitViolation(
      held_, hw_->softLimitLo(), hw_->softLimitHi(),
      options_.start_limit_buffer_rad);
  if (limit_violation_) {
    (void)shutdown();
    return refuse(
        Refusal::kStartLimit,
        formatted("joint %zu is at %.3f rad, within %.3f rad of its soft "
                  "limits [%.3f, %.3f]",
                  limit_violation_->joint, limit_violation_->position,
                  options_.start_limit_buffer_rad, limit_violation_->lower,
                  limit_violation_->upper));
  }
  return true;
}

bool CurrentSession::enterCurrentMode(model::ChainModel& chain,
                                      const model::JointMap& map) {
  if (stage_ != Stage::kHeld) {
    return refuse(Refusal::kOrder,
                  "enterCurrentMode() needs a session that hold() holds");
  }
  // Through the shared torque boundary: the config's scale applied once.
  return enterCurrentMode(gravityPreload(hw_->config(), chain, map, held_));
}

bool CurrentSession::enterCurrentMode(
    const std::vector<double>& preload_amps) {
  if (stage_ != Stage::kHeld) {
    return refuse(Refusal::kOrder,
                  "enterCurrentMode() needs a session that hold() holds");
  }
  if (static_cast<int>(preload_amps.size()) != model::kCanonicalDof) {
    (void)shutdown();
    return refuse(Refusal::kPreload,
                  "the preload is not one current per joint");
  }
  // Nothing has talked to the bus since the activation. Past the servos'
  // Bus Watchdog time they have halted and refuse goal writes: the switch
  // would carry a preload they drop. Refused well before that time.
  const double silence_s = std::chrono::duration<double>(
      std::chrono::steady_clock::now() - activated_at_).count();
  // The interval the servos were programmed with, not the requested one.
  const double watchdog_s = hw_->busWatchdogProgrammedS();
  if (!(silence_s <= kHoldSilenceShare * watchdog_s)) {
    const bool clean = shutdown();
    return refuse(
        Refusal::kHoldSilence,
        formatted("%.0f ms passed between the activation and the switch, "
                  "more than %.0f ms (%.0f %% of the Bus Watchdog time): "
                  "do the slow work before hold(). %s",
                  1e3 * silence_s, 1e3 * kHoldSilenceShare * watchdog_s,
                  1e2 * kHoldSilenceShare,
                  clean ? "The arm has been deactivated."
                        : "The shutdown was NOT confirmed (servos whose "
                          "watchdog had tripped refuse its goal write): "
                          "see the SHUTDOWN FAULT."));
  }
  // 7. The switch in place, with the preload.
  if (!hw_->switchToCurrentModeWithPreload(preload_amps)) {
    // Two hardware states (CraneX7's contract): a refusal before the
    // sequence leaves the arm ACTIVE and HELD in position mode; a failure
    // inside it has released the arm best effort. Either way the verified
    // shutdown repeats every stop write and checks it, and only its result
    // may be told to the operator.
    const std::string why = hw_->lastError();
    const bool was_held = hw_->activated();
    const bool clean = shutdown();
    std::string state;
    if (!clean) {
      state = "the arm's state is NOT confirmed: treat it as possibly "
              "torqued (see the SHUTDOWN FAULT)";
    } else if (was_held) {
      state = "the switch was refused before any torque-off; the arm has "
              "been deactivated";
    } else {
      state = "the switch failed mid-sequence; the verified shutdown then "
              "confirmed the arm limp";
    }
    return refuse(Refusal::kModeSwitch, why + " (" + state + ")");
  }
  stage_ = Stage::kCurrent;
  return true;
}

bool CurrentSession::shutdown() {
  // Before the activation there is nothing to deactivate.
  if (!guard_.has_value()) {
    if (stage_ == Stage::kOpen) stage_ = Stage::kOver;
    return true;
  }
  const bool clean = guard_->run();
  stage_ = Stage::kOver;
  return clean;
}

ReplyPacedResult runReplyPaced(CurrentSession& session,
                               const std::vector<double>& preload_amps,
                               Controller& controller, double duration_s,
                               CycleObserver* observer,
                               const ReplyPaced1kHz& loop) {
  ReplyPacedResult result;
  if (session.stage() == CurrentSession::Stage::kCurrent) {
    // Entered by the caller: torqued in current mode with no traffic.
    result.error = "runReplyPaced() enters current mode itself: it needs a "
                   "session that hold() holds; the arm has been shut down";
    result.clean = session.shutdown();
    return result;
  }
  if (session.stage() != CurrentSession::Stage::kHeld) {
    result.error = "runReplyPaced() needs a session that hold() holds";
    return result;
  }
  // The runner's own rule, applied before the switch: a duration it would
  // refuse must not cost a switch to current mode and back.
  if (!std::isfinite(duration_s) || duration_s <= 0.0) {
    result.report.end = RunEnd::kInvalidDuration;
    result.error = "the duration must be finite and positive; the arm has "
                   "been shut down";
    result.clean = session.shutdown();
    return result;
  }
  // No bus access until its first read.
  ReplyPacedArm arm(session.hw(), loop.arm);
  if (!session.enterCurrentMode(preload_amps)) {
    result.error = session.error();
    result.clean = session.shutdownClean();
    return result;
  }
  // Already active: begins the inline cycles, with no bus traffic.
  if (!arm.activate()) {
    result.error = session.hw().lastError();
    result.clean = session.shutdown();
    return result;
  }
  result.entered = true;
  try {
    result.ran = run(arm, controller, duration_s, observer, &result.report,
                     loop.policy);
  } catch (...) {
    // A controller or an observer threw: the arm is in current mode with
    // no traffic. The verified shutdown first, then the exception.
    (void)session.shutdown();
    throw;
  }
  result.stats = arm.stats();
  result.stop = arm.stop();
  result.clean = session.shutdown();
  return result;
}

}  // namespace rtctrl::arm
