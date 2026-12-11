#include "rtctrl/arm/current_session.hpp"

#include <cmath>
#include <cstdarg>
#include <cstdint>
#include <cstdio>
#include <exception>
#include <utility>

namespace rtctrl::arm {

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
  // 5. Every exit from here on deactivates and checks it.
  guard_ = std::make_unique<hw::ShutdownGuard>(*hw_);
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
  if (guard_ == nullptr) {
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
  if (session.stage() != CurrentSession::Stage::kHeld) {
    result.error = "runReplyPaced() needs a session that hold() holds";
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
  result.ran = run(arm, controller, duration_s, observer, &result.report,
                   loop.policy);
  result.stats = arm.stats();
  result.stop = arm.stop();
  result.clean = session.shutdown();
  return result;
}

}  // namespace rtctrl::arm
