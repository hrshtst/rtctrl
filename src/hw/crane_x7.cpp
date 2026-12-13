#include "rtctrl/hw/crane_x7.hpp"

#include <algorithm>
#include <cmath>

#include "rtctrl/dxl/control_table.hpp"
#include "rtctrl/dxl/conversions.hpp"
#include "rtctrl/dxl/error.hpp"
#include "rtctrl/hw/cycle_timing.hpp"

namespace rtctrl::hw {

namespace reg = rtctrl::dxl::reg;

namespace {

// "<what> failed on id N (<what the servo did>)": every setup write's
// error says whether the servo was silent, garbled or refused.
std::string failedOn(const char* what, int id, const dxl::IoResult& r) {
  return std::string(what) + " failed on id " + std::to_string(id) + " (" +
         dxl::describeFailure(r) + ")";
}

}  // namespace

CraneX7::CraneX7(dxl::PacketIO& io, Config config)
    : CraneX7(io, std::move(config), Options()) {}

CraneX7::CraneX7(dxl::PacketIO& io, Config config, Options options)
    : io_(io),
      config_(std::move(config)),
      options_(options),
      group_(io, [this] {
        std::vector<std::uint8_t> ids;
        for (const auto& joint : config_.joints) ids.push_back(joint.id);
        return ids;
      }()),
      now_([] {
        return std::chrono::duration<double>(
                   std::chrono::steady_clock::now().time_since_epoch())
            .count();
      }),
      last_command_(now_()) {
  config_.validate();  // Config is plain data — re-check the invariant
  // The transport refuses every transmission once quiesced, including one
  // already waiting inside it (the bounded read's quiet guard) when the
  // quiesce lands: this object's own gates cannot reach that one.
  io_.setTransmitInhibit(&quiesced_);
}

CraneX7::~CraneX7() {
  stopThread();
  disarmBoundedRead();
  io_.setTransmitInhibit(nullptr);
}

std::vector<std::uint8_t> CraneX7::ids() const {
  std::vector<std::uint8_t> out;
  for (const auto& joint : config_.joints) out.push_back(joint.id);
  return out;
}

bool CraneX7::verifyServos() {
  for (const auto& joint : config_.joints) {
    std::uint16_t model = 0;
    const auto ping = io_.ping(joint.id, &model);
    if (!ping.ok()) {
      last_error_ = "no response from id " + std::to_string(joint.id);
      return false;
    }
    if (model != joint.model_number) {
      last_error_ = "id " + std::to_string(joint.id) + " reports model " +
                    std::to_string(model) + ", config expects " +
                    std::to_string(joint.model_number);
      return false;
    }
    std::uint8_t firmware = 0;
    if (!io_.read8(joint.id, reg::kFirmwareVersion.addr, &firmware).ok()) {
      last_error_ = "cannot read firmware of id " + std::to_string(joint.id);
      return false;
    }
    if (firmware < dxl::kMinFirmwareBusWatchdog) {
      last_error_ = "id " + std::to_string(joint.id) + " firmware v" +
                    std::to_string(firmware) +
                    " lacks Bus Watchdog (needs >= v38)";
      return false;
    }
  }
  return true;
}

// Torque On by Goal Update (Drive Mode bit 3, firmware v45+) switches a
// torque-off servo on at any goal write, which would move torque-on from
// the end of activation to its goal snap. Refused, never changed.
bool CraneX7::verifyDriveModes() {
  for (const auto& joint : config_.joints) {
    std::uint8_t drive_mode = 0;
    if (!io_.read8(joint.id, reg::kDriveMode.addr, &drive_mode).ok()) {
      last_error_ = "cannot read Drive Mode of id " + std::to_string(joint.id);
      return false;
    }
    if ((drive_mode & dxl::kDriveModeTorqueOnByGoalUpdate) != 0) {
      last_error_ = "id " + std::to_string(joint.id) + " has Drive Mode " +
                    std::to_string(drive_mode) +
                    " with bit 3 (Torque On by Goal Update) set: a goal "
                    "write would enable torque before activation does. "
                    "Clear bit 3 with torque off, then retry";
      return false;
    }
  }
  drive_modes_verified_ = true;
  return true;
}

double CraneX7::busWatchdogProgrammedS() const {
  return watchdogUnits() * dxl::kBusWatchdogUnitSeconds;
}

std::uint8_t CraneX7::watchdogUnits() const {
  return static_cast<std::uint8_t>(std::clamp(
      std::lround(options_.bus_watchdog_timeout_s /
                  dxl::kBusWatchdogUnitSeconds),
      1L, 127L));
}

// The bounded read's limits against the Bus Watchdog activation programs.
// After an ambiguous failure nothing is sent until budget + guard after the
// failed read's instruction, and the next instruction then needs host
// scheduling and transport time to reach the servos: that is the longest
// silence the servos see. It must stay below the programmed interval less
// one 20 ms unit. ROBOTIS documents the register in 20 ms units, which
// alone do not establish the timer's uncertainty: the unit held back is a
// conservative engineering reserve.
bool CraneX7::verifyBoundedReadTiming() {
  using std::chrono::nanoseconds;
  const auto& b = options_.bounded_read;
  if (b.budget <= nanoseconds::zero() || b.guard < nanoseconds::zero() ||
      b.scheduling_allowance <= nanoseconds::zero() ||
      b.transport_allowance <= nanoseconds::zero()) {
    last_error_ = "bounded read: the budget and both allowances must be "
                  "positive and the guard at least zero";
    return false;
  }
  constexpr auto kWatchdogUnit = std::chrono::milliseconds(20);
  const nanoseconds gap =
      b.budget + b.guard + b.scheduling_allowance + b.transport_allowance;
  const nanoseconds limit = kWatchdogUnit * (watchdogUnits() - 1);
  const auto ms = [](nanoseconds d) {
    return std::to_string(std::chrono::duration<double, std::milli>(d).count());
  };
  bus_discovery_.max_instruction_gap_s =
      std::chrono::duration<double>(gap).count();
  bus_discovery_.watchdog_gap_limit_s =
      std::chrono::duration<double>(limit).count();
  if (!(gap < limit)) {
    last_error_ = "bounded read: the longest silence on the bus, " + ms(gap) +
                  " ms (budget + guard + scheduling and transport "
                  "allowances), is not below " + ms(limit) +
                  " ms, the programmed Bus Watchdog interval of " +
                  ms(kWatchdogUnit * watchdogUnits()) +
                  " ms less one 20 ms unit";
    return false;
  }
  return true;
}

// C-4a: the bus assumptions of a bounded read, read over the plain path
// before any torque write (checkBusProfile only reads). Any mismatch
// refuses activation.
bool CraneX7::verifyBusProfile() {
  bus_discovery_ = BusDiscovery{};
  if (!verifyBoundedReadTiming()) return false;
  std::string error;
  // Fast Sync Read needs its firmware whatever the profile assumes.
  BusProfile profile = options_.bounded_read.profile;
  profile.fast_sync_read = profile.fast_sync_read ||
                           options_.feedback_read.instruction ==
                               dxl::GroupedRead::kFastSync;
  if (!checkBusProfile(io_, group_.ids(), config_.baudrate, profile,
                       &bus_discovery_.profile, &error)) {
    last_error_ = "bounded read: " + error;
    return false;
  }
  return true;
}

// After the Bus Watchdog is programmed and before torque-on: every servo
// must read back the interval the timing check assumed, and only then is
// the transport's bounded read armed on the feedback window.
bool CraneX7::armBoundedRead() {
  const std::uint8_t units = watchdogUnits();
  bus_discovery_.bus_watchdog.clear();
  for (const auto& joint : config_.joints) {
    std::uint8_t watchdog = 0;
    if (!io_.read8(joint.id, reg::kBusWatchdog.addr, &watchdog).ok()) {
      last_error_ = "bounded read: cannot read back the Bus Watchdog of id " +
                    std::to_string(joint.id);
      return false;
    }
    bus_discovery_.bus_watchdog.push_back(watchdog);
    if (watchdog != units) {
      last_error_ = "bounded read: id " + std::to_string(joint.id) +
                    " Bus Watchdog reads " + std::to_string(watchdog) +
                    ", not the programmed " + std::to_string(units);
      return false;
    }
  }
  const dxl::GroupedRead instruction = options_.feedback_read.instruction;
  dxl::BoundedReadConfig config;
  config.windows = {{dxl::SyncGroup::kFeedbackAddr,
                     dxl::SyncGroup::kFeedbackSlots, instruction}};
  if (options_.feedback_read.motion_only) {
    config.windows.push_back({dxl::SyncGroup::kFeedbackAddr,
                              dxl::SyncGroup::kMotionSlots, instruction});
  }
  config.ids = group_.ids();
  config.budget = options_.bounded_read.budget;
  config.guard = options_.bounded_read.guard;
  if (!io_.armBoundedSyncRead(config)) {
    last_error_ = "bounded read: the transport cannot bound its grouped read";
    return false;
  }
  bounded_armed_ = true;
  bus_discovery_.armed = true;
  // From here on the feedback reads use the armed instruction.
  group_.setReadInstruction(instruction);
  return true;
}

void CraneX7::disarmBoundedRead() {
  if (!bounded_armed_) return;
  group_.setReadInstruction(dxl::GroupedRead::kSync);
  io_.disarmBoundedSyncRead();
  bounded_armed_ = false;
  bus_discovery_.armed = false;
}

bool CraneX7::activate() {
  if (activated_) return true;
  bus_discovery_ = BusDiscovery{};
  passive_feedback_ready_ = false;
  drive_modes_verified_ = false;
  inline_cycles_ = false;  // a fresh session begins its inline cycles anew
  const bool current_based_position = std::all_of(
      config_.joints.begin(), config_.joints.end(),
      [](const auto& joint) { return joint.operating_mode == 5; });
  if (current_based_position) {
    if (cbp_activation_limits_amps_.size() != config_.joints.size() ||
        std::any_of(cbp_activation_limits_amps_.begin(),
                    cbp_activation_limits_amps_.end(), [](double value) {
                      return !std::isfinite(value) || value <= 0.0;
                    })) {
      last_error_ = "current-based position activation requires one finite "
                    "positive current ceiling per joint";
      return false;
    }
  }
  // Option checks with no bus access: nothing to release.
  if (!verifyFeedbackRead()) return false;
  escalated_ = false;
  {
    std::lock_guard<std::mutex> lock(state_mutex_);
    submission_armed_ = false;  // fresh session for the deadman
  }
  if (!activateSteps()) {
    // A mid-sequence failure must not leave a partially torqued arm:
    // best-effort release of everything the sequence may have touched
    // (preserves last_error_ from the failing step).
    (void)bestEffortRelease();
    disarmBoundedRead();
    return false;
  }
  last_command_ = now_();
  activated_ = true;
  return true;
}

bool CraneX7::preparePassiveFeedback() {
  if (activated_ || thread_.joinable()) {
    last_error_ = "passive feedback requires an inactive arm";
    return false;
  }
  passive_feedback_ready_ = false;
  if (!verifyServos()) return false;
  for (const auto& joint : config_.joints) {
    if (!io_.write8(joint.id, reg::kTorqueEnable.addr, 0).ok()) {
      last_error_ = "torque-off failed on id " + std::to_string(joint.id);
      for (const auto& release : config_.joints) {
        io_.write8(release.id, reg::kTorqueEnable.addr, 0);
      }
      return false;
    }
  }
  for (const auto& joint : config_.joints) {
    std::uint8_t torque = 1;
    if (!io_.read8(joint.id, reg::kTorqueEnable.addr, &torque).ok() ||
        torque != 0) {
      last_error_ = "torque-off verification failed on id " +
                    std::to_string(joint.id);
      return false;
    }
  }
  passive_feedback_ready_ = true;
  return true;
}

bool CraneX7::readPassiveFeedback(std::vector<dxl::Feedback>& out) {
  if (!passive_feedback_ready_ || activated_ || thread_.joinable()) {
    last_error_ = "passive feedback is not prepared";
    return false;
  }
  if (!group_.readMotion(out).ok()) {
    last_error_ = "passive feedback read failed";
    return false;
  }
  for (auto& fb : out) {
    fb.position = std::remainder(fb.position, 2.0 * M_PI);
  }
  return true;
}

bool CraneX7::bestEffortRelease() {
  bool confirmed = true;
  for (const auto& joint : config_.joints) {
    // Until Drive Mode is verified, a goal write could itself enable
    // torque: torque off alone releases the servo.
    const bool zeroed =
        !drive_modes_verified_ ||
        io_.write16(joint.id, reg::kGoalCurrent.addr, 0).ok();
    const bool off = io_.write8(joint.id, reg::kTorqueEnable.addr, 0).ok();
    // The Bus Watchdog is the servo's last protection, as in deactivate():
    // clear it only after a confirmed torque-off (and zero goal current,
    // when one is written). A servo whose stop is unconfirmed keeps its
    // watchdog, so bus silence still stops it.
    if (zeroed && off) {
      io_.write8(joint.id, reg::kBusWatchdog.addr, 0);
    } else {
      confirmed = false;
    }
  }
  return confirmed;
}

bool CraneX7::verifyFeedbackRead() {
  const auto& f = options_.feedback_read;
  if (f.instruction != dxl::GroupedRead::kSync &&
      f.instruction != dxl::GroupedRead::kFastSync) {
    last_error_ = "the feedback read needs a grouped read instruction";
    return false;
  }
  const bool fast = f.instruction == dxl::GroupedRead::kFastSync;
  if (fast && !options_.bounded_read.enabled) {
    last_error_ = "Fast Sync Read needs the bounded read";
    return false;
  }
  if (!f.motion_only) return true;
  if (!options_.bounded_read.enabled) {
    last_error_ = "the motion-only feedback read needs the bounded read";
    return false;
  }
  if (!std::isfinite(f.aux_interval_s) || f.aux_interval_s < 0.0) {
    last_error_ = "the auxiliary read interval must be finite and at least 0";
    return false;
  }
  return true;
}

std::uint64_t CraneX7::fullReadEvery() const {
  const auto& f = options_.feedback_read;
  if (!f.motion_only) return 1;
  if (f.aux_interval_s == 0.0) return 0;
  // Whole cycles, rounded up; a quotient that is whole up to rounding
  // error (0.1 s / 2 ms) stays whole.
  const double cycles = f.aux_interval_s / options_.control_cycle_s;
  return std::max<std::uint64_t>(
      1, static_cast<std::uint64_t>(std::ceil(cycles - 1e-9)));
}

bool CraneX7::activateSteps() {
  if (!verifyServos() || !verifyDriveModes()) return false;
  const bool bounded = options_.bounded_read.enabled;
  // Before any torque write: the bounded read's bus profile, reads only.
  if (bounded && !verifyBusProfile()) return false;

  // EEPROM-side setup requires torque off; a previously triggered Bus
  // Watchdog (reads 0xFF, rejects goal writes) must be cleared before
  // the goal snap below, so write 0 first — verified on hardware after
  // a real USB-pull trip.
  for (const auto& joint : config_.joints) {
    if (const auto r = io_.write8(joint.id, reg::kTorqueEnable.addr, 0);
        !r.ok()) {
      last_error_ = failedOn("torque-off", joint.id, r);
      return false;
    }
    if (const auto r = io_.write8(joint.id, reg::kBusWatchdog.addr, 0);
        !r.ok()) {
      last_error_ = failedOn("bus-watchdog clear", joint.id, r);
      return false;
    }
  }
  if (!group_.setupIndirect().ok()) {
    last_error_ = "indirect map setup failed";
    return false;
  }
  limit_lo_.clear();
  limit_hi_.clear();
  servo_current_limit_amps_.clear();
  for (const auto& joint : config_.joints) {
    if (const auto r = io_.write8(joint.id, reg::kOperatingMode.addr,
                                  joint.operating_mode);
        !r.ok()) {
      last_error_ = failedOn("operating-mode write", joint.id, r);
      return false;
    }
  }

  // Preserve the established default, then let an explicitly loaded motor
  // parameter set override it while torque is still disabled. Operating Mode
  // must precede both because the servo resets gains and profiles on a mode
  // write.
  if (!writePositionPGain(options_.active_p_gain)) return false;
  if (options_.activation_configurator) {
    // The callback may rewrite Drive Mode (the parameter loader can), so
    // the check above no longer holds: no cleanup writes a goal until it
    // is repeated, whether the callback succeeds, fails or throws.
    drive_modes_verified_ = false;
    std::string error;
    if (!options_.activation_configurator(io_, &error)) {
      last_error_ = error.empty() ? "activation parameter setup failed"
                                  : error;
      return false;
    }
    if (!verifyDriveModes()) return false;
    // The configurator can rewrite these EEPROM registers too.
    if (bounded && !verifyBusProfile()) return false;
  }

  for (const auto& joint : config_.joints) {
    std::uint8_t torque = 1;
    if (!io_.read8(joint.id, reg::kTorqueEnable.addr, &torque).ok() ||
        torque != 0) {
      last_error_ = "activation configurator left torque enabled on id " +
                    std::to_string(joint.id);
      return false;
    }
    std::uint32_t lo = 0, hi = 0;
    if (!io_.read32(joint.id, reg::kMinPositionLimit.addr, &lo).ok() ||
        !io_.read32(joint.id, reg::kMaxPositionLimit.addr, &hi).ok()) {
      last_error_ = "limit read failed on id " + std::to_string(joint.id);
      return false;
    }
    limit_lo_.push_back(dxl::pulseToRad(static_cast<std::int32_t>(lo)) +
                        joint.pos_limit_margin);
    limit_hi_.push_back(dxl::pulseToRad(static_cast<std::int32_t>(hi)) -
                        joint.pos_limit_margin);
    std::uint16_t current_limit_raw = 0;
    if (!io_.read16(joint.id, reg::kCurrentLimit.addr,
                    &current_limit_raw).ok()) {
      last_error_ = "current-limit read failed on id " +
                    std::to_string(joint.id);
      return false;
    }
    servo_current_limit_amps_.push_back(
        dxl::currentToAmps(static_cast<std::int16_t>(current_limit_raw)));
  }

  // Snap goals to the present posture so torque-on commands no motion.
  // This HOLDS the arm only in position mode: current-mode goals are
  // zero (or the staged preload) — the arm is otherwise unsupported
  // until the first controller command.
  std::vector<dxl::Feedback> present;
  if (!readAll(present)) {
    last_error_ = "present-state read failed";
    return false;
  }
  std::vector<double> zeros(config_.joints.size(), 0.0);
  std::vector<double> positions(config_.joints.size());
  for (std::size_t i = 0; i < present.size(); ++i) {
    positions[i] = present[i].position;
  }
  std::vector<double> activation_currents = zeros;
  if (config_.joints.front().operating_mode == 5) {
    std::vector<std::uint8_t> flags;
    limitCurrentMagnitudes(cbp_activation_limits_amps_,
                           &activation_currents, &flags);
    for (std::size_t i = 0; i < flags.size(); ++i) {
      if (flags[i] != 0) {
        last_error_ = "current-based position activation ceiling clipped "
                      "on joint " +
                      std::to_string(i) + " — refusing";
        return false;
      }
    }
  }
  if (!group_.writeGoals(activation_currents, zeros, positions).ok()) {
    last_error_ = "goal snap failed";
    return false;
  }

  const std::uint8_t watchdog_units = watchdogUnits();
  for (const auto& joint : config_.joints) {
    if (const auto r =
            io_.write8(joint.id, reg::kBusWatchdog.addr, watchdog_units);
        !r.ok()) {
      last_error_ = failedOn("bus-watchdog arm", joint.id, r);
      return false;
    }
  }
  // The watchdog read back, then the bounded read armed, before torque-on.
  if (bounded && !armBoundedRead()) return false;

  // Current-mode activation preload: written while torque is still off
  // (the register accepts it and it takes effect at the enable
  // instant), through the SAME limiter as writeCurrents, against the
  // present-state read above. A failed preload fails the activation —
  // the caller's rollback releases everything.
  if (!preload_amps_.empty()) {
    for (const auto& joint : config_.joints) {
      if (joint.operating_mode != 0) {  // EVERY joint, not the first
        last_error_ = "activation preload requires current mode on all "
                      "joints (id " + std::to_string(joint.id) + ")";
        return false;
      }
    }
    if (preload_amps_.size() != config_.joints.size()) {
      last_error_ = "activation preload size mismatch";
      return false;
    }
    std::vector<double> limited;
    std::vector<std::uint8_t> flags;
    limitCurrents(preload_amps_, present, &limited, &flags);
    for (std::size_t i = 0; i < flags.size(); ++i) {
      if (flags[i] != 0) {  // a limited gravity preload cannot hold
        last_error_ = "activation preload clipped/gated on joint " +
                      std::to_string(i) + " — refusing";
        return false;
      }
    }
    if (!group_.writeGoalCurrents(limited).ok()) {
      last_error_ = "activation preload write failed";
      return false;
    }
  }

  for (const auto& joint : config_.joints) {
    if (const auto r = io_.write8(joint.id, reg::kTorqueEnable.addr, 1);
        !r.ok()) {
      last_error_ = failedOn("torque-on", joint.id, r);
      return false;
    }
  }
  return true;
}

bool CraneX7::deactivate() {
  stopThread();
  preload_amps_.clear();
  cbp_activation_limits_amps_.clear();
  // Once quiesced, the deadline watchdog has silenced the bus so the
  // servo Bus Watchdog can stop the servos — ANY further instruction
  // packet here (including these stop/torque-off writes) would feed
  // that watchdog and defeat the stop. The flag is re-checked between
  // transactions so a quiesce landing mid-sequence suppresses the
  // remainder; the quiesced cleanup only marks the session inactive.
  bool ok = true;
  // zero goal currents (relevant in current mode; harmless otherwise),
  // but only once this activation read Drive Mode bit 3 clear: before
  // that, a goal write could itself switch a torque-off servo on, and
  // torque-off alone is the stop
  const bool zero_goals = drive_modes_verified_;
  std::vector<bool> zeroed(config_.joints.size(), !zero_goals);
  for (std::size_t i = 0; zero_goals && i < config_.joints.size(); ++i) {
    if (quiesced_.load()) break;
    zeroed[i] =
        io_.write16(config_.joints[i].id, reg::kGoalCurrent.addr, 0).ok();
    ok &= zeroed[i];
  }
  for (std::size_t i = 0; i < config_.joints.size(); ++i) {
    if (quiesced_.load()) break;
    const bool off =
        io_.write8(config_.joints[i].id, reg::kTorqueEnable.addr, 0).ok();
    // The firmware Bus Watchdog is a servo's LAST protection: disarm
    // it only after a CONFIRMED zero (when one is written) + torque-off.
    // A joint whose stop writes failed must keep its watchdog armed, so
    // the caller's escalation (bus silence) still stops it — disarming
    // first could leave a torqued servo with no watchdog (review finding).
    if (!(zeroed[i] && off)) {
      ok = false;
      continue;
    }
    if (quiesced_.load()) break;
    ok &= io_.write8(config_.joints[i].id, reg::kBusWatchdog.addr, 0).ok();
  }
  activated_ = false;
  drive_modes_verified_ = false;  // the session's check ends with it
  inline_cycles_ = false;
  disarmBoundedRead();  // no transmission: safe even when quiesced
  return ok && !quiesced_.load();
}

bool CraneX7::readAll(std::vector<dxl::Feedback>& out) {
  return readFeedback(out, /*full=*/true, nullptr);
}

bool CraneX7::readFeedback(std::vector<dxl::Feedback>& out, bool full,
                           std::vector<dxl::Feedback>* auxiliary) {
  const dxl::IoResult r =
      full ? group_.readAll(out) : group_.readMotionWindow(out);
  if (!r.ok()) return false;
  if (auxiliary != nullptr) {
    if (full) {
      // Reserved at the thread's start, so the copy does not allocate.
      *auxiliary = out;
    } else {
      for (std::size_t i = 0; i < out.size() && i < auxiliary->size();
           ++i) {
        out[i].voltage = (*auxiliary)[i].voltage;
        out[i].temperature = (*auxiliary)[i].temperature;
      }
    }
  }
  // In current/velocity modes the servo reports MULTI-TURN position, so
  // hand-moving a limp joint across the encoder boundary leaves a
  // +/-2pi offset in every later reading (observed 2026-07-21: the
  // twist read +6.54 rad after repositioning, which made its soft
  // position limit gate block every positive current for a whole run).
  // All CRANE-X7 joint ranges fit inside one turn, so the principal
  // angle is the physical truth.
  for (auto& fb : out) {
    fb.position = std::remainder(fb.position, 2.0 * M_PI);
  }
  std::lock_guard<std::mutex> lock(state_mutex_);
  feedback_ = out;
  feedback_time_ = now_();
  ++feedback_seq_;
  return true;
}

std::vector<dxl::Feedback> CraneX7::lastFeedback() const {
  std::lock_guard<std::mutex> lock(state_mutex_);
  return feedback_;
}

CraneX7::StampedFeedback CraneX7::lastFeedbackStamped(
    arm::CommandSnapshot* cmds) const {
  std::lock_guard<std::mutex> lock(state_mutex_);
  if (cmds != nullptr) {
    cmds->applied = applied_rec_;
    cmds->last_attempt = attempt_rec_;
  }
  return {feedback_, feedback_time_, feedback_seq_};
}

CraneX7::StampedFeedback CraneX7::waitFeedbackStamped(
    std::uint64_t last_seen, arm::CommandSnapshot* cmds) {
  std::unique_lock<std::mutex> lock(state_mutex_);
  if (!thread_run_.load() || quiesced_.load()) return {};
  feedback_cv_.wait(lock, [this, last_seen] {
    const bool window_ready =
        !synchronize_commands_ ||
        (command_window_open_ &&
         command_window_feedback_seq_ == feedback_seq_);
    return (feedback_seq_ > last_seen && window_ready) ||
           !thread_run_.load() || quiesced_.load();
  });
  if (!thread_run_.load() || quiesced_.load() ||
      feedback_seq_ <= last_seen) {
    return {};
  }
  stampControllerWake();
  if (cmds != nullptr) {
    cmds->applied = applied_rec_;
    cmds->last_attempt = attempt_rec_;
  }
  return {feedback_, feedback_time_, feedback_seq_};
}

bool CraneX7::requireMode(std::uint8_t mode, const char* what) {
  for (const auto& joint : config_.joints) {
    if (joint.operating_mode != mode) {
      last_error_ = std::string(what) + " rejected: joint '" + joint.name +
                    "' is configured for operating mode " +
                    std::to_string(joint.operating_mode);
      return false;
    }
  }
  return true;
}

bool CraneX7::requireSize(std::size_t n, const char* what) {
  if (n == config_.joints.size()) return true;
  last_error_ = std::string(what) + " rejected: got " + std::to_string(n) +
                " values for " + std::to_string(config_.joints.size()) +
                " joints";
  return false;
}

bool CraneX7::requireActive(const char* what) {
  if (activated_) return true;
  // The limit arrays are read from the servos during activation — a
  // pre-activation command would index them empty.
  last_error_ = std::string(what) + " rejected: not activated";
  return false;
}

bool CraneX7::writePositions(const std::vector<double>& rad,
                             WriteOutcome* out) {
  if (escalated_) return false;
  if (!requireActive("position command")) return false;
  if (!requireMode(3, "position command")) return false;
  if (!requireSize(rad.size(), "position command")) return false;
  std::vector<double> local_values;
  std::vector<std::uint8_t> local_flags;
  auto& clamped = out != nullptr ? out->values : local_values;
  auto& flags = out != nullptr ? out->flags : local_flags;
  clamped.resize(rad.size());
  flags.assign(rad.size(), 0);
  for (std::size_t i = 0; i < rad.size(); ++i) {
    clamped[i] = std::clamp(rad[i], limit_lo_[i], limit_hi_[i]);
    if (clamped[i] != rad[i]) flags[i] |= arm::kCmdClamped;
  }
  if (out != nullptr) out->bus_write_start = std::chrono::steady_clock::now();
  if (!group_.writeGoalPositions(clamped).ok()) return false;
  last_command_ = now_();
  return true;
}

bool CraneX7::writeVelocities(const std::vector<double>& rad_s,
                              WriteOutcome* out) {
  return writeVelocitiesWithFeedback(rad_s, lastFeedback(), out);
}

bool CraneX7::writeVelocitiesWithFeedback(
    const std::vector<double>& rad_s,
    const std::vector<dxl::Feedback>& fb, WriteOutcome* out) {
  if (escalated_) return false;
  if (!requireActive("velocity command")) return false;
  if (!requireMode(1, "velocity command")) return false;
  if (!requireSize(rad_s.size(), "velocity command")) return false;
  if (fb.size() != config_.joints.size()) {
    last_error_ = "velocity command rejected: no position feedback yet "
                  "(software limits need it)";
    return false;
  }
  std::vector<double> local_values;
  std::vector<std::uint8_t> local_flags;
  auto& limited = out != nullptr ? out->values : local_values;
  auto& flags = out != nullptr ? out->flags : local_flags;
  limited.resize(rad_s.size());
  flags.assign(rad_s.size(), 0);
  for (std::size_t i = 0; i < rad_s.size(); ++i) {
    const double vmax = config_.joints[i].velocity_limit;
    double v = std::clamp(rad_s[i], -vmax, vmax);
    if (v != rad_s[i]) flags[i] |= arm::kCmdClamped;
    // On-servo position limits are inactive outside position mode:
    // zero any command that drives a joint past a limit.
    if ((fb[i].position >= limit_hi_[i] && v > 0.0) ||
        (fb[i].position <= limit_lo_[i] && v < 0.0)) {
      v = 0.0;
      flags[i] |= arm::kCmdGated;
    }
    limited[i] = v;
  }
  if (out != nullptr) out->bus_write_start = std::chrono::steady_clock::now();
  if (!group_.writeGoalVelocities(limited).ok()) return false;
  last_command_ = now_();
  return true;
}

bool CraneX7::writeCurrents(const std::vector<double>& amps,
                            WriteOutcome* out) {
  return writeCurrentsWithFeedback(amps, lastFeedback(), out);
}

bool CraneX7::writeCurrentsWithFeedback(
    const std::vector<double>& amps, const std::vector<dxl::Feedback>& fb,
    WriteOutcome* out) {
  if (escalated_) return false;
  if (!requireActive("current command")) return false;
  if (!requireMode(0, "current command")) return false;
  if (!requireSize(amps.size(), "current command")) return false;
  if (fb.size() != config_.joints.size()) {
    last_error_ = "current command rejected: no position feedback yet "
                  "(software limits need it)";
    return false;
  }
  std::vector<double> local_values;
  std::vector<std::uint8_t> local_flags;
  auto* limited = out != nullptr ? &out->values : &local_values;
  auto* flags = out != nullptr ? &out->flags : &local_flags;
  limitCurrents(amps, fb, limited, flags);
  if (out != nullptr) out->bus_write_start = std::chrono::steady_clock::now();
  if (!group_.writeGoalCurrents(*limited).ok()) return false;
  last_command_ = now_();
  return true;
}

bool CraneX7::writeCurrentBasedPositions(
    const std::vector<double>& rad,
    const std::vector<double>& current_limit_amps, WriteOutcome* out) {
  return writeCurrentBasedPositionsWithFeedback(
      rad, current_limit_amps, lastFeedback(), out);
}

bool CraneX7::requireInline(const char* what, bool begun) {
  if (escalated_) {
    last_error_ = std::string(what) + " rejected: escalated";
    return false;
  }
  if (quiesced_.load()) {
    // The bus must stay silent so the servo Bus Watchdogs stop the arm.
    last_error_ = std::string(what) + " rejected: quiesced";
    return false;
  }
  if (!requireActive(what)) return false;
  if (thread_.joinable()) {
    last_error_ = std::string(what) +
                  " rejected: the background thread is running";
    return false;
  }
  if (!requireMode(0, what)) return false;
  if (begun && !inline_cycles_) {
    last_error_ = std::string(what) +
                  " rejected: inline cycles not begun in this activation";
    return false;
  }
  return true;
}

bool CraneX7::beginInlineCycles() {
  inline_cycles_ = false;
  if (!requireInline("inline cycles", /*begun=*/false)) return false;
  // As the background thread seeds its own: voltage and temperature for
  // the motion-only read come from the last feedback (activation's or a
  // later read's) until the first inline full read refreshes them. Reserved
  // here, so the full reads' copies into it never allocate.
  inline_auxiliary_.reserve(config_.joints.size());
  {
    std::lock_guard<std::mutex> lock(state_mutex_);
    inline_auxiliary_ = feedback_;
  }
  inline_full_due_in_ = 0;  // the first inline read is a full one
  inline_cycles_ = true;
  return true;
}

CraneX7::CycleRead CraneX7::readCycle(std::vector<dxl::Feedback>& out) {
  CycleRead result;
  if (!requireInline("inline read", /*begun=*/true)) return result;
  // The full window every read (1), every n reads from the first, or never
  // (0); inline_full_due_in_ counts the reads until the next one. The
  // background thread's schedule, kept apart from it.
  const std::uint64_t full_every = fullReadEvery();
  const bool full =
      full_every == 1 || (full_every > 1 && inline_full_due_in_ == 0);
  result.full = full;
  const bool fresh =
      readFeedback(out, full,
                   options_.feedback_read.motion_only ? &inline_auxiliary_
                                                      : nullptr);
  if (full_every > 1) {
    // A failed full read stays due.
    if (!full) {
      --inline_full_due_in_;
    } else if (fresh) {
      inline_full_due_in_ = full_every - 1;
    }
  }
  if (!fresh) {
    last_error_ = "inline read failed";
    return result;
  }
  std::lock_guard<std::mutex> lock(state_mutex_);
  result.ok = true;
  result.time = feedback_time_;
  result.seq = feedback_seq_;
  return result;
}

bool CraneX7::writeCycleCurrents(const std::vector<double>& amps,
                                 const std::vector<dxl::Feedback>& feedback,
                                 WriteOutcome* out) {
  if (!requireInline("inline current command", /*begun=*/true)) return false;
  return writeCurrentsWithFeedback(amps, feedback, out);
}

bool CraneX7::writeCurrentBasedPositionsWithFeedback(
    const std::vector<double>& rad,
    const std::vector<double>& current_limit_amps,
    const std::vector<dxl::Feedback>& feedback, WriteOutcome* out) {
  (void)feedback;
  if (escalated_) return false;
  if (!requireActive("current-based position command")) return false;
  if (!requireMode(5, "current-based position command")) return false;
  if (!requireSize(rad.size(), "current-based position command") ||
      !requireSize(current_limit_amps.size(),
                   "current-based position effort ceiling")) {
    return false;
  }
  std::vector<double> local_positions;
  std::vector<double> local_currents;
  std::vector<std::uint8_t> local_flags;
  auto& positions = out != nullptr ? out->values : local_positions;
  auto& currents = out != nullptr ? out->auxiliary : local_currents;
  auto& flags = out != nullptr ? out->flags : local_flags;
  positions.resize(rad.size());
  flags.assign(rad.size(), 0);
  for (std::size_t i = 0; i < rad.size(); ++i) {
    positions[i] = std::clamp(rad[i], limit_lo_[i], limit_hi_[i]);
    if (positions[i] != rad[i]) flags[i] |= arm::kCmdClamped;
  }
  std::vector<std::uint8_t> current_flags;
  limitCurrentMagnitudes(current_limit_amps, &currents, &current_flags);
  for (std::size_t i = 0; i < flags.size(); ++i) flags[i] |= current_flags[i];
  const std::vector<double> zeros(rad.size(), 0.0);
  if (out != nullptr) out->bus_write_start = std::chrono::steady_clock::now();
  if (!group_.writeGoals(currents, zeros, positions).ok()) return false;
  last_command_ = now_();
  return true;
}

bool CraneX7::setTargetPositions(const std::vector<double>& rad,
                                 std::uint64_t* seq, double* time) {
  return setTargets(rad, nullptr, 0, 0.0, false, seq, time);
}

bool CraneX7::setTargets(const std::vector<double>& values,
                         const std::vector<double>* auxiliary,
                         std::uint64_t source_feedback_seq,
                         double source_feedback_time, bool tagged,
                         std::uint64_t* seq, double* time) {
  if (!requireSize(values.size(), "target submission")) return false;
  if (auxiliary != nullptr &&
      !requireSize(auxiliary->size(), "auxiliary target submission")) {
    return false;
  }
  const double submit_time = now_();
  std::unique_lock<std::mutex> lock(state_mutex_);
  if (tagged) {
    const double age = submit_time - source_feedback_time;
    const double deadline = options_.controller_deadline_s > 0.0
                                ? options_.controller_deadline_s
                                : options_.control_cycle_s;
    {
      std::lock_guard<std::mutex> cycle_lock(cycle_mutex_);
      if (std::isfinite(age) && age >= 0.0) {
        stats_.max_feedback_age_at_submission_s =
            std::max(stats_.max_feedback_age_at_submission_s, age);
      }
    }
    if (source_feedback_seq == 0 ||
        source_feedback_seq != feedback_seq_ || !std::isfinite(age) ||
        age < 0.0 || age > deadline ||
        (synchronize_commands_ &&
         (!command_window_open_ || source_feedback_seq !=
                                      command_window_feedback_seq_))) {
      // Arm the submission deadman even for the first rejected attempt:
      // a caller that ignores false cannot leave the default target flowing
      // indefinitely while being exempt as a monitor-only session.
      submission_armed_ = true;
      last_submission_ = submit_time;
      {
        std::lock_guard<std::mutex> cycle_lock(cycle_mutex_);
        ++stats_.stale_submissions;
      }
      last_error_ = "target submission rejected: source feedback is stale";
      if (seq != nullptr) *seq = 0;
      if (time != nullptr) *time = submit_time;
      return false;
    }
  }
  targets_ = values;
  auxiliary_targets_ = auxiliary != nullptr ? *auxiliary
                                             : std::vector<double>{};
  have_targets_ = true;
  // Submission freshness feeds the deadman: the background thread's own
  // retransmissions refresh last_command_, so without this a frozen
  // CONTROLLER would leave the last command active forever while both
  // watchdog layers stay fed.
  last_submission_ = submit_time;
  submission_armed_ = true;
  // Sequence + timestamp stored atomically with the targets: the
  // thread's write attempts carry this sequence, so requested-to-
  // applied causality stays unambiguous.
  ++target_seq_;
  target_submit_time_ = last_submission_;
  target_submit_ns_ = timingNs(std::chrono::steady_clock::now());
  target_source_feedback_seq_ = tagged ? source_feedback_seq : 0;
  target_source_feedback_time_ = tagged ? source_feedback_time : 0.0;
  if (seq != nullptr) *seq = target_seq_;
  if (time != nullptr) *time = target_submit_time_;
  lock.unlock();
  target_cv_.notify_all();
  return true;
}
bool CraneX7::setTargetVelocities(const std::vector<double>& rad_s,
                                  std::uint64_t* seq, double* time) {
  return setTargetPositions(rad_s, seq, time);  // same storage; units
                                                // follow the mode
}
bool CraneX7::setTargetCurrents(const std::vector<double>& amps,
                                std::uint64_t* seq, double* time) {
  return setTargetPositions(amps, seq, time);
}

bool CraneX7::setTargetCurrentBasedPositions(
    const std::vector<double>& rad,
    const std::vector<double>& current_limit_amps, std::uint64_t* seq,
    double* time) {
  return setTargets(rad, &current_limit_amps, 0, 0.0, false, seq, time);
}

bool CraneX7::setTargetPositionsFromFeedback(
    const std::vector<double>& rad, std::uint64_t source_feedback_seq,
    double source_feedback_time, std::uint64_t* seq, double* time) {
  return setTargets(rad, nullptr, source_feedback_seq, source_feedback_time,
                    true, seq, time);
}

bool CraneX7::setTargetVelocitiesFromFeedback(
    const std::vector<double>& rad_s, std::uint64_t source_feedback_seq,
    double source_feedback_time, std::uint64_t* seq, double* time) {
  return setTargets(rad_s, nullptr, source_feedback_seq, source_feedback_time,
                    true, seq, time);
}

bool CraneX7::setTargetCurrentsFromFeedback(
    const std::vector<double>& amps, std::uint64_t source_feedback_seq,
    double source_feedback_time, std::uint64_t* seq, double* time) {
  return setTargets(amps, nullptr, source_feedback_seq, source_feedback_time,
                    true, seq, time);
}

bool CraneX7::setTargetCurrentBasedPositionsFromFeedback(
    const std::vector<double>& rad,
    const std::vector<double>& current_limit_amps,
    std::uint64_t source_feedback_seq, double source_feedback_time,
    std::uint64_t* seq, double* time) {
  return setTargets(rad, &current_limit_amps, source_feedback_seq,
                    source_feedback_time, true, seq, time);
}

bool CraneX7::startThread(bool synchronize_commands) {
  if (thread_.joinable()) return true;
  if (!activated_) {
    last_error_ = "startThread: activate first";
    return false;
  }
  if (!std::isfinite(options_.control_cycle_s) ||
      options_.control_cycle_s <= 0.0) {
    last_error_ = "startThread: control cycle must be finite and positive";
    return false;
  }
  if (!std::isfinite(options_.controller_deadline_s) ||
      options_.controller_deadline_s < 0.0) {
    last_error_ =
        "startThread: controller deadline must be finite and nonnegative";
    return false;
  }
  if (synchronize_commands &&
      (!std::isfinite(options_.controller_write_margin_s) ||
       options_.controller_write_margin_s < 0.0 ||
       options_.controller_write_margin_s >= options_.control_cycle_s)) {
    last_error_ = "startThread: controller write margin must be finite, "
                  "nonnegative, and shorter than the control cycle";
    return false;
  }
  const auto mode = config_.joints.front().operating_mode;
  for (const auto& joint : config_.joints) {
    if (joint.operating_mode != mode) {
      last_error_ = "startThread: mixed operating modes in the group";
      return false;
    }
  }
  {
    // default target: hold the present state (positions) / stay still
    std::lock_guard<std::mutex> lock(state_mutex_);
    synchronize_commands_ = synchronize_commands;
    command_window_open_ = false;
    command_window_feedback_seq_ = 0;
    if (!have_targets_) {
      targets_.assign(config_.joints.size(), 0.0);
      if (mode == 3) {
        for (std::size_t i = 0; i < feedback_.size(); ++i) {
          targets_[i] = feedback_[i].position;
        }
      } else if (mode == 0 && !preload_amps_.empty()) {
        // keep the activation preload flowing (the writer re-clamps
        // every cycle) until the first controller submission
        targets_ = preload_amps_;
      } else if (mode == 5) {
        for (std::size_t i = 0; i < feedback_.size(); ++i) {
          targets_[i] = feedback_[i].position;
        }
        auxiliary_targets_ = cbp_activation_limits_amps_;
      }
      have_targets_ = true;
    }
  }
  if (options_.timing_ring_capacity > 0 && timing_ring_ == nullptr) {
    timing_ring_ = std::make_unique<util::SpscRing<CycleRecord>>(
        options_.timing_ring_capacity);
  }
  ++thread_segment_;
  thread_run_.store(true);
  thread_ = std::thread(&CraneX7::threadLoop, this);
  return true;
}

void CraneX7::stopThread() {
  if (!thread_.joinable()) return;
  thread_run_.store(false);
  feedback_cv_.notify_all();
  target_cv_.notify_all();
  if (std::this_thread::get_id() == thread_.get_id()) {
    // called from the thread itself (deadman escalation path): just
    // signal; the loop exits on its own and join happens later
    return;
  }
  thread_.join();
  if (quiesced_.load()) return;  // the bus must stay silent
  // Safety on stop: zero motion-producing targets (vendor parity).
  const auto mode = config_.joints.front().operating_mode;
  const std::vector<double> zeros(config_.joints.size(), 0.0);
  if (mode == 1) {
    group_.writeGoalVelocities(zeros);
  } else if (mode == 0) {
    group_.writeGoalCurrents(zeros);
  }
}

CraneX7::CycleStats CraneX7::cycleStats() const {
  std::lock_guard<std::mutex> lock(cycle_mutex_);
  return stats_;
}

std::uint64_t CraneX7::waitCycle(std::uint64_t last_seen) {
  std::unique_lock<std::mutex> lock(cycle_mutex_);
  if (!thread_run_.load()) return 0;
  cycle_cv_.wait(lock, [this, last_seen] {
    return cycle_seq_ > last_seen || !thread_run_.load();
  });
  return cycle_seq_;
}

std::uint64_t CraneX7::waitFeedback(std::uint64_t last_seen) {
  std::unique_lock<std::mutex> lock(state_mutex_);
  if (!thread_run_.load() || quiesced_.load()) return 0;
  feedback_cv_.wait(lock, [this, last_seen] {
    const bool window_ready =
        !synchronize_commands_ ||
        (command_window_open_ &&
         command_window_feedback_seq_ == feedback_seq_);
    return (feedback_seq_ > last_seen && window_ready) ||
           !thread_run_.load() || quiesced_.load();
  });
  if (quiesced_.load() || feedback_seq_ <= last_seen) return 0;
  stampControllerWake();
  return feedback_seq_;
}

void CraneX7::stampControllerWake() {
  // Caller holds state_mutex_. Only the first controller return for an
  // open window counts: arm::run's step() and readState() both wait on
  // the same window, and the second return is not a handoff.
  if (synchronize_commands_ && command_window_open_ &&
      window_controller_wake_ns_ < 0) {
    window_controller_wake_ns_ = timingNs(std::chrono::steady_clock::now());
  }
}

bool CraneX7::popCycleRecord(CycleRecord* out) {
  return timing_ring_ != nullptr && timing_ring_->pop(out);
}

void CraneX7::requestQuiesce() {
  quiesced_.store(true);
  feedback_cv_.notify_all();
  target_cv_.notify_all();
}

void CraneX7::threadLoop() {
  const auto cycle = std::chrono::duration_cast<
      std::chrono::steady_clock::duration>(
      std::chrono::duration<double>(options_.control_cycle_s));
  const auto write_margin = std::chrono::duration_cast<
      std::chrono::steady_clock::duration>(
      std::chrono::duration<double>(options_.controller_write_margin_s));
  const auto mode = config_.joints.front().operating_mode;
  auto next = std::chrono::steady_clock::now() + cycle;

  std::vector<dxl::Feedback> fb;
  std::vector<double> targets;
  std::vector<double> auxiliary_targets;
  fb.reserve(config_.joints.size());
  // The cycle's feedback starts empty, whatever the read: until this
  // thread's first successful read, the writers that need feedback (the
  // current and velocity limit gates) refuse rather than command from an
  // older state. A motion-only read takes voltage and temperature from
  // `auxiliary` instead: activation's full read, then each full read of
  // this thread.
  const bool motion_only = options_.feedback_read.motion_only;
  std::vector<dxl::Feedback> auxiliary;
  if (motion_only) {
    auxiliary.reserve(config_.joints.size());
    std::lock_guard<std::mutex> lock(state_mutex_);
    auxiliary = feedback_;
  }
  // The full window every cycle (1), every n cycles from the first, or
  // never (0); full_due_in counts the cycles until the next one.
  const std::uint64_t full_every = fullReadEvery();
  std::uint64_t full_due_in = 0;
  targets.reserve(config_.joints.size());
  auxiliary_targets.reserve(config_.joints.size());
  WriteOutcome outcome;
  outcome.values.reserve(config_.joints.size());
  outcome.flags.reserve(config_.joints.size());
  int failed_reads_row = 0;
  int failed_writes_row = 0;
  // Per thread run (the applied-target record's cycle numbers); timing
  // records use the lifetime count and this run's segment instead.
  std::uint64_t cycle_number = 0;
  const std::uint32_t segment = thread_segment_;
  auto cycle_started = std::chrono::steady_clock::now();
  using Clock = std::chrono::steady_clock;
  // This cycle's timing record, completed and published by end_cycle.
  // Fixed-size, so recording never allocates on this thread.
  CycleRecord cycle_rec;
  auto scheduled_wake = cycle_started;
  std::int64_t prev_wake_ns = -1;
  const auto end_cycle = [&] {
    const auto finished = std::chrono::steady_clock::now();
    const auto advance = advanceCycleDeadline(next, finished, cycle);
    cycle_rec.cycle_end_ns = timingNs(finished);
    cycle_rec.skipped_periods =
        static_cast<std::uint32_t>(advance.skipped_periods);
    const double cycle_time_s =
        std::chrono::duration<double>(finished - cycle_started).count();
    const double lateness_s =
        std::chrono::duration<double>(advance.lateness).count();
    {
      std::lock_guard<std::mutex> lock(cycle_mutex_);
      ++cycle_seq_;
      ++stats_.cycles;
      cycle_rec.cycle = stats_.cycles;
      if (cycle_rec.deadline_miss) ++stats_.controller_deadline_misses;
      if (advance.skipped_periods > 0) ++stats_.overruns;
      stats_.skipped_periods += advance.skipped_periods;
      stats_.max_cycle_time_s =
          std::max(stats_.max_cycle_time_s, cycle_time_s);
      stats_.max_lateness_s = std::max(stats_.max_lateness_s, lateness_s);
      accumulateCycleTiming(cycle_rec, prev_wake_ns, &stats_.timing);
      if (timing_ring_ != nullptr && !timing_ring_->push(cycle_rec)) {
        ++stats_.timing_drops;
      }
    }
    cycle_cv_.notify_all();
    prev_wake_ns = cycle_rec.wake_ns;
    scheduled_wake = advance.wake_time;
    std::this_thread::sleep_until(advance.wake_time);
    next = advance.wake_time + cycle;
    cycle_started = std::chrono::steady_clock::now();
  };
  while (thread_run_.load()) {
    ++cycle_number;
    cycle_rec = CycleRecord{};
    cycle_rec.segment = segment;
    cycle_rec.scheduled_wake_ns = timingNs(scheduled_wake);
    cycle_rec.wake_ns = timingNs(cycle_started);
    bool read_ok = false;
    // Quiesce gates: before the read and again before the write. Once
    // requested, no further instruction packet leaves this thread —
    // reads count against the servo Bus Watchdog too, and the ensuing
    // bus silence is what lets the servos stop themselves. Cycle
    // bookkeeping stays alive so waitCycle()/stopThread() remain
    // responsive.
    if (!quiesced_.load()) {
      const bool full =
          full_every == 1 || (full_every > 1 && full_due_in == 0);
      cycle_rec.read_len = static_cast<std::uint16_t>(
          full ? dxl::SyncGroup::kFeedbackSlots
               : dxl::SyncGroup::kMotionSlots);
      cycle_rec.read_start_ns = timingNs(Clock::now());
      const bool fresh =
          readFeedback(fb, full, motion_only ? &auxiliary : nullptr);
      if (full_every > 1) {
        // A failed full read stays due.
        if (!full) {
          --full_due_in;
        } else if (fresh) {
          full_due_in = full_every - 1;
        }
      }
      if (fresh) {
        read_ok = true;
        failed_reads_row = 0;
      } else {
        ++failed_reads_row;
        std::lock_guard<std::mutex> lock(cycle_mutex_);
        ++stats_.read_failures;
      }
      cycle_rec.read_end_ns = timingNs(Clock::now());
      cycle_rec.read_ok = read_ok;
      const dxl::SyncReadTiming io_timing = io_.lastSyncReadTiming();
      if (io_timing.sent) {
        cycle_rec.instr_return_ns = timingNs(io_timing.instruction_sent);
      }
      if (io_timing.replies > 0) {
        cycle_rec.first_reply_ns = timingNs(io_timing.first_reply);
        cycle_rec.last_reply_ns = timingNs(io_timing.last_reply);
      }
    }
    if (quiesced_.load()) {
      end_cycle();
      continue;
    }
    std::uint64_t tseq = 0;
    std::uint64_t source_feedback_seq = 0;
    double source_feedback_time = 0.0;
    bool controller_deadline_missed = false;
    {
      std::unique_lock<std::mutex> lock(state_mutex_);
      if (synchronize_commands_ && read_ok) {
        const auto target_before_window = target_seq_;
        command_window_feedback_seq_ = feedback_seq_;
        window_controller_wake_ns_ = -1;
        command_window_open_ = true;
        cycle_rec.window_open_ns = timingNs(Clock::now());
        feedback_cv_.notify_all();
        target_cv_.wait_until(
            lock, next - write_margin, [this, target_before_window] {
              return target_seq_ != target_before_window ||
                     !thread_run_.load() || quiesced_.load();
        });
        const bool received = target_seq_ != target_before_window;
        command_window_open_ = false;
        controller_deadline_missed =
            !received && submission_armed_ && thread_run_.load() &&
            !quiesced_.load();
        cycle_rec.deadline_miss = controller_deadline_missed;
        cycle_rec.controller_wake_ns = window_controller_wake_ns_;
        if (received) cycle_rec.submit_ns = target_submit_ns_;
        cycle_rec.command_kind =
            received ? CommandKind::kFresh
            : controller_deadline_missed && mode == 1
                ? CommandKind::kZeroVelocityFallback
                : CommandKind::kFallback;
      } else {
        cycle_rec.command_kind = synchronize_commands_
                                     ? CommandKind::kFallback
                                     : CommandKind::kPeriodic;
      }
      cycle_rec.feedback_seq = feedback_seq_;
      targets = targets_;
      auxiliary_targets = auxiliary_targets_;
      tseq = target_seq_;
      source_feedback_seq = target_source_feedback_seq_;
      source_feedback_time = target_source_feedback_time_;
    }
    // A missed velocity update must not keep driving indefinitely. Position
    // mode naturally holds the preceding goal; current mode retains one
    // bounded prior command and is terminated by the submission deadman if
    // the controller does not recover.
    if (controller_deadline_missed && mode == 1) {
      std::fill(targets.begin(), targets.end(), 0.0);
    }
    if (quiesced_.load() || !thread_run_.load()) {
      cycle_rec.command_kind = CommandKind::kNone;
      end_cycle();
      continue;
    }
    bool wrote_ok = false;
    outcome.bus_write_start = {};
    cycle_rec.limit_start_ns = timingNs(Clock::now());
    switch (mode) {
      case 3: wrote_ok = writePositions(targets, &outcome); break;
      case 1:
        wrote_ok = writeVelocitiesWithFeedback(targets, fb, &outcome);
        break;
      case 0:
        wrote_ok = writeCurrentsWithFeedback(targets, fb, &outcome);
        break;
      case 5:
        wrote_ok = writeCurrentBasedPositionsWithFeedback(
            targets, auxiliary_targets, fb, &outcome);
        break;
      default: break;
    }
    cycle_rec.write_return_ns = timingNs(Clock::now());
    cycle_rec.write_ok = wrote_ok;
    if (outcome.bus_write_start != Clock::time_point{}) {
      cycle_rec.bus_write_start_ns = timingNs(outcome.bus_write_start);
    }
    const double write_time = now_();
    {
      // Every attempt lands in the attempt record; only a SUCCESS may
      // touch the applied record — and its first_-fields only on the
      // first success of a NEW sequence, so retransmissions never
      // rewrite first-application facts while the latest transmission
      // owns the current limit/gate state (re-evaluated every write).
      std::lock_guard<std::mutex> lock(state_mutex_);
      attempt_rec_ = {true, tseq, write_time, wrote_ok};
      if (wrote_ok) {
        auto& rec = applied_rec_;
        if (!rec.valid || rec.target_seq != tseq) {
          rec.target_seq = tseq;
          rec.source_feedback_seq = source_feedback_seq;
          rec.source_feedback_time = source_feedback_time;
          rec.first_cycle = cycle_number;
          rec.first_time = write_time;
          rec.valid = true;
        }
        rec.latest_cycle = cycle_number;
        rec.latest_time = write_time;
        rec.mode = mode;
        for (std::size_t i = 0; i < outcome.values.size() &&
                                i < static_cast<std::size_t>(
                                        model::kCanonicalDof);
             ++i) {
          // mode-native units: current mode converts A -> Nm
          rec.applied[i] =
              mode == 0 ? outcome.values[i] * dxl::torqueConstant(
                                                  config_.joints[i]
                                                      .model_number)
                        : outcome.values[i];
          rec.effort_limit[i] =
              mode == 5 && i < outcome.auxiliary.size()
                  ? outcome.auxiliary[i] *
                        dxl::torqueConstant(config_.joints[i].model_number) /
                        config_.joints[i].command_torque_scale
                  : 0.0;
          rec.flags[i] = outcome.flags[i];
        }
      }
      if (applied_rec_.valid) {
        cycle_rec.applied_target_seq = applied_rec_.target_seq;
        cycle_rec.applied_source_feedback_seq =
            applied_rec_.source_feedback_seq;
      }
    }
    if (wrote_ok) {
      failed_writes_row = 0;
    } else {
      ++failed_writes_row;
      std::lock_guard<std::mutex> lock(cycle_mutex_);
      ++stats_.write_failures;
    }
    // Frozen feedback is the read-side trap: lastFeedback() keeps
    // serving the last good state, the controller keeps commanding into
    // a robot it can no longer see, and — sync writes being broadcast,
    // hence always "successful" — the deadman never fires. Persistent
    // write failure is the mirror trap (healthy reads, old actuator
    // goal stuck active). Both escalate exactly as a stale command
    // stream would.
    // The failure/deadman escalation path writes to the bus (via
    // deactivate()): it must not run once quiesced.
    if (!quiesced_.load()) {
      if (failed_reads_row >= options_.max_read_failures ||
          failed_writes_row >= options_.max_write_failures) {
        escalate();
        thread_run_.store(false);
      } else if (!checkDeadman()) {
        thread_run_.store(false);
      }
    }
    end_cycle();
  }
  cycle_cv_.notify_all();
  feedback_cv_.notify_all();
  target_cv_.notify_all();
}

bool CraneX7::checkDeadman() {
  if (escalated_) return false;
  if (!activated_) return true;
  const double stale = now_() - last_command_;
  if (stale > options_.host_command_timeout_s) {
    escalate();
    return false;
  }
  // Once a controller has submitted targets, the submissions themselves
  // must stay fresh: the thread's retransmissions keep last_command_
  // alive even when the controller is dead. Monitor-only sessions that
  // never submit stay exempt.
  bool armed = false;
  double last_sub = 0.0;
  {
    std::lock_guard<std::mutex> lock(state_mutex_);
    armed = submission_armed_;
    last_sub = last_submission_;
  }
  if (armed && now_() - last_sub > options_.host_command_timeout_s) {
    escalate();
    return false;
  }
  return true;
}

void CraneX7::escalate() {
  if (escalated_) return;
  escalated_ = true;
  // Best-effort stop — these writes may be the very thing that is
  // failing, which is why the bus goes silent afterwards regardless.
  deactivate();
  if (on_escalate_) on_escalate_();
}

bool CraneX7::switchToCurrentModeWithPreload(
    const std::vector<double>& amps) {
  if (!requireActive("mode switch")) return false;
  if (escalated_ || quiesced_.load()) return false;
  if (threadRunning()) {
    last_error_ = "mode switch requires the background thread stopped";
    return false;
  }
  if (!requireSize(amps.size(), "mode switch preload")) return false;
  std::vector<dxl::Feedback> present;
  if (!readAll(present)) {
    last_error_ = "mode switch: present-state read failed";
    return false;
  }
  std::vector<double> limited;
  std::vector<std::uint8_t> flags;
  limitCurrents(amps, present, &limited, &flags);
  for (std::size_t i = 0; i < flags.size(); ++i) {
    if (flags[i] != 0) {
      last_error_ = "mode-switch preload clipped/gated on joint " +
                    std::to_string(i) +
                    " — refusing (a limited gravity preload cannot "
                    "hold the arm)";
      return false;
    }
  }
  // The unsupported interval: first torque-off to last torque-on.
  // Everything already programmed at activation (verification,
  // indirect maps, limits, gains, Bus Watchdogs) is deliberately NOT
  // repeated.
  // The first transaction that failed is kept for the error: which step,
  // which servo, and what the servo did. Nothing after it is sent (the
  // sequence short-circuits exactly as before).
  bool ok = true;
  std::string first_failure;
  const auto step = [&first_failure](const char* what, int id,
                                     const dxl::IoResult& r) {
    if (r.ok()) return true;
    first_failure = std::string(what) +
                    (id >= 0 ? " on id " + std::to_string(id) : "") + ": " +
                    dxl::describeFailure(r);
    return false;
  };
  for (const auto& joint : config_.joints) {
    ok = ok && step("torque-off", joint.id,
                    io_.write8(joint.id, reg::kTorqueEnable.addr, 0));
  }
  for (const auto& joint : config_.joints) {
    ok = ok && step("operating-mode write", joint.id,
                    io_.write8(joint.id, reg::kOperatingMode.addr, 0));
  }
  std::vector<double> zeros(config_.joints.size(), 0.0);
  std::vector<double> positions(config_.joints.size());
  for (std::size_t i = 0; i < present.size(); ++i) {
    positions[i] = present[i].position;
  }
  ok = ok && step("goal preload write", -1,
                  group_.writeGoals(limited, zeros, positions));
  if (ok) {
    for (const auto& joint : config_.joints) {
      ok = ok && step("torque-on", joint.id,
                      io_.write8(joint.id, reg::kTorqueEnable.addr, 1));
    }
  }
  if (!ok) {
    // Whether the release took is part of the error: a caller must not
    // report a released arm when a stop write failed.
    last_error_ =
        bestEffortRelease()
            ? "mode switch failed mid-sequence; release confirmed (every "
              "servo acknowledged zero current and torque off)"
            : "mode switch failed mid-sequence; release NOT confirmed (a "
              "stop write failed; those servos keep their Bus Watchdog "
              "armed)";
    last_error_ += "; first failure: " + first_failure;
    activated_ = false;
    return false;
  }
  for (auto& joint : config_.joints) joint.operating_mode = 0;
  {
    std::lock_guard<std::mutex> lock(state_mutex_);
    targets_ = amps;  // the writer re-clamps every retransmission
    have_targets_ = true;
  }
  last_command_ = now_();
  return true;
}

void CraneX7::limitCurrents(const std::vector<double>& amps,
                            const std::vector<dxl::Feedback>& fb,
                            std::vector<double>* limited,
                            std::vector<std::uint8_t>* flags) const {
  limited->resize(amps.size());
  flags->assign(amps.size(), 0);
  for (std::size_t i = 0; i < amps.size(); ++i) {
    const auto& joint = config_.joints[i];
    // bound by both the URDF effort limit and the servo's own current
    // limit (read at activation), minus the configured margin
    const double imax = std::max(
        0.0, std::min(joint.effort_limit /
                          dxl::torqueConstant(joint.model_number),
                      servo_current_limit_amps_[i]) -
                 joint.current_limit_margin);
    double a = std::clamp(amps[i], -imax, imax);
    if (a != amps[i]) (*flags)[i] |= arm::kCmdClamped;
    if ((fb[i].position >= limit_hi_[i] && a > 0.0) ||
        (fb[i].position <= limit_lo_[i] && a < 0.0)) {
      a = 0.0;
      (*flags)[i] |= arm::kCmdGated;
    }
    (*limited)[i] = a;
  }
}

void CraneX7::limitCurrentMagnitudes(
    const std::vector<double>& amps, std::vector<double>* limited,
    std::vector<std::uint8_t>* flags) const {
  limited->resize(amps.size());
  flags->assign(amps.size(), 0);
  for (std::size_t i = 0; i < amps.size(); ++i) {
    const auto& joint = config_.joints[i];
    const double imax = std::max(
        0.0, std::min(joint.effort_limit /
                          dxl::torqueConstant(joint.model_number),
                      servo_current_limit_amps_[i]) -
                 joint.current_limit_margin);
    const double requested =
        std::isfinite(amps[i]) ? std::fabs(amps[i]) : 0.0;
    (*limited)[i] = std::clamp(requested, 0.0, imax);
    if (!std::isfinite(amps[i]) || (*limited)[i] != requested) {
      (*flags)[i] |= arm::kCmdClamped;
    }
  }
}

bool CraneX7::writePositionPGain(std::uint16_t gain) {
  for (const auto& joint : config_.joints) {
    if (quiesced_.load()) return false;
    if (const auto r = io_.write16(joint.id, reg::kPositionPGain.addr, gain);
        !r.ok()) {
      last_error_ = failedOn("P-gain write", joint.id, r);
      return false;
    }
  }
  return true;
}

bool CraneX7::writeProfileVelocityRadPerSec(double rad_per_sec) {
  return writeProfileVelocity(
      dxl::profileVelocityFromRadPerSec(rad_per_sec));
}

bool CraneX7::writeProfileAccelerationRadPerSec2(double rad_per_sec2) {
  return writeProfileAcceleration(
      dxl::profileAccelerationFromRadPerSec2(rad_per_sec2));
}

bool CraneX7::writeProfileVelocity(std::uint32_t raw) {
  for (const auto& joint : config_.joints) {
    if (!io_.write32(joint.id, reg::kProfileVelocity.addr, raw).ok()) {
      return false;
    }
  }
  return true;
}

bool CraneX7::writeProfileAcceleration(std::uint32_t raw) {
  for (const auto& joint : config_.joints) {
    if (!io_.write32(joint.id, reg::kProfileAcceleration.addr, raw).ok()) {
      return false;
    }
  }
  return true;
}

}  // namespace rtctrl::hw
