#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

#include <atomic>
#include <chrono>
#include <fstream>
#include <functional>
#include <sstream>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>

#include "rtctrl/arm/real_arm.hpp"
#include "rtctrl/dxl/control_table.hpp"
#include "rtctrl/dxl/conversions.hpp"
#include "rtctrl/emu/fake_packet_io.hpp"
#include "rtctrl/emu/motor_emulator.hpp"
#include "rtctrl/hw/config.hpp"
#include "rtctrl/hw/crane_x7.hpp"
#include "rtctrl/model/joint_map.hpp"

using Catch::Approx;
namespace dxl = rtctrl::dxl;
namespace emu = rtctrl::emu;
namespace hw = rtctrl::hw;
namespace reg = rtctrl::dxl::reg;

namespace {

hw::Config craneConfig() { return hw::Config::load("config/crane_x7.toml"); }

emu::MotorBus busFor(const hw::Config& config, std::uint8_t firmware = 44) {
  emu::MotorBus bus;
  for (const auto& joint : config.joints) {
    emu::MotorEmulator::Config c;
    c.id = joint.id;
    c.model_number = joint.model_number;
    c.firmware_version = firmware;
    bus.add(c);
  }
  return bus;
}

}  // namespace

TEST_CASE("config TOML loads with bus settings and canonical joints",
          "[hw]") {
  const auto config = craneConfig();
  CHECK(config.port == "/dev/ttyUSB0");
  CHECK(config.baudrate == 4000000);
  REQUIRE(config.joints.size() == 8);
  CHECK(config.joints[0].id == 2);
  CHECK(config.joints[1].model_number == dxl::kModelXm540W270);
  CHECK(config.joints[7].id == 9);
}

TEST_CASE("activation sequence arms safety and causes no motion", "[hw]") {
  const auto config = craneConfig();
  auto bus = busFor(config);
  emu::FakePacketIO io(bus);
  hw::CraneX7 arm(io, config);

  // servo sitting away from home: activation must not move it
  bus.find(4)->poke(reg::kPresentPosition, 1500);

  REQUIRE(arm.activate());
  for (const auto& joint : config.joints) {
    auto* motor = bus.find(joint.id);
    CHECK(motor->peek(reg::kTorqueEnable) == 1);
    CHECK(motor->peek(reg::kBusWatchdog) == 5);  // 100 ms / 20 ms units
    CHECK(motor->peek(reg::kPositionPGain) == 800);
    CHECK(motor->peek(reg::kOperatingMode) == joint.operating_mode);
    CHECK(motor->peek(reg::kGoalPosition) ==
          motor->peek(reg::kPresentPosition));
  }
  // keep the cycle alive (reads feed the armed Bus Watchdog) while
  // checking that nothing moves
  std::vector<dxl::Feedback> fb;
  for (int i = 0; i < 50; ++i) {
    REQUIRE(arm.readAll(fb));
    bus.tick(0.01);
  }
  CHECK(bus.find(4)->peek(reg::kPresentPosition) == 1500);  // did not move

  REQUIRE(arm.deactivate());
  for (const auto& joint : config.joints) {
    auto* motor = bus.find(joint.id);
    CHECK(motor->peek(reg::kTorqueEnable) == 0);
    CHECK(motor->peek(reg::kBusWatchdog) == 0);
    // Deactivation must not leave a surprising parameter mutation.
    CHECK(motor->peek(reg::kPositionPGain) == 800);
  }
}

TEST_CASE("passive feedback disables torque without activation side effects",
          "[hw][safety]") {
  const auto config = craneConfig();
  auto bus = busFor(config);
  emu::FakePacketIO io(bus);
  for (const auto& joint : config.joints) {
    auto* motor = bus.find(joint.id);
    motor->poke(reg::kPositionPGain, 321);
    motor->poke(reg::kOperatingMode, 5);
    motor->poke({reg::kIndirectAddressBase, 2}, 700 + joint.id);
    REQUIRE(io.write8(joint.id, reg::kTorqueEnable.addr, 1).ok());
  }
  bus.find(2)->poke(reg::kPresentPosition, 2300);

  hw::CraneX7 arm(io, config);
  REQUIRE(arm.preparePassiveFeedback());
  std::vector<dxl::Feedback> feedback;
  REQUIRE(arm.readPassiveFeedback(feedback));
  REQUIRE(feedback.size() == config.joints.size());
  CHECK(feedback[0].position == Approx(dxl::pulseToRad(2300)));
  CHECK_FALSE(arm.activated());
  for (const auto& joint : config.joints) {
    auto* motor = bus.find(joint.id);
    CHECK(motor->peek(reg::kTorqueEnable) == 0);
    CHECK(motor->peek(reg::kPositionPGain) == 321);
    CHECK(motor->peek(reg::kOperatingMode) == 5);
    CHECK(motor->peek(reg::kBusWatchdog) == 0);
    CHECK(motor->peek({reg::kIndirectAddressBase, 2}) == 700 + joint.id);
  }
}

TEST_CASE("activation refuses Torque On by Goal Update before any goal "
          "write",
          "[hw][safety]") {
  const auto config = craneConfig();
  // Goal sentinels: a goal write of any kind, which bit 3 would turn into
  // a torque-on, overwrites one of them.
  const auto mark = [](emu::MotorBus& bus) {
    for (std::uint8_t id = 2; id <= 9; ++id) {
      bus.find(id)->poke(reg::kGoalCurrent, 77);
      bus.find(id)->poke(reg::kGoalPosition, 1000 + id);
    }
  };
  const auto untouched = [](emu::MotorBus& bus) {
    for (std::uint8_t id = 2; id <= 9; ++id) {
      CAPTURE(id);
      CHECK(bus.find(id)->peek(reg::kTorqueEnable) == 0);
      CHECK(bus.find(id)->peek(reg::kGoalCurrent) == 77);
      CHECK(bus.find(id)->peek(reg::kGoalPosition) == 1000u + id);
    }
  };

  SECTION("bit 3 on one servo refuses with no goal write anywhere") {
    auto bus = busFor(config, 45);
    mark(bus);
    bus.find(7)->poke(reg::kDriveMode, dxl::kDriveModeTorqueOnByGoalUpdate);
    emu::FakePacketIO io(bus);
    hw::CraneX7 arm(io, config);
    CHECK_FALSE(arm.activate());
    CHECK_FALSE(arm.activated());
    CHECK(arm.lastError().find("id 7 has Drive Mode 8") != std::string::npos);
    CHECK(arm.lastError().find("Torque On by Goal Update") !=
          std::string::npos);
    untouched(bus);
    // Refused, never changed.
    CHECK(bus.find(7)->peek(reg::kDriveMode) ==
          dxl::kDriveModeTorqueOnByGoalUpdate);
  }

  SECTION("a failure before the check releases without a goal write") {
    // id 9 is missing, so verification stops before Drive Mode is read;
    // the release must not write a goal to id 2, which has bit 3 set.
    emu::MotorBus bus;
    for (const auto& joint : config.joints) {
      if (joint.id == 9) continue;
      emu::MotorEmulator::Config c;
      c.id = joint.id;
      c.model_number = joint.model_number;
      c.firmware_version = 45;
      bus.add(c);
    }
    for (std::uint8_t id = 2; id <= 8; ++id) {
      bus.find(id)->poke(reg::kGoalCurrent, 77);
    }
    bus.find(2)->poke(reg::kDriveMode, dxl::kDriveModeTorqueOnByGoalUpdate);
    emu::FakePacketIO io(bus);
    hw::CraneX7 arm(io, config);
    CHECK_FALSE(arm.activate());
    CHECK(arm.lastError().find("no response from id 9") != std::string::npos);
    for (std::uint8_t id = 2; id <= 8; ++id) {
      CAPTURE(id);
      CHECK(bus.find(id)->peek(reg::kTorqueEnable) == 0);
      CHECK(bus.find(id)->peek(reg::kGoalCurrent) == 77);
    }
  }

  SECTION("bit 3 clear on firmware v45 activates as before") {
    auto bus = busFor(config, 45);
    bus.find(7)->poke(reg::kDriveMode, 0x04);  // another bit only
    emu::FakePacketIO io(bus);
    hw::CraneX7 arm(io, config);
    REQUIRE(arm.activate());
    REQUIRE(arm.deactivate());
  }
}

TEST_CASE("passive feedback refuses an active arm", "[hw][safety]") {
  const auto config = craneConfig();
  auto bus = busFor(config);
  emu::FakePacketIO io(bus);
  hw::CraneX7 arm(io, config);
  REQUIRE(arm.activate());
  CHECK_FALSE(arm.preparePassiveFeedback());
  CHECK(arm.lastError().find("inactive") != std::string::npos);
  REQUIRE(arm.deactivate());
}

TEST_CASE("deactivation preserves the configured position P gain",
          "[hw][safety]") {
  const auto config = craneConfig();
  auto bus = busFor(config);
  emu::FakePacketIO io(bus);
  hw::CraneX7::Options options;
  options.active_p_gain = 640;
  hw::CraneX7 arm(io, config, options);

  REQUIRE(arm.activate());
  REQUIRE(arm.deactivate());
  for (const auto& joint : config.joints) {
    auto* motor = bus.find(joint.id);
    CHECK(motor->peek(reg::kTorqueEnable) == 0);
    CHECK(motor->peek(reg::kPositionPGain) == 640);
  }
}

TEST_CASE("activation configurator runs after mode setup with torque off",
          "[hw][parameters]") {
  auto config = craneConfig();
  for (auto& joint : config.joints) joint.operating_mode = 1;
  auto bus = busFor(config);
  emu::FakePacketIO io(bus);
  hw::CraneX7::Options options;
  options.activation_configurator = [](dxl::PacketIO& packet,
                                       std::string* error) {
    for (std::uint8_t id = 2; id <= 9; ++id) {
      std::uint8_t torque = 1;
      std::uint8_t mode = 0;
      if (!packet.read8(id, reg::kTorqueEnable.addr, &torque).ok() ||
          !packet.read8(id, reg::kOperatingMode.addr, &mode).ok() ||
          torque != 0 || mode != 1 ||
          !packet.write16(id, reg::kPositionPGain.addr, 640).ok()) {
        *error = "test activation customization failed";
        return false;
      }
    }
    return true;
  };
  hw::CraneX7 arm(io, config, options);
  REQUIRE(arm.activate());
  CHECK(bus.find(2)->peek(reg::kPositionPGain) == 640);
}

TEST_CASE("activation configurator failure releases every servo",
          "[hw][parameters][safety]") {
  const auto config = craneConfig();
  auto bus = busFor(config);
  emu::FakePacketIO io(bus);
  hw::CraneX7::Options options;
  options.activation_configurator = [](dxl::PacketIO&, std::string* error) {
    *error = "parameter readback failed";
    return false;
  };
  hw::CraneX7 arm(io, config, options);
  CHECK_FALSE(arm.activate());
  CHECK(arm.lastError() == "parameter readback failed");
  for (const auto& joint : config.joints) {
    CHECK(bus.find(joint.id)->peek(reg::kTorqueEnable) == 0);
  }
}

namespace {

// Checks every servo's torque after each write, so a torque-on that a
// later torque-off hides is still seen.
class TorqueWatchIO : public emu::FakePacketIO {
 public:
  explicit TorqueWatchIO(emu::MotorBus& bus)
      : emu::FakePacketIO(bus), bus_(bus) {}
  dxl::IoResult write(std::uint8_t id, std::uint16_t addr,
                      const std::uint8_t* data, std::uint16_t len) override {
    const auto r = emu::FakePacketIO::write(id, addr, data, len);
    observe();
    return r;
  }
  dxl::IoResult syncWrite(std::uint16_t addr, std::uint16_t len,
                          const std::vector<std::uint8_t>& ids,
                          const std::vector<std::uint8_t>& data) override {
    const auto r = emu::FakePacketIO::syncWrite(addr, len, ids, data);
    observe();
    return r;
  }
  bool torque_seen = false;

 private:
  void observe() {
    for (std::uint8_t id = 2; id <= 9; ++id) {
      if (bus_.find(id)->peek(reg::kTorqueEnable) != 0) torque_seen = true;
    }
  }
  emu::MotorBus& bus_;
};

}  // namespace

TEST_CASE("an activation configurator that sets Torque On by Goal Update "
          "never gets torque enabled",
          "[hw][parameters][safety]") {
  const auto config = craneConfig();
  auto bus = busFor(config, 45);
  TorqueWatchIO io(bus);
  hw::CraneX7::Options options;
  // The parameter loader may write Drive Mode; this one sets bit 3 on id
  // 2 after the activation's own check, then ends in each way it can.
  enum class Ending { kSuccess, kFailure, kException };
  Ending ending = Ending::kSuccess;
  options.activation_configurator = [&ending](dxl::PacketIO& packet,
                                              std::string* error) {
    if (!packet.write8(2, reg::kDriveMode.addr,
                       dxl::kDriveModeTorqueOnByGoalUpdate)
             .ok()) {
      return false;
    }
    if (ending == Ending::kException) {
      throw std::runtime_error("configurator exception");
    }
    if (ending == Ending::kFailure) {
      *error = "configurator failed after the Drive Mode write";
      return false;
    }
    return true;
  };
  hw::CraneX7 arm(io, config, options);

  SECTION("success: the recheck refuses before the goal snap") {
    CHECK_FALSE(arm.activate());
    CHECK(arm.lastError().find("id 2 has Drive Mode 8") != std::string::npos);
  }
  SECTION("failure: the release writes no goal") {
    ending = Ending::kFailure;
    CHECK_FALSE(arm.activate());
    CHECK(arm.lastError() == "configurator failed after the Drive Mode write");
  }
  SECTION("exception: RealArm's deactivate writes no goal") {
    ending = Ending::kException;
    rtctrl::arm::RealArm real(arm);
    CHECK_FALSE(real.activate());
  }
  CHECK_FALSE(arm.activated());
  CHECK_FALSE(io.torque_seen);
  // Refused, never changed.
  CHECK(bus.find(2)->peek(reg::kDriveMode) ==
        dxl::kDriveModeTorqueOnByGoalUpdate);
}

TEST_CASE("activation fails on firmware without Bus Watchdog", "[hw]") {
  const auto config = craneConfig();
  auto bus = busFor(config, /*firmware=*/37);
  emu::FakePacketIO io(bus);
  hw::CraneX7 arm(io, config);
  CHECK_FALSE(arm.activate());
  CHECK(arm.lastError().find("firmware") != std::string::npos);
  // and nothing was torqued on
  CHECK(bus.find(2)->peek(reg::kTorqueEnable) == 0);
}

TEST_CASE("activation fails on model mismatch", "[hw]") {
  auto config = craneConfig();
  auto bus = busFor(config);
  config.joints[2].model_number = dxl::kModelXm540W270;  // wrong on purpose
  emu::FakePacketIO io(bus);
  hw::CraneX7 arm(io, config);
  CHECK_FALSE(arm.activate());
  CHECK(arm.lastError().find("model") != std::string::npos);
}

TEST_CASE("position commands clamp to servo limits minus margin", "[hw]") {
  auto config = craneConfig();
  for (auto& joint : config.joints) joint.pos_limit_margin = 0.1;
  auto bus = busFor(config);
  emu::FakePacketIO io(bus);
  hw::CraneX7 arm(io, config);
  REQUIRE(arm.activate());

  // command far beyond the +pi position limit
  std::vector<double> target(8, 10.0);
  REQUIRE(arm.writePositions(target));
  const auto goal = bus.find(2)->peek(reg::kGoalPosition);
  const double goal_rad = dxl::pulseToRad(static_cast<std::int32_t>(goal));
  const double servo_hi = dxl::pulseToRad(4095);
  CHECK(goal_rad == Approx(servo_hi - 0.1).margin(2e-3));
}

TEST_CASE("tagged targets reject stale feedback without replacing the goal",
          "[hw][timing][safety]") {
  const auto config = craneConfig();
  auto bus = busFor(config);
  emu::FakePacketIO io(bus);
  hw::CraneX7 arm(io, config);
  double now = 10.0;
  arm.setTimeSource([&now] { return now; });
  REQUIRE(arm.activate());

  const auto source = arm.lastFeedbackStamped();
  std::vector<double> accepted(8, 0.2);
  REQUIRE(arm.setTargetPositionsFromFeedback(accepted, source.seq,
                                             source.time));

  // A newer acquisition makes the original source sequence stale.
  std::vector<dxl::Feedback> fb;
  now += 0.005;
  REQUIRE(arm.readAll(fb));
  std::vector<double> rejected(8, 0.8);
  CHECK_FALSE(arm.setTargetPositionsFromFeedback(rejected, source.seq,
                                                 source.time));
  CHECK(arm.lastError().find("stale") != std::string::npos);
  CHECK(arm.cycleStats().stale_submissions == 1);

  // Starting the producer after the rejection writes the last ACCEPTED
  // target, proving the rejected value never replaced it.
  REQUIRE(arm.startThread());
  REQUIRE(arm.waitCycle(0) > 0);
  rtctrl::arm::CommandSnapshot snapshot;
  arm.lastFeedbackStamped(&snapshot);
  REQUIRE(snapshot.applied.valid);
  CHECK(snapshot.applied.source_feedback_seq == source.seq);
  CHECK(snapshot.applied.source_feedback_time == Approx(source.time));
  const auto expected = bus.find(2)->peek(reg::kGoalPosition);
  CHECK(expected == static_cast<std::uint32_t>(dxl::radToPulse(0.2)));
  REQUIRE(arm.deactivate());
}

TEST_CASE("tagged target rejects an over-age unchanged feedback sample",
          "[hw][timing][safety]") {
  const auto config = craneConfig();
  auto bus = busFor(config);
  emu::FakePacketIO io(bus);
  hw::CraneX7 arm(io, config);
  double now = 20.0;
  arm.setTimeSource([&now] { return now; });
  REQUIRE(arm.activate());
  const auto source = arm.lastFeedbackStamped();

  now += 0.011;
  CHECK_FALSE(arm.setTargetPositionsFromFeedback(
      std::vector<double>(8, 0.1), source.seq, source.time));
  const auto stats = arm.cycleStats();
  CHECK(stats.stale_submissions == 1);
  CHECK(stats.max_feedback_age_at_submission_s == Approx(0.011));
  REQUIRE(arm.deactivate());
}

TEST_CASE("feedback-synchronized deadline fallbacks are mode safe",
          "[hw][timing][safety]") {
  const auto exercise = [](std::uint8_t mode, double target) {
    auto config = craneConfig();
    for (auto& joint : config.joints) joint.operating_mode = mode;
    auto bus = busFor(config);
    emu::FakePacketIO io(bus);
    hw::CraneX7::Options options;
    options.control_cycle_s = 0.005;
    options.controller_write_margin_s = 0.001;
    hw::CraneX7 arm(io, config, options);

    REQUIRE(arm.activate());
    const auto before = arm.lastFeedbackStamped().seq;
    REQUIRE(arm.startThread(true));
    const auto source = arm.waitFeedbackStamped(before);
    REQUIRE(source.seq > before);
    const std::vector<double> values(config.joints.size(), target);
    if (mode == 3) {
      REQUIRE(arm.setTargetPositionsFromFeedback(values, source.seq,
                                                 source.time));
    } else if (mode == 1) {
      REQUIRE(arm.setTargetVelocitiesFromFeedback(values, source.seq,
                                                  source.time));
    } else {
      REQUIRE(arm.setTargetCurrentsFromFeedback(values, source.seq,
                                                source.time));
    }

    auto completed = arm.cycleStats().cycles;
    REQUIRE(arm.waitCycle(completed) > completed);
    const auto next = arm.waitFeedbackStamped(source.seq);
    REQUIRE(next.seq > source.seq);
    completed = arm.cycleStats().cycles;
    REQUIRE(arm.waitCycle(completed) > completed);
    CHECK(arm.cycleStats().controller_deadline_misses == 1);

    const dxl::Reg address = mode == 3   ? reg::kGoalPosition
                             : mode == 1 ? reg::kGoalVelocity
                                         : reg::kGoalCurrent;
    const auto goal = bus.find(config.joints[0].id)->peek(address);
    arm.stopThread();
    REQUIRE(arm.deactivate());
    return goal;
  };

  CHECK(exercise(3, 0.2) ==
        static_cast<std::uint32_t>(dxl::radToPulse(0.2)));
  CHECK(static_cast<std::int32_t>(exercise(1, 0.3)) == 0);
  CHECK(static_cast<std::int16_t>(exercise(0, 0.3)) ==
        dxl::ampsToCurrent(0.3));
}

TEST_CASE(
    "deadman escalation: stalled writes with healthy reads end with the "
    "motors actually stopped",
    "[hw][safety]") {
  const auto config = craneConfig();
  auto bus = busFor(config);
  emu::FakePacketIO io(bus);
  hw::CraneX7::Options options;
  options.host_command_timeout_s = 0.05;
  hw::CraneX7 arm(io, config, options);

  double sim_time = 0.0;
  arm.setTimeSource([&sim_time] { return sim_time; });
  auto tick = [&](double dt) {
    bus.tick(dt);
    sim_time += dt;
  };

  bool bus_silenced = false;
  arm.onEscalate([&bus_silenced] { bus_silenced = true; });

  REQUIRE(arm.activate());
  // start a long move so the motor is visibly in motion
  std::vector<double> target(8, 0.0);
  target[0] = 2.0;
  REQUIRE(arm.writePositions(target));
  tick(0.01);
  REQUIRE(bus.find(2)->moving());

  // Now the write path dies while reads stay healthy — the servo-side
  // watchdog alone would never fire.
  io.setWriteFailure(-3001);
  std::vector<dxl::Feedback> fb;
  bool escalated = false;
  for (int cycle = 0; cycle < 100; ++cycle) {
    REQUIRE(arm.readAll(fb));               // reads keep succeeding
    arm.writePositions(target);             // fails silently now
    tick(0.01);
    if (!arm.checkDeadman()) {
      escalated = true;
      break;
    }
  }
  REQUIRE(escalated);
  CHECK(bus_silenced);  // the escalation hook silenced the bus

  // ACCEPTANCE IS THE MOTOR'S END STATE: after escalation the host is
  // silent; the servo Bus Watchdog fires and motion stops even though
  // the best-effort torque-off writes were failing.
  for (int i = 0; i < 30; ++i) tick(0.01);
  auto* motor = bus.find(2);
  CHECK(motor->watchdogTriggered());
  const auto pos_after_trigger = motor->peek(reg::kPresentPosition);
  for (int i = 0; i < 30; ++i) tick(0.01);
  CHECK(motor->peek(reg::kPresentPosition) == pos_after_trigger);  // stopped
  // and the arm object refuses further commands
  CHECK_FALSE(arm.writePositions(target));
}

TEST_CASE("activation recovers from a previously triggered bus watchdog",
          "[hw][safety]") {
  const auto config = craneConfig();
  auto bus = busFor(config);
  emu::FakePacketIO io(bus);
  hw::CraneX7 arm(io, config);

  // Trip every watchdog the way a real USB pull does: torqued, armed,
  // then silence past the timeout (the watchdog only counts while
  // torque is enabled, as on the real servos).
  for (const auto& joint : config.joints) {
    REQUIRE(io.write8(joint.id, reg::kTorqueEnable.addr, 1).ok());
    REQUIRE(io.write8(joint.id, reg::kBusWatchdog.addr, 5).ok());
  }
  bus.tick(0.2);
  REQUIRE(bus.find(2)->watchdogTriggered());

  // Goal writes are locked out — and activation must recover anyway
  // (verified on hardware after a real cable-pull drill).
  REQUIRE(arm.activate());
  CHECK_FALSE(bus.find(2)->watchdogTriggered());
  CHECK(bus.find(2)->peek(reg::kTorqueEnable) == 1);
  CHECK(bus.find(2)->peek(reg::kBusWatchdog) == 5);  // re-armed
  REQUIRE(arm.deactivate());
}

TEST_CASE("deadman does not fire while commands flow", "[hw][safety]") {
  const auto config = craneConfig();
  auto bus = busFor(config);
  emu::FakePacketIO io(bus);
  hw::CraneX7::Options options;
  options.host_command_timeout_s = 0.05;
  hw::CraneX7 arm(io, config, options);
  double sim_time = 0.0;
  arm.setTimeSource([&sim_time] { return sim_time; });
  REQUIRE(arm.activate());

  std::vector<dxl::Feedback> fb;
  REQUIRE(arm.readAll(fb));
  std::vector<double> hold(8);
  for (int i = 0; i < 8; ++i) hold[i] = fb[i].position;
  for (int cycle = 0; cycle < 50; ++cycle) {
    REQUIRE(arm.writePositions(hold));
    bus.tick(0.001);
    sim_time += 0.001;
    REQUIRE(arm.checkDeadman());
  }
  CHECK_FALSE(arm.escalated());
}

TEST_CASE(
    "persistent read failure escalates instead of serving frozen feedback",
    "[hw][safety]") {
  const auto config = craneConfig();
  auto bus = busFor(config);
  emu::FakePacketIO io(bus);
  hw::CraneX7::Options options;
  options.control_cycle_s = 0.001;  // fast loop, short test
  hw::CraneX7 arm(io, config, options);

  bool bus_silenced = false;
  arm.onEscalate([&bus_silenced] { bus_silenced = true; });

  REQUIRE(arm.activate());
  REQUIRE(arm.startThread());

  // healthy loop first: cycles advance, feedback flows
  const auto seq = arm.waitCycle(0);
  REQUIRE(seq > 0);
  REQUIRE(arm.lastFeedback().size() == config.joints.size());

  // Now the read path dies while writes stay "healthy" (sync writes are
  // broadcast — they succeed with nobody listening). Observed on
  // hardware 2026-07-21: feedback froze mid-run and the controller kept
  // commanding torques blind for 3 s while the app reported success.
  io.setReadFailure(-3001);

  // the thread must escalate and stop within the failure budget
  std::uint64_t last = seq;
  for (int i = 0; i < 1000 && arm.waitCycle(last) != 0; ++i) {
    last = arm.cycleStats().cycles;
  }
  CHECK(arm.escalated());
  CHECK(bus_silenced);
  CHECK(arm.cycleStats().read_failures >=
        static_cast<std::uint64_t>(options.max_read_failures));
  // waitCycle now reports the stopped thread: RealArm::step -> false,
  // so a running controller aborts instead of finishing on stale state.
  CHECK(arm.waitCycle(last) == 0);
  // and the arm refuses further commands
  std::vector<double> zeros(config.joints.size(), 0.0);
  CHECK_FALSE(arm.writePositions(zeros));
  arm.stopThread();  // join the exited loop
}

TEST_CASE("feedback wraps multi-turn present position to principal angle",
          "[hw]") {
  auto config = craneConfig();
  for (auto& joint : config.joints) joint.operating_mode = 0;  // current
  auto bus = busFor(config);
  emu::FakePacketIO io(bus);
  hw::CraneX7 arm(io, config);
  REQUIRE(arm.activate());

  // In current/velocity modes the servo reports multi-turn position:
  // hand-moving a limp joint across the encoder boundary leaves a 2*pi
  // offset (2026-07-21 hardware: twist read +6.54 rad and its soft
  // limit gate then blocked every positive current). 0.259 rad + one
  // full turn = 6313 pulses.
  const double physical = 0.2592;
  bus.find(4)->poke(reg::kPresentPosition,
                    static_cast<std::uint32_t>(dxl::radToPulse(physical) +
                                               4096));

  std::vector<dxl::Feedback> fb;
  REQUIRE(arm.readAll(fb));
  CHECK(fb[2].position == Approx(physical).margin(2e-3));
  // and the soft limit gate sees the true angle: positive current on
  // the twist (canonical 2, well inside its range) must pass through
  std::vector<double> amps(config.joints.size(), 0.0);
  amps[2] = 0.5;
  REQUIRE(arm.writeCurrents(amps));
  const auto goal = bus.find(4)->peek(reg::kGoalCurrent);
  CHECK(static_cast<std::int16_t>(goal) > 0);
}

TEST_CASE("deadman escalates when the controller stops submitting targets",
          "[hw][safety]") {
  const auto config = craneConfig();
  auto bus = busFor(config);
  emu::FakePacketIO io(bus);
  hw::CraneX7::Options options;
  options.control_cycle_s = 0.001;
  options.host_command_timeout_s = 0.05;
  hw::CraneX7 arm(io, config, options);

  bool bus_silenced = false;
  arm.onEscalate([&bus_silenced] { bus_silenced = true; });

  REQUIRE(arm.activate());
  REQUIRE(arm.startThread());

  // A live controller: fresh submissions keep the deadman fed well past
  // the timeout. (The thread's OWN retransmissions must not count —
  // that was the trap: a frozen controller left the last command active
  // forever while every write "succeeded".)
  std::vector<double> hold(config.joints.size(), 0.0);
  {
    const auto fb = arm.lastFeedback();
    for (std::size_t i = 0; i < fb.size(); ++i) hold[i] = fb[i].position;
  }
  for (int i = 0; i < 20; ++i) {
    REQUIRE(arm.setTargetPositions(hold));
    std::this_thread::sleep_for(std::chrono::milliseconds(10));
  }
  CHECK_FALSE(arm.escalated());

  // The controller dies; the thread keeps retransmitting successfully.
  std::uint64_t last = 0;
  for (int i = 0; i < 1000 && arm.waitCycle(last) != 0; ++i) {
    last = arm.cycleStats().cycles;
  }
  CHECK(arm.escalated());
  CHECK(bus_silenced);
  arm.stopThread();
}

TEST_CASE("activation failure mid-torque-on releases every servo",
          "[hw][safety]") {
  const auto config = craneConfig();
  auto bus = busFor(config);
  emu::FakePacketIO io(bus);
  // the LAST servo refuses torque-on: ids 2..8 are already torqued when
  // the sequence fails
  io.setWriteFailureOn(9, reg::kTorqueEnable.addr, 1, -3001);
  hw::CraneX7 arm(io, config);

  CHECK_FALSE(arm.activate());
  CHECK(arm.lastError().find("torque-on") != std::string::npos);
  for (const auto& joint : config.joints) {
    auto* motor = bus.find(joint.id);
    CHECK(motor->peek(reg::kTorqueEnable) == 0);   // rolled back
    CHECK(motor->peek(reg::kBusWatchdog) == 0);    // disarmed
  }
  CHECK_FALSE(arm.activated());
}

TEST_CASE("destruction joins a still-running background thread", "[hw]") {
  const auto config = craneConfig();
  auto bus = busFor(config);
  emu::FakePacketIO io(bus);
  {
    hw::CraneX7 arm(io, config);
    REQUIRE(arm.activate());
    REQUIRE(arm.startThread());
    // leaving scope without stopThread/deactivate must join, not
    // std::terminate
  }
  SUCCEED("destructor joined the thread");
}

TEST_CASE("command vectors must match the joint count", "[hw]") {
  auto config = craneConfig();
  for (auto& joint : config.joints) joint.operating_mode = 0;  // current
  auto bus = busFor(config);
  emu::FakePacketIO io(bus);
  hw::CraneX7 arm(io, config);
  REQUIRE(arm.activate());

  std::vector<double> nine(9, 0.0), seven(7, 0.0);
  CHECK_FALSE(arm.writeCurrents(nine));   // would index limits OOB
  CHECK_FALSE(arm.writeCurrents(seven));
  CHECK_FALSE(arm.setTargetCurrents(nine));
  CHECK(arm.lastError().find("rejected") != std::string::npos);
  std::vector<double> eight(8, 0.0);
  CHECK(arm.writeCurrents(eight));
}

namespace {

// A canonical-order TOML with one deliberate deviation per parameter.
std::string configToml(std::size_t count, int bad_id_at = -1,
                       int bad_id_value = 42, bool swap_first_two = false,
                       const char* model_at_2 = nullptr, int mode = 3) {
  const auto& canonical = rtctrl::model::canonicalJoints();
  std::ostringstream out;
  out << "[bus]\nport = \"/dev/null\"\nbaudrate = 3000000\n";
  for (std::size_t i = 0; i < count; ++i) {
    std::size_t src = i;
    if (swap_first_two && i < 2) src = 1 - i;
    int id = canonical[i].dxl_id;
    if (static_cast<int>(i) == bad_id_at) id = bad_id_value;
    const char* model = (i == 1) ? "XM540-W270" : "XM430-W350";
    if (model_at_2 != nullptr && i == 2) model = model_at_2;
    out << "[[joint]]\nname = \"" << canonical[src].urdf_joint << "\"\n"
        << "id = " << id << "\nmodel = \"" << model << "\"\n"
        << "operating_mode = " << mode << "\nvelocity_limit = 4.8\n"
        << "effort_limit = 4.0\npos_limit_margin = 0.0\n"
        << "current_limit_margin = 0.5\n";
  }
  return out.str();
}

std::string writeTempConfig(const std::string& text) {
  const std::string path = "build/hw_test_config.toml";
  std::ofstream f(path);
  f << text;
  return path;
}

}  // namespace

TEST_CASE("config validation rejects non-canonical deployments", "[hw]") {
  // A misordered or mistyped config would silently map controller
  // outputs onto the wrong servos — every deviation must throw.
  CHECK_THROWS(hw::Config::load(writeTempConfig(configToml(7))));
  CHECK_THROWS(hw::Config::load(writeTempConfig(configToml(8, /*bad_id*/ 3))));
  CHECK_THROWS(hw::Config::load(
      writeTempConfig(configToml(8, -1, 42, /*swap*/ true))));
  CHECK_THROWS(hw::Config::load(
      writeTempConfig(configToml(8, -1, 42, false, "XM999-W000"))));
  CHECK_THROWS(hw::Config::load(
      writeTempConfig(configToml(8, -1, 42, false, nullptr, /*mode*/ 2))));
  // Out-of-range raw values must not wrap into valid ones during the
  // int -> uint8 narrowing: id 258 would otherwise become a legal 2,
  // mode 259 a legal 3.
  CHECK_THROWS(hw::Config::load(
      writeTempConfig(configToml(8, /*at*/ 0, /*id*/ 258))));
  CHECK_THROWS(hw::Config::load(
      writeTempConfig(configToml(8, -1, 42, false, nullptr, /*mode*/ 259))));
  CHECK_NOTHROW(hw::Config::load(writeTempConfig(configToml(8))));
}

TEST_CASE("CraneX7 re-validates a hand-built config", "[hw]") {
  // Config is a plain struct: a caller can bypass load() entirely, so
  // the constructor must enforce the same invariant.
  auto config = craneConfig();
  config.joints.pop_back();
  emu::MotorBus bus = busFor(config);
  emu::FakePacketIO io(bus);
  CHECK_THROWS(hw::CraneX7(io, config));

  // unknown model_number would silently get XM430 torque scaling in
  // torqueConstant() — must be rejected too
  auto config2 = craneConfig();
  config2.joints[4].model_number = 9999;
  emu::MotorBus bus2 = busFor(config2);
  emu::FakePacketIO io2(bus2);
  CHECK_THROWS(hw::CraneX7(io2, config2));
}

TEST_CASE("writers reject commands before activation", "[hw]") {
  // The soft-limit arrays are read from the servos during activation:
  // a pre-activation command would index them empty.
  auto config = craneConfig();
  auto bus = busFor(config);
  emu::FakePacketIO io(bus);
  hw::CraneX7 arm(io, config);
  std::vector<double> eight(8, 0.0);
  CHECK_FALSE(arm.writePositions(eight));
  CHECK(arm.lastError().find("not activated") != std::string::npos);
}

TEST_CASE("feedback carries a coherent acquisition stamp and sequence",
          "[hw]") {
  const auto config = craneConfig();
  auto bus = busFor(config);
  emu::FakePacketIO io(bus);
  hw::CraneX7 arm(io, config);
  double sim_time = 100.0;
  arm.setTimeSource([&sim_time] { return sim_time; });
  REQUIRE(arm.activate());  // performs a readAll internally

  std::vector<dxl::Feedback> fb;
  sim_time = 101.5;
  REQUIRE(arm.readAll(fb));
  const auto s1 = arm.lastFeedbackStamped();
  CHECK(s1.time == Approx(101.5));  // follows the injected clock
  REQUIRE(s1.seq >= 1);

  sim_time = 101.51;
  REQUIRE(arm.readAll(fb));
  const auto s2 = arm.lastFeedbackStamped();
  CHECK(s2.seq == s1.seq + 1);
  CHECK(s2.time == Approx(101.51));

  // a failed read freezes stamp, sequence, and values alike
  io.setReadFailure(-3001);
  sim_time = 102.0;
  CHECK_FALSE(arm.readAll(fb));
  const auto s3 = arm.lastFeedbackStamped();
  CHECK(s3.seq == s2.seq);
  CHECK(s3.time == Approx(101.51));
}

TEST_CASE("applied-target record: sequencing, retransmission, gating",
          "[hw][telemetry]") {
  auto config = craneConfig();
  for (auto& joint : config.joints) joint.operating_mode = 0;  // current
  auto bus = busFor(config);
  emu::FakePacketIO io(bus);
  hw::CraneX7::Options options;
  options.control_cycle_s = 0.001;
  options.max_write_failures = 100000;  // observe failures w/o escalation
  options.host_command_timeout_s = 1e6;  // sim-time jumps must not trip
                                         // the deadman in this test
  hw::CraneX7 arm(io, config, options);
  std::atomic<double> sim_time{10.0};
  arm.setTimeSource([&sim_time] { return sim_time.load(); });

  REQUIRE(arm.activate());
  // before the thread runs, no target was ever applied
  {
    rtctrl::arm::CommandSnapshot snap;
    arm.lastFeedbackStamped(&snap);
    CHECK_FALSE(snap.applied.valid);
    CHECK_FALSE(snap.last_attempt.valid);
  }
  REQUIRE(arm.startThread());

  auto waitApplied = [&](std::uint64_t seq) {
    rtctrl::arm::CommandSnapshot snap;
    for (int i = 0; i < 2000; ++i) {
      arm.lastFeedbackStamped(&snap);
      if (snap.applied.valid && snap.applied.target_seq == seq) return snap;
      std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }
    return snap;
  };

  // submit a modest current on joint 3; verify first application
  std::vector<double> amps(8, 0.0);
  amps[3] = 0.5;
  std::uint64_t s1 = 0;
  double t1 = 0.0;
  REQUIRE(arm.setTargetCurrents(amps, &s1, &t1));
  CHECK(t1 == Approx(10.0));
  auto snap = waitApplied(s1);
  REQUIRE(snap.applied.target_seq == s1);
  const double first_time = snap.applied.first_time;
  const auto first_cycle = snap.applied.first_cycle;
  CHECK(first_time == Approx(10.0));
  CHECK(snap.applied.mode == 0);
  // Nm conversion: 0.5 A on an XM430 joint
  CHECK(snap.applied.applied[3] ==
        Approx(0.5 * dxl::torqueConstant(config.joints[3].model_number))
            .margin(1e-6));
  CHECK(snap.applied.flags[3] == 0);

  // retransmissions must advance latest_* but preserve first_*
  sim_time.store(10.5);
  rtctrl::arm::CommandSnapshot later;
  for (int i = 0; i < 2000; ++i) {
    arm.lastFeedbackStamped(&later);
    if (later.applied.latest_time == Approx(10.5).margin(1e-9)) break;
    std::this_thread::sleep_for(std::chrono::milliseconds(1));
  }
  CHECK(later.applied.target_seq == s1);
  CHECK(later.applied.first_time == Approx(first_time));
  CHECK(later.applied.first_cycle == first_cycle);
  CHECK(later.applied.latest_cycle > first_cycle);

  // a saturating command sets the clamp flag with the limited value
  std::vector<double> huge(8, 0.0);
  huge[3] = 99.0;
  std::uint64_t s2 = 0;
  REQUIRE(arm.setTargetCurrents(huge, &s2, nullptr));
  snap = waitApplied(s2);
  REQUIRE(snap.applied.target_seq == s2);
  CHECK((snap.applied.flags[3] & rtctrl::arm::kCmdClamped) != 0);
  CHECK(snap.applied.applied[3] < 99.0);

  // failed writes land only in the attempt record; a later success of
  // the NEW sequence becomes its first application
  io.setWriteFailure(-3001);
  std::vector<double> next(8, 0.0);
  next[2] = 0.3;
  std::uint64_t s3 = 0;
  REQUIRE(arm.setTargetCurrents(next, &s3, nullptr));
  rtctrl::arm::CommandSnapshot failed;
  for (int i = 0; i < 2000; ++i) {
    arm.lastFeedbackStamped(&failed);
    if (failed.last_attempt.valid && failed.last_attempt.target_seq == s3 &&
        !failed.last_attempt.ok) {
      break;
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(1));
  }
  CHECK(failed.last_attempt.target_seq == s3);
  CHECK_FALSE(failed.last_attempt.ok);
  CHECK(failed.applied.target_seq == s2);  // applied record untouched
  sim_time.store(11.0);
  io.setWriteFailure(0);
  snap = waitApplied(s3);
  REQUIRE(snap.applied.target_seq == s3);
  CHECK(snap.applied.first_time == Approx(11.0));  // retry = first apply
  CHECK(arm.cycleStats().write_failures > 0);
  arm.stopThread();
}

TEST_CASE("persistent write failure escalates like the read path",
          "[hw][safety]") {
  auto config = craneConfig();
  for (auto& joint : config.joints) joint.operating_mode = 0;
  auto bus = busFor(config);
  emu::FakePacketIO io(bus);
  hw::CraneX7::Options options;
  options.control_cycle_s = 0.001;
  hw::CraneX7 arm(io, config, options);
  bool bus_silenced = false;
  arm.onEscalate([&bus_silenced] { bus_silenced = true; });
  REQUIRE(arm.activate());
  REQUIRE(arm.startThread());
  REQUIRE(arm.waitCycle(0) > 0);

  io.setWriteFailure(-3001);  // reads stay healthy — the mirror trap
  std::uint64_t last = 0;
  for (int i = 0; i < 1000 && arm.waitCycle(last) != 0; ++i) {
    last = arm.cycleStats().cycles;
  }
  CHECK(arm.escalated());
  CHECK(bus_silenced);
  CHECK(arm.cycleStats().write_failures >=
        static_cast<std::uint64_t>(options.max_write_failures));
  arm.stopThread();
}

namespace {

// PacketIO decorator counting every bus transaction, with an optional
// per-transaction hook (used to land a quiesce request deterministically
// in the middle of a shutdown write sequence).
class CountingIO : public dxl::PacketIO {
 public:
  explicit CountingIO(dxl::PacketIO& inner) : inner_(inner) {}

  std::atomic<long> ops{0};
  std::function<void(long)> on_op;  // receives the op ordinal

  dxl::IoResult ping(std::uint8_t id,
                     std::uint16_t* model_number = nullptr) override {
    tap();
    return inner_.ping(id, model_number);
  }
  dxl::IoResult read(std::uint8_t id, std::uint16_t addr, std::uint8_t* data,
                     std::uint16_t len) override {
    tap();
    return inner_.read(id, addr, data, len);
  }
  dxl::IoResult write(std::uint8_t id, std::uint16_t addr,
                      const std::uint8_t* data, std::uint16_t len) override {
    tap();
    return inner_.write(id, addr, data, len);
  }
  dxl::IoResult syncRead(std::uint16_t addr, std::uint16_t len,
                         const std::vector<std::uint8_t>& ids,
                         std::vector<std::uint8_t>& out) override {
    tap();
    return inner_.syncRead(addr, len, ids, out);
  }
  dxl::IoResult syncWrite(std::uint16_t addr, std::uint16_t len,
                          const std::vector<std::uint8_t>& ids,
                          const std::vector<std::uint8_t>& data) override {
    tap();
    return inner_.syncWrite(addr, len, ids, data);
  }

 private:
  void tap() {
    const long n = ++ops;
    if (on_op) on_op(n);
  }
  dxl::PacketIO& inner_;
};

}  // namespace

TEST_CASE("quiesce from a second thread silences all bus traffic",
          "[hw][safety]") {
  const auto config = craneConfig();
  auto bus = busFor(config);
  emu::FakePacketIO io(bus);
  CountingIO counting(io);
  hw::CraneX7::Options options;
  options.control_cycle_s = 0.001;
  hw::CraneX7 arm(counting, config, options);

  REQUIRE(arm.activate());
  REQUIRE(arm.startThread());
  REQUIRE(arm.waitCycle(0) > 0);
  CHECK(counting.ops.load() > 0);

  // second thread (this one) requests quiesce mid-loop
  arm.requestQuiesce();
  // traffic must cease at the next gate check: allow the in-flight
  // cycle to drain, then the count must freeze
  std::uint64_t seen = arm.waitCycle(0);
  seen = arm.waitCycle(seen);
  seen = arm.waitCycle(seen);
  const long frozen = counting.ops.load();
  for (int i = 0; i < 5; ++i) seen = arm.waitCycle(seen);
  CHECK(counting.ops.load() == frozen);
  // the thread was NOT joined — bookkeeping stays alive, and the
  // silenced deadman must not escalate (its path writes to the bus)
  CHECK(arm.threadRunning());
  CHECK(seen > 0);
  CHECK_FALSE(arm.escalated());
  // feedback goes stale by design: the runner's stale policy aborts
  const auto s1 = arm.lastFeedbackStamped();
  std::this_thread::sleep_for(std::chrono::milliseconds(20));
  CHECK(arm.lastFeedbackStamped().seq == s1.seq);

  // deactivate after quiesce: zero further bus operations, session down
  CHECK_FALSE(arm.deactivate());
  CHECK(counting.ops.load() == frozen);
  CHECK_FALSE(arm.activated());
  CHECK_FALSE(arm.threadRunning());
  // the servos were never torqued off by the host: silence is the
  // mechanism — their own Bus Watchdog does the stopping
  CHECK(bus.find(config.joints[0].id)->peek(reg::kTorqueEnable) == 1);
}

TEST_CASE("quiesce landing mid-deactivate suppresses the remaining writes",
          "[hw][safety]") {
  const auto config = craneConfig();
  auto bus = busFor(config);
  emu::FakePacketIO io(bus);
  CountingIO counting(io);
  hw::CraneX7 arm(counting, config);

  REQUIRE(arm.activate());
  for (const auto& joint : config.joints) {
    REQUIRE(bus.find(joint.id)->peek(reg::kTorqueEnable) == 1);
  }
  // quiesce lands during the third transaction of the shutdown
  // sequence; every later per-transaction re-check must suppress its
  // bus operation
  const long base = counting.ops.load();
  counting.on_op = [&](long n) {
    if (n == base + 3) arm.requestQuiesce();
  };
  CHECK_FALSE(arm.deactivate());
  CHECK(counting.ops.load() == base + 3);
  CHECK_FALSE(arm.activated());
  // the torque-off writes were never reached: every servo still shows
  // torque enabled (the servo-side watchdog owns the stop)
  for (const auto& joint : config.joints) {
    CHECK(bus.find(joint.id)->peek(reg::kTorqueEnable) == 1);
  }
}

TEST_CASE("deactivate keeps the Bus Watchdog armed on a servo whose "
          "stop writes failed",
          "[hw][safety]") {
  // The firmware watchdog is a servo's LAST protection: disarming it
  // after a FAILED zero/torque-off would leave a torqued servo with no
  // watchdog while the app reports an ordinary shutdown.
  const auto config = craneConfig();
  const auto failed_id = config.joints[3].id;

  SECTION("zero-current write fails") {
    auto bus = busFor(config);
    emu::FakePacketIO io(bus);
    hw::CraneX7 arm(io, config);
    REQUIRE(arm.activate());
    io.setWriteFailureOn(failed_id, reg::kGoalCurrent.addr, 0, -3001);
    CHECK_FALSE(arm.deactivate());
    for (const auto& joint : config.joints) {
      auto* motor = bus.find(joint.id);
      if (joint.id == failed_id) {
        CHECK(motor->peek(reg::kBusWatchdog) == 5);  // still armed
      } else {
        CHECK(motor->peek(reg::kBusWatchdog) == 0);
        CHECK(motor->peek(reg::kTorqueEnable) == 0);
      }
    }
  }

  SECTION("torque-off write fails") {
    auto bus = busFor(config);
    emu::FakePacketIO io(bus);
    hw::CraneX7 arm(io, config);
    REQUIRE(arm.activate());
    io.setWriteFailureOn(failed_id, reg::kTorqueEnable.addr, 0, -3001);
    CHECK_FALSE(arm.deactivate());
    auto* motor = bus.find(failed_id);
    CHECK(motor->peek(reg::kTorqueEnable) == 1);   // still torqued...
    CHECK(motor->peek(reg::kBusWatchdog) == 5);    // ...watchdog armed
  }
}

TEST_CASE("current-mode activation preload is clamped and lands before "
          "torque enable",
          "[hw][safety]") {
  auto config = craneConfig();
  for (auto& joint : config.joints) joint.operating_mode = 0;  // current
  auto bus = busFor(config);
  emu::FakePacketIO io(bus);
  hw::CraneX7 arm(io, config);

  // reasonable holding currents land verbatim before torque enable; a
  // preload the limiter would CLIP refuses activation outright (a
  // limited gravity preload cannot hold the arm — review finding)
  std::vector<double> preload(config.joints.size(), 0.0);
  preload[0] = 0.4;
  preload[1] = 0.6;
  arm.setActivationCurrentPreload(preload);
  REQUIRE(arm.activate());
  const auto goal0 = static_cast<std::int16_t>(
      bus.find(config.joints[0].id)->peek(reg::kGoalCurrent));
  const auto goal1 = static_cast<std::int16_t>(
      bus.find(config.joints[1].id)->peek(reg::kGoalCurrent));
  CHECK(dxl::currentToAmps(goal0) == Approx(0.4).margin(0.01));
  CHECK(dxl::currentToAmps(goal1) == Approx(0.6).margin(0.01));
  CHECK(bus.find(config.joints[0].id)->peek(reg::kTorqueEnable) == 1);

  // the background thread retransmits the preload until a controller
  // submission replaces it
  REQUIRE(arm.startThread());
  REQUIRE(arm.waitCycle(0) > 0);
  const auto still0 = static_cast<std::int16_t>(
      bus.find(config.joints[0].id)->peek(reg::kGoalCurrent));
  CHECK(dxl::currentToAmps(still0) == Approx(0.4).margin(0.01));
  REQUIRE(arm.deactivate());

  // a preload beyond the limits refuses activation with full rollback
  {
    auto bus2 = busFor(config);
    emu::FakePacketIO io2(bus2);
    hw::CraneX7 arm2(io2, config);
    std::vector<double> huge(config.joints.size(), 0.0);
    huge[1] = 99.0;
    arm2.setActivationCurrentPreload(huge);
    CHECK_FALSE(arm2.activate());
    CHECK(arm2.lastError().find("clipped") != std::string::npos);
    CHECK(bus2.find(config.joints[0].id)->peek(reg::kTorqueEnable) == 0);
  }

  // preload in a non-current mode must fail activation entirely
  auto pos_config = craneConfig();
  auto pos_bus = busFor(pos_config);
  emu::FakePacketIO pos_io(pos_bus);
  hw::CraneX7 pos_arm(pos_io, pos_config);
  pos_arm.setActivationCurrentPreload(preload);
  CHECK_FALSE(pos_arm.activate());
  CHECK(pos_arm.lastError().find("preload") != std::string::npos);
  CHECK(pos_bus.find(pos_config.joints[0].id)->peek(reg::kTorqueEnable) ==
        0);  // rollback released everything
}

TEST_CASE("in-place position->current switch: preload lands before "
          "torque re-enable and a current bridge reattaches",
          "[hw][safety]") {
  const auto config = craneConfig();  // position mode per the config
  auto bus = busFor(config);
  emu::FakePacketIO io(bus);
  hw::CraneX7 arm(io, config);
  rtctrl::arm::RealArm position_bridge(arm);
  REQUIRE(position_bridge.setMode(rtctrl::arm::ControlMode::Position));
  REQUIRE(position_bridge.activate());
  arm.stopThread();

  std::vector<double> preload(config.joints.size(), 0.0);
  preload[1] = 0.5;
  REQUIRE(arm.switchToCurrentModeWithPreload(preload));
  for (const auto& joint : config.joints) {
    auto* motor = bus.find(joint.id);
    CHECK(motor->peek(reg::kOperatingMode) == 0);
    CHECK(motor->peek(reg::kTorqueEnable) == 1);
    CHECK(motor->peek(reg::kBusWatchdog) == 5);  // left armed
  }
  const auto goal1 = static_cast<std::int16_t>(
      bus.find(config.joints[1].id)->peek(reg::kGoalCurrent));
  CHECK(dxl::currentToAmps(goal1) == Approx(0.5).margin(0.01));
  // The device stayed active, so setMode is no longer a valid operation.
  // A fresh bridge instead attaches directly and restarts the synchronized
  // thread without repeating the hardware activation sequence.
  rtctrl::arm::RealArm current_bridge(arm);
  CHECK_FALSE(current_bridge.setMode(rtctrl::arm::ControlMode::Current));
  REQUIRE(current_bridge.activate());
  rtctrl::arm::JointState state;
  REQUIRE(current_bridge.readState(state));
  rtctrl::arm::JointCommand command;
  command.mode = rtctrl::arm::ControlMode::Current;
  rtctrl::arm::CommandReceipt receipt;
  REQUIRE(current_bridge.writeCommand(command, &receipt));
  CHECK(receipt.accepted);
  REQUIRE(current_bridge.step());
  REQUIRE(current_bridge.deactivate());

  // a preload the limiter would clip REFUSES the switch and leaves the
  // arm exactly as it was (active, position mode, torqued)
  auto bus2 = busFor(config);
  emu::FakePacketIO io2(bus2);
  hw::CraneX7 arm2(io2, config);
  REQUIRE(arm2.activate());
  std::vector<double> huge(config.joints.size(), 0.0);
  huge[2] = 99.0;
  CHECK_FALSE(arm2.switchToCurrentModeWithPreload(huge));
  CHECK(arm2.lastError().find("clipped") != std::string::npos);
  CHECK(arm2.activated());
  for (const auto& joint : config.joints) {
    auto* motor = bus2.find(joint.id);
    CHECK(motor->peek(reg::kTorqueEnable) == 1);   // still held
    CHECK(motor->peek(reg::kOperatingMode) == 3);  // still position
  }
  REQUIRE(arm2.deactivate());
}

namespace {

// The last servo (id 9) refuses torque-on, so the in-place switch fails
// after ids 2..8 are torqued again; with release_fault, id 5 then refuses
// every torque-off as well (the release after the failure, and the app's
// verified shutdown after that). Armed after activation, which writes the
// same registers.
class SwitchFaultIO : public emu::FakePacketIO {
 public:
  explicit SwitchFaultIO(emu::MotorBus& bus) : emu::FakePacketIO(bus) {}
  dxl::IoResult write(std::uint8_t id, std::uint16_t addr,
                      const std::uint8_t* data, std::uint16_t len) override {
    if (armed && addr == reg::kTorqueEnable.addr && len >= 1) {
      if (id == 9 && data[0] == 1) {
        torque_on_failed = true;
        return {-3001, dxl::kErrNone};
      }
      if (release_fault && torque_on_failed && id == 5 && data[0] == 0) {
        return {-3001, dxl::kErrNone};
      }
    }
    return emu::FakePacketIO::write(id, addr, data, len);
  }
  bool armed = false;
  bool release_fault = false;
  bool torque_on_failed = false;
};

}  // namespace

TEST_CASE("a mid-sequence switch failure says whether its release was "
          "confirmed",
          "[hw][safety]") {
  // Review finding: the switch released the arm best-effort and reported
  // nothing, so an app could tell the operator the arm was released when
  // a torque-off write had failed.
  const auto config = craneConfig();  // position mode per the config
  std::vector<double> preload(config.joints.size(), 0.0);
  preload[1] = 0.5;

  SECTION("every stop write acknowledged") {
    auto bus = busFor(config);
    SwitchFaultIO io(bus);
    hw::CraneX7 arm(io, config);
    REQUIRE(arm.activate());
    io.armed = true;
    CHECK_FALSE(arm.switchToCurrentModeWithPreload(preload));
    CHECK(io.torque_on_failed);
    CHECK_FALSE(arm.activated());
    CHECK(arm.lastError().find("mid-sequence; release confirmed") !=
          std::string::npos);
    // The first failed transaction: its step, its servo, what the servo did.
    CHECK(arm.lastError().find("; first failure: torque-on on id 9: no reply "
                               "(timeout), comm -3001") != std::string::npos);
    for (const auto& joint : config.joints) {
      auto* motor = bus.find(joint.id);
      CHECK(motor->peek(reg::kTorqueEnable) == 0);
      CHECK(motor->peek(reg::kGoalCurrent) == 0);
      CHECK(motor->peek(reg::kBusWatchdog) == 0);  // cleared after the stop
    }
    // The app's verified shutdown repeats the stop writes and confirms.
    CHECK(arm.deactivate());
  }

  SECTION("a torque-off write fails as well") {
    auto bus = busFor(config);
    SwitchFaultIO io(bus);
    hw::CraneX7 arm(io, config);
    REQUIRE(arm.activate());
    io.armed = true;
    io.release_fault = true;
    CHECK_FALSE(arm.switchToCurrentModeWithPreload(preload));
    CHECK_FALSE(arm.activated());
    CHECK(arm.lastError().find("mid-sequence; release NOT confirmed") !=
          std::string::npos);
    CHECK(arm.lastError().find("; first failure: torque-on on id 9: no reply "
                               "(timeout), comm -3001") != std::string::npos);
    for (const auto& joint : config.joints) {
      auto* motor = bus.find(joint.id);
      if (joint.id == 5) {
        // Torqued again before id 9 failed, never released: its watchdog
        // stays armed, so bus silence still stops it.
        CHECK(motor->peek(reg::kTorqueEnable) == 1);
        CHECK(motor->peek(reg::kBusWatchdog) == 5);
      } else {
        CHECK(motor->peek(reg::kTorqueEnable) == 0);
        CHECK(motor->peek(reg::kBusWatchdog) == 0);
      }
    }
    // The verified shutdown cannot confirm it either: the app must report
    // the arm's state as unconfirmed (x7_float, ShutdownGuard).
    CHECK_FALSE(arm.deactivate());
    CHECK(bus.find(5)->peek(reg::kTorqueEnable) == 1);
    io.release_fault = false;
    CHECK(arm.deactivate());
    CHECK(bus.find(5)->peek(reg::kTorqueEnable) == 0);
  }
}

namespace {

// Fails the next fail_reads grouped reads and records, in order, each
// grouped read's outcome and each sync write. The background thread only
// appends; the test reads them after stopThread().
class FirstReadIO : public emu::FakePacketIO {
 public:
  explicit FirstReadIO(emu::MotorBus& bus) : emu::FakePacketIO(bus) {}
  dxl::IoResult syncRead(std::uint16_t addr, std::uint16_t len,
                         const std::vector<std::uint8_t>& ids,
                         std::vector<std::uint8_t>& out) override {
    if (fail_reads > 0) {
      --fail_reads;
      traffic.push_back("read failed");
      return {-3001, dxl::kErrNone};  // the SDK's COMM_RX_TIMEOUT
    }
    traffic.push_back("read");
    return emu::FakePacketIO::syncRead(addr, len, ids, out);
  }
  dxl::IoResult syncWrite(std::uint16_t addr, std::uint16_t len,
                          const std::vector<std::uint8_t>& ids,
                          const std::vector<std::uint8_t>& data) override {
    traffic.push_back("write");
    return emu::FakePacketIO::syncWrite(addr, len, ids, data);
  }
  int fail_reads = 0;
  std::vector<std::string> traffic;
};

}  // namespace

TEST_CASE("a failed first background read commands no current or "
          "velocity from activation's feedback",
          "[hw][safety]") {
  // Review of control-rate B2 (2026-11-05): the cycle's feedback starts
  // empty, not from activation's read. After a failed first read the
  // current and velocity writers have no position for their limit gates
  // and refuse; the first successful read enables them.
  auto config = craneConfig();
  std::uint8_t mode = 0;
  SECTION("current") { mode = 0; }
  SECTION("velocity") { mode = 1; }
  for (auto& joint : config.joints) joint.operating_mode = mode;
  auto bus = busFor(config);
  FirstReadIO io(bus);
  hw::CraneX7::Options options;
  options.timing_ring_capacity = 64;
  hw::CraneX7 arm(io, config, options);
  REQUIRE(arm.activate());
  // A nonzero command is waiting when the thread starts.
  const std::vector<double> command(config.joints.size(), 0.2);
  const bool submitted = mode == 0 ? arm.setTargetCurrents(command)
                                    : arm.setTargetVelocities(command);
  REQUIRE(submitted);
  io.traffic.clear();
  io.fail_reads = 1;
  REQUIRE(arm.startThread());
  std::uint64_t seen = 0;
  while (seen < 3) seen = arm.waitCycle(seen);
  arm.stopThread();
  std::vector<hw::CycleRecord> records;
  hw::CycleRecord r;
  while (arm.popCycleRecord(&r)) records.push_back(r);
  REQUIRE(records.size() >= 3);
  CHECK_FALSE(records[0].read_ok);
  CHECK_FALSE(records[0].write_ok);
  CHECK(records[1].read_ok);
  CHECK(records[1].write_ok);
  // Nothing reached the bus between the failed read and the next one.
  REQUIRE(io.traffic.size() >= 3);
  CHECK(io.traffic[0] == "read failed");
  CHECK(io.traffic[1] == "read");
  CHECK(io.traffic[2] == "write");
  CHECK(arm.cycleStats().write_failures == 1);
  CHECK(arm.lastError().find("no position feedback yet") !=
        std::string::npos);
  REQUIRE(arm.deactivate());
}

TEST_CASE("a failed transaction is described by what the servo did",
          "[hw][dxl]") {
  // 2026-12-01: seven launches failed in the setup writes, and "write
  // failed on id N" could not say whether the servo had been silent or had
  // answered with an error.
  CHECK(dxl::describeFailure({0, dxl::kErrNone}) == "ok");
  CHECK(dxl::describeFailure({-3001, dxl::kErrNone}) ==
        "no reply (timeout), comm -3001");
  CHECK(dxl::describeFailure({-3002, dxl::kErrNone}) ==
        "corrupt reply, comm -3002");
  CHECK(dxl::describeFailure({-1001, dxl::kErrNone}) ==
        "the instruction could not be sent, comm -1001");
  CHECK(dxl::describeFailure({dxl::kCommTransmitInhibited, dxl::kErrNone}) ==
        "transmissions inhibited, comm -9001");
  CHECK(dxl::describeFailure({-4242, dxl::kErrNone}) ==
        "communication failed, comm -4242");
  // A comm failure wins over whatever the error field holds.
  CHECK(dxl::describeFailure({-3001, dxl::kErrAccess}) ==
        "no reply (timeout), comm -3001");
  CHECK(dxl::describeFailure({0, dxl::kErrAccess}) ==
        "the servo answered with status error 0x07 (access error)");
  CHECK(dxl::describeFailure({0, dxl::kErrDataRange}) ==
        "the servo answered with status error 0x04 (data range error)");
  // The alert bit alone, and with a code.
  CHECK(dxl::describeFailure({0, 0x80}) ==
        "the servo answered with status error 0x80 (no error code, hardware "
        "alert set)");
  CHECK(dxl::describeFailure({0, 0x87}) ==
        "the servo answered with status error 0x87 (access error, hardware "
        "alert set)");
  CHECK(dxl::describeFailure({0, 0x7F}) ==
        "the servo answered with status error 0x7F (unknown error)");
}

namespace {

// One write (id, address) answers with a status error instead of success;
// armed after activation where a test needs the switch to meet it.
class StatusErrorIO : public emu::FakePacketIO {
 public:
  StatusErrorIO(emu::MotorBus& bus, std::uint8_t id, std::uint16_t addr,
                std::uint8_t error)
      : emu::FakePacketIO(bus), id_(id), addr_(addr), error_(error) {}
  dxl::IoResult write(std::uint8_t id, std::uint16_t addr,
                      const std::uint8_t* data, std::uint16_t len) override {
    if (armed && id == id_ && addr == addr_) return {0, error_};
    return emu::FakePacketIO::write(id, addr, data, len);
  }
  bool armed = false;

 private:
  std::uint8_t id_;
  std::uint16_t addr_;
  std::uint8_t error_;
};

}  // namespace

TEST_CASE("a failed setup write says what the servo did", "[hw][safety]") {
  const auto config = craneConfig();

  SECTION("activation: the P-gain write, a servo that does not answer") {
    auto bus = busFor(config);
    emu::FakePacketIO io(bus);
    // Position P Gain 800 = 0x0320: the low byte goes first on the wire.
    io.setWriteFailureOn(3, reg::kPositionPGain.addr, 0x20, -3001);
    hw::CraneX7 arm(io, config);
    CHECK_FALSE(arm.activate());
    CHECK(arm.lastError() ==
          "P-gain write failed on id 3 (no reply (timeout), comm -3001)");
    for (const auto& joint : config.joints) {
      CHECK(bus.find(joint.id)->peek(reg::kTorqueEnable) == 0);
    }
  }

  SECTION("activation: a servo that answers with an error") {
    auto bus = busFor(config);
    StatusErrorIO io(bus, 7, reg::kPositionPGain.addr, dxl::kErrAccess);
    io.armed = true;
    hw::CraneX7 arm(io, config);
    CHECK_FALSE(arm.activate());
    CHECK(arm.lastError() ==
          "P-gain write failed on id 7 (the servo answered with status error "
          "0x07 (access error))");
  }

  SECTION("activation: the operating-mode write and torque-on") {
    auto bus = busFor(config);
    emu::FakePacketIO io(bus);
    io.setWriteFailureOn(4, reg::kOperatingMode.addr,
                         config.joints.front().operating_mode, -3002);
    hw::CraneX7 arm(io, config);
    CHECK_FALSE(arm.activate());
    CHECK(arm.lastError() ==
          "operating-mode write failed on id 4 (corrupt reply, comm -3002)");
    auto bus2 = busFor(config);
    emu::FakePacketIO io2(bus2);
    io2.setWriteFailureOn(9, reg::kTorqueEnable.addr, 1, -3001);
    hw::CraneX7 arm2(io2, config);
    CHECK_FALSE(arm2.activate());
    CHECK(arm2.lastError() ==
          "torque-on failed on id 9 (no reply (timeout), comm -3001)");
  }

  SECTION("the switch: the first failed step, its servo and the reason; "
          "nothing after it is sent") {
    auto bus = busFor(config);
    StatusErrorIO io(bus, 5, reg::kOperatingMode.addr, 0x87);
    hw::CraneX7 arm(io, config);
    REQUIRE(arm.activate());
    std::vector<double> preload(config.joints.size(), 0.0);
    preload[1] = 0.5;
    io.armed = true;
    CHECK_FALSE(arm.switchToCurrentModeWithPreload(preload));
    CHECK_FALSE(arm.activated());
    CHECK(arm.lastError() ==
          "mode switch failed mid-sequence; release confirmed (every servo "
          "acknowledged zero current and torque off); first failure: "
          "operating-mode write on id 5: the servo answered with status "
          "error 0x87 (access error, hardware alert set)");
    for (const auto& joint : config.joints) {
      auto* motor = bus.find(joint.id);
      CHECK(motor->peek(reg::kTorqueEnable) == 0);
      // ids 2..4 took the mode write before id 5 refused; 5..9 were never
      // written after it.
      CHECK(motor->peek(reg::kOperatingMode) == (joint.id < 5 ? 0 : 3));
    }
  }
}
