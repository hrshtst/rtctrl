#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

#include <cmath>
#include <cstdint>
#include <vector>

#include "rtctrl/dxl/conversions.hpp"
#include "rtctrl/dxl/sync_group.hpp"
#include "rtctrl/emu/fake_packet_io.hpp"
#include "rtctrl/emu/motor_emulator.hpp"

using Catch::Approx;
namespace dxl = rtctrl::dxl;
namespace emu = rtctrl::emu;
namespace reg = rtctrl::dxl::reg;

namespace {

emu::MotorBus craneBus() {
  emu::MotorBus bus;
  for (std::uint8_t id = 2; id <= 9; ++id) {
    emu::MotorEmulator::Config config;
    config.id = id;
    config.model_number =
        (id == 3) ? dxl::kModelXm540W270 : dxl::kModelXm430W350;
    bus.add(config);
  }
  return bus;
}

// Records each grouped read's data length.
class CountingIO : public emu::FakePacketIO {
 public:
  explicit CountingIO(emu::MotorBus& bus) : emu::FakePacketIO(bus) {}
  dxl::IoResult syncRead(std::uint16_t addr, std::uint16_t len,
                         const std::vector<std::uint8_t>& ids,
                         std::vector<std::uint8_t>& out) override {
    sync_read_lengths.push_back(len);
    return emu::FakePacketIO::syncRead(addr, len, ids, out);
  }
  std::vector<std::uint16_t> sync_read_lengths;
};

}  // namespace

TEST_CASE("unit conversions round-trip", "[dxl]") {
  CHECK(dxl::pulseToRad(2048) == Approx(0.0));
  CHECK(dxl::radToPulse(0.0) == 2048);
  for (const double rad : {-2.5, -0.7, 0.0, 1.3, 2.9}) {
    CHECK(dxl::pulseToRad(dxl::radToPulse(rad)) == Approx(rad).margin(2e-3));
  }
  for (const double amps : {-2.0, -0.1, 0.0, 0.5, 3.1}) {
    CHECK(dxl::currentToAmps(dxl::ampsToCurrent(amps)) ==
          Approx(amps).margin(2e-3));
  }
  for (const double w : {-3.0, 0.0, 1.5, 4.8}) {
    CHECK(dxl::velocityToRadPerSec(dxl::radPerSecToVelocity(w)) ==
          Approx(w).margin(2e-2));
  }
  CHECK(dxl::torqueConstant(dxl::kModelXm540W270) == Approx(2.409));
  CHECK(dxl::torqueConstant(dxl::kModelXm430W350) == Approx(1.783));
}

TEST_CASE("torque-enable gating", "[emu]") {
  emu::MotorBus bus = craneBus();
  emu::FakePacketIO io(bus);

  // torque off: operating mode and indirect slots accept writes
  CHECK(io.write8(2, reg::kOperatingMode.addr, 0).ok());
  CHECK(io.write16(2, reg::kIndirectAddressBase, 132).ok());

  REQUIRE(io.write8(2, reg::kTorqueEnable.addr, 1).ok());
  // torque on: EEPROM and indirect-address writes rejected with 0x07
  CHECK(io.write8(2, reg::kOperatingMode.addr, 3).error == dxl::kErrAccess);
  CHECK(io.write16(2, reg::kIndirectAddressBase, 116).error ==
        dxl::kErrAccess);
  // RAM goals still writable
  CHECK(io.write32(2, reg::kGoalPosition.addr, 2100).ok());
}

TEST_CASE("mode change resets goals and torque-on snaps goal to present",
          "[emu]") {
  emu::MotorBus bus = craneBus();
  emu::MotorEmulator* motor = bus.find(2);
  emu::FakePacketIO io(bus);

  motor->poke(reg::kPresentPosition, 1500);
  REQUIRE(io.write8(2, reg::kTorqueEnable.addr, 1).ok());
  CHECK(motor->peek(reg::kGoalPosition) == 1500);  // no motion on enable

  REQUIRE(io.write8(2, reg::kTorqueEnable.addr, 0).ok());
  REQUIRE(io.write8(2, reg::kOperatingMode.addr, 0).ok());
  CHECK(motor->peek(reg::kGoalCurrent) == 0);
  CHECK(motor->peek(reg::kGoalVelocity) == 0);
}

TEST_CASE("position mode moves toward the goal, bounded by the profile",
          "[emu]") {
  emu::MotorBus bus = craneBus();
  emu::MotorEmulator* motor = bus.find(2);
  emu::FakePacketIO io(bus);

  REQUIRE(io.write8(2, reg::kTorqueEnable.addr, 1).ok());
  REQUIRE(io.write32(2, reg::kGoalPosition.addr, 3000).ok());
  bus.tick(0.05);
  const auto p1 = motor->peek(reg::kPresentPosition);
  CHECK(p1 > 2048);
  CHECK(p1 < 3000);  // bounded speed, not teleporting
  CHECK(motor->moving());
  for (int i = 0; i < 100; ++i) bus.tick(0.05);
  CHECK(motor->peek(reg::kPresentPosition) == 3000);
  CHECK_FALSE(motor->moving());
}

TEST_CASE("current-based position mode moves with a current ceiling",
          "[emu][modes]") {
  emu::MotorBus bus = craneBus();
  emu::MotorEmulator* motor = bus.find(2);
  emu::FakePacketIO io(bus);

  REQUIRE(io.write8(2, reg::kOperatingMode.addr, 5).ok());
  REQUIRE(io.write16(2, reg::kGoalCurrent.addr, 100).ok());
  REQUIRE(io.write8(2, reg::kTorqueEnable.addr, 1).ok());
  REQUIRE(io.write16(2, reg::kGoalCurrent.addr, 100).ok());
  REQUIRE(io.write32(2, reg::kGoalPosition.addr, 2600).ok());
  bus.tick(0.05);
  CHECK(motor->peek(reg::kPresentPosition) > dxl::kHomePulse);
  CHECK(std::abs(static_cast<std::int16_t>(
            motor->peek(reg::kPresentCurrent))) <= 100);
}

TEST_CASE("current mode keeps the position, unless a test scripts a ramp",
          "[emu]") {
  emu::MotorBus bus = craneBus();
  emu::MotorEmulator* still = bus.find(2);
  emu::MotorEmulator* carried = bus.find(8);
  emu::FakePacketIO io(bus);
  // 30 degrees, from 0.5 s after torque-on in Current mode, over 1 s
  const double delta = 30.0 * M_PI / 180.0;
  carried->setCurrentModeRamp(0.5, delta, 1.0);
  // position mode and torque-off time never count toward the delay
  REQUIRE(io.write8(8, reg::kTorqueEnable.addr, 1).ok());
  for (int i = 0; i < 1000; ++i) bus.tick(0.001);
  REQUIRE(io.write8(8, reg::kTorqueEnable.addr, 0).ok());
  for (std::uint8_t id : {2, 8}) {
    REQUIRE(io.write8(id, reg::kOperatingMode.addr, 0).ok());
  }
  for (int i = 0; i < 1000; ++i) bus.tick(0.001);
  CHECK(carried->peek(reg::kPresentPosition) == dxl::kHomePulse);
  for (std::uint8_t id : {2, 8}) {
    REQUIRE(io.write8(id, reg::kTorqueEnable.addr, 1).ok());
  }
  for (int i = 0; i < 500; ++i) bus.tick(0.001);
  CHECK(carried->peek(reg::kPresentPosition) == dxl::kHomePulse);
  // halfway through, moving at the ramp's speed
  for (int i = 0; i < 500; ++i) bus.tick(0.001);
  CHECK(carried->presentPositionRad() == Approx(delta / 2).margin(2e-3));
  CHECK(carried->moving());
  CHECK(dxl::velocityToRadPerSec(static_cast<std::int32_t>(
            carried->peek(reg::kPresentVelocity))) ==
        Approx(delta).margin(0.05));
  // done: displaced by delta, at rest, and never again
  for (int i = 0; i < 600; ++i) bus.tick(0.001);
  CHECK(carried->presentPositionRad() == Approx(delta).margin(2e-3));
  CHECK_FALSE(carried->moving());
  for (int i = 0; i < 3000; ++i) bus.tick(0.001);
  CHECK(carried->presentPositionRad() == Approx(delta).margin(2e-3));
  // the other servo in Current mode never moved
  CHECK(still->peek(reg::kPresentPosition) == dxl::kHomePulse);
}

TEST_CASE("two ramps on one servo run one after the other, each from where "
          "the joint is",
          "[emu]") {
  emu::MotorBus bus = craneBus();
  emu::MotorEmulator* carried = bus.find(5);
  emu::FakePacketIO io(bus);
  // out by 20 counts over 0.2 s from 0.5 s, back by 12 counts over 0.2 s
  // from 1.5 s (on one clock: torque-on time in Current mode)
  const double count = 2.0 * M_PI / dxl::kPulsesPerRevolution;
  carried->addCurrentModeRamp(0.5, 20 * count, 0.2);
  carried->addCurrentModeRamp(1.5, -12 * count, 0.2);
  REQUIRE(io.write8(5, reg::kOperatingMode.addr, 0).ok());
  REQUIRE(io.write8(5, reg::kTorqueEnable.addr, 1).ok());
  const auto pulses = [&] {
    return static_cast<std::int32_t>(carried->peek(reg::kPresentPosition));
  };
  for (int i = 0; i < 500; ++i) bus.tick(0.001);
  CHECK(pulses() == dxl::kHomePulse);
  for (int i = 0; i < 600; ++i) bus.tick(0.001);
  CHECK(pulses() == dxl::kHomePulse + 20);
  CHECK_FALSE(carried->moving());
  // at rest between the two (1.1 s to 1.4 s)
  for (int i = 0; i < 300; ++i) bus.tick(0.001);
  CHECK(pulses() == dxl::kHomePulse + 20);
  // the second ramp, halfway at 1.6 s and then done
  for (int i = 0; i < 200; ++i) bus.tick(0.001);
  CHECK(pulses() == dxl::kHomePulse + 14);
  CHECK(carried->moving());
  for (int i = 0; i < 300; ++i) bus.tick(0.001);
  CHECK(pulses() == dxl::kHomePulse + 8);
  CHECK_FALSE(carried->moving());
  // setCurrentModeRamp replaces every ramp set before
  carried->setCurrentModeRamp(0.0, 4 * count, 0.1);
  for (int i = 0; i < 200; ++i) bus.tick(0.001);
  CHECK(pulses() == dxl::kHomePulse + 12);
}

TEST_CASE("goal writes clamp against limits", "[emu]") {
  emu::MotorBus bus = craneBus();
  emu::MotorEmulator* motor = bus.find(2);
  emu::FakePacketIO io(bus);

  REQUIRE(io.write32(2, reg::kMaxPositionLimit.addr, 3000).ok());
  REQUIRE(io.write32(2, reg::kGoalPosition.addr, 4000).ok());
  CHECK(motor->peek(reg::kGoalPosition) == 3000);

  const auto limit = static_cast<std::int16_t>(motor->peek(reg::kCurrentLimit));
  REQUIRE(io.write16(2, reg::kGoalCurrent.addr,
                     static_cast<std::uint16_t>(limit + 500))
              .ok());
  CHECK(static_cast<std::int16_t>(motor->peek(reg::kGoalCurrent)) == limit);
}

TEST_CASE("indirect data redirects to the mapped registers", "[emu]") {
  emu::MotorBus bus = craneBus();
  emu::MotorEmulator* motor = bus.find(2);
  emu::FakePacketIO io(bus);

  // Map slot 0/1 to PresentPosition low bytes; write through slot to a
  // goal register to prove write redirection too.
  REQUIRE(io.write16(2, reg::kIndirectAddressBase,
                     reg::kPresentPosition.addr).ok());
  motor->poke(reg::kPresentPosition, 0xAB);
  std::uint8_t value = 0;
  REQUIRE(io.read8(2, reg::kIndirectDataBase, &value).ok());
  CHECK(value == 0xAB);

  REQUIRE(io.write16(2, reg::kIndirectAddressBase,
                     reg::kGoalVelocity.addr).ok());
  REQUIRE(io.write8(2, reg::kIndirectDataBase, 0x11).ok());
  CHECK((motor->peek(reg::kGoalVelocity) & 0xFF) == 0x11);
}

TEST_CASE("Torque On by Goal Update enables torque on a goal write",
          "[emu][safety]") {
  const auto motorBus = [](std::uint8_t firmware) {
    emu::MotorBus bus;
    for (std::uint8_t id = 2; id <= 9; ++id) {
      emu::MotorEmulator::Config config;
      config.id = id;
      config.firmware_version = firmware;
      bus.add(config);
    }
    return bus;
  };
  const auto torque = [](emu::MotorBus& bus, std::uint8_t id) {
    return bus.find(id)->peek(reg::kTorqueEnable);
  };

  SECTION("a direct goal write, keeping the written goal") {
    emu::MotorBus bus = motorBus(45);
    emu::FakePacketIO io(bus);
    REQUIRE(io.write8(2, reg::kDriveMode.addr,
                      dxl::kDriveModeTorqueOnByGoalUpdate)
                .ok());
    REQUIRE(torque(bus, 2) == 0);
    REQUIRE(io.write32(2, reg::kGoalPosition.addr, 2100).ok());
    CHECK(torque(bus, 2) == 1);
    CHECK(bus.find(2)->peek(reg::kGoalPosition) == 2100);
    // Now torqued, the EEPROM (Drive Mode included) is locked.
    CHECK(io.write8(2, reg::kDriveMode.addr, 0).error == dxl::kErrAccess);
  }

  SECTION("every goal register, never a profile register") {
    for (const dxl::Reg goal : {reg::kGoalPwm, reg::kGoalCurrent,
                                reg::kGoalVelocity, reg::kGoalPosition}) {
      emu::MotorBus bus = motorBus(45);
      emu::FakePacketIO io(bus);
      REQUIRE(io.write8(3, reg::kDriveMode.addr, 0x08).ok());
      REQUIRE(io.write32(3, reg::kProfileVelocity.addr, 100).ok());
      REQUIRE(io.write32(3, reg::kProfileAcceleration.addr, 10).ok());
      CHECK(torque(bus, 3) == 0);
      const std::uint8_t zeros[4] = {};
      REQUIRE(io.write(3, goal.addr, zeros, goal.len).ok());
      CAPTURE(goal.addr);
      CHECK(torque(bus, 3) == 1);
    }
  }

  SECTION("indirect goal writes through the grouped transaction") {
    emu::MotorBus bus = motorBus(45);
    emu::FakePacketIO io(bus);
    dxl::SyncGroup group(io, {2, 3, 4, 5, 6, 7, 8, 9});
    REQUIRE(group.setupIndirect().ok());
    for (const auto id : group.ids()) {
      REQUIRE(io.write8(id, reg::kDriveMode.addr, 0x08).ok());
    }
    std::vector<dxl::Feedback> feedback;
    REQUIRE(group.readAll(feedback).ok());  // reads never enable torque
    for (const auto id : group.ids()) CHECK(torque(bus, id) == 0);
    REQUIRE(group.writeGoalCurrents(std::vector<double>(8, 0.0)).ok());
    for (const auto id : group.ids()) CHECK(torque(bus, id) == 1);
  }

  SECTION("not below firmware v45, and not with the bit clear") {
    emu::MotorBus old_firmware = motorBus(44);
    emu::FakePacketIO old_io(old_firmware);
    REQUIRE(old_io.write8(2, reg::kDriveMode.addr, 0x08).ok());
    REQUIRE(old_io.write32(2, reg::kGoalPosition.addr, 2100).ok());
    CHECK(torque(old_firmware, 2) == 0);

    emu::MotorBus clear = motorBus(45);
    emu::FakePacketIO io(clear);
    REQUIRE(io.write8(2, reg::kDriveMode.addr, 0x05).ok());  // bits 0, 2
    REQUIRE(io.write32(2, reg::kGoalPosition.addr, 2100).ok());
    CHECK(torque(clear, 2) == 0);
  }
}

TEST_CASE("firmware v47 in current mode keeps present values for "
          "torque-off goal writes",
          "[emu]") {
  // Observed on the arm (2026-11-03, id 9, XM430-W350, firmware v47,
  // operating mode 0): the write is acknowledged, the goal is not kept.
  const auto motorBus = [](std::uint8_t firmware, std::uint16_t model) {
    emu::MotorBus bus;
    emu::MotorEmulator::Config config;
    config.id = 9;
    config.firmware_version = firmware;
    config.model_number = model;
    bus.add(config);
    return bus;
  };
  const auto setMode = [](emu::FakePacketIO& io, dxl::OperatingMode mode) {
    REQUIRE(io.write8(9, reg::kOperatingMode.addr,
                      static_cast<std::uint8_t>(mode))
                .ok());
  };

  SECTION("the observed combination, directly and through the group") {
    emu::MotorBus bus = motorBus(47, dxl::kModelXm430W350);
    emu::FakePacketIO io(bus);
    emu::MotorEmulator* motor = bus.find(9);
    setMode(io, dxl::OperatingMode::kCurrent);
    motor->poke(reg::kPresentPosition, 2028);

    const dxl::IoResult position = io.write32(9, reg::kGoalPosition.addr, 2048);
    CHECK(position.ok());
    CHECK(motor->peek(reg::kGoalPosition) == 2028);
    const dxl::IoResult current = io.write16(9, reg::kGoalCurrent.addr, 1);
    CHECK(current.ok());
    CHECK(motor->peek(reg::kGoalCurrent) == 0);

    dxl::SyncGroup group(io, {9});
    REQUIRE(group.setupIndirect().ok());
    REQUIRE(group.writeGoalCurrents({dxl::kCurrentUnitAmps}).ok());
    CHECK(motor->peek(reg::kGoalCurrent) == 0);
    REQUIRE(group.writeGoalPositions({dxl::pulseToRad(2100)}).ok());
    CHECK(motor->peek(reg::kGoalPosition) == 2028);
    CHECK(motor->peek(reg::kTorqueEnable) == 0);
  }

  SECTION("unobserved combinations keep the written goal") {
    struct Case {
      std::uint8_t firmware;
      std::uint16_t model;
      dxl::OperatingMode mode;
    };
    for (const Case c :
         {Case{45, dxl::kModelXm430W350, dxl::OperatingMode::kCurrent},
          Case{47, dxl::kModelXm430W350, dxl::OperatingMode::kPosition},
          Case{47, dxl::kModelXm540W270, dxl::OperatingMode::kCurrent}}) {
      CAPTURE(static_cast<int>(c.firmware), c.model, static_cast<int>(c.mode));
      emu::MotorBus bus = motorBus(c.firmware, c.model);
      emu::FakePacketIO io(bus);
      setMode(io, c.mode);
      REQUIRE(io.write32(9, reg::kGoalPosition.addr, 2100).ok());
      CHECK(bus.find(9)->peek(reg::kGoalPosition) == 2100);
      REQUIRE(io.write16(9, reg::kGoalCurrent.addr, 1).ok());
      CHECK(bus.find(9)->peek(reg::kGoalCurrent) == 1);
    }
  }

  SECTION("Torque On by Goal Update still performs the written goal") {
    emu::MotorBus bus = motorBus(47, dxl::kModelXm430W350);
    emu::FakePacketIO io(bus);
    setMode(io, dxl::OperatingMode::kCurrent);
    REQUIRE(io.write8(9, reg::kDriveMode.addr,
                      dxl::kDriveModeTorqueOnByGoalUpdate)
                .ok());
    REQUIRE(io.write16(9, reg::kGoalCurrent.addr, 1).ok());
    CHECK(bus.find(9)->peek(reg::kTorqueEnable) == 1);
    CHECK(bus.find(9)->peek(reg::kGoalCurrent) == 1);
  }
}

TEST_CASE("bus watchdog triggers on silence and not on chatty reads",
          "[emu]") {
  emu::MotorBus bus = craneBus();
  emu::MotorEmulator* motor = bus.find(2);
  emu::FakePacketIO io(bus);

  REQUIRE(io.write8(2, reg::kBusWatchdog.addr, 5).ok());  // 100 ms

  // Torque off: real XM firmware does not monitor the bus interval —
  // total silence must NOT trip (e-manual, register 98).
  bus.tick(0.3);
  CHECK_FALSE(motor->watchdogTriggered());
  REQUIRE(io.write8(2, reg::kTorqueEnable.addr, 1).ok());

  // Chatty reads keep it fed even though nothing is written: the trap
  // case — the servo-side watchdog alone cannot catch a stalled writer.
  std::uint8_t v = 0;
  for (int i = 0; i < 20; ++i) {
    bus.tick(0.05);
    REQUIRE(io.read8(2, reg::kPresentTemperature.addr, &v).ok());
  }
  CHECK_FALSE(motor->watchdogTriggered());

  // Total silence past the timeout: triggered, goals rejected, motion
  // halted; register reads back 0xFF until cleared with 0.
  bus.tick(0.2);
  CHECK(motor->watchdogTriggered());
  CHECK(io.write32(2, reg::kGoalPosition.addr, 2100).error ==
        dxl::kErrAccess);
  REQUIRE(io.read8(2, reg::kBusWatchdog.addr, &v).ok());
  CHECK(v == dxl::kBusWatchdogTriggered);
  REQUIRE(io.write8(2, reg::kBusWatchdog.addr, 0).ok());
  CHECK_FALSE(motor->watchdogTriggered());
  CHECK(io.write32(2, reg::kGoalPosition.addr, 2100).ok());
}

TEST_CASE("bus watchdog refuses to arm on firmware below v38", "[emu]") {
  emu::MotorEmulator::Config config;
  config.id = 2;
  config.firmware_version = 37;
  emu::MotorBus bus;
  bus.add(config);
  emu::FakePacketIO io(bus);

  REQUIRE(io.write8(2, reg::kBusWatchdog.addr, 5).ok());
  std::uint8_t v = 0xEE;
  REQUIRE(io.read8(2, reg::kBusWatchdog.addr, &v).ok());
  CHECK(v == 0);  // silently not armed — caller must check
}

TEST_CASE("hardware error status surfaces in transactions", "[emu]") {
  emu::MotorBus bus = craneBus();
  bus.find(2)->setHardwareError(0x04);  // overheating
  emu::FakePacketIO io(bus);
  std::uint8_t v = 0;
  CHECK(io.read8(2, reg::kPresentTemperature.addr, &v).error ==
        dxl::kErrResultFail);
}

TEST_CASE("SyncGroup reads all signals in one transaction and writes goals",
          "[dxl][emu]") {
  emu::MotorBus bus = craneBus();
  emu::FakePacketIO io(bus);
  dxl::SyncGroup group(io, {2, 3, 4, 5, 6, 7, 8, 9});

  REQUIRE(group.setupIndirect().ok());
  for (const auto id : group.ids()) {
    REQUIRE(io.write8(id, reg::kTorqueEnable.addr, 1).ok());
  }

  // Command distinct positions; run the motion sim to convergence.
  std::vector<double> currents(8, 0.0), velocities(8, 0.0), positions(8);
  for (int i = 0; i < 8; ++i) positions[i] = 0.1 * (i + 1);
  REQUIRE(group.writeGoals(currents, velocities, positions).ok());
  for (int i = 0; i < 200; ++i) bus.tick(0.05);

  std::vector<dxl::Feedback> fb;
  REQUIRE(group.readAll(fb).ok());
  REQUIRE(fb.size() == 8);
  for (int i = 0; i < 8; ++i) {
    CHECK(fb[i].position == Approx(positions[i]).margin(2e-3));
    CHECK(fb[i].voltage == Approx(12.0));
    CHECK(fb[i].temperature == Approx(35.0));
  }
}

TEST_CASE("SyncGroup reads motion directly without an indirect map",
          "[dxl][emu]") {
  emu::MotorBus bus = craneBus();
  emu::FakePacketIO io(bus);
  dxl::SyncGroup group(io, {2, 3, 4, 5, 6, 7, 8, 9});

  bus.find(2)->poke(reg::kPresentCurrent, 37);
  bus.find(2)->poke(reg::kPresentVelocity, 19);
  bus.find(2)->poke(reg::kPresentPosition, 2300);
  std::vector<dxl::Feedback> feedback;
  REQUIRE(group.readMotion(feedback).ok());
  REQUIRE(feedback.size() == 8);
  CHECK(feedback[0].current == Approx(dxl::currentToAmps(37)));
  CHECK(feedback[0].velocity == Approx(dxl::velocityToRadPerSec(19)));
  CHECK(feedback[0].position == Approx(dxl::pulseToRad(2300)));
  CHECK(feedback[0].voltage == 0.0);
  CHECK(feedback[0].temperature == 0.0);
}

TEST_CASE("SyncGroup's motion-only read refreshes motion and keeps voltage "
          "and temperature",
          "[dxl][emu]") {
  emu::MotorBus bus = craneBus();
  CountingIO io(bus);
  dxl::SyncGroup group(io, {2, 3, 4, 5, 6, 7, 8, 9});
  REQUIRE(group.setupIndirect().ok());
  std::vector<dxl::Feedback> fb;
  REQUIRE(group.readAll(fb).ok());
  CHECK(fb[0].voltage == Approx(12.0));

  bus.find(2)->poke(reg::kPresentCurrent, 41);
  bus.find(2)->poke(reg::kPresentVelocity, 23);
  bus.find(2)->poke(reg::kPresentPosition, 2400);
  bus.find(2)->poke(reg::kPresentInputVoltage, 111);  // 11.1 V, unread
  bus.find(2)->poke(reg::kPresentTemperature, 52);
  io.sync_read_lengths.clear();
  REQUIRE(group.readMotionWindow(fb).ok());
  // One grouped read of the window's first 10 bytes.
  CHECK(io.sync_read_lengths == std::vector<std::uint16_t>{10});
  REQUIRE(fb.size() == 8);
  CHECK(fb[0].current == Approx(dxl::currentToAmps(41)));
  CHECK(fb[0].velocity == Approx(dxl::velocityToRadPerSec(23)));
  CHECK(fb[0].position == Approx(dxl::pulseToRad(2400)));
  CHECK(fb[0].voltage == Approx(12.0));
  CHECK(fb[0].temperature == Approx(35.0));
  // The next full read brings them.
  REQUIRE(group.readAll(fb).ok());
  CHECK(fb[0].voltage == Approx(11.1));
  CHECK(fb[0].temperature == Approx(52.0));
}

TEST_CASE("the emulator answers Fast Sync Read from firmware v45 only",
          "[dxl][emu][fast]") {
  emu::MotorBus bus = craneBus();
  emu::FakePacketIO io(bus);
  const std::vector<std::uint8_t> ids{2, 3, 4, 5, 6, 7, 8, 9};
  for (auto& motor : bus.motors()) motor.poke(reg::kFirmwareVersion, 45);
  bus.find(4)->poke(reg::kPresentPosition, 2222);
  std::vector<std::uint8_t> fast;
  std::vector<std::uint8_t> sync;
  REQUIRE(io.fastSyncRead(reg::kPresentPosition.addr, 4, ids, fast).ok());
  REQUIRE(io.syncRead(reg::kPresentPosition.addr, 4, ids, sync).ok());
  CHECK(fast == sync);
  CHECK(io.lastSyncReadTiming().replies == 8);
  // One servo that predates the instruction breaks the chain.
  bus.find(7)->poke(reg::kFirmwareVersion, 44);
  CHECK_FALSE(io.fastSyncRead(reg::kPresentPosition.addr, 4, ids, fast).ok());
  // SyncGroup uses it when told to.
  for (auto& motor : bus.motors()) motor.poke(reg::kFirmwareVersion, 47);
  dxl::SyncGroup group(io, ids);
  REQUIRE(group.setupIndirect().ok());
  group.setReadInstruction(dxl::GroupedRead::kFastSync);
  std::vector<dxl::Feedback> feedback;
  REQUIRE(group.readAll(feedback).ok());
  CHECK(feedback[2].position == Approx(dxl::pulseToRad(2222)));
}

TEST_CASE("SyncGroup indirect setup is rejected while torque is on",
          "[dxl][emu]") {
  emu::MotorBus bus = craneBus();
  emu::FakePacketIO io(bus);
  dxl::SyncGroup group(io, {2, 3});
  REQUIRE(io.write8(2, reg::kTorqueEnable.addr, 1).ok());
  CHECK(group.setupIndirect().error == dxl::kErrAccess);
}

TEST_CASE("comm failures surface through the seam", "[dxl][emu]") {
  emu::MotorBus bus = craneBus();
  emu::FakePacketIO io(bus);
  io.setCommFailure(-3001);
  std::uint8_t v = 0;
  CHECK(io.read8(2, reg::kPresentTemperature.addr, &v).comm == -3001);
  CHECK_FALSE(io.ping(2).ok());
}
