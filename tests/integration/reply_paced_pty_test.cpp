// Integration: arm::ReplyPacedArm over the pty bus emulator through the
// real SDK stack and dxl::Port's bounded read, in the near-1 kHz
// configuration: current mode, Fast Sync Read, the motion-only feedback read
// and a 1 ms control cycle. The emulator services its port on its own
// polling tick, so no rate is asserted here.
#include <catch2/catch_test_macros.hpp>

#include <chrono>
#include <cstdint>
#include <vector>

#include "rtctrl/arm/reply_paced_arm.hpp"
#include "rtctrl/dxl/control_table.hpp"
#include "rtctrl/dxl/conversions.hpp"
#include "rtctrl/dxl/port.hpp"
#include "rtctrl/emu/motor_emulator.hpp"
#include "rtctrl/emu/pty_bus.hpp"
#include "rtctrl/hw/command_current.hpp"
#include "rtctrl/hw/config.hpp"
#include "rtctrl/hw/crane_x7.hpp"

#include "fault_bus.hpp"

// The fixture (FaultBus) and its helpers, with the dxl/emu/reg aliases.
using namespace fault_bus;  // NOLINT(build/namespaces)
namespace arm = rtctrl::arm;
namespace hw = rtctrl::hw;

namespace {

constexpr int kDof = rtctrl::model::kCanonicalDof;

hw::Config currentConfig() {
  auto config = hw::Config::load("config/crane_x7.toml");
  for (auto& joint : config.joints) joint.operating_mode = 0;
  return config;
}

// The full window every tenth read (10 ms at the 1 ms cycle).
hw::CraneX7::Options nearKhzOptions(Clock::duration budget,
                                    Clock::duration guard) {
  hw::CraneX7::Options o;
  o.control_cycle_s = 0.001;
  o.bounded_read.enabled = true;
  o.bounded_read.budget = budget;
  o.bounded_read.guard = guard;
  o.bounded_read.scheduling_allowance = milliseconds(10);
  o.bounded_read.transport_allowance = milliseconds(10);
  o.feedback_read.motion_only = true;
  o.feedback_read.aux_interval_s = 0.01;
  o.feedback_read.instruction = dxl::GroupedRead::kFastSync;
  return o;
}

// A small constant torque on every joint, alternating in sign.
void fillCommand(arm::JointCommand& cmd) {
  cmd.mode = arm::ControlMode::Current;
  for (int i = 0; i < kDof; ++i) {
    zVecElemNC(cmd.tau.get(), i) = (i % 2 == 0 ? 0.1 : -0.1);
  }
}

// The servos ship Return Delay Time 250; the bounded read needs 0, as on
// the arm. Fast Sync Read needs firmware v45 or later.
struct Rig {
  Rig(Clock::duration budget, Clock::duration guard)
      : config(currentConfig()),
        port(bus.path(), config.baudrate),
        x7(port, config, nearKhzOptions(budget, guard)) {
    bus.withBus([](emu::MotorBus& b) {
      for (auto& motor : b.motors()) motor.poke(reg::kReturnDelayTime, 0);
    });
  }

  FaultBus bus{47};
  hw::Config config;
  dxl::Port port;
  hw::CraneX7 x7;
};

// readState -> writeCommand -> step for n cycles, checking that every
// read and write succeeds and that sequences and stamps advance.
void runCycles(arm::ReplyPacedArm& a, int n, const arm::JointCommand& cmd,
               arm::JointState& state, std::uint64_t* seq, double* t) {
  arm::CommandReceipt receipt;
  for (int k = 0; k < n; ++k) {
    CAPTURE(k);
    REQUIRE(a.readState(state));
    if (*seq != 0) {
      CHECK(state.seq == *seq + 1);
      CHECK(state.t > *t);
    }
    *seq = state.seq;
    *t = state.t;
    REQUIRE(a.writeCommand(cmd, &receipt));
    REQUIRE(receipt.accepted);
    REQUIRE(a.step());
  }
}

// Every servo's Goal Current register holds the command, converted as the
// writer converts it (nothing in this command reaches a limit).
void checkGoalCurrents(Rig& r, const arm::JointCommand& cmd) {
  r.bus.withBus([&](emu::MotorBus& b) {
    for (int i = 0; i < kDof; ++i) {
      CAPTURE(i);
      const double amps = hw::commandCurrentFromTorque(
          r.config.joints[i], zVecElemNC(cmd.tau.get(), i));
      CHECK(static_cast<std::int16_t>(
                b.find(r.config.joints[i].id)->peek(reg::kGoalCurrent)) ==
            dxl::ampsToCurrent(amps));
    }
  });
}

}  // namespace

TEST_CASE("ReplyPacedArm drives the arm over the wire with the bounded "
          "Fast Sync Read",
          "[pty][reply]") {
  Rig r(milliseconds(20), milliseconds(20));
  arm::ReplyPacedArm a(r.x7);
  REQUIRE(a.activate());
  REQUIRE(r.port.boundedSyncReadArmed());
  const std::size_t before = r.bus.pty().arrivals().size();
  arm::JointCommand cmd;
  fillCommand(cmd);
  arm::JointState state;
  std::uint64_t seq = 0;
  double t = 0.0;
  constexpr int kCycles = 300;
  runCycles(a, kCycles, cmd, state, &seq, &t);

  // On the wire: one Fast Sync Read, then one goal write, every cycle; the
  // full window first and on every tenth read.
  const auto arrivals = r.bus.waitArrivals(before + 2 * kCycles);
  REQUIRE(arrivals.size() == before + 2 * kCycles);
  for (int k = 0; k < kCycles; ++k) {
    CAPTURE(k);
    const auto& read = arrivals[before + 2 * k];
    const auto& write = arrivals[before + 2 * k + 1];
    CHECK(read.instruction == kFastSyncRead);
    CHECK(read.data_length == (k % 10 == 0 ? dxl::SyncGroup::kFeedbackSlots
                                           : dxl::SyncGroup::kMotionSlots));
    CHECK(write.instruction == kSyncWrite);
  }
  checkGoalCurrents(r, cmd);

  const auto& s = a.stats();
  CHECK(s.cycles == kCycles);
  CHECK(s.full_reads == kCycles / 10);
  CHECK(s.read_failures == 0);
  CHECK(s.write_failures == 0);
  CHECK(s.reply_to_write_count == kCycles);
  CHECK(s.max_reply_to_write_s >= s.meanReplyToWriteS());
  CHECK(s.max_reply_to_write_s < 0.1);
  CHECK(s.max_feedback_interval_s > 0.0);
  CHECK(s.max_feedback_interval_s < 0.1);
  CHECK(s.max_write_to_read_s < 0.1);
  CHECK(r.port.boundedReadStats().reads == kCycles);
  CHECK(r.port.boundedReadStats().timeouts == 0);
  CHECK(r.port.boundedReadStats().malformed == 0);
  INFO("max interval " << s.max_feedback_interval_s << " s, floor waits "
                       << s.floor_waits << ", mean reply to write "
                       << s.meanReplyToWriteS() << " s");

  REQUIRE(a.deactivate());
  r.bus.withBus([](emu::MotorBus& b) {
    for (const auto& motor : b.motors()) {
      CHECK(motor.peek(reg::kTorqueEnable) == 0);
      CHECK(motor.peek(reg::kGoalCurrent) == 0);
    }
  });
  CHECK_FALSE(r.port.boundedSyncReadArmed());
}

TEST_CASE("a lost reply costs one read failure and the run continues after "
          "the guard",
          "[pty][reply]") {
  // A short budget and guard: the recovery read leaves about 6 ms after the
  // lost one, within the 10 ms feedback gap.
  constexpr auto kShortBudget = milliseconds(4);
  constexpr auto kShortGuard = milliseconds(2);
  Rig r(kShortBudget, kShortGuard);
  arm::ReplyPacedArm a(r.x7);
  REQUIRE(a.activate());
  const std::size_t start = r.bus.pty().arrivals().size();
  arm::JointCommand cmd;
  fillCommand(cmd);
  arm::JointState state;
  std::uint64_t seq = 0;
  double t = 0.0;
  runCycles(a, 50, cmd, state, &seq, &t);
  // Every instruction of the first 50 cycles has reached the emulator.
  const std::size_t before = start + 2 * 50;
  REQUIRE(r.bus.waitArrivals(before).size() == before);
  r.bus.pty().scriptSyncReadFaults(
      {{emu::ReplyFault::Kind::kDrop, milliseconds(0), 0, {}}});
  runCycles(a, 50, cmd, state, &seq, &t);

  const auto& s = a.stats();
  CHECK(s.cycles == 100);
  CHECK(s.read_failures == 1);
  CHECK(s.write_failures == 0);
  // The interval across the fault spans the budget and the guard.
  const double spanned =
      std::chrono::duration<double>(kShortBudget + kShortGuard).count();
  CHECK(s.max_feedback_interval_s >= spanned);
  CHECK(s.intervals_over_5_periods >= 1);
  CHECK(r.port.boundedReadStats().timeouts == 1);
  CHECK(r.port.boundedReadStats().recoveries == 1);
  // On the wire: the lost read, then at once the one-byte-longer recovery
  // read; no write between them.
  const auto arrivals = r.bus.waitArrivals(before + 3);
  REQUIRE(arrivals.size() >= before + 3);
  CHECK(arrivals[before].instruction == kFastSyncRead);
  CHECK(arrivals[before + 1].instruction == kFastSyncRead);
  CHECK(arrivals[before + 1].data_length ==
        arrivals[before].data_length + 1);
  CHECK(arrivals[before + 2].instruction == kSyncWrite);
  checkGoalCurrents(r, cmd);
  REQUIRE(a.deactivate());
}

TEST_CASE("two lost replies stop the reads at about 8 ms with no third "
          "read, and the release leaves after the guard",
          "[pty][reply]") {
  // x7_float's limits: a 3 ms read budget and a 2 ms quiet guard. The
  // emulator records when it took each instruction off the pty (at or
  // after its transmission); the port records when the last request's
  // write() returned and when its guard ends. All on the steady clock,
  // which is also CraneX7's default clock.
  constexpr auto kBudget3 = milliseconds(3);
  constexpr auto kGuard2 = milliseconds(2);
  const auto seconds = [](Clock::time_point t) {
    return std::chrono::duration<double>(t.time_since_epoch()).count();
  };
  Rig r(kBudget3, kGuard2);
  arm::ReplyPacedArm a(r.x7);
  REQUIRE(a.activate());
  const std::size_t start = r.bus.pty().arrivals().size();
  arm::JointCommand cmd;
  fillCommand(cmd);
  arm::JointState state;
  std::uint64_t seq = 0;
  double last_good = 0.0;
  constexpr int kCycles = 25;
  runCycles(a, kCycles, cmd, state, &seq, &last_good);
  // A slow emulator reply in these cycles would add a retried read.
  const std::uint64_t failures = a.stats().read_failures;
  const std::size_t before = start + 2 * kCycles + failures;
  REQUIRE(r.bus.waitArrivals(before).size() == before);
  const std::uint64_t timeouts = r.port.boundedReadStats().timeouts;
  r.bus.pty().scriptSyncReadFaults(
      {{emu::ReplyFault::Kind::kDrop, milliseconds(0), 0, {}},
       {emu::ReplyFault::Kind::kDrop, milliseconds(0), 0, {}}});

  // The next cycle's read: lost, retried after the guard, lost again.
  CHECK_FALSE(a.readState(state));
  const double gave_up = r.x7.now();
  CHECK(a.stop() == arm::ReplyPacedArm::Stop::kFeedbackGap);
  CHECK(a.stats().read_failures == failures + 2);
  CHECK(r.port.boundedReadStats().timeouts == timeouts + 2);
  REQUIRE(r.port.quietGuardPending());
  const Clock::time_point guard_end = r.port.quietUntil();
  const double retry_sent =
      seconds(r.port.lastSyncReadTiming().instruction_sent);
  // The release at once, while the second read's guard still runs.
  REQUIRE(a.deactivate());

  // On the wire: the lost read, its recovery read, then only the release's
  // single-register writes (zero goal, torque off, watchdog off per servo):
  // no third read and no goal-current sync write after the first loss.
  const std::size_t release = 3 * kDof;
  const auto arrivals = r.bus.waitArrivals(before + 2 + release);
  REQUIRE(arrivals.size() == before + 2 + release);
  CHECK(arrivals[before].instruction == kFastSyncRead);
  CHECK(arrivals[before + 1].instruction == kFastSyncRead);
  CHECK(arrivals[before + 1].data_length ==
        arrivals[before].data_length + 1);
  for (std::size_t i = before + 2; i < arrivals.size(); ++i) {
    CAPTURE(i);
    CHECK(arrivals[i].instruction == kWrite);
  }

  // The timing, from the last good feedback stamp. The guard spaces the
  // two requests by at least the budget and the guard (5 ms), so the
  // second times out at least 8 ms after the stamp, and its guard ends at
  // least 10 ms after it: a third read would have left past the 10 ms
  // deadline. The arm gives up at that second timeout, before 10 ms.
  const double first_seen = seconds(arrivals[before].at) - last_good;
  const double retry = retry_sent - last_good;
  const double stop = gave_up - last_good;
  const double guard = seconds(guard_end) - last_good;
  const double release_seen = seconds(arrivals[before + 2].at) - last_good;
  INFO("from the last good stamp: first request seen " << first_seen
       << " s, retry sent " << retry << " s, gave up " << stop
       << " s, guard ends " << guard << " s, first release write seen "
       << release_seen << " s");
  CHECK(retry >= 0.005);
  CHECK(stop >= 0.008);
  CHECK(stop < 0.010);
  CHECK(guard >= 0.010);
  // The release's first write left only when the guard had ended.
  CHECK(arrivals[before + 2].at >= guard_end);
  r.bus.withBus([](emu::MotorBus& b) {
    for (const auto& motor : b.motors()) {
      CHECK(motor.peek(reg::kTorqueEnable) == 0);
      CHECK(motor.peek(reg::kGoalCurrent) == 0);
    }
  });
}
