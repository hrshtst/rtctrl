// Allocation accounting for the background thread's timing path and the
// reply-paced cycle path. Lives in its own executable because it replaces
// the global operator new.
#include <catch2/catch_test_macros.hpp>

#include <chrono>
#include <cstdlib>
#include <new>
#include <vector>

#include "rtctrl/arm/reply_paced_arm.hpp"
#include "rtctrl/dxl/control_table.hpp"
#include "rtctrl/emu/fake_packet_io.hpp"
#include "rtctrl/emu/motor_emulator.hpp"
#include "rtctrl/hw/config.hpp"
#include "rtctrl/hw/crane_x7.hpp"
#include "rtctrl/hw/cycle_record.hpp"
#include "rtctrl/util/spsc_ring.hpp"

namespace {
thread_local bool g_counting = false;
thread_local std::size_t g_allocations = 0;
}  // namespace

void* operator new(std::size_t n) {
  if (g_counting) ++g_allocations;
  if (void* p = std::malloc(n == 0 ? 1 : n)) return p;
  throw std::bad_alloc();
}
void* operator new[](std::size_t n) { return operator new(n); }
void operator delete(void* p) noexcept { std::free(p); }
void operator delete[](void* p) noexcept { std::free(p); }
void operator delete(void* p, std::size_t) noexcept { std::free(p); }
void operator delete[](void* p, std::size_t) noexcept { std::free(p); }

TEST_CASE("recording, accumulating and publishing a cycle never allocates",
          "[hw][timing]") {
  rtctrl::util::SpscRing<rtctrl::hw::CycleRecord> ring(64);
  rtctrl::hw::CycleTimingStats stats;
  g_counting = true;
  g_allocations = 0;
  std::int64_t prev_wake = -1;
  for (int i = 0; i < 10000; ++i) {
    rtctrl::hw::CycleRecord r;
    r.cycle = static_cast<std::uint64_t>(i + 1);
    r.scheduled_wake_ns = i * 1000000LL;
    r.wake_ns = r.scheduled_wake_ns + 20000;
    r.read_start_ns = r.wake_ns + 1000;
    r.read_end_ns = r.read_start_ns + 650000;
    r.limit_start_ns = r.read_end_ns + 50000;
    r.bus_write_start_ns = r.limit_start_ns + 5000;
    r.write_return_ns = r.bus_write_start_ns + 30000;
    r.cycle_end_ns = r.write_return_ns + 5000;
    rtctrl::hw::accumulateCycleTiming(r, prev_wake, &stats);
    prev_wake = r.wake_ns;
    if (!ring.push(r)) {
      rtctrl::hw::CycleRecord drained;
      while (ring.pop(&drained)) {
      }
    }
  }
  const std::size_t allocations = g_allocations;
  g_counting = false;
  CHECK(allocations == 0);
  CHECK(stats.host_work.count() == 10000);
}

namespace {

namespace dxl = rtctrl::dxl;
namespace emu = rtctrl::emu;
namespace hw = rtctrl::hw;
constexpr int kDof = rtctrl::model::kCanonicalDof;

// The in-process emulator, able to arm a bounded read as dxl::Port is (the
// motion-only read needs one). Neither it nor FakePacketIO allocates per
// transaction once the callers' buffers have their size.
class ArmableIO : public emu::FakePacketIO {
 public:
  explicit ArmableIO(emu::MotorBus& bus) : emu::FakePacketIO(bus) {}
  bool armBoundedSyncRead(const dxl::BoundedReadConfig&) override {
    return true;
  }
};

// The near-1 kHz configuration: current mode, the bounded motion-only
// read with a full read every fifth cycle.
struct InlineRig {
  InlineRig() : config(currentConfig()), bus(busFor(config)), io(bus),
                x7(io, config, options()) {
    x7.setTimeSource([this] { return clock; });
  }
  static hw::Config currentConfig() {
    auto c = hw::Config::load("config/crane_x7.toml");
    for (auto& joint : c.joints) joint.operating_mode = 0;
    return c;
  }
  static emu::MotorBus busFor(const hw::Config& c) {
    emu::MotorBus b;
    for (const auto& joint : c.joints) {
      emu::MotorEmulator::Config m;
      m.id = joint.id;
      m.model_number = joint.model_number;
      b.add(m)->poke(dxl::reg::kReturnDelayTime, 0);
    }
    return b;
  }
  static hw::CraneX7::Options options() {
    hw::CraneX7::Options o;
    o.control_cycle_s = 0.001;
    o.bounded_read.enabled = true;
    o.bounded_read.budget = std::chrono::milliseconds(20);
    o.bounded_read.guard = std::chrono::milliseconds(20);
    o.bounded_read.scheduling_allowance = std::chrono::milliseconds(10);
    o.bounded_read.transport_allowance = std::chrono::milliseconds(10);
    o.feedback_read.motion_only = true;
    o.feedback_read.aux_interval_s = 0.005;
    return o;
  }

  hw::Config config;
  emu::MotorBus bus;
  ArmableIO io;
  hw::CraneX7 x7;
  double clock = 0.0;
};

}  // namespace

TEST_CASE("an inline read and current write cycle never allocates",
          "[hw][inline]") {
  InlineRig r;
  REQUIRE(r.x7.activate());
  REQUIRE(r.x7.beginInlineCycles());
  std::vector<dxl::Feedback> fb;
  fb.reserve(kDof);
  hw::CraneX7::WriteOutcome outcome;
  outcome.values.reserve(kDof);
  outcome.flags.reserve(kDof);
  const std::vector<double> amps(kDof, 0.1);
  // Warm-up: both read windows and the write, once each at least.
  for (int i = 0; i < 10; ++i) {
    r.clock += 0.001;
    REQUIRE(r.x7.readCycle(fb).ok);
    REQUIRE(r.x7.writeCycleCurrents(amps, fb, &outcome));
    REQUIRE(r.x7.checkDeadman());
  }
  bool ok = true;
  g_counting = true;
  g_allocations = 0;
  for (int i = 0; i < 1000; ++i) {
    r.clock += 0.001;
    ok = r.x7.readCycle(fb).ok && ok;
    ok = r.x7.writeCycleCurrents(amps, fb, &outcome) && ok;
    ok = r.x7.checkDeadman() && ok;
  }
  const std::size_t allocations = g_allocations;
  g_counting = false;
  CHECK(ok);
  CHECK(allocations == 0);
}

TEST_CASE("a reply-paced arm cycle never allocates after the first",
          "[arm][reply]") {
  InlineRig r;
  rtctrl::arm::ReplyPacedArm::Options options;
  options.min_period_s = 0.0;  // instant replies: no floor sleeps here
  rtctrl::arm::ReplyPacedArm arm(r.x7, options);
  REQUIRE(arm.activate());
  rtctrl::arm::JointState state;
  rtctrl::arm::JointCommand cmd;
  cmd.mode = rtctrl::arm::ControlMode::Current;
  for (int i = 0; i < kDof; ++i) zVecElemNC(cmd.tau.get(), i) = 0.1;
  rtctrl::arm::CommandSnapshot snap;
  rtctrl::arm::CommandReceipt receipt;
  REQUIRE(arm.readState(state, &snap));
  REQUIRE(arm.writeCommand(cmd, &receipt));
  REQUIRE(arm.step());
  bool ok = true;
  g_counting = true;
  g_allocations = 0;
  for (int i = 0; i < 1000; ++i) {
    r.clock += 0.001;
    ok = arm.readState(state, &snap) && ok;
    ok = arm.writeCommand(cmd, &receipt) && ok;
    ok = arm.step() && ok;
  }
  const std::size_t allocations = g_allocations;
  g_counting = false;
  CHECK(ok);
  CHECK(allocations == 0);
  CHECK(arm.stats().cycles == 1001);
  CHECK(arm.stats().full_reads == 201);
}
