// CraneX7's inline cycle IO and arm::ReplyPacedArm (near-1 kHz, step 2)
// over the in-process emulator, with an injected clock: preconditions, the
// feedback-read schedule, the shared limiter in the path, the stop rules,
// the command records, the floor and the statistics.
#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

#include <chrono>
#include <cmath>
#include <cstdint>
#include <functional>
#include <set>
#include <stdexcept>
#include <string>
#include <vector>

#include "rtctrl/arm/reply_paced_arm.hpp"
#include "rtctrl/arm/runner.hpp"
#include "rtctrl/dxl/control_table.hpp"
#include "rtctrl/dxl/conversions.hpp"
#include "rtctrl/emu/fake_packet_io.hpp"
#include "rtctrl/emu/motor_emulator.hpp"
#include "rtctrl/hw/command_current.hpp"
#include "rtctrl/hw/config.hpp"
#include "rtctrl/hw/crane_x7.hpp"

using Catch::Approx;
namespace arm = rtctrl::arm;
namespace dxl = rtctrl::dxl;
namespace emu = rtctrl::emu;
namespace hw = rtctrl::hw;
namespace reg = rtctrl::dxl::reg;
using std::chrono::milliseconds;
using Stop = arm::ReplyPacedArm::Stop;

namespace {

constexpr int kDof = rtctrl::model::kCanonicalDof;

hw::Config configIn(std::uint8_t mode) {
  auto config = hw::Config::load("config/crane_x7.toml");
  for (auto& joint : config.joints) joint.operating_mode = mode;
  return config;
}

// The arm's servos: Return Delay Time 0, as the bounded read requires.
emu::MotorBus busFor(const hw::Config& config) {
  emu::MotorBus bus;
  for (const auto& joint : config.joints) {
    emu::MotorEmulator::Config c;
    c.id = joint.id;
    c.model_number = joint.model_number;
    bus.add(c)->poke(reg::kReturnDelayTime, 0);
  }
  return bus;
}

// A transport that arms a bounded read (as dxl::Port does), counts every
// transaction, and records in order each grouped read (with its length)
// and each sync write. It can fail the next fail_reads grouped reads or
// the next full window read, advances the injected clock by read_advance_s
// on every grouped read (and once by next_read_delay_s, a late reply), and
// calls on_write before each single write. Like dxl::Port's quiet guard, a
// failed read sets a transmit hold of fail_hold, and every transaction
// first waits out a pending hold (the test's own or a failed read's): the
// injected clock advances by it and the hold ends.
class CycleIO : public emu::FakePacketIO {
 public:
  CycleIO(emu::MotorBus& bus, double* clock)
      : emu::FakePacketIO(bus), clock_(clock) {}

  dxl::IoResult ping(std::uint8_t id, std::uint16_t* model) override {
    ++ops;
    waitHold();
    return emu::FakePacketIO::ping(id, model);
  }
  dxl::IoResult read(std::uint8_t id, std::uint16_t addr, std::uint8_t* data,
                     std::uint16_t len) override {
    ++ops;
    waitHold();
    return emu::FakePacketIO::read(id, addr, data, len);
  }
  dxl::IoResult write(std::uint8_t id, std::uint16_t addr,
                      const std::uint8_t* data, std::uint16_t len) override {
    ++ops;
    waitHold();
    if (on_write && len == 1) on_write(id, addr, data[0]);
    return emu::FakePacketIO::write(id, addr, data, len);
  }
  dxl::IoResult syncRead(std::uint16_t addr, std::uint16_t len,
                         const std::vector<std::uint8_t>& ids,
                         std::vector<std::uint8_t>& out) override {
    ++ops;
    waitHold();
    *clock_ += read_advance_s + next_read_delay_s;
    next_read_delay_s = 0.0;
    const std::string length = std::to_string(len);
    if (fail_reads > 0 ||
        (fail_next_full && len == dxl::SyncGroup::kFeedbackSlots)) {
      if (fail_reads > 0) {
        --fail_reads;
      } else {
        fail_next_full = false;
      }
      traffic.push_back("failed " + length);
      setTransmitHold(fail_hold);
      return {-3001, dxl::kErrNone};  // the SDK's COMM_RX_TIMEOUT
    }
    traffic.push_back("read " + length);
    return emu::FakePacketIO::syncRead(addr, len, ids, out);
  }
  dxl::IoResult syncWrite(std::uint16_t addr, std::uint16_t len,
                          const std::vector<std::uint8_t>& ids,
                          const std::vector<std::uint8_t>& data) override {
    ++ops;
    waitHold();
    traffic.push_back("write");
    return emu::FakePacketIO::syncWrite(addr, len, ids, data);
  }
  bool armBoundedSyncRead(const dxl::BoundedReadConfig&) override {
    return true;
  }

  long ops = 0;
  int fail_reads = 0;
  bool fail_next_full = false;
  double read_advance_s = 0.0;
  double next_read_delay_s = 0.0;
  std::chrono::nanoseconds fail_hold{0};
  std::vector<std::string> traffic;
  std::function<void(std::uint8_t, std::uint16_t, std::uint8_t)> on_write;

 private:
  void waitHold() {
    const std::chrono::nanoseconds held = transmitHold();
    if (held > std::chrono::nanoseconds::zero()) {
      *clock_ += std::chrono::duration<double>(held).count();
      setTransmitHold(std::chrono::nanoseconds::zero());
    }
  }

  double* clock_;
};

// The near-1 kHz read path: bounded, motion-only with a full read every
// five reads (5 ms at the 1 ms cycle).
hw::CraneX7::Options inlineOptions() {
  hw::CraneX7::Options o;
  o.control_cycle_s = 0.001;
  o.bounded_read.enabled = true;
  o.bounded_read.budget = milliseconds(20);
  o.bounded_read.guard = milliseconds(20);
  o.bounded_read.scheduling_allowance = milliseconds(10);
  o.bounded_read.transport_allowance = milliseconds(10);
  o.feedback_read.motion_only = true;
  o.feedback_read.aux_interval_s = 0.005;
  return o;
}

// The emulated arm with an injected clock (in seconds).
struct Rig {
  explicit Rig(hw::CraneX7::Options options = inlineOptions(),
               hw::Config c = configIn(0))
      : config(std::move(c)),
        bus(busFor(config)),
        io(bus, &clock),
        x7(io, config, options) {
    x7.setTimeSource([this] {
      if (clock_throws) throw std::runtime_error("clock");
      return clock;
    });
  }
  emu::MotorEmulator& motor(std::size_t joint) {
    return *bus.find(config.joints[joint].id);
  }
  double goalAmps(std::size_t joint) {
    return dxl::currentToAmps(
        static_cast<std::int16_t>(motor(joint).peek(reg::kGoalCurrent)));
  }

  hw::Config config;
  emu::MotorBus bus;
  double clock = 100.0;
  bool clock_throws = false;
  CycleIO io;
  hw::CraneX7 x7;
};

arm::ReplyPacedArm::Options noFloor() {
  arm::ReplyPacedArm::Options o;
  o.min_period_s = 0.0;
  return o;
}

bool contains(const std::string& text, const std::string& part) {
  return text.find(part) != std::string::npos;
}

std::vector<std::string> repeat(const std::vector<std::string>& unit,
                                int n) {
  std::vector<std::string> out;
  for (int i = 0; i < n; ++i) out.insert(out.end(), unit.begin(), unit.end());
  return out;
}

// Goal-current writes (sync writes) in a traffic record.
long writes(const std::vector<std::string>& traffic) {
  long n = 0;
  for (const auto& entry : traffic) n += entry == "write" ? 1 : 0;
  return n;
}

// A current command of small, distinct torques on every joint.
void fillSmallTorques(arm::JointCommand& cmd) {
  cmd.mode = arm::ControlMode::Current;
  for (int i = 0; i < kDof; ++i) {
    zVecElemNC(cmd.tau.get(), i) = 0.05 * (i + 1) * (i % 2 == 0 ? 1 : -1);
  }
}
arm::JointCommand smallTorques() {
  arm::JointCommand cmd;
  fillSmallTorques(cmd);
  return cmd;
}

double commandAmps(const hw::Config& config, const arm::JointCommand& cmd,
                   int joint) {
  return hw::commandCurrentFromTorque(config.joints[joint],
                                      zVecElemNC(cmd.tau.get(), joint));
}

// The current limiter's bound for a joint, as CraneX7 computes it.
double currentBound(const Rig& r, int joint) {
  const auto& j = r.config.joints[joint];
  return std::min(j.effort_limit / dxl::torqueConstant(j.model_number),
                  r.x7.servoCurrentLimitAmps()[joint]) -
         j.current_limit_margin;
}

// One goal-current LSB, for comparisons through the register.
constexpr double kAmpsLsb = 0.00269;

}  // namespace

// ---------------------------------------------------------------------------
// hw::CraneX7 inline cycle IO

TEST_CASE("inline cycle IO refuses outside its preconditions",
          "[hw][inline]") {
  std::vector<dxl::Feedback> fb;
  hw::CraneX7::WriteOutcome outcome;
  const std::vector<double> zeros(kDof, 0.0);

  SECTION("before activation, with no bus traffic") {
    Rig r;
    CHECK_FALSE(r.x7.beginInlineCycles());
    CHECK(contains(r.x7.lastError(), "not activated"));
    CHECK_FALSE(r.x7.readCycle(fb).ok);
    CHECK_FALSE(r.x7.writeCycleCurrents(zeros, fb, &outcome));
    CHECK(r.io.ops == 0);
  }
  SECTION("in position mode") {
    Rig r(inlineOptions(), configIn(3));
    REQUIRE(r.x7.activate());
    CHECK_FALSE(r.x7.beginInlineCycles());
    CHECK(contains(r.x7.lastError(), "operating mode 3"));
    REQUIRE(r.x7.deactivate());
  }
  SECTION("with the background thread running") {
    Rig r;
    REQUIRE(r.x7.activate());
    REQUIRE(r.x7.startThread());
    CHECK_FALSE(r.x7.beginInlineCycles());
    CHECK(contains(r.x7.lastError(), "background thread is running"));
    r.x7.stopThread();
    REQUIRE(r.x7.beginInlineCycles());
    REQUIRE(r.x7.startThread());
    CHECK_FALSE(r.x7.readCycle(fb).ok);
    CHECK(contains(r.x7.lastError(), "background thread is running"));
    r.x7.stopThread();
    REQUIRE(r.x7.deactivate());
  }
  SECTION("until begun in this activation") {
    Rig r;
    REQUIRE(r.x7.activate());
    const long before = r.io.ops;
    CHECK_FALSE(r.x7.readCycle(fb).ok);
    CHECK(contains(r.x7.lastError(), "not begun"));
    CHECK_FALSE(r.x7.writeCycleCurrents(zeros, r.x7.lastFeedback(),
                                        &outcome));
    CHECK(r.io.ops == before);
    REQUIRE(r.x7.beginInlineCycles());
    CHECK(r.io.ops == before);  // beginning issues no bus traffic
    REQUIRE(r.x7.readCycle(fb).ok);
    REQUIRE(r.x7.writeCycleCurrents(zeros, fb, &outcome));
    // A new activation must begin again.
    REQUIRE(r.x7.deactivate());
    CHECK_FALSE(r.x7.readCycle(fb).ok);
    REQUIRE(r.x7.activate());
    CHECK_FALSE(r.x7.readCycle(fb).ok);
    CHECK(contains(r.x7.lastError(), "not begun"));
    REQUIRE(r.x7.beginInlineCycles());
    CHECK(r.x7.readCycle(fb).ok);
    REQUIRE(r.x7.deactivate());
  }
  SECTION("once quiesced, with no bus traffic") {
    Rig r;
    REQUIRE(r.x7.activate());
    REQUIRE(r.x7.beginInlineCycles());
    REQUIRE(r.x7.readCycle(fb).ok);
    r.x7.requestQuiesce();
    const long before = r.io.ops;
    CHECK_FALSE(r.x7.readCycle(fb).ok);
    CHECK(contains(r.x7.lastError(), "quiesced"));
    CHECK_FALSE(r.x7.writeCycleCurrents(zeros, fb, &outcome));
    CHECK_FALSE(r.x7.beginInlineCycles());
    CHECK(r.io.ops == before);
  }
  SECTION("once escalated") {
    Rig r;
    REQUIRE(r.x7.activate());
    REQUIRE(r.x7.beginInlineCycles());
    REQUIRE(r.x7.readCycle(fb).ok);
    r.x7.escalate();
    const long before = r.io.ops;
    CHECK_FALSE(r.x7.readCycle(fb).ok);
    CHECK(contains(r.x7.lastError(), "escalated"));
    CHECK_FALSE(r.x7.writeCycleCurrents(zeros, fb, &outcome));
    CHECK(r.io.ops == before);
  }
}

TEST_CASE("inline reads follow the feedback-read schedule, stamped by the "
          "injected clock",
          "[hw][inline]") {
  std::vector<dxl::Feedback> fb;
  const auto& volts = reg::kPresentInputVoltage;

  SECTION("motion-only: the full window first, then every fifth read, with "
          "voltage and temperature carried") {
    Rig r;
    REQUIRE(r.x7.activate());
    const auto activation = r.x7.lastFeedbackStamped();
    REQUIRE(r.x7.beginInlineCycles());
    r.io.traffic.clear();
    r.motor(0).poke(volts, 111);
    r.motor(0).poke(reg::kPresentTemperature, 52);
    std::vector<double> voltage;
    for (int k = 1; k <= 11; ++k) {
      CAPTURE(k);
      r.clock = 100.0 + 0.001 * k;
      if (k == 2) r.motor(0).poke(volts, 115);  // seen at the next full read
      const auto read = r.x7.readCycle(fb);
      REQUIRE(read.ok);
      CHECK(read.full == (k % 5 == 1));
      CHECK(read.seq == activation.seq + static_cast<std::uint64_t>(k));
      CHECK(read.time == r.clock);
      // The cache, its stamp and its sequence, exactly as a thread read.
      const auto cached = r.x7.lastFeedbackStamped();
      CHECK(cached.seq == read.seq);
      CHECK(cached.time == read.time);
      REQUIRE(cached.feedback.size() == fb.size());
      CHECK(cached.feedback.front().position == fb.front().position);
      CHECK(cached.feedback.front().voltage == fb.front().voltage);
      voltage.push_back(fb.front().voltage);
      CHECK(fb.front().temperature == 52.0);
    }
    const std::vector<double> want{11.1, 11.1, 11.1, 11.1, 11.1, 11.5,
                                   11.5, 11.5, 11.5, 11.5, 11.5};
    for (std::size_t i = 0; i < want.size(); ++i) {
      CHECK(voltage[i] == Approx(want[i]));
    }
    CHECK(r.io.traffic ==
          std::vector<std::string>{"read 13", "read 10", "read 10",
                                   "read 10", "read 10", "read 13",
                                   "read 10", "read 10", "read 10",
                                   "read 10", "read 13"});
  }
  SECTION("a failed full read stays due") {
    Rig r;
    REQUIRE(r.x7.activate());
    REQUIRE(r.x7.beginInlineCycles());
    r.io.traffic.clear();
    r.io.fail_next_full = true;
    const auto failed = r.x7.readCycle(fb);
    CHECK_FALSE(failed.ok);
    CHECK(failed.full);
    CHECK(contains(r.x7.lastError(), "inline read failed"));
    for (int k = 0; k < 6; ++k) REQUIRE(r.x7.readCycle(fb).ok);
    CHECK(r.io.traffic ==
          std::vector<std::string>{"failed 13", "read 13", "read 10",
                                   "read 10", "read 10", "read 10",
                                   "read 13"});
  }
  SECTION("no auxiliary reads: voltage stays the last feedback's") {
    auto options = inlineOptions();
    options.feedback_read.aux_interval_s = 0.0;
    Rig r(options);
    REQUIRE(r.x7.activate());
    const double activation_volts = r.x7.lastFeedback().front().voltage;
    REQUIRE(activation_volts == Approx(12.0));
    REQUIRE(r.x7.beginInlineCycles());
    r.io.traffic.clear();
    r.motor(0).poke(volts, 111);
    for (int k = 0; k < 4; ++k) {
      const auto read = r.x7.readCycle(fb);
      REQUIRE(read.ok);
      CHECK_FALSE(read.full);
      CHECK(fb.front().voltage == activation_volts);
    }
    CHECK(r.io.traffic == repeat({"read 10"}, 4));
  }
  SECTION("the full window every read without the motion-only read") {
    auto options = inlineOptions();
    options.feedback_read.motion_only = false;
    Rig r(options);
    REQUIRE(r.x7.activate());
    REQUIRE(r.x7.beginInlineCycles());
    r.io.traffic.clear();
    r.motor(0).poke(volts, 111);
    for (int k = 0; k < 3; ++k) {
      const auto read = r.x7.readCycle(fb);
      REQUIRE(read.ok);
      CHECK(read.full);
      CHECK(fb.front().voltage == Approx(11.1));
    }
    CHECK(r.io.traffic == repeat({"read 13"}, 3));
  }
}

// ---------------------------------------------------------------------------
// arm::ReplyPacedArm

TEST_CASE("ReplyPacedArm options must be usable", "[arm][reply]") {
  Rig r;
  const auto with = [](auto change) {
    arm::ReplyPacedArm::Options o;
    change(o);
    return o;
  };
  using Options = arm::ReplyPacedArm::Options;
  CHECK_THROWS_AS(arm::ReplyPacedArm(r.x7, with([](Options& o) {
                    o.nominal_period_s = 0.0;
                  })),
                  std::invalid_argument);
  CHECK_THROWS_AS(arm::ReplyPacedArm(r.x7, with([](Options& o) {
                    o.min_period_s = -1e-4;
                  })),
                  std::invalid_argument);
  CHECK_THROWS_AS(arm::ReplyPacedArm(r.x7, with([](Options& o) {
                    o.max_read_failures = 0;
                  })),
                  std::invalid_argument);
  CHECK_THROWS_AS(arm::ReplyPacedArm(r.x7, with([](Options& o) {
                    o.max_feedback_gap_s = 0.0;
                  })),
                  std::invalid_argument);
  arm::ReplyPacedArm a(r.x7);
  CHECK(a.dt() == 0.001);
  CHECK(a.dof() == kDof);
}

TEST_CASE("ReplyPacedArm refuses outside its preconditions",
          "[arm][reply]") {
  arm::JointState state;
  arm::JointCommand cmd = smallTorques();
  arm::CommandReceipt receipt{true, 7, 1.0};

  SECTION("inactive: no reads, no writes, no bus traffic") {
    Rig r;
    arm::ReplyPacedArm a(r.x7, noFloor());
    CHECK(a.setMode(arm::ControlMode::Current));
    CHECK_FALSE(a.setMode(arm::ControlMode::Position));
    CHECK_FALSE(a.readState(state));
    CHECK(a.stop() == Stop::kNotActive);
    CHECK_FALSE(a.writeCommand(cmd, &receipt));
    CHECK_FALSE(receipt.accepted);
    CHECK(receipt.submitted_seq == 0);
    CHECK(r.io.ops == 0);
    REQUIRE(a.activate());
    CHECK(a.stop() == Stop::kNone);  // reset by the activation
    CHECK_FALSE(a.setMode(arm::ControlMode::Current));  // only while inactive
    REQUIRE(a.deactivate());
  }
  SECTION("a position-mode configuration, refused before any bus access") {
    Rig r(inlineOptions(), configIn(3));
    arm::ReplyPacedArm a(r.x7, noFloor());
    CHECK_FALSE(a.setMode(arm::ControlMode::Current));
    CHECK_FALSE(a.setMode(arm::ControlMode::Position));
    CHECK_FALSE(a.activate());
    CHECK(r.io.ops == 0);
    CHECK_FALSE(r.x7.activated());
  }
  SECTION("writeCommand before the first read, and in another mode") {
    Rig r;
    arm::ReplyPacedArm a(r.x7, noFloor());
    REQUIRE(a.activate());
    r.io.traffic.clear();
    CHECK_FALSE(a.writeCommand(cmd, &receipt));
    CHECK_FALSE(receipt.accepted);
    REQUIRE(a.readState(state));
    cmd.mode = arm::ControlMode::Position;
    CHECK_FALSE(a.writeCommand(cmd, &receipt));
    cmd.mode = arm::ControlMode::Velocity;
    CHECK_FALSE(a.writeCommand(cmd, &receipt));
    CHECK(r.io.traffic == std::vector<std::string>{"read 13"});
    CHECK(a.stats().write_failures == 0);
    REQUIRE(a.deactivate());
  }
}

TEST_CASE("a reply-paced cycle reads fresh feedback, writes the limited "
          "command and records it",
          "[arm][reply]") {
  Rig r;
  arm::ReplyPacedArm a(r.x7, noFloor());
  r.clock = 200.0;  // the first read follows within the feedback gap
  REQUIRE(a.activate());
  // Activation made no read of its own, and the first readState reads
  // fresh: the controller never sees activation-era feedback.
  const auto activation = r.x7.lastFeedbackStamped();
  r.io.traffic.clear();
  const arm::JointCommand cmd = smallTorques();
  arm::JointState state;
  arm::CommandSnapshot snap;
  arm::CommandReceipt receipt;
  arm::CommandReceipt previous;
  std::uint64_t previous_seq = 0;
  double previous_t = 0.0;
  for (int k = 1; k <= 7; ++k) {
    CAPTURE(k);
    r.clock = 200.0 + 0.001 * k;
    REQUIRE(a.readState(state, &snap));
    CHECK(state.seq == activation.seq + static_cast<std::uint64_t>(k));
    CHECK(state.t == r.clock);
    const auto fb = r.x7.lastFeedback();
    for (int i = 0; i < kDof; ++i) {
      CHECK(state.q[i] == fb[i].position);
      CHECK(state.dq[i] == fb[i].velocity);
      CHECK(state.tau[i] ==
            fb[i].current *
                dxl::torqueConstant(r.config.joints[i].model_number));
    }
    if (k == 1) {
      CHECK_FALSE(snap.applied.valid);
      CHECK_FALSE(snap.last_attempt.valid);
    } else {
      // The previous cycle's write, with the meaning the thread gives it.
      const auto& rec = snap.applied;
      REQUIRE(rec.valid);
      CHECK(rec.target_seq == previous.submitted_seq);
      CHECK(rec.source_feedback_seq == previous_seq);
      CHECK(rec.source_feedback_time == previous_t);
      CHECK(rec.first_cycle == static_cast<std::uint64_t>(k - 1));
      CHECK(rec.latest_cycle == rec.first_cycle);
      CHECK(rec.first_time == previous.submission_time);
      CHECK(rec.latest_time == rec.first_time);
      CHECK(rec.mode == 0);
      for (int i = 0; i < kDof; ++i) {
        CHECK(rec.applied[i] ==
              Approx(commandAmps(r.config, cmd, i) *
                     dxl::torqueConstant(r.config.joints[i].model_number)));
        CHECK(rec.flags[i] == 0);
        CHECK(rec.effort_limit[i] == 0.0);
      }
      CHECK(snap.last_attempt.valid);
      CHECK(snap.last_attempt.ok);
      CHECK(snap.last_attempt.target_seq == previous.submitted_seq);
      CHECK(snap.last_attempt.time == previous.submission_time);
    }
    REQUIRE(a.writeCommand(cmd, &receipt));
    CHECK(receipt.accepted);
    CHECK(receipt.submitted_seq == static_cast<std::uint64_t>(k));
    CHECK(receipt.submission_time == r.clock);
    for (int i = 0; i < kDof; ++i) {
      CHECK(r.goalAmps(i) ==
            Approx(commandAmps(r.config, cmd, i)).margin(kAmpsLsb));
    }
    REQUIRE(a.step());
    previous = receipt;
    previous_seq = state.seq;
    previous_t = state.t;
  }
  // One read, then its write: nothing else on the bus.
  CHECK(r.io.traffic ==
        std::vector<std::string>{"read 13", "write", "read 10", "write",
                                 "read 10", "write", "read 10", "write",
                                 "read 10", "write", "read 13", "write",
                                 "read 10", "write"});
  CHECK(a.stats().cycles == 7);
  CHECK(a.stats().full_reads == 2);
  CHECK(a.stop() == Stop::kNone);
  REQUIRE(a.deactivate());
  for (const auto& motor : r.bus.motors()) {
    CHECK(motor.peek(reg::kTorqueEnable) == 0);
    CHECK(motor.peek(reg::kGoalCurrent) == 0);
  }
}

TEST_CASE("the shared current limiter is in the reply-paced path",
          "[arm][reply][safety]") {
  Rig r;
  // Joint 3's soft upper limit at pulse 2500; the joint then sits past it.
  r.motor(3).poke(reg::kMaxPositionLimit, 2500);
  arm::ReplyPacedArm a(r.x7, noFloor());
  REQUIRE(a.activate());
  r.motor(3).poke(reg::kPresentPosition, 2600);
  arm::JointState state;
  arm::CommandSnapshot snap;
  REQUIRE(a.readState(state));
  REQUIRE(state.q[3] >= r.x7.softLimitHi()[3]);

  arm::JointCommand cmd;
  cmd.mode = arm::ControlMode::Current;
  zVecElemNC(cmd.tau.get(), 0) = 50.0;  // far above the limit
  zVecElemNC(cmd.tau.get(), 3) = 0.2;   // drives the joint further out
  zVecElemNC(cmd.tau.get(), 4) = 0.1;   // ordinary
  REQUIRE(a.writeCommand(cmd));
  const double bound = currentBound(r, 0);
  CHECK(r.goalAmps(0) == Approx(bound).margin(kAmpsLsb));
  CHECK(r.goalAmps(3) == 0.0);
  CHECK(r.goalAmps(4) == Approx(commandAmps(r.config, cmd, 4))
                             .margin(kAmpsLsb));
  REQUIRE(a.readState(state, &snap));
  const double kt0 = dxl::torqueConstant(r.config.joints[0].model_number);
  CHECK((snap.applied.flags[0] & arm::kCmdClamped) != 0);
  CHECK(snap.applied.applied[0] == Approx(bound * kt0));
  CHECK((snap.applied.flags[3] & arm::kCmdGated) != 0);
  CHECK(snap.applied.applied[3] == 0.0);
  CHECK(snap.applied.flags[4] == 0);

  // Back toward the range passes the gate.
  zVecElemNC(cmd.tau.get(), 0) = 0.0;
  zVecElemNC(cmd.tau.get(), 3) = -0.2;
  REQUIRE(a.writeCommand(cmd));
  CHECK(r.goalAmps(3) ==
        Approx(commandAmps(r.config, cmd, 3)).margin(kAmpsLsb));
  REQUIRE(a.readState(state, &snap));
  CHECK(snap.applied.flags[3] == 0);
  REQUIRE(a.deactivate());
}

TEST_CASE("failed reads are retried with no write in between, and the "
          "third in a row stops",
          "[arm][reply][safety]") {
  Rig r;
  arm::ReplyPacedArm a(r.x7, noFloor());
  REQUIRE(a.activate());
  const arm::JointCommand cmd = smallTorques();
  arm::JointState state;
  REQUIRE(a.readState(state));  // the full window
  REQUIRE(a.writeCommand(cmd));
  REQUIRE(a.step());
  const std::uint64_t seq = state.seq;
  r.io.traffic.clear();

  int failures = 0;
  SECTION("one failure: the run continues") { failures = 1; }
  SECTION("two failures: the run continues") { failures = 2; }
  SECTION("three failures: readState gives up") { failures = 3; }
  CAPTURE(failures);
  if (failures < 3) {
    r.io.fail_reads = failures;
    REQUIRE(a.readState(state));
    CHECK(state.seq == seq + 1);
    CHECK(a.stats().read_failures == static_cast<std::uint64_t>(failures));
    std::vector<std::string> want = repeat({"failed 10"}, failures);
    want.push_back("read 10");
    CHECK(r.io.traffic == want);
    REQUIRE(a.writeCommand(cmd));
    REQUIRE(a.step());
    // The count is of consecutive failures: a success resets it.
    r.io.fail_reads = 2;
    REQUIRE(a.readState(state));
    CHECK(a.stats().read_failures ==
          static_cast<std::uint64_t>(failures + 2));
    CHECK(a.stats().max_consecutive_read_failures == 2);
    CHECK(a.stop() == Stop::kNone);
  } else {
    r.io.fail_reads = 3;
    CHECK_FALSE(a.readState(state));
    CHECK(a.stats().read_failures == 3);
    CHECK(a.stats().max_consecutive_read_failures == 3);
    CHECK(r.io.traffic == repeat({"failed 10"}, 3));
    CHECK(a.stop() == Stop::kReadFailures);
    // Nothing to write against: no feedback for this cycle.
    CHECK_FALSE(a.writeCommand(cmd));
    CHECK(r.io.traffic == repeat({"failed 10"}, 3));
    CHECK(a.stats().write_failures == 0);
    CHECK(a.stop() == Stop::kReadFailures);  // the first stop is kept
    // The servos keep the last goal current; the caller shuts down.
    CHECK(r.goalAmps(0) ==
          Approx(commandAmps(r.config, cmd, 0)).margin(kAmpsLsb));
  }
  CHECK(a.stats().cycles >= 1);
  REQUIRE(a.deactivate());
}

TEST_CASE("a feedback gap beyond 10 ms stops reads with fewer than three "
          "failures",
          "[arm][reply][safety]") {
  Rig r;
  arm::ReplyPacedArm a(r.x7, noFloor());
  arm::JointState state;

  SECTION("measured from activation before the first good read: a read "
          "11 ms after it is not sent") {
    r.clock = 50.0;
    REQUIRE(a.activate());
    r.io.traffic.clear();
    r.clock = 50.011;
    r.io.fail_reads = 1;
    CHECK_FALSE(a.readState(state));
    CHECK(r.io.traffic.empty());
    CHECK(r.io.fail_reads == 1);  // never reached the bus
    CHECK(a.stats().read_failures == 0);
    CHECK(a.stop() == Stop::kFeedbackGap);
  }
  SECTION("measured from the last good feedback stamp") {
    r.clock = 60.0;
    REQUIRE(a.activate());
    REQUIRE(a.readState(state));
    REQUIRE(a.writeCommand(smallTorques()));
    r.io.traffic.clear();
    SECTION("a read 11 ms after it is not sent") {
      r.clock = 60.011;
      r.io.fail_reads = 1;
      CHECK_FALSE(a.readState(state));
      CHECK(r.io.traffic.empty());
      CHECK(a.stats().read_failures == 0);
      CHECK(a.stop() == Stop::kFeedbackGap);
    }
    SECTION("a failure 9 ms after it is retried") {
      r.clock = 60.009;
      r.io.fail_reads = 1;
      CHECK(a.readState(state));
      CHECK(a.stats().read_failures == 1);
      CHECK(a.stop() == Stop::kNone);
    }
    SECTION("the gap grows across retries") {
      // Each read takes 6 ms on the injected clock: after the second
      // failure, 12 ms after the last good feedback, nothing is sent.
      r.io.read_advance_s = 0.006;
      r.io.fail_reads = 2;
      CHECK_FALSE(a.readState(state));
      CHECK(a.stats().read_failures == 2);
      CHECK(r.io.traffic == repeat({"failed 10"}, 2));
      CHECK(a.stop() == Stop::kFeedbackGap);
    }
  }
  REQUIRE(a.deactivate());
}

TEST_CASE("the feedback deadline runs from activation to the first sample, "
          "and nothing is written after it",
          "[arm][reply][safety]") {
  // The review's startup case: the first read 12 ms late.
  Rig r;
  arm::ReplyPacedArm a(r.x7, noFloor());
  arm::JointState state;
  r.clock = 50.0;
  REQUIRE(a.activate());
  r.io.traffic.clear();
  std::vector<std::string> sent;
  SECTION("the read would leave 12 ms after activation: not sent") {
    r.clock = 50.012;
    CHECK_FALSE(a.readState(state));
    CHECK(a.stop() == Stop::kFeedbackGap);
    CHECK(a.stats().cycles == 0);
  }
  SECTION("its reply comes 12 ms after activation: refused") {
    r.io.next_read_delay_s = 0.012;
    CHECK_FALSE(a.readState(state));
    CHECK(a.stop() == Stop::kLateFeedback);
    sent = {"read 13"};
    const auto& s = a.stats();
    CHECK(s.cycles == 1);  // a successful read, refused
    CHECK(s.late_feedback_refusals == 1);
    CHECK(s.first_feedback_time_s == r.clock);
    CHECK(s.first_feedback_delay_s == Approx(0.012).margin(1e-9));
    CHECK(s.max_feedback_interval_s == 0.0);  // no interval yet
  }
  CHECK(r.io.traffic == sent);
  // No command follows, and no later read is sent: the deadline stays
  // passed for this activation.
  CHECK_FALSE(a.writeCommand(smallTorques()));
  CHECK_FALSE(a.readState(state));
  CHECK(r.io.traffic == sent);
  CHECK(writes(r.io.traffic) == 0);
  CHECK(a.stats().write_failures == 0);
  // Activation snapped the goals to zero current; nothing changed them.
  for (int i = 0; i < kDof; ++i) CHECK(r.goalAmps(i) == 0.0);
  REQUIRE(a.deactivate());
}

TEST_CASE("a feedback gap after the first write stops before a second "
          "write",
          "[arm][reply][safety]") {
  // The review's second case: 12 ms between the first write and the next
  // read, which the runner's first interval would not catch.
  Rig r;
  arm::ReplyPacedArm a(r.x7, noFloor());
  arm::JointState state;
  r.clock = 50.0;
  REQUIRE(a.activate());
  r.io.traffic.clear();
  REQUIRE(a.readState(state));
  REQUIRE(a.writeCommand(smallTorques()));
  REQUIRE(a.step());
  std::vector<std::string> sent{"read 13", "write"};
  SECTION("the next read would leave 12 ms after the sample: not sent") {
    r.clock += 0.012;
    CHECK_FALSE(a.readState(state));
    CHECK(a.stop() == Stop::kFeedbackGap);
    CHECK(a.stats().cycles == 1);
  }
  SECTION("the next reply comes 12 ms after the sample: refused") {
    r.io.next_read_delay_s = 0.012;
    CHECK_FALSE(a.readState(state));
    CHECK(a.stop() == Stop::kLateFeedback);
    sent.push_back("read 10");
    const auto& s = a.stats();
    CHECK(s.cycles == 2);
    CHECK(s.late_feedback_refusals == 1);
    // The gap stays visible in the interval statistics.
    CHECK(s.max_feedback_interval_s == Approx(0.012).margin(1e-9));
    CHECK(s.intervals_over_5_periods == 1);
    CHECK(s.last_feedback_time_s == r.clock);
  }
  CHECK_FALSE(a.writeCommand(smallTorques()));
  CHECK_FALSE(a.readState(state));
  CHECK(r.io.traffic == sent);
  CHECK(writes(r.io.traffic) == 1);  // the first, inside the deadline
  REQUIRE(a.deactivate());
}

TEST_CASE("arm::run ends at an expired feedback deadline with no command "
          "after it",
          "[arm][reply][safety]") {
  // The review's reproduction, one delay at a time, under the 1 kHz
  // policy: the runner exempts its first interval, the arm does not.
  Rig r;
  r.io.read_advance_s = 0.001;  // each read takes one adapter tick
  arm::ReplyPacedArm a(r.x7, noFloor());
  struct Constant : arm::Controller {
    void update(const arm::JointState&, arm::JointCommand& cmd,
                double) override {
      fillSmallTorques(cmd);
      ++updates;
    }
    long updates = 0;
  } controller;
  // Acts once, after the first write (the observer follows writeCommand).
  struct AfterFirstWrite : arm::CycleObserver {
    bool observe(double, const arm::JointState&, const arm::CommandSnapshot&,
                 const arm::JointCommand&,
                 const arm::CommandReceipt&) override {
      if (calls++ == 0 && action) action();
      return true;
    }
    std::function<void()> action;
    long calls = 0;
  } observer;
  r.clock = 50.0;
  REQUIRE(a.activate());
  r.io.traffic.clear();
  long cycle = 0;
  Stop stop = Stop::kNone;
  std::vector<std::string> sent;
  SECTION("the first read would leave 12 ms after activation") {
    r.clock += 0.012;
    stop = Stop::kFeedbackGap;
  }
  SECTION("the first reply comes 12 ms after activation") {
    r.io.next_read_delay_s = 0.011;  // with the 1 ms read
    stop = Stop::kLateFeedback;
    sent = {"read 13"};
  }
  SECTION("12 ms pass after the first write") {
    observer.action = [&r] { r.clock += 0.012; };
    cycle = 1;
    stop = Stop::kFeedbackGap;
    sent = {"read 13", "write"};
  }
  SECTION("the reply after the first write comes 12 ms after the sample") {
    observer.action = [&r] { r.io.next_read_delay_s = 0.011; };
    cycle = 1;
    stop = Stop::kLateFeedback;
    sent = {"read 13", "write", "read 10"};
  }
  arm::RunReport report;
  CHECK_FALSE(arm::run(a, controller, 1.0, &observer, &report,
                       arm::replyPaced1kHzPolicy()));
  CHECK(report.end == arm::RunEnd::kReadFailed);
  CHECK(report.cycle == cycle);
  CHECK(report.long_intervals == 0);
  CHECK(a.stop() == stop);
  CHECK(controller.updates == cycle);
  // The bus record: at most the first cycle's write, none after the
  // deadline.
  CHECK(r.io.traffic == sent);
  CHECK(writes(r.io.traffic) == cycle);
  CHECK_FALSE(r.x7.escalated());
  REQUIRE(a.deactivate());
}

TEST_CASE("a feedback gap equal to the limit carries on, a longer one "
          "stops",
          "[arm][reply][safety]") {
  // Stamps near zero, where a 10 ms difference is exact in doubles. The
  // reference is the activation, or the first good read (stamped 0).
  struct Case {
    const char* what;
    double leave;  // when the read is attempted
    double delay;  // how long after that its reply is stamped
    bool fresh;
  };
  const double gap = arm::ReplyPacedArm::Options{}.max_feedback_gap_s;
  const double over = std::nextafter(gap, 1.0);
  const std::vector<Case> cases{
      {"leaves at the limit", gap, 0.0, true},
      {"leaves just below it", 0.0099, 0.0, true},
      {"would leave just past it", over, 0.0, false},
      {"its reply is stamped at the limit", 0.0, gap, true},
      {"its reply is stamped just past it", 0.0, over, false},
  };
  for (const bool established : {false, true}) {
    for (const Case& c : cases) {
      CAPTURE(established, c.what);
      Rig r;
      arm::ReplyPacedArm a(r.x7, noFloor());
      arm::JointState state;
      r.clock = 0.0;
      REQUIRE(a.activate());
      if (established) {
        REQUIRE(a.readState(state));
        REQUIRE(state.t == 0.0);
        REQUIRE(a.writeCommand(smallTorques()));
      }
      r.io.traffic.clear();
      r.clock = c.leave;
      r.io.next_read_delay_s = c.delay;
      const std::string read = established ? "read 10" : "read 13";
      if (c.fresh) {
        CHECK(a.readState(state));
        CHECK(state.t == c.leave + c.delay);
        CHECK(a.writeCommand(smallTorques()));
        CHECK(r.io.traffic == std::vector<std::string>{read, "write"});
        CHECK(a.stop() == Stop::kNone);
      } else if (c.leave > gap) {
        CHECK_FALSE(a.readState(state));
        CHECK(r.io.traffic.empty());
        CHECK(a.stop() == Stop::kFeedbackGap);
      } else {
        CHECK_FALSE(a.readState(state));
        CHECK(r.io.traffic == std::vector<std::string>{read});
        CHECK(a.stop() == Stop::kLateFeedback);
      }
      REQUIRE(a.deactivate());
    }
  }
  {
    // The command: written exactly the limit after its feedback, refused
    // just past it.
    Rig r;
    arm::ReplyPacedArm a(r.x7, noFloor());
    arm::JointState state;
    r.clock = 0.0;
    REQUIRE(a.activate());
    REQUIRE(a.readState(state));  // stamped 0
    r.clock = gap;
    CHECK(a.writeCommand(smallTorques()));
    CHECK(a.stop() == Stop::kNone);
    r.clock = over;
    CHECK_FALSE(a.writeCommand(smallTorques()));
    CHECK(a.stop() == Stop::kStaleCommand);
    REQUIRE(a.deactivate());
  }
}

TEST_CASE("a read the transport would hold past the feedback deadline is "
          "not sent",
          "[arm][reply][safety]") {
  for (const bool established : {false, true}) {
    for (const bool fits : {true, false}) {
      CAPTURE(established, fits);
      Rig r;
      arm::ReplyPacedArm a(r.x7, noFloor());
      arm::JointState state;
      r.clock = 60.0;
      REQUIRE(a.activate());
      if (established) {
        REQUIRE(a.readState(state));  // stamped 60.0
        REQUIRE(a.writeCommand(smallTorques()));
      }
      r.io.traffic.clear();
      // 1 ms on, the transport still holds transmissions (a quiet guard):
      // the read could leave at 9 ms, or only at 11 ms.
      r.clock = 60.001;
      const milliseconds hold(fits ? 8 : 10);
      r.io.setTransmitHold(hold);
      REQUIRE(r.x7.transmitHoldS() == Approx(fits ? 0.008 : 0.010));
      const std::string read = established ? "read 10" : "read 13";
      if (fits) {
        CHECK(a.readState(state));
        // It left when the hold ended; its reply is stamped there.
        CHECK(r.io.traffic == std::vector<std::string>{read});
        CHECK(state.t == Approx(60.009).margin(1e-9));
        CHECK(a.writeCommand(smallTorques()));
        CHECK(a.stop() == Stop::kNone);
      } else {
        CHECK_FALSE(a.readState(state));
        CHECK(r.io.traffic.empty());  // no read instruction left
        CHECK(a.stats().read_failures == 0);
        CHECK(a.stop() == Stop::kFeedbackGap);
        CHECK(r.io.transmitHold() == hold);  // the arm left the hold alone
        CHECK_FALSE(a.writeCommand(smallTorques()));
        CHECK(r.io.traffic.empty());
      }
      r.io.setTransmitHold(std::chrono::nanoseconds::zero());
      REQUIRE(a.deactivate());
    }
  }
}

TEST_CASE("under the quiet guard a second lost reply stops the reads at "
          "about 8 ms, with no third read",
          "[arm][reply][safety]") {
  // dxl::Port's dead-reply timing on the injected clock, as x7_float sets
  // it: a read takes up to its 3 ms budget, and a failed one leaves a 2 ms
  // quiet guard.
  Rig r;
  arm::ReplyPacedArm a(r.x7, noFloor());
  arm::JointState state;
  const arm::JointCommand cmd = smallTorques();
  r.clock = 60.0;
  REQUIRE(a.activate());
  REQUIRE(a.readState(state));  // the last good stamp: 60.0
  REQUIRE(a.writeCommand(cmd));
  REQUIRE(a.step());
  r.io.traffic.clear();
  r.io.read_advance_s = 0.003;
  r.io.fail_hold = milliseconds(2);
  r.clock = 60.0002;  // the next request leaves 0.2 ms after the stamp

  SECTION("one lost reply: the retry leaves at 5.2 ms and its reply is "
          "fresh") {
    r.io.fail_reads = 1;
    REQUIRE(a.readState(state));
    CHECK(r.io.traffic == std::vector<std::string>{"failed 10", "read 10"});
    CHECK(state.t == Approx(60.0082).margin(1e-9));  // 0.2 + 3 + 2 + 3 ms
    CHECK(a.stats().read_failures == 1);
    CHECK(a.writeCommand(cmd));
    CHECK(a.stop() == Stop::kNone);
    REQUIRE(a.deactivate());
  }
  SECTION("two lost replies: the reads stop at the second timeout") {
    r.io.fail_reads = 2;
    CHECK_FALSE(a.readState(state));
    CHECK(a.stop() == Stop::kFeedbackGap);
    CHECK(a.stats().read_failures == 2);
    // The second timeout came at 8.2 ms; the guard would hold a third read
    // until 10.2 ms, past the 10 ms deadline, so none was sent.
    CHECK(r.clock == Approx(60.0082).margin(1e-9));
    CHECK(r.io.traffic ==
          std::vector<std::string>{"failed 10", "failed 10"});
    CHECK_FALSE(a.writeCommand(cmd));
    CHECK(writes(r.io.traffic) == 0);
    // The release waits out the guard: its writes leave at 10.2 ms.
    REQUIRE(a.deactivate());
    CHECK(r.clock == Approx(60.0102).margin(1e-9));
  }
}

TEST_CASE("stop() keeps the first stop of an activation until the next "
          "activation",
          "[arm][reply]") {
  Rig r;
  arm::ReplyPacedArm a(r.x7, noFloor());
  arm::JointState state;
  arm::JointCommand cmd = smallTorques();
  CHECK(a.stop() == Stop::kNone);
  REQUIRE(a.activate());
  Stop want = Stop::kNone;
  SECTION("a command before the first read") {
    CHECK_FALSE(a.writeCommand(cmd));
    want = Stop::kNoFeedback;
  }
  SECTION("a command in another mode, then a stale one") {
    REQUIRE(a.readState(state));
    cmd.mode = arm::ControlMode::Position;
    CHECK_FALSE(a.writeCommand(cmd));
    // A later refusal of another kind does not replace the first.
    r.clock += 0.011;
    cmd.mode = arm::ControlMode::Current;
    CHECK_FALSE(a.writeCommand(cmd));
    CHECK(a.stats().stale_feedback_refusals == 1);
    want = Stop::kNotCurrentMode;
  }
  SECTION("a write the quiesced bus refuses") {
    REQUIRE(a.readState(state));
    r.x7.requestQuiesce();
    CHECK_FALSE(a.writeCommand(cmd));
    CHECK(a.stats().write_failures == 1);
    CHECK(a.stop() == Stop::kQuiesced);
    CHECK_FALSE(a.deactivate());  // quiesced: nothing more is sent
    return;  // a quiesce is one-way: no new activation
  }
  CHECK(a.stop() == want);
  REQUIRE(a.deactivate());
  CHECK(a.stop() == want);  // kept by the deactivation
  REQUIRE(a.activate());
  CHECK(a.stop() == Stop::kNone);  // reset by the next activation
  REQUIRE(a.readState(state));
  REQUIRE(a.writeCommand(smallTorques()));
  CHECK(a.stop() == Stop::kNone);
  REQUIRE(a.deactivate());
}

TEST_CASE("describe names every stop distinctly", "[arm][reply]") {
  const std::vector<Stop> all{
      Stop::kNone,          Stop::kNotActive,    Stop::kQuiesced,
      Stop::kEscalated,     Stop::kDeadman,      Stop::kReadFailures,
      Stop::kFeedbackGap,   Stop::kLateFeedback, Stop::kNoFeedback,
      Stop::kNotCurrentMode, Stop::kStaleCommand, Stop::kWriteFailed};
  std::set<std::string> phrases;
  for (const Stop stop : all) {
    const std::string phrase = arm::describe(stop);
    CAPTURE(phrase);
    CHECK_FALSE(phrase.empty());
    CHECK(phrase != "unknown");
    phrases.insert(phrase);
  }
  CHECK(phrases.size() == all.size());
  CHECK(std::string(arm::describe(Stop::kNone)) == "none");
}

TEST_CASE("a command from feedback older than 10 ms is refused unsent",
          "[arm][reply][safety]") {
  Rig r;
  arm::ReplyPacedArm a(r.x7, noFloor());
  REQUIRE(a.activate());
  arm::JointState state;
  arm::CommandSnapshot snap;
  arm::CommandReceipt first;
  const arm::JointCommand cmd = smallTorques();
  r.clock = 70.0;
  REQUIRE(a.readState(state));
  REQUIRE(a.writeCommand(cmd, &first));
  REQUIRE(a.step());
  r.clock = 70.001;
  REQUIRE(a.readState(state));
  r.io.traffic.clear();
  arm::JointCommand other = cmd;
  zVecElemNC(other.tau.get(), 0) = 0.3;
  arm::CommandReceipt receipt{true, 7, 1.0};

  SECTION("9 ms after the read: written") {
    r.clock = 70.010;
    REQUIRE(a.writeCommand(other, &receipt));
    CHECK(receipt.accepted);
    CHECK(receipt.submitted_seq == first.submitted_seq + 1);
    CHECK(r.io.traffic == std::vector<std::string>{"write"});
    CHECK(a.stats().stale_feedback_refusals == 0);
  }
  SECTION("11 ms after the read: refused, with no traffic and no record") {
    r.clock = 70.012;
    CHECK_FALSE(a.writeCommand(other, &receipt));
    CHECK_FALSE(receipt.accepted);
    CHECK(receipt.submitted_seq == 0);
    CHECK(r.io.traffic.empty());
    CHECK(a.stats().stale_feedback_refusals == 1);
    CHECK(a.stats().write_failures == 0);
    CHECK(a.stats().reply_to_write_count == 1);  // the first write only
    CHECK(a.stop() == Stop::kStaleCommand);
    // The servo keeps the first command's goal.
    CHECK(r.goalAmps(0) ==
          Approx(commandAmps(r.config, cmd, 0)).margin(kAmpsLsb));
    // The feedback deadline has passed, so no later read of this
    // activation is sent, and no command follows: the caller releases.
    CHECK_FALSE(a.readState(state, &snap));
    CHECK_FALSE(a.writeCommand(other, &receipt));
    CHECK(r.io.traffic.empty());
    CHECK(a.stop() == Stop::kStaleCommand);  // the first stop is kept
  }
  REQUIRE(a.deactivate());
}

TEST_CASE("arm::run ends with a rejected command when the controller "
          "stalls past the feedback gap",
          "[arm][reply][safety]") {
  Rig r;
  r.io.read_advance_s = 0.001;  // each read takes one adapter tick
  arm::ReplyPacedArm a(r.x7, noFloor());
  REQUIRE(a.activate());
  // The fifth update takes 11 ms on the injected clock.
  struct Stalling : arm::Controller {
    explicit Stalling(double* clock) : clock_(clock) {}
    void update(const arm::JointState&, arm::JointCommand& cmd,
                double) override {
      fillSmallTorques(cmd);
      if (++updates == 5) *clock_ += 0.011;
    }
    double* clock_;
    long updates = 0;
  } controller(&r.clock);
  arm::RunReport report;
  CHECK_FALSE(arm::run(a, controller, 1.0, nullptr, &report,
                       arm::replyPaced1kHzPolicy()));
  CHECK(report.end == arm::RunEnd::kCommandRejected);
  CHECK(report.cycle == 4);
  CHECK(controller.updates == 5);
  CHECK(a.stop() == Stop::kStaleCommand);
  CHECK(a.stats().stale_feedback_refusals == 1);
  CHECK(a.stats().write_failures == 0);
  CHECK(a.stats().reply_to_write_count == 4);
  CHECK_FALSE(r.x7.escalated());
  REQUIRE(a.deactivate());
}

TEST_CASE("a failed write returns false and leaves the applied record",
          "[arm][reply]") {
  Rig r;
  arm::ReplyPacedArm a(r.x7, noFloor());
  REQUIRE(a.activate());
  arm::JointState state;
  arm::CommandSnapshot snap;
  arm::CommandReceipt first;
  arm::CommandReceipt failed;
  const arm::JointCommand cmd = smallTorques();
  REQUIRE(a.readState(state));
  REQUIRE(a.writeCommand(cmd, &first));
  REQUIRE(a.readState(state));
  r.clock += 0.001;
  arm::JointCommand other = cmd;
  zVecElemNC(other.tau.get(), 0) = 0.3;
  r.io.setWriteFailure(-3001);
  CHECK_FALSE(a.writeCommand(other, &failed));
  r.io.setWriteFailure(0);
  CHECK_FALSE(failed.accepted);
  CHECK(failed.submitted_seq == first.submitted_seq + 1);
  CHECK(a.stats().write_failures == 1);
  CHECK(a.stop() == Stop::kWriteFailed);
  // The servo keeps the first command's goal.
  CHECK(r.goalAmps(0) ==
        Approx(commandAmps(r.config, cmd, 0)).margin(kAmpsLsb));
  REQUIRE(a.readState(state, &snap));
  CHECK(snap.applied.target_seq == first.submitted_seq);
  CHECK(snap.applied.first_time == first.submission_time);
  CHECK(snap.last_attempt.valid);
  CHECK_FALSE(snap.last_attempt.ok);
  CHECK(snap.last_attempt.target_seq == failed.submitted_seq);
  CHECK(snap.last_attempt.time == failed.submission_time);
  REQUIRE(a.deactivate());
}

TEST_CASE("step() fails once escalated or when the deadman expires",
          "[arm][reply][safety]") {
  auto options = inlineOptions();
  options.host_command_timeout_s = 0.05;
  Rig r(options);
  bool silenced = false;
  r.x7.onEscalate([&silenced] { silenced = true; });
  arm::ReplyPacedArm a(r.x7, noFloor());
  REQUIRE(a.activate());
  arm::JointState state;
  const arm::JointCommand cmd = smallTorques();
  // Writes flowing every cycle keep the deadman fed well past its timeout.
  for (int k = 0; k < 100; ++k) {
    r.clock += 0.001;
    REQUIRE(a.readState(state));
    REQUIRE(a.writeCommand(cmd));
    REQUIRE(a.step());
  }
  REQUIRE_FALSE(r.x7.escalated());

  REQUIRE(a.stop() == Stop::kNone);
  Stop want = Stop::kNone;
  SECTION("the deadman: no write for longer than the timeout") {
    r.clock += 0.06;
    CHECK_FALSE(a.step());
    want = Stop::kDeadman;
  }
  SECTION("a direct escalation") {
    r.x7.escalate();
    CHECK_FALSE(a.step());
    want = Stop::kEscalated;
  }
  CHECK(a.stop() == want);
  CHECK(r.x7.escalated());
  CHECK(silenced);
  for (const auto& motor : r.bus.motors()) {
    CHECK(motor.peek(reg::kTorqueEnable) == 0);
  }
  const long before = r.io.ops;
  CHECK_FALSE(a.readState(state));
  CHECK_FALSE(a.writeCommand(cmd));
  CHECK(r.io.ops == before);
}

TEST_CASE("a quiesce stops reads and writes with no bus traffic",
          "[arm][reply][safety]") {
  Rig r;
  arm::ReplyPacedArm a(r.x7, noFloor());
  REQUIRE(a.activate());
  arm::JointState state;
  const arm::JointCommand cmd = smallTorques();
  REQUIRE(a.readState(state));
  REQUIRE(a.writeCommand(cmd));
  r.x7.requestQuiesce();
  const long before = r.io.ops;
  CHECK_FALSE(a.readState(state));
  CHECK(a.stop() == Stop::kQuiesced);
  CHECK_FALSE(a.writeCommand(cmd));
  CHECK_FALSE(a.deactivate());  // the quiesced cleanup sends nothing
  CHECK(r.io.ops == before);
  CHECK(a.stats().read_failures == 0);
  CHECK(a.stop() == Stop::kQuiesced);
  // Silence is the stop: the servos' own Bus Watchdog takes over.
  CHECK(r.motor(0).peek(reg::kTorqueEnable) == 1);
}

TEST_CASE("activation failures release the arm", "[arm][reply][safety]") {
  SECTION("a throw after torque-on runs the verified shutdown") {
    Rig r;
    bool unclean = false;
    SECTION("clean") {}
    SECTION("unclean: one servo's torque-off fails, so the bus quiesces") {
      unclean = true;
    }
    // The clock throws from the last servo's torque-on: CraneX7::activate
    // then throws with every servo torqued.
    r.io.on_write = [&r, unclean](std::uint8_t id, std::uint16_t addr,
                                  std::uint8_t value) {
      if (id == 9 && addr == reg::kTorqueEnable.addr && value == 1) {
        r.clock_throws = true;
        if (unclean) {
          r.io.setWriteFailureOn(5, reg::kTorqueEnable.addr, 0, -3001);
        }
      }
    };
    arm::ReplyPacedArm a(r.x7, noFloor());
    CHECK_FALSE(a.activate());
    CHECK_FALSE(r.x7.activated());
    CHECK(r.x7.quiesced() == unclean);
    for (const auto& motor : r.bus.motors()) {
      CAPTURE(static_cast<int>(motor.id()));
      CHECK(motor.peek(reg::kGoalCurrent) == 0);
      if (unclean && motor.id() == 5) {
        CHECK(motor.peek(reg::kTorqueEnable) == 1);
        CHECK(motor.peek(reg::kBusWatchdog) == 5);  // still protected
      } else {
        CHECK(motor.peek(reg::kTorqueEnable) == 0);
        CHECK(motor.peek(reg::kBusWatchdog) == 0);
      }
    }
  }
  SECTION("a background thread already running") {
    Rig r;
    REQUIRE(r.x7.activate());
    REQUIRE(r.x7.startThread());
    arm::ReplyPacedArm a(r.x7, noFloor());
    CHECK_FALSE(a.activate());
    CHECK_FALSE(r.x7.threadRunning());
    CHECK_FALSE(r.x7.activated());
    for (const auto& motor : r.bus.motors()) {
      CHECK(motor.peek(reg::kTorqueEnable) == 0);
    }
  }
  SECTION("a refused hardware activation") {
    Rig r;
    r.motor(2).poke(reg::kFirmwareVersion, 37);  // no Bus Watchdog
    arm::ReplyPacedArm a(r.x7, noFloor());
    CHECK_FALSE(a.activate());
    CHECK(contains(r.x7.lastError(), "firmware"));
    for (const auto& motor : r.bus.motors()) {
      CHECK(motor.peek(reg::kTorqueEnable) == 0);
    }
  }
}

TEST_CASE("an already active current-mode arm attaches without a new "
          "activation",
          "[arm][reply]") {
  // The apps' flow: position-mode activation, the in-place switch with a
  // preload, then this arm.
  Rig r(inlineOptions(), configIn(3));
  REQUIRE(r.x7.activate());
  std::vector<double> preload(kDof, 0.0);
  preload[1] = 0.5;
  REQUIRE(r.x7.switchToCurrentModeWithPreload(preload));
  const long before = r.io.ops;
  arm::ReplyPacedArm a(r.x7, noFloor());
  REQUIRE(a.activate());
  CHECK(r.io.ops == before);  // no bus access until the first read
  arm::JointState state;
  REQUIRE(a.readState(state));
  REQUIRE(a.writeCommand(smallTorques()));
  REQUIRE(a.deactivate());
}

TEST_CASE("the floor bounds the rate when replies return at once",
          "[arm][reply][timing]") {
  Rig r;
  arm::ReplyPacedArm::Options options;
  double floor_s = 0.0;
  SECTION("a 10 ms floor") { floor_s = 0.01; }
  SECTION("no floor") { floor_s = 0.0; }
  options.min_period_s = floor_s;
  arm::ReplyPacedArm a(r.x7, options);
  REQUIRE(a.activate());
  arm::JointState state;
  const arm::JointCommand cmd = smallTorques();
  const auto start = std::chrono::steady_clock::now();
  for (int k = 0; k < 6; ++k) {
    REQUIRE(a.readState(state));
    REQUIRE(a.writeCommand(cmd));
    REQUIRE(a.step());
  }
  const double elapsed = std::chrono::duration<double>(
                             std::chrono::steady_clock::now() - start)
                             .count();
  if (floor_s > 0.0) {
    CHECK(a.stats().floor_waits == 5);  // every start after the first
    CHECK(elapsed >= 5 * floor_s);
  } else {
    CHECK(a.stats().floor_waits == 0);
  }
  REQUIRE(a.deactivate());
}

TEST_CASE("Stats count reads, intervals and the cycle's host times",
          "[arm][reply]") {
  Rig r;
  arm::ReplyPacedArm a(r.x7, noFloor());
  REQUIRE(a.activate());
  arm::JointState state;
  const arm::JointCommand cmd = smallTorques();
  // Feedback intervals of 1, 1, 2, 6 and 1 ms.
  const std::vector<double> stamps{10.000, 10.001, 10.002, 10.004, 10.010,
                                   10.011};
  for (const double t : stamps) {
    r.clock = t;
    REQUIRE(a.readState(state));
    REQUIRE(a.writeCommand(cmd));
    REQUIRE(a.step());
  }
  r.io.fail_reads = 1;
  r.clock = 10.012;
  REQUIRE(a.readState(state));
  REQUIRE(a.writeCommand(cmd));
  const auto& s = a.stats();
  CHECK(s.cycles == 7);
  CHECK(s.full_reads == 2);  // reads 1 and 6
  CHECK(s.read_failures == 1);
  CHECK(s.max_consecutive_read_failures == 1);
  CHECK(s.write_failures == 0);
  CHECK(s.stale_feedback_refusals == 0);
  CHECK(s.late_feedback_refusals == 0);
  CHECK(s.floor_waits == 0);
  CHECK(s.first_feedback_time_s == 10.000);
  CHECK(s.last_feedback_time_s == 10.012);
  CHECK(s.max_feedback_interval_s == Approx(0.006).margin(1e-9));
  CHECK(s.intervals_over_1_5_periods == 2);
  CHECK(s.intervals_over_5_periods == 1);
  CHECK(s.reply_to_write_count == 7);
  CHECK(s.max_reply_to_write_s >= 0.0);
  CHECK(s.max_reply_to_write_s < 0.1);
  CHECK(s.meanReplyToWriteS() >= 0.0);
  CHECK(s.meanReplyToWriteS() <= s.max_reply_to_write_s);
  CHECK(s.total_reply_to_write_s ==
        Approx(s.meanReplyToWriteS() * 7.0));
  CHECK(s.max_write_to_read_s >= 0.0);
  CHECK(s.max_write_to_read_s < 0.1);
  // A new activation starts its statistics afresh.
  REQUIRE(a.deactivate());
  REQUIRE(a.activate());
  CHECK(a.stats().cycles == 0);
  CHECK(a.stats().read_failures == 0);
  CHECK(a.stats().max_consecutive_read_failures == 0);
  CHECK(a.stats().max_feedback_interval_s == 0.0);
  CHECK(a.stats().first_feedback_time_s == 0.0);
  CHECK(a.stats().last_feedback_time_s == 0.0);
  CHECK(a.stats().first_feedback_delay_s == 0.0);
  CHECK(a.stats().late_feedback_refusals == 0);
  REQUIRE(a.deactivate());
}

TEST_CASE("arm::run drives a current-mode controller over the reply-paced "
          "arm end to end",
          "[arm][reply]") {
  Rig r;
  r.io.read_advance_s = 0.001;  // each read takes one adapter tick
  arm::ReplyPacedArm a(r.x7);   // the default floor binds on instant replies
  REQUIRE(a.setMode(arm::ControlMode::Current));
  REQUIRE(a.activate());
  struct Constant : arm::Controller {
    void update(const arm::JointState&, arm::JointCommand& cmd,
                double) override {
      fillSmallTorques(cmd);
      ++updates;
    }
    long updates = 0;
  } controller;
  arm::RunReport report;
  CHECK(arm::run(a, controller, 0.3, nullptr, &report));
  CHECK(report.end == arm::RunEnd::kCompleted);
  CHECK(report.duplicates == 0);
  CHECK(a.stop() == Stop::kNone);
  const auto& s = a.stats();
  CHECK(s.cycles >= 300);
  CHECK(s.cycles <= 305);
  CHECK(controller.updates == static_cast<long>(s.cycles) - 1);
  CHECK(s.read_failures == 0);
  CHECK(s.write_failures == 0);
  CHECK(s.full_reads == (s.cycles + 4) / 5);
  CHECK(s.max_feedback_interval_s == Approx(0.001).margin(1e-9));
  CHECK(s.intervals_over_1_5_periods == 0);
  const arm::JointCommand cmd = smallTorques();
  for (int i = 0; i < kDof; ++i) {
    CHECK(r.goalAmps(i) ==
          Approx(commandAmps(r.config, cmd, i)).margin(kAmpsLsb));
  }
  CHECK_FALSE(r.x7.escalated());
  REQUIRE(a.deactivate());
}
