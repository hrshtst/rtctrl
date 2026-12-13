// Integration: arm::CurrentSession and arm::runReplyPaced over the pty bus
// emulator through the real SDK stack: the start in current mode (torque
// scale stated, position-mode hold, soft-limit buffer, preload, switch),
// a run on the reply-paced loop ended by the time, by the motion stop and
// by a stop signal, and the verified shutdown after each.
//
// The read path is this fixture's (reply_paced_pty_test.cpp: a 20 ms
// budget and guard, the in-process emulator polls on its own tick); the
// loop's stop rules and the runner's policy are the 1 kHz preset's. The
// preset's own read path runs end to end in the example's smoke test
// (float_1khz_example_smoke.sh, on dxl_emu).
#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

#include <signal.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <limits>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>

#include "rtctrl/arm/current_session.hpp"
#include "rtctrl/arm/gravity_comp.hpp"
#include "rtctrl/arm/motion_envelope.hpp"
#include "rtctrl/arm/reply_paced_1khz.hpp"
#include "rtctrl/arm/stop_observer.hpp"
#include "rtctrl/dxl/control_table.hpp"
#include "rtctrl/emu/motor_emulator.hpp"
#include "rtctrl/model/chain_model.hpp"
#include "rtctrl/model/joint_map.hpp"
#include "rtctrl/util/stop_signal.hpp"

#include "fault_bus.hpp"

using namespace fault_bus;  // NOLINT(build/namespaces)
namespace arm = rtctrl::arm;
namespace hw = rtctrl::hw;
namespace model = rtctrl::model;
namespace util = rtctrl::util;

namespace {

constexpr const char* kVendorConfig = "config/crane_x7_vendor_scale.toml";
constexpr const char* kPlainConfig = "config/crane_x7.toml";
constexpr const char* kModel = "models/crane_x7/crane_x7.ztk";
constexpr const char* kNoPort = "/nonexistent-rtctrl-port";

// The preset with this fixture's read path.
arm::ReplyPaced1kHz ptyLoop() {
  arm::ReplyPaced1kHz loop = arm::replyPaced1kHz();
  loop.session.bounded_read.budget = milliseconds(20);
  loop.session.bounded_read.guard = milliseconds(20);
  loop.session.bounded_read.scheduling_allowance = milliseconds(10);
  loop.session.bounded_read.transport_allowance = milliseconds(10);
  loop.session.feedback_read.aux_interval_s = 0.01;
  return loop;
}

// The emulated arm, Return Delay Time 0 as on the arm (the bounded read
// needs it), firmware with Fast Sync Read.
struct Rig {
  Rig() {
    bus.withBus([](emu::MotorBus& b) {
      for (auto& motor : b.motors()) motor.poke(reg::kReturnDelayTime, 0);
    });
  }
  arm::CurrentSession::Options options(arm::TorqueScale scale) {
    arm::CurrentSession::Options o(std::move(scale));
    o.session = loop.session;
    o.port = bus.path();
    return o;
  }
  void checkEveryServo(const dxl::Reg& address, std::uint32_t value) {
    bus.withBus([&](emu::MotorBus& b) {
      for (const auto& motor : b.motors()) {
        CAPTURE(static_cast<int>(motor.id()));
        CHECK(motor.peek(address) == value);
      }
    });
  }

  FaultBus bus{47};
  arm::ReplyPaced1kHz loop = ptyLoop();
};

}  // namespace

TEST_CASE("a config without the stated torque scale is refused before any "
          "bus contact",
          "[pty][session]") {
  // The port does not exist: a refusal for the scale shows that the port
  // was never opened.
  arm::CurrentSession::Options o(arm::TorqueScale::vendor());
  o.port = kNoPort;
  arm::CurrentSession session(o);
  CHECK_FALSE(session.open(kPlainConfig));
  CHECK(session.refusal() == arm::CurrentSession::Refusal::kTorqueScale);
  CHECK(session.stage() == arm::CurrentSession::Stage::kClosed);
  REQUIRE(session.torqueScaleMismatch());
  CHECK(session.torqueScaleMismatch()->joint == 0);
  CHECK(session.torqueScaleMismatch()->actual == 1.0);
  CHECK(session.error().find("0.810455") != std::string::npos);
  // nothing to shut down
  CHECK(session.shutdown());
  CHECK_FALSE(session.shutdownDone());
}

TEST_CASE("a torque scale of the program's own, or the config's, passes the "
          "check and reaches the port",
          "[pty][session]") {
  {
    arm::CurrentSession::Options o(
        arm::TorqueScale::given(std::vector<double>(8, 1.0)));
    o.port = kNoPort;
    arm::CurrentSession session(o);
    CHECK_FALSE(session.open(kPlainConfig));
    CHECK(session.refusal() == arm::CurrentSession::Refusal::kPort);
  }
  {
    arm::CurrentSession::Options o(arm::TorqueScale::fromConfig());
    o.port = kNoPort;
    arm::CurrentSession session(o);
    CHECK_FALSE(session.open(kPlainConfig));
    CHECK(session.refusal() == arm::CurrentSession::Refusal::kPort);
  }
  {
    // a scale changed after the load is compared as changed
    arm::CurrentSession::Options o(arm::TorqueScale::vendor());
    o.port = kNoPort;
    o.customize = [](hw::Config& c) {
      c.joints[4].command_torque_scale = 0.9;
    };
    arm::CurrentSession session(o);
    CHECK_FALSE(session.open(kVendorConfig));
    CHECK(session.refusal() == arm::CurrentSession::Refusal::kTorqueScale);
    REQUIRE(session.torqueScaleMismatch());
    CHECK(session.torqueScaleMismatch()->joint == 4);
  }
  {
    // a file that is not there
    arm::CurrentSession session(
        arm::CurrentSession::Options(arm::TorqueScale::vendor()));
    CHECK_FALSE(session.open("config/no-such-config.toml"));
    CHECK(session.refusal() == arm::CurrentSession::Refusal::kConfig);
  }
}

TEST_CASE("the steps are refused out of order", "[pty][session]") {
  Rig r;
  arm::CurrentSession session(r.options(arm::TorqueScale::vendor()));
  CHECK_FALSE(session.hold());
  CHECK(session.refusal() == arm::CurrentSession::Refusal::kOrder);
  CHECK_FALSE(session.enterCurrentMode(std::vector<double>(8, 0.0)));
  CHECK(session.refusal() == arm::CurrentSession::Refusal::kOrder);
  REQUIRE(session.open(kVendorConfig));
  CHECK(session.stage() == arm::CurrentSession::Stage::kOpen);
  CHECK_FALSE(session.open(kVendorConfig));
  CHECK(session.refusal() == arm::CurrentSession::Refusal::kOrder);
  CHECK_FALSE(session.enterCurrentMode(std::vector<double>(8, 0.0)));
  // an order refusal changes nothing
  CHECK(session.stage() == arm::CurrentSession::Stage::kOpen);
  // no servo was written: torque is off everywhere
  r.checkEveryServo(reg::kTorqueEnable, 0);
  // A shutdown before the activation has nothing to deactivate: true, and
  // shutdownDone() says that no shutdown ran (a program must not report a
  // limp arm on it).
  CHECK(session.shutdown());
  CHECK_FALSE(session.shutdownDone());
  CHECK_FALSE(session.shutdownClean());
}

TEST_CASE("a customize hook that takes a joint out of position mode is "
          "refused before any bus contact",
          "[pty][session]") {
  arm::CurrentSession::Options options(arm::TorqueScale::vendor());
  options.port = kNoPort;
  options.customize = [](hw::Config& config) {
    config.joints[3].operating_mode = 0;  // current mode: no hold
  };
  arm::CurrentSession session(options);
  CHECK_FALSE(session.open(kVendorConfig));
  CHECK(session.refusal() == arm::CurrentSession::Refusal::kConfig);
  CHECK(session.error().find("position mode") != std::string::npos);
  CHECK(session.stage() == arm::CurrentSession::Stage::kClosed);
}

TEST_CASE("a switch too long after the activation is refused: the servos' "
          "Bus Watchdog may have halted them",
          "[pty][session]") {
  Rig r;
  arm::CurrentSession session(r.options(arm::TorqueScale::vendor()));
  REQUIRE(session.open(kVendorConfig));
  REQUIRE(session.hold());
  // 70 ms of bus silence: more than half the 100 ms watchdog time.
  std::this_thread::sleep_for(std::chrono::milliseconds(70));
  CHECK_FALSE(session.enterCurrentMode(std::vector<double>(8, 0.0)));
  CHECK(session.refusal() == arm::CurrentSession::Refusal::kHoldSilence);
  CHECK(session.stage() == arm::CurrentSession::Stage::kOver);
  CHECK(session.shutdownDone());
  // never switched, and released
  r.checkEveryServo(reg::kOperatingMode, 3);
  r.checkEveryServo(reg::kTorqueEnable, 0);
}

TEST_CASE("the silence bound follows the watchdog interval the servos were "
          "programmed with, not the requested one",
          "[pty][session]") {
  Rig r;
  arm::CurrentSession::Options options =
      r.options(arm::TorqueScale::vendor());
  // A request of 6 s programs 127 units of 20 ms: 2.54 s, so the bound is
  // 1.27 s (half of the request would be 3 s).
  options.session.bus_watchdog_timeout_s = 6.0;
  arm::CurrentSession session(options);
  REQUIRE(session.open(kVendorConfig));
  CHECK(session.hw().busWatchdogProgrammedS() == Catch::Approx(2.54));
  REQUIRE(session.hold());
  r.checkEveryServo(reg::kBusWatchdog, 127);
  std::this_thread::sleep_for(std::chrono::milliseconds(1400));
  CHECK_FALSE(session.enterCurrentMode(std::vector<double>(8, 0.0)));
  CHECK(session.refusal() == arm::CurrentSession::Refusal::kHoldSilence);
  // within the programmed interval: no watchdog tripped, a clean release
  CHECK(session.shutdownDone());
  CHECK(session.shutdownClean());
  r.checkEveryServo(reg::kOperatingMode, 3);
  r.checkEveryServo(reg::kTorqueEnable, 0);
}

TEST_CASE("runReplyPaced refuses a bad duration before the switch and a "
          "session already in current mode, and releases the arm",
          "[pty][session]") {
  model::ChainModel chain(kModel);
  model::JointMap map(chain);
  arm::GravityComp controller(chain, map);
  {
    Rig r;
    arm::CurrentSession session(r.options(arm::TorqueScale::vendor()));
    REQUIRE(session.open(kVendorConfig));
    REQUIRE(session.hold());
    const arm::ReplyPacedResult result = arm::runReplyPaced(
        session, std::vector<double>(8, 0.0), controller,
        std::numeric_limits<double>::quiet_NaN(), nullptr, r.loop);
    CHECK_FALSE(result.entered);
    CHECK(result.report.end == arm::RunEnd::kInvalidDuration);
    CHECK(result.clean);
    CHECK(session.stage() == arm::CurrentSession::Stage::kOver);
    // the arm never left position mode
    r.checkEveryServo(reg::kOperatingMode, 3);
    r.checkEveryServo(reg::kTorqueEnable, 0);
  }
  {
    Rig r;
    arm::CurrentSession session(r.options(arm::TorqueScale::vendor()));
    REQUIRE(session.open(kVendorConfig));
    REQUIRE(session.hold());
    REQUIRE(session.enterCurrentMode(chain, map));
    const arm::ReplyPacedResult result = arm::runReplyPaced(
        session, std::vector<double>(8, 0.0), controller, 0.3, nullptr,
        r.loop);
    CHECK_FALSE(result.entered);
    CHECK_FALSE(result.error.empty());
    CHECK(result.clean);
    CHECK(session.stage() == arm::CurrentSession::Stage::kOver);
    r.checkEveryServo(reg::kTorqueEnable, 0);
  }
}

TEST_CASE("a controller that throws in a run leaves a released arm: the "
          "verified shutdown runs before the exception goes on",
          "[pty][session]") {
  Rig r;
  model::ChainModel chain(kModel);
  model::JointMap map(chain);
  struct Throwing : arm::Controller {
    Throwing(model::ChainModel& chain, const model::JointMap& map)
        : gravity(chain, map) {}
    void update(const arm::JointState& state, arm::JointCommand& cmd,
                double t) override {
      if (++calls == 50) throw std::runtime_error("controller fault");
      gravity.update(state, cmd, t);
    }
    arm::GravityComp gravity;
    int calls = 0;
  } controller(chain, map);
  arm::CurrentSession session(r.options(arm::TorqueScale::vendor()));
  REQUIRE(session.open(kVendorConfig));
  REQUIRE(session.hold());
  const std::vector<double> preload = arm::gravityPreload(
      session.config(), chain, map, session.heldFeedback());
  CHECK_THROWS_AS(
      arm::runReplyPaced(session, preload, controller, 1.0, nullptr, r.loop),
      std::runtime_error);
  CHECK(controller.calls == 50);
  CHECK(session.stage() == arm::CurrentSession::Stage::kOver);
  CHECK(session.shutdownDone());
  CHECK(session.shutdownClean());
  r.checkEveryServo(reg::kOperatingMode, 0);
  r.checkEveryServo(reg::kTorqueEnable, 0);
  r.checkEveryServo(reg::kGoalCurrent, 0);
}

TEST_CASE("a session holds in position mode, floats on the reply-paced "
          "loop and shuts down verified",
          "[pty][session]") {
  Rig r;
  model::ChainModel chain(kModel);
  model::JointMap map(chain);
  arm::CurrentSession session(r.options(arm::TorqueScale::vendor()));
  REQUIRE(session.open(kVendorConfig));
  REQUIRE(session.hold());
  CHECK(session.stage() == arm::CurrentSession::Stage::kHeld);
  REQUIRE(session.heldFeedback().size() == 8);
  r.checkEveryServo(reg::kTorqueEnable, 1);
  r.checkEveryServo(reg::kOperatingMode, 3);

  arm::GravityComp controller(chain, map);
  const std::vector<double> preload = arm::gravityPreload(
      session.config(), chain, map, session.heldFeedback());
  REQUIRE(preload.size() == 8);
  const arm::ReplyPacedResult result =
      arm::runReplyPaced(session, preload, controller, 0.3, nullptr, r.loop);
  INFO(result.error);
  REQUIRE(result.entered);
  CHECK(result.ran);
  CHECK(result.report.end == arm::RunEnd::kCompleted);
  CHECK(result.stop == arm::ReplyPacedArm::Stop::kNone);
  CHECK(result.stats.cycles > 100);
  CHECK(result.stats.read_failures == 0);
  CHECK(result.stats.write_failures == 0);
  CHECK(result.clean);
  CHECK(session.stage() == arm::CurrentSession::Stage::kOver);
  CHECK(session.shutdownDone());
  CHECK(session.shutdownClean());
  // the config follows the switch; the servos are in current mode, limp
  CHECK(session.config().joints[0].operating_mode == 0);
  r.checkEveryServo(reg::kOperatingMode, 0);
  r.checkEveryServo(reg::kTorqueEnable, 0);
  r.checkEveryServo(reg::kGoalCurrent, 0);
  // idempotent
  CHECK(session.shutdown());
  // and nothing starts again on a session that is over
  CHECK_FALSE(session.hold());
  CHECK(session.refusal() == arm::CurrentSession::Refusal::kOrder);
}

TEST_CASE("the gravity preload of the held posture is the default",
          "[pty][session]") {
  Rig r;
  model::ChainModel chain(kModel);
  model::JointMap map(chain);
  arm::CurrentSession session(r.options(arm::TorqueScale::vendor()));
  REQUIRE(session.open(kVendorConfig));
  REQUIRE(session.hold());
  REQUIRE(session.enterCurrentMode(chain, map));
  CHECK(session.stage() == arm::CurrentSession::Stage::kCurrent);
  r.checkEveryServo(reg::kOperatingMode, 0);
  r.checkEveryServo(reg::kTorqueEnable, 1);
  CHECK(session.shutdown());
  r.checkEveryServo(reg::kTorqueEnable, 0);
}

TEST_CASE("a preload that is not one current per joint releases the arm",
          "[pty][session]") {
  Rig r;
  arm::CurrentSession session(r.options(arm::TorqueScale::vendor()));
  REQUIRE(session.open(kVendorConfig));
  REQUIRE(session.hold());
  CHECK_FALSE(session.enterCurrentMode(std::vector<double>(3, 0.0)));
  CHECK(session.refusal() == arm::CurrentSession::Refusal::kPreload);
  CHECK(session.shutdownDone());
  CHECK(session.shutdownClean());
  r.checkEveryServo(reg::kTorqueEnable, 0);
}

TEST_CASE("a posture inside the soft-limit buffer is refused and released; "
          "the buffer is the program's",
          "[pty][session]") {
  // Where the pan stands relative to its soft limits is the emulator's;
  // the buffer is chosen around that distance.
  double room = 0.0;
  {
    Rig r;
    arm::CurrentSession session(r.options(arm::TorqueScale::vendor()));
    REQUIRE(session.open(kVendorConfig));
    REQUIRE(session.hold());
    const double q = session.heldFeedback()[0].position;
    room = std::min(q - session.hw().softLimitLo()[0],
                    session.hw().softLimitHi()[0] - q);
    REQUIRE(room > 0.1);
    CHECK(session.shutdown());
  }
  {
    // a buffer wider than the room on the pan: refused, the arm released
    Rig r;
    arm::CurrentSession::Options o = r.options(arm::TorqueScale::vendor());
    o.start_limit_buffer_rad = room + 0.05;
    arm::CurrentSession session(o);
    REQUIRE(session.open(kVendorConfig));
    CHECK_FALSE(session.hold());
    CHECK(session.refusal() == arm::CurrentSession::Refusal::kStartLimit);
    REQUIRE(session.limitViolation());
    CHECK(session.shutdownDone());
    CHECK(session.shutdownClean());
    CHECK(session.stage() == arm::CurrentSession::Stage::kOver);
    r.checkEveryServo(reg::kTorqueEnable, 0);
  }
}

TEST_CASE("the motion stop ends a run on the loop, and the arm is released",
          "[pty][session]") {
  Rig r;
  model::ChainModel chain(kModel);
  model::JointMap map(chain);
  arm::CurrentSession session(r.options(arm::TorqueScale::vendor()));
  REQUIRE(session.open(kVendorConfig));
  REQUIRE(session.hold());
  arm::GravityComp controller(chain, map);
  // After 100 cycles the emulated wrist reads 0.2 rad further: beyond a
  // displacement limit of 0.1 rad.
  struct Carry : arm::CycleObserver {
    explicit Carry(Rig& rig) : r(rig) {}
    bool observe(double, const arm::JointState&, const arm::CommandSnapshot&,
                 const arm::JointCommand&,
                 const arm::CommandReceipt&) override {
      if (++cycles == 100) {
        r.bus.withBus([](emu::MotorBus& b) {
          auto* wrist = b.find(8);
          wrist->poke(reg::kPresentPosition,
                      wrist->peek(reg::kPresentPosition) + 130);
        });
      }
      return true;
    }
    Rig& r;
    int cycles = 0;
  } carry(r);
  arm::MotionEnvelope::Limits limits;
  limits.displacement_rad = 0.1;
  limits.speed_rad_s = std::numeric_limits<double>::infinity();
  arm::MotionStopObserver stop(arm::MotionEnvelope(limits), &carry);
  const arm::ReplyPacedResult result = arm::runReplyPaced(
      session,
      arm::gravityPreload(session.config(), chain, map, session.heldFeedback()),
      controller, 5.0, &stop, r.loop);
  INFO(result.error);
  REQUIRE(result.entered);
  CHECK_FALSE(result.ran);
  CHECK(result.report.end == arm::RunEnd::kObserverVeto);
  REQUIRE(stop.envelope().stopped());
  CHECK(stop.envelope().stop().kind ==
        arm::MotionEnvelope::Kind::kDisplacement);
  CHECK(stop.envelope().stop().joint == 6);
  CHECK(result.report.run_t < 2.0);
  CHECK(result.clean);
  r.checkEveryServo(reg::kTorqueEnable, 0);
}

TEST_CASE("a stop signal ends a run on the loop through the verified "
          "shutdown",
          "[pty][session]") {
  Rig r;
  model::ChainModel chain(kModel);
  model::JointMap map(chain);
  const util::StopSignal stop_signal;
  REQUIRE(stop_signal.installed());
  arm::CurrentSession session(r.options(arm::TorqueScale::vendor()));
  REQUIRE(session.open(kVendorConfig));
  REQUIRE(session.hold());
  arm::GravityComp controller(chain, map);
  // The process sends itself SIGINT in cycle 150, as Ctrl-C would.
  struct Interrupt : arm::CycleObserver {
    bool observe(double, const arm::JointState&, const arm::CommandSnapshot&,
                 const arm::JointCommand&,
                 const arm::CommandReceipt&) override {
      if (++cycles == 150) ::raise(SIGINT);
      return true;
    }
    int cycles = 0;
  } interrupt;
  arm::SignalStopObserver observer(&interrupt);
  const arm::ReplyPacedResult result = arm::runReplyPaced(
      session,
      arm::gravityPreload(session.config(), chain, map, session.heldFeedback()),
      controller, 5.0, &observer, r.loop);
  INFO(result.error);
  REQUIRE(result.entered);
  CHECK_FALSE(result.ran);
  CHECK(result.report.end == arm::RunEnd::kObserverVeto);
  CHECK(observer.stopRequested());
  CHECK(interrupt.cycles <= 152);
  CHECK(result.clean);
  r.checkEveryServo(reg::kTorqueEnable, 0);
  r.checkEveryServo(reg::kGoalCurrent, 0);
  util::StopSignal::clear();
}
