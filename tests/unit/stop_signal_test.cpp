// util::StopSignal and arm::SignalStopObserver: SIGINT becomes a request
// that ends the run, instead of killing the process with torque on.
#include <catch2/catch_test_macros.hpp>

#include <signal.h>

#include "rtctrl/arm/stop_observer.hpp"
#include "rtctrl/util/stop_signal.hpp"

namespace arm = rtctrl::arm;
namespace util = rtctrl::util;

TEST_CASE("a first SIGINT only sets the flag, and the observer ends the run",
          "[stop_signal]") {
  struct sigaction before {};
  REQUIRE(::sigaction(SIGINT, nullptr, &before) == 0);
  {
    const util::StopSignal stop;
    REQUIRE(stop.installed());
    CHECK_FALSE(util::StopSignal::requested());
    CHECK(util::StopSignal::signal() == 0);

    struct Counter : arm::CycleObserver {
      bool observe(double, const arm::JointState&,
                   const arm::CommandSnapshot&, const arm::JointCommand&,
                   const arm::CommandReceipt&) override {
        ++calls;
        return true;
      }
      int calls = 0;
    } next;
    arm::SignalStopObserver observer(&next);
    const arm::JointState state;
    const arm::CommandSnapshot cmds;
    const arm::JointCommand cmd;
    const arm::CommandReceipt receipt;
    CHECK(observer.observe(0.1, state, cmds, cmd, receipt));
    CHECK_FALSE(observer.stopRequested());

    // the process survives its own SIGINT
    REQUIRE(::raise(SIGINT) == 0);
    CHECK(util::StopSignal::requested());
    CHECK(util::StopSignal::signal() == SIGINT);

    // the cycle that notices it is still shown to the next observer
    CHECK_FALSE(observer.observe(0.2, state, cmds, cmd, receipt));
    CHECK(observer.stopRequested());
    CHECK(observer.stopTime() == 0.2);
    CHECK(next.calls == 2);
    // and it stays a stop
    CHECK_FALSE(observer.observe(0.3, state, cmds, cmd, receipt));
    CHECK(observer.stopTime() == 0.2);

    util::StopSignal::clear();
    CHECK_FALSE(util::StopSignal::requested());
  }
  // the action in force before is back
  struct sigaction after {};
  REQUIRE(::sigaction(SIGINT, nullptr, &after) == 0);
  CHECK(after.sa_handler == before.sa_handler);
}

TEST_CASE("SIGTERM is a stop request too", "[stop_signal]") {
  const util::StopSignal stop;
  REQUIRE(stop.installed());
  REQUIRE(::raise(SIGTERM) == 0);
  CHECK(util::StopSignal::requested());
  CHECK(util::StopSignal::signal() == SIGTERM);
  util::StopSignal::clear();
}
