// arm::replyPaced1kHz (rtctrl/arm/reply_paced_1khz.hpp): the preset's
// numbers are the owner-approved ones of the 1 kHz regime. A change here
// is a change of the loop's limits and is made on purpose or not at all.
#include <catch2/catch_test_macros.hpp>

#include <chrono>

#include "rtctrl/arm/reply_paced_1khz.hpp"

namespace arm = rtctrl::arm;
using std::chrono::milliseconds;

TEST_CASE("the 1 kHz preset carries the loop's approved numbers",
          "[reply_paced_1khz]") {
  const arm::ReplyPaced1kHz loop = arm::replyPaced1kHz();
  const auto& s = loop.session;
  CHECK(s.control_cycle_s == 0.001);
  CHECK(s.feedback_read.motion_only);
  CHECK(s.feedback_read.aux_interval_s == 0.1);
  CHECK(s.feedback_read.instruction == rtctrl::dxl::GroupedRead::kFastSync);
  CHECK(s.bounded_read.enabled);
  CHECK(s.bounded_read.budget == milliseconds(3));
  CHECK(s.bounded_read.guard == milliseconds(2));
  CHECK(s.bounded_read.scheduling_allowance == milliseconds(5));
  CHECK(s.bounded_read.transport_allowance == milliseconds(2));
  // the session's watchdog layers are the library's defaults
  CHECK(s.bus_watchdog_timeout_s == 0.1);
  CHECK(s.host_command_timeout_s == 0.25);

  CHECK(loop.arm.nominal_period_s == 0.001);
  CHECK(loop.arm.min_period_s == 0.0005);
  CHECK(loop.arm.max_read_failures == 3);
  CHECK(loop.arm.max_feedback_gap_s == 0.010);

  CHECK(loop.policy.max_seq_gap == arm::kMaxSeqGap);
  CHECK(loop.policy.max_sample_interval == 0.010);
  CHECK(loop.policy.long_sample_interval == 0.005);

  CHECK(loop.log_capacity_bytes == (std::size_t{48} << 20));
}
