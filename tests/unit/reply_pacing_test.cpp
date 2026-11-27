#include <catch2/catch_test_macros.hpp>

#include <chrono>

#include "rtctrl/hw/reply_pacing.hpp"

namespace hw = rtctrl::hw;

TEST_CASE("reply-paced next start", "[hw][reply_pacing]") {
  using namespace std::chrono_literals;
  const std::chrono::steady_clock::time_point origin{};
  const auto start = origin + 10ms;

  SECTION("no wait needed: the write returned after the floor") {
    // floor 500 us, write back at 1.2 ms, decided at 1.3 ms.
    const auto next = hw::nextReplyPacedStart(start, start + 1200us, 0us,
                                              500us, start + 1300us);
    CHECK(next.start == start + 1200us);
    CHECK_FALSE(next.wait);
    CHECK_FALSE(next.floor_wait);
  }

  SECTION("the gap binds") {
    const auto next = hw::nextReplyPacedStart(start, start + 800us, 300us,
                                              500us, start + 850us);
    CHECK(next.start == start + 1100us);
    CHECK(next.wait);
    CHECK_FALSE(next.floor_wait);
  }

  SECTION("the floor binds") {
    const auto next = hw::nextReplyPacedStart(start, start + 100us, 0us,
                                              500us, start + 150us);
    CHECK(next.start == start + 500us);
    CHECK(next.wait);
    CHECK(next.floor_wait);
  }

  SECTION("a floor already past delays nothing") {
    // The floor is later than the write, but the cycle's end is later
    // still: start at once, no floor wait.
    const auto next = hw::nextReplyPacedStart(start, start + 100us, 0us,
                                              500us, start + 600us);
    CHECK(next.start == start + 500us);
    CHECK_FALSE(next.wait);
    CHECK_FALSE(next.floor_wait);
  }

  SECTION("both bind: the later one sets the start") {
    // write + gap = 400 us, floor 500 us: the floor delays it further.
    const auto floor_later = hw::nextReplyPacedStart(
        start, start + 100us, 300us, 500us, start + 150us);
    CHECK(floor_later.start == start + 500us);
    CHECK(floor_later.wait);
    CHECK(floor_later.floor_wait);
    // write + gap = 700 us, floor 500 us: the gap alone delays it.
    const auto gap_later = hw::nextReplyPacedStart(
        start, start + 100us, 600us, 500us, start + 150us);
    CHECK(gap_later.start == start + 700us);
    CHECK(gap_later.wait);
    CHECK_FALSE(gap_later.floor_wait);
    // A tie is not a floor wait: the floor delays nothing beyond the gap.
    const auto tie = hw::nextReplyPacedStart(start, start + 200us, 300us,
                                             500us, start + 250us);
    CHECK(tie.start == start + 500us);
    CHECK(tie.wait);
    CHECK_FALSE(tie.floor_wait);
  }

  SECTION("no floor and no gap: start as soon as the write returned") {
    const auto next = hw::nextReplyPacedStart(start, start + 300us, 0us, 0us,
                                              start + 300us);
    CHECK(next.start == start + 300us);
    CHECK_FALSE(next.wait);
    CHECK_FALSE(next.floor_wait);
  }
}

TEST_CASE("reply-paced missed ticks round to the nominal period",
          "[hw][reply_pacing]") {
  using namespace std::chrono_literals;
  const std::chrono::steady_clock::duration period = 1ms;
  // llround(span / period) - 1 on either side of the half-period edges.
  CHECK(hw::replyPacedSkippedPeriods(1000us, period) == 0);  // 1.0x
  CHECK(hw::replyPacedSkippedPeriods(1490us, period) == 0);  // 1.49x
  CHECK(hw::replyPacedSkippedPeriods(1510us, period) == 1);  // 1.51x
  CHECK(hw::replyPacedSkippedPeriods(2000us, period) == 1);  // 2.0x
  CHECK(hw::replyPacedSkippedPeriods(3200us, period) == 2);  // 3.2x
  // Shorter than a period (the floor bound the start): none missed.
  CHECK(hw::replyPacedSkippedPeriods(500us, period) == 0);
  CHECK(hw::replyPacedSkippedPeriods(100us, period) == 0);
  CHECK(hw::replyPacedSkippedPeriods(0us, period) == 0);
  CHECK(hw::replyPacedSkippedPeriods(-5us, period) == 0);
  // A non-1 ms nominal period: 1.75 ms at 700 Hz is 1.225 periods.
  using Duration = std::chrono::steady_clock::duration;
  const auto p700 = std::chrono::duration_cast<Duration>(
      std::chrono::duration<double>(1.0 / 700.0));
  CHECK(hw::replyPacedSkippedPeriods(1750us, p700) == 0);
  CHECK(hw::replyPacedSkippedPeriods(4300us, p700) == 2);  // 3.01 periods
  CHECK(hw::replyPacedSkippedPeriods(1ms, Duration::zero()) == 0);
}
