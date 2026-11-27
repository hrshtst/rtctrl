#pragma once

#include <chrono>
#include <cmath>
#include <cstdint>

namespace rtctrl::hw {

// Reply-paced cycles: no host timer grid. A cycle reads, then writes, and
// the next cycle's read starts as soon as the write has returned (plus an
// optional pause), so the bus reply paces the loop. A floor after the
// cycle's start bounds the rate when replies come back at once (an
// emulator). Time points come in as arguments, so every decision here is
// deterministic in unit tests, as in cycle_timing.hpp.

// When the next reply-paced cycle may start, decided at `now`.
struct ReplyPacedStart {
  // The earliest next start: max(write_return + write_gap,
  // cycle_start + floor).
  std::chrono::steady_clock::time_point start;
  // start is after now: sleep until it. Otherwise start at once.
  bool wait = false;
  // The floor set start (it is later than write_return + write_gap) and
  // start is after now: the floor, not the gap, delays the next start.
  bool floor_wait = false;
};

inline ReplyPacedStart nextReplyPacedStart(
    std::chrono::steady_clock::time_point cycle_start,
    std::chrono::steady_clock::time_point write_return,
    std::chrono::steady_clock::duration write_gap,
    std::chrono::steady_clock::duration floor,
    std::chrono::steady_clock::time_point now) {
  const auto after_write = write_return + write_gap;
  const auto after_floor = cycle_start + floor;
  ReplyPacedStart result;
  const bool floor_bound = after_floor > after_write;
  result.start = floor_bound ? after_floor : after_write;
  result.wait = result.start > now;
  result.floor_wait = floor_bound && result.wait;
  return result;
}

// Nominal ticks a reply-paced cycle missed, for a cycle that lasted `span`
// (start to the next cycle's start, or to its own end when none follows):
// llround(span / nominal_period) - 1, at least 0. A cycle within half a
// period of one nominal period missed none. 0 for a non-positive period.
inline std::uint64_t replyPacedSkippedPeriods(
    std::chrono::steady_clock::duration span,
    std::chrono::steady_clock::duration nominal_period) {
  if (nominal_period <= std::chrono::steady_clock::duration::zero()) return 0;
  const double ratio = std::chrono::duration<double>(span).count() /
                       std::chrono::duration<double>(nominal_period).count();
  const long long ticks = std::llround(ratio);
  return ticks > 1 ? static_cast<std::uint64_t>(ticks - 1) : 0;
}

}  // namespace rtctrl::hw
