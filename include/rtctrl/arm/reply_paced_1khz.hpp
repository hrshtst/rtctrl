// The reply-paced 1 kHz loop's session preset: every number of the loop
// in one place (docs/hardware/near-1khz.md; the study's record is
// docs/records/near-1khz.md). x7_float --loop reply and x7_pd run with
// exactly these; a program of its own starts from them and changes a field
// only with a reason it can state.
//
//   const arm::ReplyPaced1kHz loop = arm::replyPaced1kHz();
//   hw::CraneX7 hw(port, config, loop.session);
//   arm::ReplyPacedArm arm(hw, loop.arm);
//   arm::run(arm, controller, duration, &observer, &report, loop.policy);
#pragma once

#include <chrono>
#include <cstddef>

#include "rtctrl/arm/reply_paced_arm.hpp"
#include "rtctrl/arm/runner.hpp"
#include "rtctrl/dxl/sync_group.hpp"
#include "rtctrl/hw/crane_x7.hpp"

namespace rtctrl::arm {

struct ReplyPaced1kHz {
  hw::CraneX7::Options session;  // the CraneX7's read path
  ReplyPacedArm::Options arm;    // its stop rules and floor
  SamplePolicy policy;           // the runner's limits
  // A log writer's queue for one row per cycle
  // (util::AsyncWriter::Options::capacity_bytes).
  std::size_t log_capacity_bytes = 0;
};

inline ReplyPaced1kHz replyPaced1kHz() {
  ReplyPaced1kHz loop;
  hw::CraneX7::Options& s = loop.session;
  // The adapter's 1 ms receive tick paces the loop; the full-feedback
  // schedule counts this cycle.
  s.control_cycle_s = 0.001;
  // Current, velocity and position by one Fast Sync Read every cycle; the
  // full window (adding voltage and temperature) every 100 ms.
  s.feedback_read.motion_only = true;
  s.feedback_read.aux_interval_s = 0.1;
  s.feedback_read.instruction = dxl::GroupedRead::kFastSync;
  // The bounded read. A reply normally arrives within 1 ms of its request
  // and within 2 ms after a missed adapter tick; one later than 3 ms
  // counts as a failed read. After a failure the bus stays quiet for the
  // 2 ms guard: one adapter tick plus a full reply at 4 Mbps. A lost or
  // corrupted reply is therefore retried 5 ms after its request and
  // answered about 6 ms after the last good feedback, which leaves 4 ms
  // to the 10 ms stop; a second failure in a row passes it. With 5 ms for
  // host scheduling and 2 ms for the transport, the longest silence on
  // the bus (12 ms) stays below the 100 ms Bus Watchdog less one 20 ms
  // unit, which activation verifies. The bus profile is the default one
  // (Return Delay Time 0, replies on, adapter latency timer 1 ms where
  // exposed).
  s.bounded_read.enabled = true;
  s.bounded_read.budget = std::chrono::milliseconds(3);
  s.bounded_read.guard = std::chrono::milliseconds(2);
  s.bounded_read.scheduling_allowance = std::chrono::milliseconds(5);
  s.bounded_read.transport_allowance = std::chrono::milliseconds(2);
  // The owner-approved limits of the 1 kHz regime, as the library defines
  // them: three failed reads in a row or 10 ms without fresh feedback stop
  // the arm (and a command from feedback that old is refused); an interval
  // above 10 ms stops the run; one above 5 ms is counted.
  loop.arm = ReplyPacedArm::Options{};
  loop.policy = replyPaced1kHzPolicy();
  // The log queue. x7_float's row is about 0.5 kB (0.47 kB measured on the
  // emulator; about 0.6 kB with every field at its widest), so the default
  // 4 MiB queue would absorb only about 8 s of a stalled writer at
  // 1000 rows/s, where the 100 Hz log has about 30 s. A dropped row voids
  // the attempt, so the queue holds the whole longest session instead:
  // 48 MiB is 60 s at 1000 rows/s of rows up to 0.8 kB. The writer
  // reserves it twice (queue and batch); pages are touched only as far as
  // the queue ever fills (a few kB per 20 ms flush while the writer keeps
  // up).
  loop.log_capacity_bytes = std::size_t{48} << 20;
  return loop;
}

}  // namespace rtctrl::arm
