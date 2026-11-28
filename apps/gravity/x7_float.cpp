// M7 hardware phase: gravity compensation on the real arm. The arm
// floats — held against gravity, freely back-drivable by hand — while
// the console compares measured torque (current × torque constant)
// against the rkChainID_G prediction each second.
//
// SAFETY: current mode. Keep the power cutoff in reach. Verified in
// sim first (gravity_sim_test): drift < 0.05 rad over 10 s.
//
// UN-PARKED (2026-07-31, owner decision recorded in
// docs/records/history.md (gravity calibration); parked 2026-07-29 after gravity
// over-compensation drove the untouched arm upright at ~2.37 rad/s):
// the M-GC3 objective acceptance PASSED on the vendor-scale
// configuration; the subjective back-drive criterion remains FAILED
// and is WAIVED as an explicit risk/quality acceptance of two
// characterized behaviors — the j1 notch (energized actuator-side
// behavior, strongly associated with crossing the low-current
// transition region q1 ~ +0.27..+0.53 rad; mechanism not isolated)
// and the small j4 positive bias (model-amplitude mismatch, command
// <= 0.055 Nm). Default-scale adoption was DECLINED — the repo
// default config keeps the known-failed all-1.0 scales — so EVERY
// x7_float session refuses to touch the bus without the APPROVED
// vendor calibration (config/crane_x7_vendor_scale.toml) and a
// REQUIRED --log file, created exclusively (an existing file is
// never overwritten). x7_track remains parked (separate
// disposition).
//
// Startup (M-GC1, the pose-first placement pattern): the arm activates
// in POSITION mode — servo-held, no free-fall instant — the held
// posture is read, a start inside the soft-limit margin band is
// refused, and the scale-calibrated gravity currents are staged
// through the in-place switch to current mode
// (CraneX7::switchToCurrentModeWithPreload), so support flows from
// the first torque-on instant. The per-joint command_torque_scale is
// printed and recorded in the log header.
//
// Release marker (M-GC3 protocol): press ENTER while STILL SUPPORTING
// the arm; the console acknowledges and the CSV records the
// `released` column transition — release the arm ON that cue, so the
// logged marker slightly precedes the physical release (with --loop
// reply the transition waits for the cue's confirmation, and a cue that
// cannot be confirmed ends the run instead: see below). The run ends
// automatically after the selected evaluation window (10 s by
// default); without a marker within 8 s of the switch the run aborts
// (the commanded duration is only the outer deadline).
//
// Usage: x7_float [--config path] [--port dev] [--log out.csv]
//                 [--evaluation-time seconds] [--feel]
//                 [--loop grid|reply [--rt-priority N --rt-cpu C]]
//                 [seconds]
//   --config MUST carry the approved vendor scales in every mode
//   (config/crane_x7_vendor_scale.toml) — refused before bus contact
//   otherwise; the repo default config is deliberately NOT accepted.
//   --evaluation-time sets the normal-mode, marker-anchored evaluation
//   window (default 10 s, range 5..50 s). The outer duration must cover
//   the 8 s marker deadline, the selected window, and a 2 s margin.
//   A non-default window is demonstration-only: its log self-labels
//   "demonstration" and is never acceptance evidence.
//   It is rejected with --feel, whose duration already controls the
//   complete post-marker demonstration session.
//   --feel: feel-check mode for the M-GC3 back-drive confirmation.
//   The marker contract is UNCHANGED (press ENTER while supporting
//   within 8 s or the run aborts), but the session then runs to the
//   commanded outer deadline instead of ending after the evaluation
//   window — room to back-drive each joint carefully. TORQUE REMAINS
//   ENABLED until that deadline (the release cue says so). Duration is
//   bounded to 60 s in EVERY mode (normal runs self-terminate at the
//   selected marker-anchored window), and EVERY mode requires the
//   APPROVED vendor calibration vector (±1e-6) BEFORE bus contact — the
//   known-failed all-1.0 default, near-1 lookalikes, and
//   under-supporting low scales are all refused (feel-only
//   originally; mode-independent since the 2026-07-31 un-parking).
//   The log self-marks "# run_mode: feel-check" and is NEVER
//   acceptance evidence; the acceptance protocol (no --feel) is
//   unchanged.
//   --log is REQUIRED (un-parking condition): the file is created
//   EXCLUSIVELY — an existing file is refused, never overwritten —
//   enforcing the unique-filename-per-attempt rule before bus
//   contact. It writes one row per cycle through the CycleObserver — AFTER
//   writeCommand, so each row pairs three distinct events explicitly:
//   the FEEDBACK snapshot the cycle started from (q, dqservo — the
//   servo's lagged estimate — and current-derived tau_meas), THIS
//   CYCLE'S REQUEST (tau_request, the g(q) command, with its receipt:
//   submitted_seq / submission_time / accepted — it is applied LATER),
//   and the LATEST APPLIED command in the COHERENT SNAPSHOT
//   (tau_applied with the hardware clamp/gate flags). The applied
//   record may POSTDATE this row's feedback — the producer reads
//   before it writes — so tau_meas vs tau_applied in one row is not a
//   causal pair either: use the SIGNED feedback_minus_latest_apply
//   column to order the events before comparing torques. With a
//   command scale s < 1 the agreement print and tau_applied read
//   ~s × tau_request BY DESIGN — the scale is finally visible.
//   Reviewer-directed instrumentation (back-drive exceptions): after
//   the release marker, every further ENTER press is an OPERATOR
//   EVENT MARK — operator_event=1 on that row, its t the event
//   timestamp — so a felt notch can be correlated with current
//   behavior; goal_cnt/present_cnt carry the RAW servo current counts
//   (goal from the latest applied record, present from feedback),
//   reconstructed exactly through the wire's own dxl conversion (a
//   deliberate raw-unit exception confined to this log). Raw
//   hardware CSVs land at the repo root gitignored and belong in the
//   private archive (docs/records/data-archive.md); use a unique filename per
//   attempt.
//   --loop chooses what paces the control loop. grid (the default) is the
//   session accepted on the arm at 100 Hz: arm::RealArm, whose background
//   thread reads, limits and writes on a host-timer grid and retransmits
//   the latest command. reply is the near-1 kHz loop
//   (docs/hardware/near-1khz.md), EXPERIMENTAL until its first supervised
//   hardware sitting: arm::ReplyPacedArm, whose bus IO runs on this thread
//   with no host timer (the feedback reply, delivered on the USB adapter's
//   1 ms tick, paces the loop), over the bounded Fast Sync Read of the
//   motion-only feedback window, with the runner's 1 kHz sample policy
//   (arm::replyPaced1kHzPolicy). replyLoop() below holds every number.
//   Every gate above is unchanged. What differs, in reply mode only:
//    * --rt-priority N --rt-cpu C run this thread under SCHED_FIFO N on
//      CPU C with 1 ns timer slack (util::RealtimePolicy; --rt-cpu alone
//      pins without a priority). The policy is applied before any bus
//      contact and after the log's writer thread exists, so that thread
//      keeps normal scheduling: a thread created afterwards would inherit
//      the policy and starve behind the busy-polling control thread.
//      Without a priority a warning says the timing is not representative.
//    * no background thread retransmits anything, and the servos' 100 ms
//      Bus Watchdog stops them when the bus falls silent: the arm,
//      controller and observer are built and the operator instructions
//      printed BEFORE the switch to current mode, and the first cycle
//      follows the switch with no output, file I/O or setup in between.
//    * no once-per-second measured-vs-predicted print (it computed a
//      second gravity vector and wrote to the terminal inside the cycle);
//      the RELEASED and EVENT MARK lines stay, written so that this thread
//      never blocks on the console (common/operator_cue.hpp). Standard
//      output is opened again with its own non-blocking file description
//      before any bus contact (a terminal, pipe, socket, regular file or
//      /dev/null; anything else, or a failure, refuses the run), and
//      everything stdio holds is flushed before the switch, so a direct
//      write never overtakes buffered text.
//    * the release counts only once its cue is CONFIRMED (review finding:
//      a cue blocked behind a stalled console could reach the operator
//      after the run had stopped and torque was gone). At the first ENTER
//      the RELEASED line is written in one non-blocking write, unless
//      earlier output is still untaken (the reader is stalled). On each
//      later cycle it is confirmed as soon as the console has nothing
//      pending (a pipe: its reader has read it; a pseudo-terminal, file or
//      /dev/null: the write took it whole), and only then do the marker,
//      the log's released column and the evaluation window start (the
//      confirming cycle's time). A cue that was not written whole, or not
//      confirmed within 0.05 s (replyLoop), has FAILED: the run ends at
//      once while the operator still supports the arm, untaken output is
//      discarded where the OS allows it (a terminal), a "RELEASE CUE VOID:
//      KEEP SUPPORTING THE ARM" line is written right after any part of
//      the cue that reached the console, torque is removed by the verified
//      shutdown, and the attempt is void (nonzero exit; footer
//      cue_failed=1). A run that ends for any other reason with the cue
//      still pending gets the same retraction. ENTER while the cue is
//      pending, or in the cycle that confirmed it, is ignored; an EVENT
//      MARK line the console refuses is dropped and counted (the row keeps
//      its operator_event). The 8 s marker deadline applies to the ENTER
//      press. Nothing else is printed during the run.
//    * the log keeps every column, and its applied record is the PREVIOUS
//      cycle's write (applied_seq = the previous row's submitted_seq). The
//      header adds "# loop: reply" and a "# reply_loop:" parameter line;
//      "# reply_paced: key=value ..." footer lines record the loop's
//      counters, why the arm stopped and how the run and the release cue
//      ended. check_float_log.py --reply validates such a log, and every
//      other mode refuses it: the M-GC3 acceptance was defined at 100 Hz.
//      tools/rate_limits.py reads it.
//    * the end of the run prints a loop summary (rate, intervals,
//      failures, reply-to-write times, why the arm stopped).

#include <fcntl.h>
#include <unistd.h>

#include <algorithm>
#include <cerrno>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <memory>
#include <optional>
#include <string>
#include <vector>

#include "rtctrl/arm/gravity_comp.hpp"
#include "rtctrl/arm/real_arm.hpp"
#include "rtctrl/arm/reply_paced_arm.hpp"
#include "rtctrl/arm/runner.hpp"
#include "rtctrl/dxl/conversions.hpp"
#include "rtctrl/dxl/sync_group.hpp"
#include "rtctrl/hw/command_current.hpp"
#include "rtctrl/model/chain_model.hpp"
#include "rtctrl/model/joint_map.hpp"
#include "rtctrl/model/zvector.hpp"
#include "rtctrl/util/async_writer.hpp"
#include "rtctrl/util/realtime.hpp"
#include "common/operator_cue.hpp"
#include "common/timing_log.hpp"
#include "common/x7_common.hpp"
#include "gravity/gravity_support.hpp"

namespace arm = rtctrl::arm;
namespace hw = rtctrl::hw;
namespace model = rtctrl::model;

namespace {

struct ReportingGravityComp : arm::GravityComp {
  ReportingGravityComp(model::ChainModel& chain,
                       const model::JointMap& map)
      : GravityComp(chain, map), chain_(chain), map_(map) {}

  void update(const arm::JointState& state, arm::JointCommand& cmd,
              double t) override {
    GravityComp::update(state, cmd, t);
    if (t - last_report_ >= 1.0) {
      last_report_ = t;
      chain_.gravityTorque(map_, state.q.get(), predicted_.get());
      std::printf("t=%4.0fs  measured vs predicted tau [Nm]:\n", t);
      for (int i = 0; i < model::kCanonicalDof; ++i) {
        std::printf("  j%d %+6.2f / %+6.2f", i,
                    zVecElemNC(state.tau.get(), i), predicted_[i]);
      }
      std::printf("\n");
    }
  }

  model::ChainModel& chain_;
  const model::JointMap& map_;
  model::ZVector predicted_{model::kCanonicalDof};
  double last_report_ = -1.0;
};

// Nonblocking check for the release key (ENTER). Only actual bytes
// count — EOF on a piped stdin must never read as a keypress.
bool pollReleaseKey() {
  static bool configured = false;
  if (!configured) {
    const int flags = fcntl(STDIN_FILENO, F_GETFL, 0);
    if (flags >= 0) fcntl(STDIN_FILENO, F_SETFL, flags | O_NONBLOCK);
    configured = true;
  }
  char buf[64];
  return read(STDIN_FILENO, buf, sizeof buf) > 0;
}

// Marker state shared between the observer (which detects and
// terminates) and main (which interprets the run's end).
struct ReleaseMarker {
  bool released = false;
  double t_released = 0.0;
  bool window_complete = false;  // selected window ended after marker
  bool marker_timeout = false;   // no marker within 8 s of the switch
  // --loop reply: the release cue failed and the observer ended the run.
  bool cue_failed = false;
};

// The release cue as the operator reads it (both loops: the same text);
// the byte count written into buf (always fits: t and the deadline are
// at most 60 s).
std::size_t formatReleaseCue(char* buf, std::size_t size, bool feel, double t,
                             double outer_deadline_s,
                             double evaluation_window_s) {
  // The normal-mode cue would mislead in feel-check mode: after its
  // evaluation window NOTHING ends — an operator expecting a limp arm
  // could be surprised by a still-torqued one (review finding).
  const int n =
      feel ? std::snprintf(buf, size,
                           "RELEASED (t=%.2f s) — release the arm NOW; "
                           "FEEL-CHECK continues, TORQUE REMAINS ENABLED "
                           "until the outer deadline (%.0f s); press ENTER "
                           "again at each notch to log an EVENT MARK\n",
                           t, outer_deadline_s)
           : std::snprintf(buf, size,
                           "RELEASED (t=%.2f s) — release the arm NOW; "
                           "%.1f s evaluation window started\n",
                           t, evaluation_window_s);
  return n < 0 ? 0 : std::min(static_cast<std::size_t>(n), size - 1);
}

// The post-release EVENT MARK acknowledgement (both loops).
std::size_t formatEventMark(char* buf, std::size_t size, double t) {
  const int n = std::snprintf(buf, size, "EVENT MARK recorded (t=%.2f s)\n", t);
  return n < 0 ? 0 : std::min(static_cast<std::size_t>(n), size - 1);
}

constexpr double kDefaultEvaluationWindowS = 10.0;  // after the marker
constexpr double kMarkerDeadlineS = 8.0;             // after the mode switch
constexpr double kDurationMarginS = 2.0;
constexpr double kMinEvaluationWindowS = 5.0;
constexpr double kMaxEvaluationWindowS = 50.0;
constexpr double kMinFeelDurationS = 15.0;
// GLOBAL upper bound (reviewed): one feel joint per run needs no
// more, normal runs self-terminate at the selected window anyway, an
// unbounded torqued session with a healthy command stream never trips
// any watchdog, and a huge duration reaches the runner's
// floating-to-long cycle conversion (review findings).
constexpr double kMaxDurationS = 60.0;
// The APPROVED M-GC3 calibration vector (mirrors
// config/crane_x7_vendor_scale.toml and the log checker): feel mode
// requires exactly this — near-1 values are effectively the failed
// calibration, very low values under-support the arm.
// Per-cycle telemetry via the CycleObserver — invoked AFTER
// writeCommand, so the row carries this cycle's receipt (was the
// request accepted?) and the pre-write snapshot's latest-applied
// record, keeping the three events distinguishable (review finding:
// logging inside update() recorded a request before knowing whether
// it was ever accepted or applied). Also owns the release-marker
// detection and the marker-anchored termination. With a cue (--loop
// reply) the release waits for the cue's confirmation and every console
// line goes through the cue's non-blocking console; without one (the grid
// loop) the cue is printed and the release counts at once, as before.
struct FloatLogObserver : arm::CycleObserver {
  FloatLogObserver(rtctrl::util::AsyncWriter* log, ReleaseMarker* marker,
                   const hw::Config* config, bool feel,
                   double outer_deadline_s, double evaluation_window_s,
                   x7::ReleaseCue* cue = nullptr,
                   x7::CueConsole* console = nullptr)
      : log_(log), marker_(marker), config_(config), feel_(feel),
        outer_deadline_s_(outer_deadline_s),
        evaluation_window_s_(evaluation_window_s), cue_(cue),
        console_(console) {}

  bool observe(double t, const arm::JointState& state,
               const arm::CommandSnapshot& cmds,
               const arm::JointCommand& cmd,
               const arm::CommandReceipt& receipt) override {
    using CueState = x7::ReleaseCue::State;
    bool event_mark = false;
    const bool released_before = marker_->released;
    // A pending cue is confirmed (the release counts from this cycle on)
    // or fails; never in the cycle of the press itself.
    if (cue_ != nullptr && cue_->state() == CueState::kPending &&
        cue_->poll(t) == CueState::kConfirmed) {
      marker_->released = true;
      marker_->t_released = t;
    }
    if (pollReleaseKey()) {
      if (cue_ == nullptr) {
        if (!marker_->released) {
          marker_->released = true;
          marker_->t_released = t;
          char line[256];
          (void)formatReleaseCue(line, sizeof line, feel_, t,
                                 outer_deadline_s_, evaluation_window_s_);
          std::fputs(line, stdout);
        } else {
          // Post-release ENTER = operator event mark
          // (reviewer-directed instrumentation, back-drive exceptions):
          // the row's t timestamps the sensation so a felt notch can be
          // correlated offline with count-level current behavior.
          // Presses landing within one cycle merge into one mark.
          event_mark = true;
          char line[64];
          (void)formatEventMark(line, sizeof line, t);
          std::fputs(line, stdout);
        }
      } else if (released_before) {
        // The event mark, as above; its line is never waited for.
        event_mark = true;
        char line[64];
        const std::size_t n = formatEventMark(line, sizeof line, t);
        if (!console_->writeLine(line, n)) ++console_lines_dropped;
      } else if (!cue_->pressed()) {
        // The release marker: the cue is written (or fails) now, and the
        // release counts only once a later cycle confirms it.
        char line[256];
        const std::size_t n = formatReleaseCue(
            line, sizeof line, feel_, t, outer_deadline_s_,
            evaluation_window_s_);
        (void)cue_->press(t, line, n);
      }
      // Else ENTER while the cue is pending, or in the cycle that confirmed
      // it: consumed and ignored (an event mark must follow the release
      // row).
    }
    if (cue_ != nullptr && cue_->state() == CueState::kFailed &&
        !marker_->cue_failed) {
      // Fail closed while the operator still supports the arm: the
      // retraction now; the run ends after this cycle's row (released
      // still 0), and the verified shutdown follows.
      voidCue();
      marker_->cue_failed = true;
    }
    if (log_ != nullptr) {
      const auto& applied = cmds.applied;
      // Timing fields as in x7_track's log: the latest apply may
      // POSTDATE this row's feedback (the producer reads before it
      // writes), so the offset is signed; both are meaningful only
      // when applied_valid = 1.
      log_->appendf("%.4f,%.6f,%llu,%llu,%.6f,%d,%d,%llu,%.6f,%.6f,%d,%d", t,
                    state.t, static_cast<unsigned long long>(state.seq),
                    static_cast<unsigned long long>(receipt.submitted_seq),
                    receipt.submission_time, receipt.accepted ? 1 : 0,
                    applied.valid ? 1 : 0,
                    static_cast<unsigned long long>(applied.target_seq),
                    applied.valid ? applied.latest_time : 0.0,
                    applied.valid ? state.t - applied.latest_time : 0.0,
                    marker_->released ? 1 : 0, event_mark ? 1 : 0);
      for (int i = 0; i < model::kCanonicalDof; ++i) {
        // RAW goal/present current counts (reviewer-directed
        // instrumentation — a deliberate raw-unit exception in this
        // log only): the wire path converts SI amps with
        // dxl::ampsToCurrent (lround at the 2.69 mA LSB) and feedback
        // amps are count × LSB exactly, so reconverting the SI
        // telemetry through the SAME function reproduces the wire's
        // int16 (a 1-ulp round-trip on the applied record; an exact
        // half-count boundary is the only — measure-zero — exception).
        const double kt = rtctrl::dxl::torqueConstant(
            config_->joints[i].model_number);
        const int goal_cnt =
            applied.valid
                ? rtctrl::dxl::ampsToCurrent(applied.applied[i] / kt)
                : 0;
        const int present_cnt = rtctrl::dxl::ampsToCurrent(
            zVecElemNC(state.tau.get(), i) / kt);
        log_->appendf(
            ",%.6f,%.6f,%.4f,%.4f,%.4f,%d,%d,%d,%d",
            zVecElemNC(state.q.get(), i), zVecElemNC(state.dq.get(), i),
            zVecElemNC(state.tau.get(), i), zVecElemNC(cmd.tau.get(), i),
            applied.valid ? applied.applied[i] : 0.0,
            (applied.flags[i] & arm::kCmdClamped) ? 1 : 0,
            (applied.flags[i] & arm::kCmdGated) ? 1 : 0, goal_cnt, present_cnt);
      }
      log_->appendf("\n");
      // A dropped row or failed write latches in the writer and voids the
      // attempt after the run (main checks close()); the run itself goes
      // on, since aborting here would de-torque a released arm.
      if (log_->commitRow()) ++rows_logged;
    }
    // Marker-anchored termination (docs/records/history.md gravity calibration M-GC1):
    // the full evaluation window is always logged; a run past the
    // marker deadline without a marker is an aborted test. (The
    // enforced minimum duration guarantees these branches are always
    // reachable before the outer deadline.) Feel-check mode keeps the
    // marker deadline but runs to the OUTER deadline after the marker.
    // A failed release cue (reply) ends the run as a void attempt.
    if (marker_->cue_failed) return false;
    if (!feel_ && marker_->released &&
        t >= marker_->t_released + evaluation_window_s_) {
      marker_->window_complete = true;
      return false;
    }
    // The deadline is the ENTER press's: a cue pending past it (at most
    // the cue's bound) is confirmed or fails on its own.
    const bool pressed =
        marker_->released || (cue_ != nullptr && cue_->pressed());
    if (!pressed && t > kMarkerDeadlineS) {
      marker_->marker_timeout = true;
      return false;
    }
    return true;
  }

  // After the run (reply): a cue still pending is voided now, without
  // blocking, before the shutdown. Nothing for an idle, confirmed or
  // already voided cue, or without one.
  void endRun() {
    if (cue_ != nullptr) voidCue();
  }

  rtctrl::util::AsyncWriter* log_;  // rows are queued, never written here
  ReleaseMarker* marker_;
  const hw::Config* config_;  // per-joint model numbers for the counts
  bool feel_;
  double outer_deadline_s_;
  double evaluation_window_s_;
  x7::ReleaseCue* cue_;      // reply only: the confirmed release cue
  x7::CueConsole* console_;  // reply only: its non-blocking console
  std::uint64_t rows_logged = 0;  // rows the writer accepted
  // Reply only: lines the console refused (EVENT MARK acknowledgements and
  // a cue retraction); the rows keep their events.
  std::uint64_t console_lines_dropped = 0;

 private:
  // The retraction of a failed or still pending cue, once.
  void voidCue() {
    if (cue_voided_) return;
    if (cue_->state() != x7::ReleaseCue::State::kPending &&
        cue_->state() != x7::ReleaseCue::State::kFailed) {
      return;
    }
    cue_voided_ = true;
    cue_->retract();
    if (cue_->retracted() && !cue_->retractionWritten()) {
      ++console_lines_dropped;
    }
  }

  bool cue_voided_ = false;
};

// --loop reply (docs/hardware/near-1khz.md): every number of the
// reply-paced loop, in one place.
struct ReplyLoop {
  hw::CraneX7::Options session;     // the CraneX7's read path
  arm::ReplyPacedArm::Options arm;  // its stop rules and floor
  arm::SamplePolicy policy;         // the runner's limits
  // The log writer's queue (util::AsyncWriter::Options::capacity_bytes).
  std::size_t log_capacity_bytes = 0;
  // [s] The release cue's confirmation bound (x7::ReleaseCue).
  double release_cue_bound_s = 0.0;
};

ReplyLoop replyLoop() {
  ReplyLoop loop;
  hw::CraneX7::Options& s = loop.session;
  // The adapter's 1 ms receive tick paces the loop; the full-feedback
  // schedule counts this cycle.
  s.control_cycle_s = 0.001;
  // Current, velocity and position by one Fast Sync Read every cycle; the
  // full window (adding voltage and temperature) every 100 ms.
  s.feedback_read.motion_only = true;
  s.feedback_read.aux_interval_s = 0.1;
  s.feedback_read.instruction = rtctrl::dxl::GroupedRead::kFastSync;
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
  loop.arm = arm::ReplyPacedArm::Options{};
  loop.policy = arm::replyPaced1kHzPolicy();
  // The log queue. A row is about 0.5 kB (0.47 kB measured on the
  // emulator; about 0.6 kB with every field at its widest), so the default
  // 4 MiB queue would absorb only about 8 s of a stalled writer at
  // 1000 rows/s, where the 100 Hz log has about 30 s. A dropped row voids
  // the attempt, so the queue holds the whole longest session instead:
  // 48 MiB is 60 s at 1000 rows/s of rows up to 0.8 kB. The writer
  // reserves it twice (queue and batch); pages are touched only as far as
  // the queue ever fills (a few kB per 20 ms flush while the writer keeps
  // up).
  loop.log_capacity_bytes = std::size_t{48} << 20;
  // The release cue counts once the console has taken it (a pipe's reader
  // has read it; a terminal or file has accepted it whole). One not taken
  // within 50 ms of the ENTER press fails, and the run ends while the
  // operator still supports the arm. Far below a human reaction time, far
  // above a healthy terminal's or pipe reader's latency (well under 1 ms).
  loop.release_cue_bound_s = 0.05;
  return loop;
}

// The run's end as one word, for the log footer.
const char* runEndToken(arm::RunEnd end) {
  switch (end) {
    case arm::RunEnd::kCompleted: return "completed";
    case arm::RunEnd::kInvalidDuration: return "invalid_duration";
    case arm::RunEnd::kReadFailed: return "read_failed";
    case arm::RunEnd::kBackwardClock: return "backward_clock";
    case arm::RunEnd::kSequenceGap: return "sequence_gap";
    case arm::RunEnd::kSampleInterval: return "sample_interval";
    case arm::RunEnd::kCommandRejected: return "command_rejected";
    case arm::RunEnd::kObserverVeto: return "observer_veto";
    case arm::RunEnd::kStepFailed: return "step_failed";
    case arm::RunEnd::kCycleCap: return "cycle_cap";
  }
  return "unknown";
}

// Why the reply-paced arm stopped as one word, for the log footer
// (arm::describe for the console).
const char* stopToken(arm::ReplyPacedArm::Stop stop) {
  using Stop = arm::ReplyPacedArm::Stop;
  switch (stop) {
    case Stop::kNone: return "none";
    case Stop::kNotActive: return "not_active";
    case Stop::kQuiesced: return "quiesced";
    case Stop::kEscalated: return "escalated";
    case Stop::kDeadman: return "deadman";
    case Stop::kReadFailures: return "consecutive_read_failures";
    case Stop::kFeedbackGap: return "feedback_gap";
    case Stop::kLateFeedback: return "late_feedback";
    case Stop::kNoFeedback: return "no_feedback";
    case Stop::kNotCurrentMode: return "not_current_mode";
    case Stop::kStaleCommand: return "stale_command";
    case Stop::kWriteFailed: return "write_failed";
  }
  return "unknown";
}

// The header's reply-mode lines: the marker the checker keys on, then the
// loop's parameters as key=value (rt_* "none" when not given).
void appendReplyLoopHeader(rtctrl::util::AsyncWriter& log,
                           const ReplyLoop& loop,
                           const rtctrl::util::RealtimePolicy& realtime,
                           int baudrate) {
  const auto& s = loop.session;
  const auto seconds = [](std::chrono::nanoseconds d) {
    return std::chrono::duration<double>(d).count();
  };
  log.appendf("# loop: reply\n");
  log.appendf(
      "# reply_loop: nominal_period_s=%.9g min_period_s=%.9g "
      "max_read_failures=%d max_feedback_gap_s=%.9g max_seq_gap=%llu "
      "max_sample_interval_s=%.9g long_sample_interval_s=%.9g "
      "control_cycle_s=%.9g feedback=%s aux_interval_s=%.9g "
      "read_instruction=%s read_budget_s=%.9g read_guard_s=%.9g "
      "scheduling_allowance_s=%.9g transport_allowance_s=%.9g "
      "baudrate=%d log_capacity_bytes=%zu release_cue_bound_s=%.9g",
      loop.arm.nominal_period_s, loop.arm.min_period_s,
      loop.arm.max_read_failures, loop.arm.max_feedback_gap_s,
      static_cast<unsigned long long>(loop.policy.max_seq_gap),
      loop.policy.max_sample_interval, loop.policy.long_sample_interval,
      s.control_cycle_s, s.feedback_read.motion_only ? "motion" : "full",
      s.feedback_read.aux_interval_s,
      s.feedback_read.instruction == rtctrl::dxl::GroupedRead::kFastSync
          ? "fast_sync"
          : "sync",
      seconds(s.bounded_read.budget), seconds(s.bounded_read.guard),
      seconds(s.bounded_read.scheduling_allowance),
      seconds(s.bounded_read.transport_allowance), baudrate,
      loop.log_capacity_bytes, loop.release_cue_bound_s);
  if (realtime.priority > 0) {
    log.appendf(" rt_priority=%d", realtime.priority);
  } else {
    log.appendf(" rt_priority=none");
  }
  if (realtime.cpu >= 0) {
    log.appendf(" rt_cpu=%d\n", realtime.cpu);
  } else {
    log.appendf(" rt_cpu=none\n");
  }
}

// The footer of a reply-paced log, appended after the shutdown: the loop's
// counters (ReplyPacedArm::Stats) and why the arm stopped, then how the
// run and the release cue ended. Plain "# reply_paced: key=value ..."
// lines; every key appears once. cue_press_t_s is the ENTER press's run
// time ("none" without one); cue_retracted says a retraction line was
// attempted after a cue that had (at least partly) reached the console.
bool appendReplyFooter(rtctrl::util::AsyncWriter& log,
                       const arm::ReplyPacedArm::Stats& s,
                       arm::ReplyPacedArm::Stop stop,
                       const arm::RunReport& report,
                       const ReleaseMarker& marker,
                       const FloatLogObserver& observer,
                       const x7::ReleaseCue& cue) {
  const auto u = [](std::uint64_t v) {
    return static_cast<unsigned long long>(v);
  };
  log.appendf(
      "# reply_paced: cycles=%llu full_reads=%llu read_failures=%llu "
      "max_consecutive_read_failures=%llu write_failures=%llu "
      "stale_feedback_refusals=%llu floor_waits=%llu "
      "first_feedback_time_s=%.6f last_feedback_time_s=%.6f "
      "max_feedback_interval_s=%.9f intervals_over_1_5_periods=%llu "
      "intervals_over_5_periods=%llu reply_to_write_count=%llu "
      "mean_reply_to_write_s=%.9f max_reply_to_write_s=%.9f "
      "max_write_to_read_s=%.9f stop=%s late_feedback_refusals=%llu "
      "first_feedback_delay_s=%.9f\n",
      u(s.cycles), u(s.full_reads), u(s.read_failures),
      u(s.max_consecutive_read_failures), u(s.write_failures),
      u(s.stale_feedback_refusals), u(s.floor_waits),
      s.first_feedback_time_s, s.last_feedback_time_s,
      s.max_feedback_interval_s, u(s.intervals_over_1_5_periods),
      u(s.intervals_over_5_periods), u(s.reply_to_write_count),
      s.meanReplyToWriteS(), s.max_reply_to_write_s, s.max_write_to_read_s,
      stopToken(stop), u(s.late_feedback_refusals),
      s.first_feedback_delay_s);
  char press[32] = "none";
  if (cue.pressed()) {
    std::snprintf(press, sizeof press, "%.6f", cue.pressTime());
  }
  log.appendf(
      "# reply_paced: end=%s end_cycle=%ld long_intervals=%llu "
      "max_interval_s=%.9f duplicates=%llu rows=%llu released=%d "
      "window_complete=%d marker_timeout=%d cue_failed=%d "
      "cue_retracted=%d console_lines_dropped=%llu cue_press_t_s=%s\n",
      runEndToken(report.end), report.cycle, u(report.long_intervals),
      report.max_interval, u(report.duplicates), u(observer.rows_logged),
      marker.released ? 1 : 0, marker.window_complete ? 1 : 0,
      marker.marker_timeout ? 1 : 0, marker.cue_failed ? 1 : 0,
      cue.retracted() ? 1 : 0, u(observer.console_lines_dropped), press);
  return log.commitRow();
}

// The end-of-run loop summary on the console (reply mode).
void printReplySummary(const arm::ReplyPacedArm::Stats& s,
                       arm::ReplyPacedArm::Stop stop,
                       const arm::RunReport& report,
                       const arm::SamplePolicy& policy) {
  const auto u = [](std::uint64_t v) {
    return static_cast<unsigned long long>(v);
  };
  const double span = s.last_feedback_time_s - s.first_feedback_time_s;
  const double rate =
      s.cycles > 1 && span > 0.0 ? static_cast<double>(s.cycles - 1) / span
                                 : 0.0;
  std::printf("reply-paced loop: %llu cycles, mean %.2f Hz over %.3f s of "
              "feedback stamps\n",
              u(s.cycles), rate, span);
  std::printf("  feedback intervals: %llu over 1.5 ms, %llu over 5 ms, "
              "largest %.3f ms; runner: %llu over %.0f ms, largest "
              "accepted %.3f ms\n",
              u(s.intervals_over_1_5_periods), u(s.intervals_over_5_periods),
              1e3 * s.max_feedback_interval_s, u(report.long_intervals),
              1e3 * policy.long_sample_interval, 1e3 * report.max_interval);
  std::printf("  read failures %llu (longest run %llu), write failures "
              "%llu, stale-feedback refusals %llu, floor waits %llu\n",
              u(s.read_failures), u(s.max_consecutive_read_failures),
              u(s.write_failures), u(s.stale_feedback_refusals),
              u(s.floor_waits));
  std::printf("  reply to write: mean %.3f ms, max %.3f ms; write to next "
              "read: max %.3f ms\n",
              1e3 * s.meanReplyToWriteS(), 1e3 * s.max_reply_to_write_s,
              1e3 * s.max_write_to_read_s);
  if (stop != arm::ReplyPacedArm::Stop::kNone) {
    std::printf("  the arm stopped the loop: %s\n", arm::describe(stop));
  }
}

// The operator's instructions before the run (both loops; the same text).
void printOperatorInstructions(bool feel, bool demonstration,
                               double duration_s,
                               double evaluation_window_s) {
  if (feel) {
    std::printf("FEEL-CHECK session (outer deadline %.0f s) — press "
                "ENTER while still supporting (deadline %.0f s), "
                "release on the cue, then back-drive each joint; the "
                "run lasts until the deadline. After release, press "
                "ENTER again at each notch — every press is logged "
                "as a timestamped EVENT MARK\n",
                duration_s, kMarkerDeadlineS);
  } else {
    std::printf("floating%s (outer deadline %.0f s) — press ENTER "
                "while still supporting to mark release (deadline "
                "%.0f s), then release on the cue; the run ends "
                "%.1f s after the marker\n",
                demonstration ? " DEMONSTRATION" : "", duration_s,
                kMarkerDeadlineS, evaluation_window_s);
  }
}

// fopen only — BEFORE any bus contact, so a bad path fails without
// ever torquing the arm. EXCLUSIVE creation ("x"): an existing file
// is refused, never truncated — the unique-filename-per-attempt rule
// is enforced, not advisory (review finding: the stated un-parking
// condition was not enforced). The headers need the loaded config
// (the scales), so they are written separately once it exists.
std::FILE* openFloatLogFile(const std::string& path) {
  return std::fopen(path.c_str(), "wx");
}

// reply (--loop reply only) adds the reply-mode lines after run_mode; null
// leaves the grid header exactly as it was.
void writeFloatLogHeader(rtctrl::util::AsyncWriter& log,
                         const hw::Config& config, bool feel,
                         bool demonstration, double duration_s,
                         double evaluation_window_s, const ReplyLoop* reply,
                         const rtctrl::util::RealtimePolicy& realtime) {
  // The log self-classifies: feel-check and non-default demonstration
  // windows must never be readable as acceptance evidence. The requested
  // duration and evaluation window let the checker prove that the selected
  // timing contract completed (review finding: without duration provenance
  // a truncated feel session passed validation).
  const char* run_mode =
      feel ? "feel-check" : (demonstration ? "demonstration" : "acceptance");
  log.appendf("# run_mode: %s\n", run_mode);
  // A reply-paced log is never M-GC3 evidence (defined at 100 Hz): the
  // checker refuses "# loop: reply" in every mode but --reply.
  if (reply != nullptr) {
    appendReplyLoopHeader(log, *reply, realtime, config.baudrate);
  }
  log.appendf("# duration_s: %.1f\n", duration_s);
  if (!feel) {
    log.appendf("# evaluation_window_s: %.17g\n", evaluation_window_s);
  }
  log.appendf(
      "# events per row: FEEDBACK (feedback_time/feedback_seq, "
      "q, dqservo, tau_meas) | THIS CYCLE'S REQUEST "
      "(submitted_seq/submission_time/accepted, tau_request — "
      "applied LATER) | LATEST APPLIED in the coherent "
      "snapshot (applied_valid/applied_seq/latest_apply_time, "
      "tau_applied, clamped/gated). feedback_minus_latest_apply "
      "is SIGNED: the producer reads before it writes, so the "
      "latest apply may post-date this row's feedback; applied "
      "fields are meaningful only when applied_valid=1. "
      "released flips to 1 at the operator's marker, which "
      "PRECEDES the physical release. operator_event marks a "
      "post-release ENTER press on its row (the row's t is "
      "the operator's event timestamp). goal_cnt/present_cnt "
      "are RAW servo current counts (goal from the LATEST "
      "APPLIED record, 0 while applied_valid=0; present from "
      "this row's feedback), reconstructed through the "
      "wire's own conversion at the 2.69 mA LSB.\n");
  log.appendf("# command_torque_scale:");
  for (const auto& joint : config.joints) {
    log.appendf(" %.6f", joint.command_torque_scale);
  }
  log.appendf("\n");
  log.appendf(
      "t,feedback_time,feedback_seq,submitted_seq,"
      "submission_time,accepted,applied_valid,applied_seq,"
      "latest_apply_time,feedback_minus_latest_apply,"
      "released,operator_event");
  for (int i = 0; i < model::kCanonicalDof; ++i) {
    log.appendf(
        ",q%d,dqservo%d,tau_meas%d,tau_request%d,tau_applied%d,"
        "clamped%d,gated%d,goal_cnt%d,present_cnt%d",
        i, i, i, i, i, i, i, i, i);
  }
  log.appendf("\n");
  (void)log.commitRow();  // the header block as one queued row
}

}  // namespace

int main(int argc, char* argv[]) {
  const auto cli = x7::parseCli(argc, argv);
  if (!cli.ok) return 1;
  double duration_s = 30.0;
  double evaluation_window_s = kDefaultEvaluationWindowS;
  bool duration_given = false;
  bool evaluation_window_given = false;
  bool feel_mode = false;
  std::string log_path;
  std::string evaluation_window_token;
  bool reply = false;  // --loop reply
  rtctrl::util::RealtimePolicy realtime;
  bool realtime_given = false;
  const auto& rest = cli.rest;
  for (std::size_t i = 0; i < rest.size(); ++i) {
    if (std::strcmp(rest[i], "--feel") == 0) {
      feel_mode = true;
    } else if (std::strcmp(rest[i], "--loop") == 0) {
      // As --log: a flag-looking next token is a missing value.
      if (i + 1 >= rest.size() ||
          std::strncmp(rest[i + 1], "--", 2) == 0) {
        std::fprintf(stderr, "--loop requires a value (grid or reply)\n");
        return 1;
      }
      const std::string loop = rest[++i];
      if (loop != "grid" && loop != "reply") {
        std::fprintf(stderr, "--loop must be grid or reply, not %s\n",
                     loop.c_str());
        return 1;
      }
      reply = loop == "reply";
    } else if (std::strcmp(rest[i], "--rt-priority") == 0 ||
               std::strcmp(rest[i], "--rt-cpu") == 0) {
      const bool priority = std::strcmp(rest[i], "--rt-priority") == 0;
      long value = 0;
      // A negative cpu is a value here, not a flag: parsed strictly.
      if (i + 1 >= rest.size() ||
          std::strncmp(rest[i + 1], "--", 2) == 0) {
        std::fprintf(stderr, "%s requires a value\n", rest[i]);
        return 1;
      }
      if (!x7::parseStrictLong(rest[i + 1], &value) || value < -1000 ||
          value > 100000) {
        std::fprintf(stderr, "%s: not a valid integer: %s\n", rest[i],
                     rest[i + 1]);
        return 1;
      }
      ++i;
      (priority ? realtime.priority : realtime.cpu) =
          static_cast<int>(value);
      realtime_given = true;
    } else if (std::strcmp(rest[i], "--log") == 0) {
      // A flag-looking next token is a MISSING value, not a filename —
      // otherwise "--log --bogus" silently creates ./--bogus and
      // proceeds toward the hardware session (review finding). A
      // genuinely flag-like filename can be written as ./--name.
      if (i + 1 >= rest.size() ||
          std::strncmp(rest[i + 1], "--", 2) == 0) {
        std::fprintf(stderr, "--log requires a value\n");
        return 1;
      }
      log_path = rest[++i];
    } else if (std::strcmp(rest[i], "--evaluation-time") == 0) {
      if (i + 1 >= rest.size() ||
          std::strncmp(rest[i + 1], "--", 2) == 0) {
        std::fprintf(stderr, "--evaluation-time requires a value\n");
        return 1;
      }
      evaluation_window_token = rest[++i];
      if (!x7::parseStrictDouble(evaluation_window_token.c_str(),
                                 &evaluation_window_s)) {
        std::fprintf(stderr, "invalid evaluation time: %s\n", rest[i]);
        return 1;
      }
      evaluation_window_given = true;
    } else if (rest[i][0] == '-' && rest[i][1] == '-') {
      std::fprintf(stderr, "unknown argument: %s\n", rest[i]);
      return 1;
    } else if (duration_given) {
      std::fprintf(stderr, "usage: x7_float [--config path] [--port dev] "
                           "[--log out.csv] [--evaluation-time seconds] "
                           "[--feel] [--loop grid|reply [--rt-priority N "
                           "--rt-cpu C]] [seconds]\n");
      return 1;
    } else if (!x7::parseStrictDouble(rest[i], &duration_s)) {
      std::fprintf(stderr, "invalid duration: %s\n", rest[i]);
      return 1;
    } else {
      duration_given = true;
    }
  }

  if (evaluation_window_s < kMinEvaluationWindowS ||
      evaluation_window_s > kMaxEvaluationWindowS) {
    std::fprintf(stderr,
                 "evaluation time %s s is outside the reviewed "
                 "[%.0f, %.0f] s range\n",
                 evaluation_window_token.c_str(), kMinEvaluationWindowS,
                 kMaxEvaluationWindowS);
    return 1;
  }
  if (feel_mode && evaluation_window_given) {
    std::fprintf(stderr,
                 "--evaluation-time is not used with --feel; set the "
                 "feel session duration instead\n");
    return 1;
  }
  const bool demonstration_mode =
      !feel_mode && evaluation_window_s != kDefaultEvaluationWindowS;

  // Normal mode needs room for the marker deadline plus the selected
  // evaluation window and margin. The margin guarantees that the outer
  // deadline cannot truncate a window whose marker lands at the deadline's
  // edge. Feel mode runs to its outer deadline and retains its reviewed
  // 15 s minimum. Rejected BEFORE bus contact.
  const double min_duration_s =
      feel_mode ? kMinFeelDurationS
                : kMarkerDeadlineS + evaluation_window_s +
                      kDurationMarginS;
  if (duration_s < min_duration_s) {
    if (feel_mode) {
      std::fprintf(stderr,
                   "duration %.1f s is shorter than the reviewed feel "
                   "session minimum (%.1f s)\n",
                   duration_s, min_duration_s);
    } else {
      std::fprintf(stderr,
                   "duration %.1f s is shorter than the marker deadline "
                   "+ evaluation window + margin (%.1f s minimum) — "
                   "the marker-anchored protocol requires at least "
                   "that\n",
                   duration_s, min_duration_s);
    }
    return 1;
  }
  if (duration_s > kMaxDurationS) {
    std::fprintf(stderr,
                 "duration %.0f s exceeds the reviewed %.0f s bound — "
                 "normal runs end at the selected evaluation time, one "
                 "feel joint per run needs no more, and a torqued "
                 "session with a healthy command stream never trips a "
                 "watchdog\n",
                 duration_s, kMaxDurationS);
    return 1;
  }
  // The real-time policy is the reply-paced loop's (its thread does the
  // bus IO); the grid loop's background thread has none. Checked here,
  // before any bus contact; applied after the log writer starts (below).
  if (realtime_given && !reply) {
    std::fprintf(stderr, "--rt-priority and --rt-cpu apply to --loop "
                         "reply only\n");
    return 1;
  }
  if (realtime_given) {
    realtime.fine_timer_slack = true;  // as the bus timing probe ran
    const std::string why = rtctrl::util::validateRealtimePolicy(realtime);
    if (!why.empty()) {
      std::fprintf(stderr, "%s\n", why.c_str());
      return 1;
    }
  }
  const ReplyLoop loop = replyLoop();
  // Reply mode: the console the control thread writes the release cue on,
  // never blocking (common/operator_cue.hpp). Set up before any bus
  // contact; a standard output it cannot write that way, or whose reader
  // it cannot observe, refuses the run here.
  x7::CueConsole console;
  if (reply) {
    std::string why;
    if (!console.open(STDOUT_FILENO, &why)) {
      std::fprintf(stderr,
                   "--loop reply writes the release cue without ever "
                   "blocking and refuses this standard output: %s\n",
                   why.c_str());
      return 1;
    }
  }

  // Declared outside the try so every exit path drains the queue.
  std::unique_ptr<rtctrl::util::AsyncWriter> log;
  try {
    // EVERY session requires the approved vendor vector BEFORE any
    // bus contact (un-parking decision 2026-07-31): default-scale
    // adoption was DECLINED, so the repo default config remains the
    // known-failed all-1.0 float configuration — an un-parked
    // x7_float must not be runnable against it by accident. (The
    // gate began as feel-only — a review finding on torque held to
    // the outer deadline — and is now mode-independent.)
    {
      const auto probe = hw::Config::load(cli.config_path);
      // Not merely "< 1.0" (review finding: 0.999 is effectively the
      // failed calibration, and 0.5 would under-support): the APPROVED
      // vendor vector, within a fixed tolerance.
      if (const auto mismatch = x7::gravity::calibrationMismatch(probe)) {
        const auto& joint = probe.joints[mismatch->joint];
        std::fprintf(stderr,
                     "x7_float requires the APPROVED vendor "
                     "calibration (%.6f for this servo model); "
                     "joint '%s' carries %.6f — use "
                     "config/crane_x7_vendor_scale.toml\n",
                     mismatch->expected, joint.name.c_str(),
                     mismatch->actual);
        return 1;
      }
    }
    // The log is REQUIRED and opened BEFORE any bus contact
    // (un-parking condition, review finding: "unique --log per
    // attempt" was stated but not enforced): an unlogged hardware
    // attempt and an accidental overwrite are both refused here.
    if (log_path.empty()) {
      std::fprintf(stderr,
                   "--log is REQUIRED: every x7_float attempt records "
                   "telemetry under a unique filename\n");
      return 1;
    }
    std::FILE* log_file = openFloatLogFile(log_path);
    if (log_file == nullptr) {
      if (errno == EEXIST) {
        std::fprintf(stderr,
                     "log file %s already exists — never overwritten; "
                     "use a unique --log filename per attempt\n",
                     log_path.c_str());
      } else {
        std::fprintf(stderr, "cannot open log file %s\n",
                     log_path.c_str());
      }
      return 1;
    }
    if (reply) {
      // 1000 rows/s (see replyLoop): the queue holds the whole session.
      rtctrl::util::AsyncWriter::Options log_options;
      log_options.capacity_bytes = loop.log_capacity_bytes;
      log = std::make_unique<rtctrl::util::AsyncWriter>(
          log_file, rtctrl::util::AsyncWriter::AdoptStream{}, log_options);
    } else {
      log = std::make_unique<rtctrl::util::AsyncWriter>(
          log_file, rtctrl::util::AsyncWriter::AdoptStream{});
    }
    if (reply) {
      // THREADS: the log's writer thread exists from here on, and it is
      // the only other thread of this process in reply mode (dxl::Port and
      // CraneX7 start none without the background cycle, which this loop
      // never starts). It was created under the normal policy and keeps
      // it. Only now may this thread take the real-time policy: a thread
      // created after it would inherit SCHED_FIFO and the CPU pin and
      // starve behind the busy-polling control loop (dropped log rows).
      // Applied before any bus contact, so a refusal never reaches the arm.
      if (!realtime.isDefault()) {
        std::string why;
        if (!rtctrl::util::applyRealtimePolicy(realtime, &why)) {
          std::fprintf(stderr, "real-time policy refused: %s\n",
                       why.c_str());
          return 1;
        }
        std::printf("control thread: %s\n",
                    rtctrl::util::describeRealtimeState(
                        rtctrl::util::currentRealtimeState())
                        .c_str());
      }
      if (realtime.priority == 0) {
        std::printf("WARNING: --loop reply without --rt-priority runs "
                    "under normal scheduling: its timing is not "
                    "representative of the arm's loop\n");
      }
    }
    // POSITION-mode session: activation holds the arm (goals snap to
    // the present posture) — no free-fall instant. The switch to
    // current mode below carries the calibrated gravity preload.
    // Reply mode arms the bounded Fast Sync Read at that activation.
    auto session = x7::openSession(
        cli, /*operating_mode_override=*/3, {},
        reply ? loop.session : hw::CraneX7::Options{});
    if (log != nullptr) {
      writeFloatLogHeader(*log, session.config, feel_mode,
                          demonstration_mode, duration_s,
                          evaluation_window_s, reply ? &loop : nullptr,
                          realtime);
    }
    if (reply) {
      std::printf("loop: reply-paced (no host timer, nominal %.1f ms); "
                  "bounded Fast Sync Read (budget %.0f ms, guard %.0f "
                  "ms), motion-only with the full window every %.0f ms\n",
                  1e3 * loop.arm.nominal_period_s,
                  1e3 * std::chrono::duration<double>(
                            loop.session.bounded_read.budget)
                            .count(),
                  1e3 * std::chrono::duration<double>(
                            loop.session.bounded_read.guard)
                            .count(),
                  1e3 * loop.session.feedback_read.aux_interval_s);
    }
    std::printf("command_torque_scale:");
    for (const auto& joint : session.config.joints) {
      std::printf(" %.6f", joint.command_torque_scale);
    }
    std::printf("\n");

    model::ChainModel chain("models/crane_x7/crane_x7.ztk");
    model::JointMap map(chain);

    if (!session.arm->activate()) {
      std::fprintf(stderr, "position activation failed: %s\n",
                   session.arm->lastError().c_str());
      return 1;
    }
    x7::ShutdownGuard shutdown{*session.arm};

    // Held posture — the preload's evaluation point.
    const auto fb = session.arm->lastFeedback();
    if (static_cast<int>(fb.size()) != model::kCanonicalDof) {
      std::fprintf(stderr, "held-posture read failed — aborting\n");
      shutdown.run();
      return 1;
    }
    // Refuse a float from inside the soft-limit margin band, as
    // x7_track does: the current gate would cut the gravity support in
    // one whole direction there.
    if (const auto violation = x7::gravity::startLimitViolation(
            fb, session.arm->softLimitLo(), session.arm->softLimitHi())) {
      std::fprintf(stderr,
                   "joint %zu is at %.3f rad, within its soft-limit "
                   "margin band [%.3f, %.3f] — reposition mid-range "
                   "and rerun\n",
                   violation->joint, violation->position, violation->lower,
                   violation->upper);
      shutdown.run();
      return 1;
    }

    // Calibrated gravity preload from the HELD posture, through THE
    // shared torque boundary (scale applied exactly once).
    const auto preload = x7::gravity::gravityPreload(
        session.config, chain, map, fb);
    // ORDER AROUND TORQUE in reply mode: no background thread retransmits
    // the preload after the switch, and the servos' Bus Watchdog (100 ms)
    // stops them once no instruction packet arrives. So the arm (no bus
    // access until its first read), the controller and the observer are
    // built and the operator is told BEFORE the switch. Between the
    // switch's return and the first read there is only the arm's
    // activation (no bus traffic) and the runner's setup: no output, no
    // file I/O. The grid loop keeps its order: its thread starts
    // retransmitting the preload at once.
    ReleaseMarker marker;
    std::optional<arm::ReplyPacedArm> reply_arm;
    std::optional<arm::GravityComp> reply_controller;
    std::optional<x7::ReleaseCue> reply_cue;
    std::optional<FloatLogObserver> reply_observer;
    if (reply) {
      reply_arm.emplace(*session.arm, loop.arm);
      reply_controller.emplace(chain, map);
      reply_cue.emplace(console, loop.release_cue_bound_s);
      reply_observer.emplace(log.get(), &marker, &session.config, feel_mode,
                             duration_s, evaluation_window_s, &*reply_cue,
                             &console);
      printOperatorInstructions(feel_mode, demonstration_mode, duration_s,
                                evaluation_window_s);
      std::printf("reply loop: the release counts only once the console "
                  "has taken the RELEASED cue; if it cannot within %.0f ms "
                  "of ENTER, the run ends and the arm goes limp: keep "
                  "supporting the arm until the cue appears\n",
                  1e3 * loop.release_cue_bound_s);
    }
    std::printf("switching to current mode in place (calibrated gravity "
                "preload armed)...\n");
    // Reply mode: everything stdio holds goes out now, before the switch.
    // The cue is written past stdio, and must never overtake buffered text
    // (stdout to a pipe or file is fully buffered); nothing is printed
    // between the switch and the first cycle.
    if (reply) std::fflush(stdout);
    if (!session.arm->switchToCurrentModeWithPreload(preload)) {
      std::fprintf(stderr, "mode switch failed: %s\n",
                   session.arm->lastError().c_str());
      // Two distinct hardware states: a PRE-sequence refusal (state
      // read, clipped/gated preload) leaves the arm ACTIVE and HELD in
      // position mode — deactivate and verify; a mid-sequence failure
      // has already best-effort released it, but that release may be
      // unconfirmed (its error says).
      if (session.arm->activated()) {
        // "deactivated" only when the verified shutdown actually
        // SUCCEEDED — a false reassurance after a SHUTDOWN FAULT
        // could send the operator toward a still-torqued arm (review
        // finding); on failure the guard has already reported the
        // fault and silenced the bus.
        if (shutdown.run()) {
          std::fprintf(stderr, "the switch was refused before any "
                               "torque-off; the arm has been "
                               "deactivated\n");
        }
      } else if (shutdown.run()) {
        // The verified shutdown repeats every stop write and checks it
        // (review finding: "released the arm" was printed even when a
        // torque-off write of the switch's own release had failed).
        std::fprintf(stderr, "the switch failed mid-sequence; the verified "
                             "shutdown then confirmed the arm limp (zero "
                             "current and torque off on every servo) — "
                             "check it before rerunning\n");
      } else {
        // The guard has printed the SHUTDOWN FAULT instructions and
        // silenced the bus.
        std::fprintf(stderr, "the switch failed mid-sequence and the arm's "
                             "state is NOT confirmed: treat it as possibly "
                             "torqued (see the SHUTDOWN FAULT above)\n");
      }
      return 1;
    }
    for (auto& joint : session.config.joints) joint.operating_mode = 0;

    arm::RunReport report;
    bool ran = false;
    x7::ArmEndState arm_end;
    arm::ReplyPacedArm::Stats loop_stats;
    arm::ReplyPacedArm::Stop loop_stop = arm::ReplyPacedArm::Stop::kNone;
    bool clean = false;
    if (reply) {
      // Already active: begins the inline cycles, with no bus traffic.
      if (!reply_arm->activate()) {
        std::fprintf(stderr, "reply-paced loop start failed: %s\n",
                     session.arm->lastError().c_str());
        shutdown.run();
        return 1;
      }
      ran = arm::run(*reply_arm, *reply_controller, duration_s,
                     &*reply_observer, &report, loop.policy);
      // A cue the run left pending is retracted now: one non-blocking
      // write, before the shutdown (the observer voided a failed one).
      reply_observer->endRun();
      arm_end = x7::captureArmEnd(*session.arm);
      loop_stats = reply_arm->stats();
      loop_stop = reply_arm->stop();
      clean = shutdown.run();
      // The outcome, after the release: queued in memory like the rows.
      if (log != nullptr) {
        (void)appendReplyFooter(*log, loop_stats, loop_stop, report, marker,
                                *reply_observer, *reply_cue);
      }
    } else {
      arm::RealArm robot(*session.arm);
      if (!robot.activate()) {  // already active: starts the thread,
                                // which retransmits the preload
        std::fprintf(stderr, "thread start failed: %s\n",
                     session.arm->lastError().c_str());
        shutdown.run();
        return 1;
      }
      ReportingGravityComp controller(chain, map);
      FloatLogObserver observer(log.get(), &marker, &session.config,
                                feel_mode, duration_s, evaluation_window_s);
      printOperatorInstructions(feel_mode, demonstration_mode, duration_s,
                                evaluation_window_s);
      ran = arm::run(robot, controller, duration_s, &observer, &report);
      arm_end = x7::captureArmEnd(*session.arm);
      clean = shutdown.run();
    }
    // Drains the queued rows: file I/O only after the arm is released.
    const bool log_ok = log == nullptr || log->close();
    // Verdict. Acceptance: ONLY a completed evaluation window is
    // success (review finding: a ran-based form could print "done"
    // after a marker whose window the outer deadline truncated).
    // Feel-check: success is the marker followed by the session
    // reaching its outer deadline. Marker timeout and runner failure
    // abort in both modes.
    const bool success_pending =
        feel_mode ? (ran && marker.released && !marker.marker_timeout)
                  : marker.window_complete;
    // Any attempt that did not succeed says why the run ended. A
    // completed window also ends the run through the observer, so the
    // runner's result alone cannot decide this. The reply loop has no
    // background CycleStats; its own summary follows in every case.
    if (!success_pending) {
      if (reply) {
        x7::printRunEndReason(report, arm_end);
      } else {
        x7::printRunEnd(report, arm_end);
      }
    }
    if (reply) {
      // Ordinary stdio output again, now that the arm has been released.
      printReplySummary(loop_stats, loop_stop, report, loop.policy);
      if (reply_cue->state() == x7::ReleaseCue::State::kFailed) {
        const char* retraction = "";
        if (reply_cue->retracted()) {
          retraction = reply_cue->retractionWritten()
                           ? "; a RELEASE CUE VOID line followed the cue"
                           : "; the RELEASE CUE VOID line was refused too";
        }
        std::printf("RELEASE CUE %s (ENTER at t=%.3f s, bound %.0f ms): %s; "
                    "the release was never counted%s\n",
                    marker.cue_failed ? "FAILED" : "VOID",
                    reply_cue->pressTime(), 1e3 * reply_cue->bound(),
                    reply_cue->describeFailure(), retraction);
      }
    }
    if (!clean) {
      std::printf("SHUTDOWN FAULT (run %s)\n",
                  success_pending ? "done" : "ABORTED");
      return 1;
    }
    if (!log_ok) {
      std::printf("LOG INCOMPLETE: writing %s failed — the telemetry of "
                  "this attempt is not complete (void attempt)\n",
                  log_path.c_str());
      return 1;
    }
    if (marker.marker_timeout) {
      std::printf("NO release marker within %.0f s — aborted test "
                  "(void attempt, arm deactivated)\n",
                  kMarkerDeadlineS);
      return 1;
    }
    if (marker.cue_failed) {
      std::printf("release cue NOT confirmed — the run ended before the "
                  "release counted: aborted test (void attempt, arm "
                  "deactivated)\n");
      return 1;
    }
    if (feel_mode) {
      if (success_pending) {
        std::printf("feel-check session complete (marker at %.2f s; "
                    "NOT acceptance evidence) — done\n",
                    marker.t_released);
        return 0;
      }
      std::printf("ABORTED\n");
      return 1;
    }
    if (marker.window_complete) {
      if (demonstration_mode) {
        std::printf("demonstration window complete (marker at %.2f s; "
                    "NOT acceptance evidence) — done\n",
                    marker.t_released);
      } else {
        std::printf("evaluation window complete (marker at %.2f s) — "
                    "done\n",
                    marker.t_released);
      }
      return 0;
    }
    if (marker.released) {
      std::printf("evaluation window INCOMPLETE (marker at %.2f s, "
                  "run ended before marker + %.1f s) — aborted "
                  "attempt\n",
                  marker.t_released, evaluation_window_s);
      return 1;
    }
    std::printf("ABORTED\n");
    return 1;
  } catch (const std::exception& e) {
    std::fprintf(stderr, "error: %s\n", e.what());
    return 1;
  }
}
