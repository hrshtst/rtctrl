// Gravity-compensation DEMONSTRATION with customizable effective
// torque constants: the arm floats — held against gravity, freely
// back-drivable by hand — while the console compares measured torque
// (current x kt_effective) against the rkChainID_G command each
// second. The SIMPLIFIED sibling of x7_float, which remains the M-GC3
// acceptance instrument: no marker protocol, no evaluation windows,
// no feel mode. This app's log self-labels "demonstration" and is
// NEVER acceptance evidence.
//
// Torque-constant customization (--kt-xm430 / --kt-xm540, [Nm/A]):
// mapped onto command_torque_scale = kt_nominal / kt_effective, so
// every command still flows through THE one calibrated
// torque->current boundary (hw::commandCurrentFromTorque; see
// gravity_demo_common.hpp) and the reviewed config bound [0.5, 1.0]
// binds unchanged — in kt terms [kt_nominal, 2 x kt_nominal]. The
// DEFAULTS are the vendor-empirical constants (2.20 / 3.60 Nm/A):
// a flagless run reproduces exactly the approved vendor calibration.
// Any DEVIATING constant additionally requires the unmistakable
// --experimental-calibration opt-in (reviewer directive: the config
// bound is an ELECTRICAL bound, not a validated float envelope —
// scale 1.0 inside it is the known-failed float configuration),
// warns in BOTH directions — below vendor commands HOTTER currents
// (the 2026-07-29 over-compensation incident class), above vendor
// UNDER-supports (the arm sinks) — and the log self-labels the
// calibration EXPERIMENTAL.
//
// SAFETY: current mode on real hardware — keep the power cutoff in
// reach (docs/hardware/bringup.md). Startup is the pose-first
// placement pattern proven by x7_float: activate in POSITION mode
// (servo-held, no free-fall instant), refuse a start inside the
// soft-limit margin band, then switch to current mode in place with
// the scale-calibrated gravity currents preloaded, so support flows
// from the first torque-on instant. --log is REQUIRED and created
// EXCLUSIVELY (unique filename per attempt; raw CSVs stay gitignored
// at the repo root and belong in the private archive per
// docs/records/data-archive.md).
//
// Usage: x7_gravity_demo [--config path] [--port dev] --log out.csv
//                        [--kt-xm430 Nm_per_A] [--kt-xm540 Nm_per_A]
//                        [--experimental-calibration] [seconds]
//   seconds: session length, default 20, bounded to (0, 60] (the
//   reviewed global bound). Press ENTER at any time to end the
//   session early through the verified shutdown.

#include <fcntl.h>
#include <unistd.h>

#include <cerrno>
#include <cstdio>
#include <cstring>
#include <memory>
#include <string>
#include <utility>
#include <vector>

#include "gravity/gravity_demo_common.hpp"
#include "rtctrl/arm/gravity_comp.hpp"
#include "rtctrl/arm/real_arm.hpp"
#include "rtctrl/arm/runner.hpp"
#include "rtctrl/dxl/conversions.hpp"
#include "rtctrl/hw/command_current.hpp"
#include "rtctrl/model/chain_model.hpp"
#include "rtctrl/model/joint_map.hpp"
#include "rtctrl/model/zvector.hpp"
#include "rtctrl/util/async_writer.hpp"
#include "common/x7_common.hpp"

namespace arm = rtctrl::arm;
namespace hw = rtctrl::hw;
namespace model = rtctrl::model;

namespace {

constexpr double kDefaultDurationS = 20.0;
// The reviewed GLOBAL upper bound shared with x7_float: a torqued
// session with a healthy command stream never trips a watchdog, and a
// huge duration would reach the runner's floating-to-long cycle
// conversion (review findings there).
constexpr double kMaxDurationS = 60.0;
// Approved-vendor equality is judged in the scale domain within
// x7_float's own gate tolerance.
constexpr double kVendorScaleTol = 1e-6;

// Nonblocking check for the stop key (ENTER). Only actual bytes
// count — EOF on a piped stdin must never read as a keypress.
bool pollStopKey() {
  static bool configured = false;
  if (!configured) {
    const int flags = fcntl(STDIN_FILENO, F_GETFL, 0);
    if (flags >= 0) fcntl(STDIN_FILENO, F_SETFL, flags | O_NONBLOCK);
    configured = true;
  }
  char buf[64];
  return read(STDIN_FILENO, buf, sizeof buf) > 0;
}

// Per-cycle telemetry plus the 1 Hz console comparison. tau_model is
// this cycle's g(q) request; tau_meas is present current x
// kt_effective, computed from the bridge's nominal-constant estimate
// as tau / scale. When the arm floats untouched the two agree — an
// agreement that verifies the servo CURRENT LOOP tracking the
// command, not output-shaft torque
// (docs/theory/gravity-compensation.md).
struct DemoObserver : arm::CycleObserver {
  DemoObserver(rtctrl::util::AsyncWriter* log, std::vector<double> inv_scale)
      : log_(log), inv_scale_(std::move(inv_scale)) {}

  bool observe(double t, const arm::JointState& state,
               const arm::CommandSnapshot& cmds,
               const arm::JointCommand& cmd,
               const arm::CommandReceipt& receipt) override {
    (void)receipt;
    if (pollStopKey()) {
      user_stop_ = true;
      t_stop_ = t;
      return false;  // main reads user_stop_: a clean early finish
    }
    if (log_ != nullptr) {
      const auto& applied = cmds.applied;
      log_->appendf("%.4f", t);
      for (int i = 0; i < model::kCanonicalDof; ++i) {
        log_->appendf(
            ",%.6f,%.6f,%.4f,%.4f,%d,%d", zVecElemNC(state.q.get(), i),
            zVecElemNC(state.dq.get(), i), zVecElemNC(cmd.tau.get(), i),
            zVecElemNC(state.tau.get(), i) * inv_scale_[i],
            (applied.valid && (applied.flags[i] & arm::kCmdClamped)) ? 1 : 0,
            (applied.valid && (applied.flags[i] & arm::kCmdGated)) ? 1 : 0);
      }
      log_->appendf("\n");
      // A dropped row or failed write latches in the writer and voids the
      // session after the run (main checks close()); the run itself goes
      // on, since aborting here would de-torque a floating arm.
      (void)log_->commitRow();
    }
    if (t - last_report_ >= 1.0) {
      last_report_ = t;
      std::printf("t=%4.0fs  measured (i x kt_eff) vs model g(q) [Nm]:\n",
                  t);
      for (int i = 0; i < model::kCanonicalDof; ++i) {
        std::printf("  j%d %+6.2f / %+6.2f", i,
                    zVecElemNC(state.tau.get(), i) * inv_scale_[i],
                    zVecElemNC(cmd.tau.get(), i));
      }
      std::printf("\n");
    }
    return true;
  }

  rtctrl::util::AsyncWriter* log_;  // rows are queued, never written here
  std::vector<double> inv_scale_;  // 1/scale = kt_effective/kt_nominal
  double last_report_ = -1.0;
  bool user_stop_ = false;
  double t_stop_ = 0.0;
};

void writeDemoLogHeader(rtctrl::util::AsyncWriter& log,
                        const hw::Config& config,
                        const gravity_demo::TorqueConstants& kt,
                        double duration_s, bool experimental) {
  log.appendf("# app: x7_gravity_demo\n");
  // Self-classification, same contract as x7_float's demonstration
  // windows: this log must never be readable as acceptance evidence,
  // and an experimental-calibration session must never be readable as
  // the approved vendor demonstration.
  log.appendf("# run_mode: demonstration\n");
  log.appendf("# calibration: %s\n",
              experimental ? "EXPERIMENTAL" : "vendor-approved");
  log.appendf("# duration_s: %.1f\n", duration_s);
  log.appendf("# kt_nominal_Nm_per_A:");
  for (const auto& joint : config.joints) {
    log.appendf(" %.6f", rtctrl::dxl::torqueConstant(joint.model_number));
  }
  log.appendf("\n# kt_effective_Nm_per_A:");
  for (const auto& joint : config.joints) {
    log.appendf(" %.6f", gravity_demo::ktFor(joint.model_number, kt));
  }
  log.appendf("\n# command_torque_scale:");
  for (const auto& joint : config.joints) {
    log.appendf(" %.6f", joint.command_torque_scale);
  }
  log.appendf("\n");
  log.appendf(
      "# tau_model is the cycle's g(q) torque request [Nm]; "
      "tau_meas is present current x kt_effective [Nm] — a "
      "current-loop agreement check, NOT an output-shaft "
      "measurement; clamped/gated are the limiter flags of "
      "the LATEST APPLIED command at the row's snapshot "
      "(0 before the first application).\n");
  log.appendf("t");
  for (int i = 0; i < model::kCanonicalDof; ++i) {
    log.appendf(",q%d,dq%d,tau_model%d,tau_meas%d,clamped%d,gated%d", i, i, i,
                i, i, i);
  }
  log.appendf("\n");
  (void)log.commitRow();  // the header block as one queued row
}

}  // namespace

int main(int argc, char* argv[]) {
  const auto cli = x7::parseCli(argc, argv);
  if (!cli.ok) return 1;
  double duration_s = kDefaultDurationS;
  bool duration_given = false;
  bool experimental_opt_in = false;
  std::string log_path;
  gravity_demo::TorqueConstants kt;
  const auto& rest = cli.rest;
  for (std::size_t i = 0; i < rest.size(); ++i) {
    if (std::strcmp(rest[i], "--experimental-calibration") == 0) {
      experimental_opt_in = true;
    } else if (std::strcmp(rest[i], "--log") == 0) {
      // A flag-looking next token is a MISSING value, not a filename
      // (x7_float review finding); ./--name spells a flag-like name.
      if (i + 1 >= rest.size() ||
          std::strncmp(rest[i + 1], "--", 2) == 0) {
        std::fprintf(stderr, "--log requires a value\n");
        return 1;
      }
      log_path = rest[++i];
    } else if (std::strcmp(rest[i], "--kt-xm430") == 0 ||
               std::strcmp(rest[i], "--kt-xm540") == 0) {
      const char* flag = rest[i];
      if (i + 1 >= rest.size() ||
          std::strncmp(rest[i + 1], "--", 2) == 0) {
        std::fprintf(stderr, "%s requires a value\n", flag);
        return 1;
      }
      double value = 0.0;
      if (!x7::parseStrictDouble(rest[++i], &value)) {
        std::fprintf(stderr, "invalid torque constant: %s\n", rest[i]);
        return 1;
      }
      (std::strcmp(flag, "--kt-xm430") == 0 ? kt.kt_xm430
                                            : kt.kt_xm540) = value;
    } else if (rest[i][0] == '-' && rest[i][1] == '-') {
      std::fprintf(stderr, "unknown argument: %s\n", rest[i]);
      return 1;
    } else if (duration_given) {
      std::fprintf(stderr,
                   "usage: x7_gravity_demo [--config path] [--port dev] "
                   "--log out.csv [--kt-xm430 Nm_per_A] "
                   "[--kt-xm540 Nm_per_A] [--experimental-calibration] "
                   "[seconds]\n");
      return 1;
    } else if (!x7::parseStrictDouble(rest[i], &duration_s)) {
      std::fprintf(stderr, "invalid duration: %s\n", rest[i]);
      return 1;
    } else {
      duration_given = true;
    }
  }

  if (duration_s <= 0.0) {
    std::fprintf(stderr, "duration must be positive\n");
    return 1;
  }
  if (duration_s > kMaxDurationS) {
    std::fprintf(stderr,
                 "duration %.0f s exceeds the reviewed %.0f s bound — "
                 "a demonstration needs no more\n",
                 duration_s, kMaxDurationS);
    return 1;
  }
  // kt-denominated refusals BEFORE the config backstop runs, so the
  // messages speak the operator's units.
  const struct {
    const char* name;
    std::uint16_t model;
    double kt;
    double vendor;
  } kt_checks[] = {
      {"XM430-W350", rtctrl::dxl::kModelXm430W350, kt.kt_xm430,
       gravity_demo::kVendorKtXm430},
      {"XM540-W270", rtctrl::dxl::kModelXm540W270, kt.kt_xm540,
       gravity_demo::kVendorKtXm540},
  };
  // Vendor deviation per model, judged in the scale domain: +1 below
  // vendor (hotter currents), -1 above vendor (weaker support), 0 the
  // approved value.
  int deviation[2] = {0, 0};
  for (std::size_t c = 0; c < 2; ++c) {
    const auto& check = kt_checks[c];
    // negated form: NaN must land in the refusal branch
    if (!(check.kt >= gravity_demo::ktMin(check.model) &&
          check.kt <= gravity_demo::ktMax(check.model))) {
      std::fprintf(stderr,
                   "kt %.3f Nm/A for the %s is outside [%.3f, %.3f] — "
                   "the reviewed command-scale bound [0.5, 1.0] "
                   "expressed as an effective torque constant (below "
                   "nominal would OVER-compensate; above 2x nominal "
                   "under-supports)\n",
                   check.kt, check.name, gravity_demo::ktMin(check.model),
                   gravity_demo::ktMax(check.model));
      return 1;
    }
    const double scale =
        rtctrl::dxl::torqueConstant(check.model) / check.kt;
    const double vendor_scale =
        rtctrl::dxl::torqueConstant(check.model) / check.vendor;
    if (scale > vendor_scale + kVendorScaleTol) {
      deviation[c] = 1;
    } else if (scale < vendor_scale - kVendorScaleTol) {
      deviation[c] = -1;
    }
  }
  // Reviewer directive (P1): the config's [0.5, 1.0] scale bound is
  // an ELECTRICAL bound, not a validated gravity-compensation
  // envelope — only the vendor calibration is approved for floating
  // (scale 1.0 inside the bound is the known-failed configuration).
  // A deviating session must be an unmistakable choice, never a
  // default or a typo.
  const bool experimental_kt = deviation[0] != 0 || deviation[1] != 0;
  if (experimental_kt && !experimental_opt_in) {
    std::fprintf(stderr,
                 "non-vendor torque constants require "
                 "--experimental-calibration: the approved "
                 "demonstration runs the M-GC3 vendor calibration "
                 "(kt %.2f / %.2f Nm/A); the config's [0.5, 1.0] "
                 "scale bound is an electrical bound, not a validated "
                 "float envelope\n",
                 gravity_demo::kVendorKtXm430,
                 gravity_demo::kVendorKtXm540);
    return 1;
  }
  for (std::size_t c = 0; c < 2; ++c) {
    const auto& check = kt_checks[c];
    if (deviation[c] > 0) {
      std::printf("WARNING: kt %.3f Nm/A for the %s is below the "
                  "vendor-calibrated %.2f — every torque command runs "
                  "HOTTER than the approved calibration (the 2026-07-29 "
                  "incident class was excess current); keep the power "
                  "cutoff in hand\n",
                  check.kt, check.name, check.vendor);
    } else if (deviation[c] < 0) {
      std::printf("WARNING: kt %.3f Nm/A for the %s is above the "
                  "vendor-calibrated %.2f — every torque command runs "
                  "WEAKER than the approved calibration: the arm will "
                  "not fully hold itself and will sink toward gravity; "
                  "be ready to support it\n",
                  check.kt, check.name, check.vendor);
    }
  }
  if (experimental_kt) {
    std::printf("EXPERIMENTAL calibration session — NOT the approved "
                "vendor demonstration; the log self-labels "
                "accordingly\n");
  }

  // Declared outside the try so every exit path drains the queue.
  std::unique_ptr<rtctrl::util::AsyncWriter> log;
  try {
    // Refusals before ANY device open: the REQUIRED log path, the
    // customized config (probe load; the session reloads and
    // re-applies), then the exclusive log creation — an existing file
    // is refused, never overwritten (unique filename per attempt).
    if (log_path.empty()) {
      std::fprintf(stderr,
                   "--log is REQUIRED: every hardware attempt records "
                   "telemetry under a unique filename\n");
      return 1;
    }
    const auto customize = [&kt](hw::Config& config) {
      gravity_demo::applyTorqueConstants(config, kt);
    };
    {
      auto probe = hw::Config::load(cli.config_path);
      customize(probe);
      probe.validate();
    }
    std::FILE* log_file = std::fopen(log_path.c_str(), "wx");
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
    log = std::make_unique<rtctrl::util::AsyncWriter>(
        log_file, rtctrl::util::AsyncWriter::AdoptStream{});

    // POSITION-mode session: activation holds the arm (goals snap to
    // the present posture) — no free-fall instant. The switch to
    // current mode below carries the calibrated gravity preload.
    auto session = x7::openSession(cli, /*operating_mode_override=*/3,
                                   customize);
    std::printf("torque constants (kt_nominal -> kt_effective, scale):\n");
    for (const auto& joint : session.config.joints) {
      std::printf("  %-45s %5.3f -> %5.3f  (scale %.6f)\n",
                  joint.name.c_str(),
                  rtctrl::dxl::torqueConstant(joint.model_number),
                  gravity_demo::ktFor(joint.model_number, kt),
                  joint.command_torque_scale);
    }
    writeDemoLogHeader(*log, session.config, kt, duration_s,
                       experimental_kt);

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
    // Refuse a float from inside the soft-limit margin band (as
    // x7_float does): the current gate would cut the gravity support
    // in one whole direction there.
    {
      const auto& lo = session.arm->softLimitLo();
      const auto& hi = session.arm->softLimitHi();
      constexpr double kBuffer = 0.05;  // [rad] beyond the margin
      for (int i = 0; i < model::kCanonicalDof; ++i) {
        if (fb[i].position < lo[i] + kBuffer ||
            fb[i].position > hi[i] - kBuffer) {
          std::fprintf(stderr,
                       "joint %d is at %.3f rad, within its soft-limit "
                       "margin band [%.3f, %.3f] — reposition mid-range "
                       "and rerun\n",
                       i, fb[i].position, lo[i], hi[i]);
          shutdown.run();
          return 1;
        }
      }
    }

    // Calibrated gravity preload from the HELD posture, through THE
    // shared torque boundary (scale applied exactly once).
    model::ZVector q_held(model::kCanonicalDof);
    model::ZVector tau_g(model::kCanonicalDof);
    for (int i = 0; i < model::kCanonicalDof; ++i) {
      zVecElemNC(q_held.get(), i) = fb[i].position;
    }
    chain.gravityTorque(map, q_held.get(), tau_g.get());
    std::vector<double> preload(model::kCanonicalDof);
    for (int i = 0; i < model::kCanonicalDof; ++i) {
      preload[i] = hw::commandCurrentFromTorque(session.config.joints[i],
                                                tau_g[i]);
    }
    std::printf("switching to current mode in place (calibrated gravity "
                "preload armed)...\n");
    if (!session.arm->switchToCurrentModeWithPreload(preload)) {
      std::fprintf(stderr, "mode switch failed: %s\n",
                   session.arm->lastError().c_str());
      // Two distinct hardware states: a PRE-sequence refusal leaves
      // the arm ACTIVE and HELD in position mode — deactivate and
      // verify; a mid-sequence failure has already best-effort
      // released it, but that release may be unconfirmed (its error
      // says), so the verified shutdown repeats and checks every stop
      // write before anything is said about the arm (as x7_float does).
      if (session.arm->activated()) {
        if (shutdown.run()) {
          std::fprintf(stderr, "the switch was refused before any "
                               "torque-off; the arm has been "
                               "deactivated\n");
        }
      } else if (shutdown.run()) {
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

    arm::RealArm robot(*session.arm);
    if (!robot.activate()) {  // already active: starts the thread,
                              // which retransmits the preload
      std::fprintf(stderr, "thread start failed: %s\n",
                   session.arm->lastError().c_str());
      shutdown.run();
      return 1;
    }
    std::vector<double> inv_scale(model::kCanonicalDof);
    for (int i = 0; i < model::kCanonicalDof; ++i) {
      inv_scale[i] = 1.0 / session.config.joints[i].command_torque_scale;
    }
    arm::GravityComp controller(chain, map);
    DemoObserver observer(log.get(), std::move(inv_scale));
    std::printf("floating DEMONSTRATION (%.0f s) — the arm is supported "
                "by the calibrated gravity currents; back-drive it "
                "gently; press ENTER to end the session early\n",
                duration_s);
    const bool ran = arm::run(robot, controller, duration_s, &observer);
    const bool clean = shutdown.run();
    // Drains the queued rows: file I/O only after the arm is released.
    const bool log_ok = log == nullptr || log->close();
    // Verdict: a completed session or the operator's stop are the two
    // clean ends; anything else aborted. SHUTDOWN FAULT dominates —
    // success text must never print over an unverified shutdown.
    const bool success = ran || observer.user_stop_;
    if (!clean) {
      std::printf("SHUTDOWN FAULT (run %s)\n",
                  success ? "done" : "ABORTED");
      return 1;
    }
    if (!log_ok) {
      std::printf("LOG INCOMPLETE: writing %s failed — the telemetry of "
                  "this session is not complete\n",
                  log_path.c_str());
      return 1;
    }
    if (observer.user_stop_) {
      std::printf("stopped by operator (t=%.2f s) — demonstration "
                  "complete (NOT acceptance evidence)\n",
                  observer.t_stop_);
      return 0;
    }
    if (ran) {
      std::printf("demonstration complete (%.0f s; NOT acceptance "
                  "evidence) — done\n",
                  duration_s);
      return 0;
    }
    std::printf("ABORTED\n");
    return 1;
  } catch (const std::exception& e) {
    std::fprintf(stderr, "error: %s\n", e.what());
    return 1;
  }
}
