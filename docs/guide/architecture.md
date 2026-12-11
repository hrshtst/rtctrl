# Architecture

## Layers

```mermaid
flowchart TB
    C["controllers (yours)<br>via Arm · Controller · Runner"]

    subgraph ARM["arm/ — L3 · the sim⇄real bridge"]
        SIM["SimArm"]
        REAL["RealArm"]
    end

    MODEL["model/ — L2<br>roki wrappers: ChainModel, JointMap,<br>IkSolver, Cartesian PTP, trajectories"]
    LEARN["learn/<br>command offset, ILC and<br>feedforward updates (offline)"]
    HW["hw/ — L4<br>CraneX7, safety, Config"]
    MILIB["mi-lib<br>(roki, zm, …)"]
    DXL["dxl/ — L1<br>PacketIO seam, Port(SDK), SyncGroup,<br>control table, conversions"]

    subgraph EMU["emu/ — test double"]
        direction TB
        ME["MotorEmulator"]
        PTY["PtyBus<br>(wire-level Protocol 2.0)"]
        FAKE["FakePacketIO<br>(in-process)"]
        ME --- PTY
        ME --- FAKE
    end

    MOTORS["CRANE-X7 servos<br>(7× XM430-W350, 1× XM540-W270,<br>USB serial bus)"]

    C --> SIM
    C --> REAL
    SIM --> MODEL
    REAL --> HW
    MODEL --> MILIB
    LEARN --> MODEL
    HW --> DXL
    DXL --> MOTORS
    HW -.-> FAKE
    DXL -.-> PTY
```

- **`dxl/`: motor communication.** `PacketIO` is the abstract
  transaction seam (ping/read/write/syncRead/syncWrite). `Port`
  implements it over DynamixelSDK; the emulator implements it twice
  for tests. `SyncGroup` programs the servos' indirect-address banks
  so one sync-read fetches position/velocity/current/voltage/
  temperature for the whole group and one sync-write sets the goals.
  `readMotionWindow` reads only the window's first 10 bytes (current,
  velocity, position) and keeps the voltage and temperature it holds.
  `control_table.hpp`/`conversions.hpp` fix the XM register map and
  raw-unit conversions (incl. per-model torque constants).
  `StatusReplyParser` checks the status replies to one grouped read
  strictly (header, ID and order, length, byte stuffing, CRC, nothing
  after the last reply) and reports a fault as soon as the bytes received
  rule out a valid reply. It also checks a Fast Sync Read's single packet
  (broadcast ID, exact length, each servo's ID in order, the final CRC;
  never stuffed).
- **The bounded grouped read (control-rate Phase R).** Above 100 Hz,
  `Port::armBoundedSyncRead` replaces the SDK's receive for its grouped
  read windows (one list of servos, one or more lengths) with its own: a deadline (`budget`) on the monotonic clock after
  the instruction leaves, and `StatusReplyParser` on the bytes as they
  arrive. Nothing is accepted at or after the deadline, even bytes that a
  receiver paused across it then holds complete. A timeout or a malformed
  reply is ambiguous, since late bytes may still come. The read fails, and a quiet guard holds every
  transmission (fallback writes included) until `budget + guard` after
  the instruction. Input received meanwhile is discarded, and the next
  read, of whichever window, asks for one byte more, so a late reply of
  the normal length fails on its length field. A reply does not name its
  register, so two windows of one instruction must differ in length by at
  least 2. A window is a Sync Read or a Fast Sync Read
  (`PacketIO::fastSyncRead`, firmware v45 and later), which `Port` sends
  only on an armed window. Unarmed, every transaction takes the SDK
  path unchanged, and no guard is ever set. `CraneX7` registers its
  quiesce flag with the port (`PacketIO::setTransmitInhibit`): once it
  is set, every transmission is refused just before sending, and one
  waiting in the guard gives up instead of going out after it. `emu::PtyBus` can delay,
  truncate, garble or drop sync-read replies and records when each
  instruction arrived, for the fault tests.
  `CraneX7::Options::bounded_read` arms it for a session. Activation then
  checks, before its first torque write and again after the activation
  configurator, every servo's Return Delay Time, Status Return Level,
  baud register and (for Fast Sync Read) firmware, plus the adapter's
  latency timer where the device exposes one. It also checks that the
  longest silence on the bus (`budget + guard` and the scheduling and
  transport allowances) stays below the programmed Bus Watchdog interval
  less one 20 ms unit, a conservative engineering reserve. After programming the watchdog it reads it back,
  and only then arms the feedback window, just before torque-on. The
  checks are read-only. Any mismatch refuses activation with nothing
  armed, and the usual release cleans up: it clears a servo's Bus
  Watchdog only after a confirmed torque-off. `busDiscovery()` reports
  what was found. Deactivation, a failed activation and the
  destructor disarm.
- **The motion-only read (control-rate Phase B2).**
  `CraneX7::Options::feedback_read` with `motion_only` reads current,
  velocity and position every cycle, and the full window (with input
  voltage and temperature) on the thread's first cycle, then every
  `aux_interval_s` (default 0.1 s, rounded up to whole cycles), or never
  after activation with 0. A failed full read is retried the next cycle.
  Only voltage and temperature carry over from activation: until the
  thread's first successful read, of either window, the current and
  velocity writers have no feedback and refuse, as with the full read.
  It needs the bounded read, which then arms both windows; activation
  refuses it otherwise, before any bus access. Each `CycleRecord` notes
  the bytes per servo its read requested (`read_len`), so the cycles
  with the full read, the longest, can be budgeted on their own. Nothing
  in the control path uses voltage or temperature. With `instruction`
  `kFastSync` (Phase B3) the feedback reads become Fast Sync Reads from
  the arming on; activation then also checks firmware v45 on every servo.
- **`model/`: kinematics and dynamics.** RAII wrappers over mi-lib's
  C API: `ChainModel` (load `.ztk`, FK, gravity torque, inverse
  dynamics), `JointMap` (coordinate/force mappings), `IkSolver`
  (error-damped LM with structured `IkResult`), continuation-seeded
  Cartesian PTP planning, trajectories, and `.zvs` motion logging for
  `rk_anim`.
- **`arm/`: the bridge.** `Arm` (activate/deactivate/setMode/
  readState/writeCommand/step), `Controller` + `run()`, the two
  implementations `SimArm`/`RealArm`, and the shipped controllers
  `GravityComp`, textbook `ComputedTorque`, and the retained historical
  `PracticalComputedTorque`.
- **`hw/`: the real robot.** `Config` (TOML), `CraneX7` (activation
  sequence, mode-checked limited writers, background RW thread,
  deadman), consumed by `RealArm`.
- **`util/`: support.** `AsyncWriter` keeps row-oriented file logging
  off control threads: rows go into a bounded in-memory queue that its
  own writer thread drains. Every app run log goes through it, and
  `x7_wave`'s `.zvs` export through `model::AsyncZvsWriter`, built on it.
- **`learn/`: learning between follow trials.** The command offset of the
  servo-side follower (its tracking grid, limits and file format) and the two
  offline updates that produce one, iterative learning control and
  feedback-error learning. Pure logic on arrays: the updates run between
  trials, and the follower uses only the offset's samples and the shared
  tracking-grid definition; see
  [learning between follow trials](#learning-between-follow-trials).
- **`emu/`: the test double.** One control-table state machine, two
  transports. Everything ships in the single `rtctrl` library for
  build simplicity, so the emulator is *linked* everywhere, but no
  controller or production header ever *includes* it; only tests and
  the standalone `dxl_emu` do.

Include-dependency rule (what may `#include` what; the build is one
library, so this, not linkage, is the real boundary): `dxl` and
`model` are independent of each other; `hw` depends on `dxl` +
`model`, plus `arm/types.hpp` for the shared bridge DATA types
(command records and snapshots: types only, no behavior); `arm`'s
bridge types and `SimArm` depend on `model`, and its `RealArm` adapter
additionally on `hw` (the arm→hw edge exists solely there); `emu`
depends only on `dxl` types; `util` depends on nothing else in the
library; `learn` depends only on `model` (the canonical joint count, and
`ChainModel` for the regressors' model terms), and only apps include it.
Controllers depend on `arm` (and `model` for dynamics), never on
`dxl`/`hw`/`emu` directly.

## Directory map

```
include/rtctrl/{dxl,model,arm,hw,emu,util,learn}/   public headers (src/ mirrors)
apps/         sources by domain: bus/ (dxl_emu, dxl_inspect,
              dxl_load_params),
              bringup/ (x7_onoff, x7_read, x7_set_param,
              x7_move_simple, x7_pose), gravity/ (x7_float,
              x7_gravity_demo), track/ (x7_track, x7_track_sim),
              plan/ (x7_plan_ptp), follow/ (x7_follow, x7_follow_sim),
              learn/ (x7_follow_learn, x7_model_torque),
              ident/ (x7_ident_sim),
              study/ (x7_efl_study, x7_adaptive_follow_study),
              disturb/ (x7_force_budget),
              common/ (shared app headers); binaries land flat in
              build/apps/
examples/     make_motion, make_pose (kinematic .zvs), x7_wave
              (bridge demo), x7_ct_mass_error (offline study)
models/crane_x7/   crane_x7.ztk + meshes + contactinfo.ztk  (generated, committed),
              crane_x7.init.ztk (hand-written rk_pen posture)
config/       crane_x7.toml (bus, joints, limits, margins),
              ptp_example.toml, link_force_example.toml,
              force_budget_example.toml, versioned postures/*.toml,
              follow_learn_example.toml, follow_sim_servo_like.toml,
              learn_study/ (simulation study plans)
tools/        port_model.py, ident_analysis.py, replay_compare.py,
              ct_mass_error_study.py, follow_learnability.py,
              follow_learn_study.py, plot/{ptp_trajectory,
              follow_tracking,follow_mode_comparison,track_comparison}.py (uv),
              bootstrap_milib.sh
tests/{unit,integration}/   Catch2; integration = pty emulator + sim
docs/         this documentation
third_party/  pinned submodules (mi-lib metapackage, DynamixelSDK, URDF source)
```

## Canonical coordinates

One joint order is fixed project-wide (`model::canonicalJoints()`):

| canonical | joint | DXL id | servo |
|---|---|---|---|
| 0 | shoulder pan | 2 | XM430-W350 |
| 1 | shoulder tilt | 3 | XM540-W270 |
| 2 | upper-arm twist | 4 | XM430-W350 |
| 3 | elbow | 5 | XM430-W350 |
| 4 | forearm twist | 6 | XM430-W350 |
| 5 | wrist pitch | 7 | XM430-W350 |
| 6 | wrist rotate | 8 | XM430-W350 |
| 7 | gripper (finger A) | 9 | XM430-W350 |

The roki model has a ninth joint (finger B, mimicking A).
`JointMap` resolves model indices **by link name at load time** and
provides `expand` ($q_9 = E q_8$), `reduce`, and `reduceTorque`
($\tau_8 = E^\mathsf{T}\tau_9$); see
[dynamics foundations](../theory/dynamics-foundations.md). Every
`JointState`/`JointCommand` on the bridge is canonical 8-DOF; only
`SimArm`/`RealArm` translate at their boundaries.

The model also carries one virtual fixed link, `crane_x7_tcp_link`:
the tool-center frame at the closed-fingertip midpoint, aligned with
the world axes when the gripper points forward. It adds no degree of
freedom; it exists as the IK target for world-frame pose commands
(`x7_pose --tcp`).

## The bridge contract

```cpp
class Arm {
  int dof();                    // 8
  double dt();                  // control period
  bool activate();              // torque on, safety armed; holds in
                                // position mode, zero-current in
                                // current mode unless preloaded
  bool deactivate();            // verified torque-off, NOT an e-stop
  bool setMode(ControlMode);    // Position=3 / Velocity=1 / Current=0
  bool readState(JointState&);  // q, dq, tau (est.), t
  bool writeCommand(const JointCommand&);
  bool step();                  // sim: integrate dt; real: wait feedback
};
```

One cycle is `readState → Controller::update → writeCommand → step`
(`arm::run`). `SimArm` integrates plain-roki forward dynamics,
$(M + \mathrm{diag}\,J_r)\,\ddot q = \tau - b$, with reflected motor
inertia $J_r$, semi-implicit Euler, inelastic joint stops, and an
overdamped equal-and-opposite finger coupling. `RealArm` rides `CraneX7`'s
background thread. A successful grouped read opens a command window and
wakes the controller. A feedback-tagged command is accepted only before the
window cutoff, leaving the configured margin for limiting, transmission, and
safety bookkeeping. `step()` blocks until the next grouped read opens the
next window.

The default 10 ms cycle reserves its final 2 ms for limiting, bus
transmission, and safety bookkeeping. A command that misses the open window
is rejected instead of being applied from stale feedback. On a missed window,
position mode retains its preceding goal, velocity mode sends zero, and
current mode retains the preceding bounded current for that cycle. Continued
misses reach the 250 ms submission deadman. `CycleStats` reports rejected
stale submissions and command-window misses separately.

Scheduling uses absolute monotonic deadlines. When work finishes after a
deadline, the producer advances to the next future boundary instead of
issuing catch-up bus traffic. This bounds burst behavior but is not a hard
real-time guarantee: the process still uses ordinary operating-system thread
scheduling. Maximum cycle duration, lateness, skipped periods, failed reads,
and failed writes remain observable in `CycleStats`.

File I/O stays off the control thread for the same reason. A buffered write
to a regular file can block in the kernel for tens to hundreds of
milliseconds, long enough to miss command windows, trip `arm::run`'s 25 ms
feedback-gap abort, or reach the 250 ms deadman. The apps therefore queue their
CSV rows through `util::AsyncWriter` and close the log only after the arm is
released.

## Safety architecture (hardware)

Two independent watchdog layers, because each alone has a blind spot:

1. **Servo-side Bus Watchdog** (register 98, armed at activation,
   firmware ≥ v38 enforced): the servo freezes itself (motion halted,
   goal writes locked out, **torque stays on**) when no instruction
   packet arrives in time. Covers host death and cable loss. Blind
   spot: *any* packet feeds it, so a host whose reads continue while
   command writes stall never trips it.
2. **Host-side deadman**: tracks the time since the last *successful
   command write* and, once a controller has submitted targets, the
   last fresh *submission* (write success alone is not liveness: the
   background thread's retransmissions succeed even when the controller
   is dead). On staleness it best-effort zeroes/torque-offs and
   then **silences the bus entirely** (closes the port), which
   guarantees layer 1 fires even if the safety writes themselves were
   failing. The same escalation fires after a few consecutive *failed
   feedback reads*: frozen feedback would otherwise leave the
   controller commanding into a robot it can no longer see, while
   broadcast sync writes keep "succeeding" and never trip the
   staleness check (`CycleStats::read_failures` counts these).

The activation sequence additionally verifies servo models and
firmware, clears previously tripped watchdogs, snaps goals to the
present posture, and applies soft-start gains. Before any write it
refuses a servo whose Drive Mode has bit 3 (Torque On by Goal Update,
firmware v45 and later) set, since the goal snap would switch that
servo's torque on ahead of the sequence. An activation configurator
(the motor parameter loader can write Drive Mode) voids that check, so
Drive Mode is checked again after it. Until the check holds, cleanup
after a failure or an exception (activation's own release, or
`deactivate()`) writes torque-off alone, never a goal. Activation's own
steps never change Drive Mode. Command writers clamp
against position/velocity/effort limits and reject mode-mismatched or
feedback-less commands. All of it is asserted in tests whose
acceptance criterion is the *emulated motor's end state*, and was
drilled on the physical arm (USB pull → freeze within 100 ms).

`deactivate()` is not an emergency stop. Hardware sessions require an
independent actuator-power cutoff within reach
([bring-up checklist](../hardware/bringup.md)).

## Learning between follow trials

Learning between trials is an offline loop around the servo-side follower: a
program reads a finished trial's log and writes a position offset, and the
follower adds that offset to its tracking command in the next trial. The
servo gains and the follower's tracking gates are not changed by it. The
method is in the [position-based learning control](../theory/learning-control.md)
note, the commands and file formats in
[learning between follow trials](usage.md#learning-between-follow-trials)
(the settings in [choosing the settings](usage.md#choosing-the-settings)),
and what ran on the arm in the [learning trials](../hardware/learning-trials.md).

```mermaid
flowchart LR
    RUN["x7_follow / x7_follow_sim<br>trial k commands q_d + delta_k"]
    LOG["trial k log<br>(CSV; hardware.csv in a bundle)"]
    UPD["x7_follow_learn ilc or fel<br>offline, between trials"]
    OUT["offset_k+1.csv<br>(fel: also weights_k+1.toml)"]
    PRE["follower preflight<br>files only, before the bus"]
    RUN --> LOG --> UPD --> OUT --> PRE
    PRE -->|"trial k+1"| RUN
```

**The library** (`include/rtctrl/learn/`, `src/learn/`, namespace
`rtctrl::learn`), in canonical joint order, with no bus code:

- `joint_array.hpp`: `JointArray`, one value per canonical joint.
- `command_offset`: the `CommandOffset` record (method `zero`, `ilc` or
  `fel`, the trial, the grid step, the reference duration, the reference
  signature, the parent and source-log hashes, one `JointArray` per sample);
  `OffsetLimits` (0.15 rad and 0.5 rad/s by default) and the 0.01 rad/s floor
  of the rate limit; `trackingGrid`, the one definition of the tracking grid,
  which the follower, its preflight and the learning tool all call;
  `zeroOffset`; the structural check and `checkOffsetForRun` (grid,
  signature, value and rate limits); and the strict reader and exclusive
  writer of the offset file. The hashes are stored and compared here; the app
  layer computes them.
- `ilc_update`: `zeroPhaseLowPass` (the forward and backward Butterworth
  filter Q) and `ilcUpdate`, one ILC update with its trial-step and value
  clamps, reporting per joint how many samples each clamp changed.
- `regressor_feedforward`: the six regressors evaluated on the smoothed
  reference (`buildRegressors`, with `ChainModel` for the gravity and
  inverse-dynamics terms), in the order and with the names that
  `tools/follow_learnability.py` uses; the `FeedforwardWeights` and their
  strict TOML file; `synthesizeOffset`; and `felUpdate`, a normalised-gradient
  or least-squares step, the former with its eigenvalue guard.

**The programs.**

- `apps/learn/`: `x7_follow_learn` (`x7_follow_learn.cpp`, its logic in
  `follow_learn.hpp`) with the subcommands `init`, `init-weights`, `ilc`,
  `fel` and `synth`. It loads the reference from the follow configuration as
  the follower does, checks that the log, the offset, the weights and the
  reference belong together, calls the library, and writes its outputs
  exclusively, with their lineage and an optional TOML report; a failure after
  the first output removes every output already written. `x7_model_torque`
  (`x7_model_torque.cpp`, `model_torque.hpp`) evaluates the model's gravity
  and inverse-dynamics torques along the reference columns of a follow log,
  for the analysis tool; `follow_learn.hpp` reuses its strict CSV field
  helpers. Neither program opens the bus.
- `apps/study/`: `x7_adaptive_follow_study`, with its pure logic in
  `adaptive_position.hpp`, the simulation-only study of Slotine and Li's law
  in position form: in-loop adaptation every control cycle, with the
  library's regressors, on the plant of `follow_sim_plant.hpp`. It has no bus
  code and is not a controller for the arm.

**The follower side** (`apps/follow/`):

- `follow_config.hpp`: the `[learning]` table (`offset`, `max_offset_rad`,
  `max_offset_rate_rad_s`; the limits default to `OffsetLimits` and can only
  be lowered, the rate not below 0.01 rad/s), and `--offset`, which overrides
  `[learning] offset`.
- `reference_signature.hpp`: the reference signature that binds an offset to
  its run, the SHA-256 of a canonical text over the reference file's SHA-256,
  `control.rate_hz`, `control.mode` and every `[reference_processing]` field
  (a structured binding of the options struct, so a new processing field
  cannot be left out unnoticed). `x7_follow`, `x7_follow_sim` and
  `x7_follow_learn` all compute it here. The servo gains, the model, and the
  homing, safety and finalization settings are not covered, by decision.
- `follow_preflight.hpp`: `preflightOffset` reads the offset file (hashed
  before and after the read), applies `checkOffsetForRun` against this run's
  grid, signature and `[learning]` limits, and checks every command
  `q_d + delta` against the model's joint limits. It reads files only and
  runs before any bus contact, `--check` included; both frontends print its
  acceptance line.
- `follow_run.hpp`: `FollowRun::setCommandOffset` takes the accepted offset.
  The run then adds the `offset_ramp` phase after homing (from the last
  homing command to `q_d(0) + delta[0]` at no more than the rate limit, then
  a hold of `home.settle_time_s`), commands `q_d(t_i) + delta[i]` at each
  tracking sample, and holds `q_d(T) + delta[N-1]` at the end. The tracking
  gates and the logged reference stay on `q_d`, abort holds carry no offset,
  and a posture run refuses one.
- `follow_bundle.hpp` and `follow_bundle.cpp`: a bundle archives the offset
  as `offset.csv`, writes the `[learning]` table into its portable
  `follow.toml`, and records `offset_method`, `offset_trial` and
  `offset_sha256` in `result.toml`.
- `follow_sim_plant.hpp`: the simulated plant of `x7_follow_sim`, built from
  a follow configuration: the `SimArm` options (per-joint servo gains and
  optional joint friction among them) and, for a command delay or encoder
  quantization, the `LaggedArm` of `apps/common/lagged_arm.hpp` in its
  hold-preloaded mode. `x7_adaptive_follow_study` shares it, so the study runs
  on exactly the plant the follower simulates. The servo-like keys and
  `config/follow_sim_servo_like.toml` are described in
  [servo-like simulation](usage.md#servo-like-simulation).

**The analysis tools**, in the `tools/` uv project:
`tools/follow_learnability.py` (`anatomy`, `repeat`, `predict`; `predict`
calls `x7_model_torque`) produces the evidence of the theory note and, per
run, the error above 3 Hz and the missed cycles; `tools/follow_learn_study.py`
runs whole series in simulation through `x7_plan_ptp`, `x7_follow_sim` and
`x7_follow_learn` and evaluates a plan's predeclared criteria. Neither opens
the bus.

**One learning step**, and where each part runs:

1. Trial k runs the follower with `offset_k.csv`. Its log holds one row per
   commanded cycle (the phase, the reference `qref`, the command `qcmd` and
   the measured state); the rows go through `util::AsyncWriter`, as in every
   app.
2. Between trials, offline, `x7_follow_learn ilc` (or `fel`, which also reads
   `weights_k.toml` and writes `weights_k+1.toml`) reads that log and
   `offset_k.csv` and writes `offset_k+1.csv`, naming its parent and the log
   by their hashes. This is the only place anything is learned.
3. The next trial's preflight accepts `offset_k+1.csv` or refuses it, from
   files alone, before the bus is opened.
4. During the run the offset is an array in memory. On the control thread its
   only cost is in the command: each tracking cycle adds one sample of it to
   the reference (`offsetCommand` in `follow_run.hpp`), and the ramp before
   tracking interpolates linearly to `q_d(0) + delta[0]`. No update, no file
   read and no learning happens on the control thread, and nothing changes
   the offset during a run.

**Refusals and limits, and where they live.**

- The follower's ceilings, 0.15 rad on every value and 0.5 rad/s on every
  change from one sample to the next, are the defaults of
  `learn::OffsetLimits`; 0.15 rad is also homing's correction clamp.
  `[learning]` can only lower them, and the preflight applies them to every
  offset (`follow_config.hpp`, `follow_preflight.hpp`).
- The tool's limits live in its learn configuration (`follow_learn.hpp`): its
  own `[limits]`, with the same ceilings and independent of the follow
  configuration's (keep the two equal); `phi` below 2 and `psi_s` at most
  0.1 s for ILC; a gain in (0, 1] for feedback-error learning, and for the
  normalised gradient the eigenvalue guard of `felUpdate`. The ILC clamps
  belong to the update law; the finished offset must then pass the limits,
  and one that does not is refused, never clipped.
- Hash binding: an offset file names its reference signature, its parent
  (the previous offset, or for `fel` the weights file) and its source log.
  The follower refuses an offset whose grid or signature is not the run's.
  The tool refuses a log whose tracking rows do not match the reference and
  the offset (`qref`, and `qcmd - qref`, each within 1e-6 rad), an incomplete
  trial, a `[learning] offset` whose content differs from `--offset`, and, for
  `fel`, an offset that is not its weights' synthesis (within 1e-9 rad).
- Nothing in the module binds an offset to the servo gains or the model, and
  nothing in it changes the follower's tracking gates, which stay judged on
  `q_d`.

**The testing ladder** (see the
[design philosophy](overview.md#design-philosophy)):

- Pure logic, in Catch2 unit tests under `tests/unit/` (label `unit`):
  `command_offset_test.cpp`, `ilc_update_test.cpp` and
  `regressor_feedforward_test.cpp` for the library; `follow_learn_test.cpp`
  and `model_torque_test.cpp` for the programs' logic;
  `follow_config_test.cpp` (the `[learning]` table), `follow_offset_test.cpp`
  (the preflight and the bundle's provenance) and `follow_run_test.cpp` (the
  ramp and the offset commands) for the follower; `lagged_arm_test.cpp` for
  the hold-preloaded lag; `adaptive_position_test.cpp` for the study. The
  Python tools have `tools/test_follow_learnability.py` and
  `tools/test_follow_learn_study.py`, run by ctest with the same label.
- The simulator and the programs end to end (label `integration`):
  `tests/integration/sim_arm_test.cpp` (the per-joint gains and friction of
  `SimArm`), `follow_servo_like_smoke.sh`, `model_torque_smoke.sh`,
  `follow_learn_smoke.sh` (every subcommand on a simulated trial, and its
  refusals), `follow_offset_smoke.sh` (an offset through both frontends;
  `x7_follow` gets only `--check` or a refusal), `follow_learn_loop_smoke.sh`
  (four ILC trials in the servo-like simulation, the RMS falling at every
  trial), and the ctest `x7_adaptive_follow_study_smoke`.
- The wire: `follow_offset_emulator_smoke.sh` runs the hardware frontend
  `x7_follow` with an offset over the pty emulator `dxl_emu` (zero and
  nonzero offsets, an `ilc` update from its hardware log, an over-limit offset
  refused before the bus is opened). The emulated servo has no dynamics and
  moves straight to each goal, so this covers plumbing and lineage, not the
  arm.
- Motion: the servo-like simulation first, then the arm under the
  [learning trials](../hardware/learning-trials.md) procedure. A simulation
  pass is necessary, never sufficient.

## Verification tiers

| Tier | Command | Covers |
|---|---|---|
| unit | `ctest -L unit` | pure logic + in-process emulator |
| integration | `ctest -L integration` | wire-level emulator through the real SDK; roki dynamics sim |
| hardware | staged apps | the physical checklist + controller phases |

CI runs the first two from a clean clone, including the mi-lib
bootstrap.
