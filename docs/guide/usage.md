# Using the library

All code below is real API; headers live under `include/rtctrl/`.
Link against the `rtctrl::rtctrl` CMake target.

## Model and coordinates

```cpp
#include "rtctrl/model/chain_model.hpp"
#include "rtctrl/model/joint_map.hpp"
#include "rtctrl/model/zvector.hpp"

using namespace rtctrl;

model::ChainModel chain("models/crane_x7/crane_x7.ztk");
model::JointMap map(chain);   // canonical 8-DOF ↔ DXL ids ↔ roki indices

model::ZVector q8(model::kCanonicalDof);   // RAII zVec, starts zeroed
model::ZVector q9(model::kModelDof);
q8[1] = 0.6;                    // shoulder tilt
map.expand(q8, q9);             // finger B mimics finger A
chain.fk(q9);                   // forward kinematics
```

`ChainModel::chain()` exposes the underlying `rkChain*` for any roki
API not wrapped yet: the wrappers are conveniences, not a wall.
Model loading resolves mesh paths relative to the `.ztk` file (the
mi-lib convention), so it works from any working directory.

## Inverse kinematics

```cpp
#include "rtctrl/model/ik_solver.hpp"

model::IkSolver ik(chain, map);          // arm joints only; fingers excluded
zVec3D target_pos; zMat3D target_att;    // world-frame gripper-base pose
// ... fill target ...

model::ZVector init(model::kModelDof), solution(model::kModelDof);
const auto result = ik.solve(target_pos, target_att, init, solution);
if (!result.converged) {
  // unreachable or constrained: residuals/iterations say why.
  // A finite-but-wrong answer never comes back as success.
}
```

`IkResult` carries position/attitude residuals, the iteration count,
and joint-limit/finiteness flags. The solver uses roki's
Levenberg–Marquardt iteration with the error-damped equation solver;
it converges at reachable singular poses (that robustness is pinned by
tests).

The effector defaults to the gripper base; pass a link name to target
another frame. The model ships a virtual **tool-center point**,
`crane_x7_tcp_link`: a fixed, massless frame at the midpoint of the
closed fingertips whose axes coincide with the world axes when the
gripper points forward (+x), so TCP x is the approach direction and
TCP z is up when the gripper is level. World-frame pose targets then
read naturally (identity attitude = level, forward-pointing gripper):

```cpp
model::IkSolver tcp_ik(chain, map, "crane_x7_tcp_link");
```

On hardware,
`x7_pose --tcp X Y Z ROLL_RAD PITCH_RAD YAW_RAD` uses exactly this
solver (seeded from the measured posture; a non-converged solve is
refused before any motion), and adding `--preview <basename>` writes
an `.init.ztk` for `rk_pen` without touching the bus. For both `--tcp`
and `--posture`, the subsequent hardware placement must bring every
measured joint within 0.01 rad of its resolved target. A stalled or
exhausted placement correction, or any dropped position command,
deactivates the arm and returns a nonzero exit instead of entering the
normal hold phase.

### Authored postures

Authored joint postures use strict, versioned TOML files under
`config/postures/`:

```toml
format_version = 1
name = "Zeros posture"
joint_positions = [0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0]
```

`joint_positions` contains the eight canonical joint displacements in
radians. Unknown keys, incompatible versions, non-finite values, and a
joint count other than eight are errors. Use a posture without hardware
by adding `--preview`:

```sh
./build/apps/x7_pose --posture config/postures/zeros.toml \
  --preview /tmp/zeros
```

Identification `.dwells.json` files are generated experiment sidecars,
not authored posture files. Archived sidecars remain usable through the
explicit `--legacy-anchor-sidecar <file.dwells.json>` compatibility
option. Arbitrary text or JSON is not accepted by `--posture`.

Hardware placement defaults to normal servo position mode. Select
current-based-position explicitly when that mode is part of the experiment:

```sh
./build/apps/x7_pose --posture config/postures/zeros.toml \
  --mode current-based-position --effort-limit-nm 2.5
```

The CBP path stages the requested all-joint effort ceiling before torque-on
and carries it through placement and the final hold. The ceiling defaults to
2.5 Nm when omitted and must not exceed any joint's configured limit.
`--effort-limit-nm` is rejected in position mode so a safety-relevant value is
never silently ignored. CBP changes the servo operating mode; it does not add
host-side feedback or computed torque. Keep the power cutoff in reach and
support the arm before pressing Enter to disable torque.

## Trajectories and motion files

```cpp
#include "rtctrl/model/trajectory.hpp"
#include "rtctrl/model/zvs_writer.hpp"

auto traj = model::MinJerkTrajectory::withVelocityLimit(q_start, q_goal,
                                                        /*vel limit*/ 1.0);
model::ZVector q(model::kCanonicalDof), dq(model::kCanonicalDof),
    ddq(model::kCanonicalDof);
traj.sample(t, q, dq, ddq);     // C² quintic; dq/ddq optional

model::ZvsWriter log("motion.zvs");   // one "<dt> <zVec>" line per frame
log.frame(0.01, q9);                  // view: rk_anim <model.ztk> motion.zvs
if (!log.close()) { /* a write failed; the file is incomplete */ }

chain.writeInitZtk("pose.init.ztk", q9);  // static posture for
                                          // rk_pen -model <model.ztk> -init pose.init.ztk
```

`ZvsWriter` buffers its frames, so a write error (a full disk, for example)
often surfaces only when the buffer is flushed. The first failure latches:
`frame()` returns false for it and every later frame, and `close()` returns
false. Only `close()` returning true means the file holds every counted frame.
Every app and example that writes through `ZvsWriter` checks it: the planner
fails with `cannot finish PTP output` before publishing a bundle, and the
follow and track simulators report `motion: writing <file> failed; the motion
is incomplete` and exit 1.

`writeInitZtk` delegates to roki's own `rkChainInitWriteZTK`: the
`[roki::chain::init]` format stores revolute displacements in degrees,
so a hand-written radian file loads as a near-zero posture.

### Cartesian PTP planning

`x7_plan_ptp` plans a straight world-frame TCP translation with a
shortest-path spherical attitude interpolation. It solves IK at every
sample, writes the model's nine joint coordinates to a `.zvs` file, and
writes an analysis-ready trajectory diagnostics CSV. The app is entirely
offline and never opens the hardware bus.

Start with the checked-in configuration:

```sh
./build/apps/x7_plan_ptp --config config/ptp_example.toml
rk_anim models/crane_x7/crane_x7.ztk ptp.zvs
```

For a top-down approach toward a nominal tabletop object, use the separate
pick example:

```sh
./build/apps/x7_plan_ptp --config config/ptp_pick_example.toml
rk_anim models/crane_x7/crane_x7.ztk ptp_pick_approach.zvs
uv run --project tools tools/plot/ptp_trajectory.py \
  ptp_pick_approach.csv --output /tmp/ptp-pick-review.png
```

It starts at `[0.22, -0.10, 0.26]` m with the TCP pointing forward, then reaches
forward and across the workspace to `[0.28, 0.10, 0.08]` m while pitching by
`pi/2` so the TCP approach axis finishes downward. Those coordinates are
illustrative. Measure the actual table and object frame, check collisions, and
update both endpoints before using the trajectory around hardware. The plan
does not command the gripper to close.

The configuration schema is:

```toml
model = "../models/crane_x7/crane_x7.ztk"
output = "ptp.zvs"
end_effector = "crane_x7_tcp_link"

[diagnostics]
enabled = true
output = "ptp.csv"

[trajectory]
profile = "minimum-jerk" # linear, trapezoidal, or minimum-jerk
sample_rate = 100.0
motion_time = 2.0
max_linear_velocity = 0.05
max_angular_velocity = 0.5
trapezoid_acceleration_fraction = 0.2

[start]
position = [0.20, 0.0, 0.25] # m, world frame
rpy_rad = [0.0, 0.0, 0.0]   # roll, pitch, yaw in radians

[end]
position = [0.22, 0.0, 0.25]
rpy_rad = [0.0, 0.0, 0.0]

[ik]
strict = true
position_tolerance = 1.0e-4
attitude_tolerance = 1.0e-3
max_iterations = 200
initial_joints = [0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0]
```

The attitude convention is
$R=R_z(\mathit{yaw})R_y(\mathit{pitch})R_x(\mathit{roll})$, matching
`x7_pose --tcp`. Both apps convert these world-frame RPY radians to an
attitude matrix before calling `IkSolver`; the solver receives the
matrix, not an angle-axis vector. RoKi's degree-valued angle-axis syntax
applies to textual ZTK input and is not the runtime IK reference
convention. The model path is relative to the TOML file. Trajectory and
diagnostics output paths are relative to the directory where the app is
invoked; `.zvs` and `.csv` are appended when absent. Unknown keys and
malformed values are errors, which prevents misspelled options from
silently using defaults.

`model`, `[start]`, and `[end]` are required. Optional defaults are
`ptp.zvs`, a same-basename `ptp.csv` diagnostics file,
`crane_x7_tcp_link`, minimum jerk, 100 Hz, strict IK, position tolerance
$10^{-4}$ m, attitude tolerance $10^{-3}$ rad, 200 IK iterations, and
an all-zero canonical initial joint seed.

The three profiles apply to one scalar path-progress variable. The
geometric translation remains a line and attitude remains SLERP for
all profiles:

- `linear` has constant path speed and an instantaneous velocity
  change at each endpoint.
- `trapezoidal` has symmetric acceleration and deceleration ramps.
  Each ramp occupies 20 percent of the motion by default.
- `minimum-jerk` uses the quintic
  $10u^3-15u^4+6u^5$ and is the default.

Motion time and Cartesian velocity limits are compatible constraints,
not mutually exclusive choices. The selected duration is

```math
T=\max\left(T_{requested},\;c\frac{\lVert\Delta p\rVert}{v_{max}},\;
 c\frac{\theta}{\omega_{max}}\right),
```

where $\theta$ is the shortest attitude change and $c$ is the
profile's peak progress speed: 1 for linear, $1/(1-a)$ for a
trapezoid with ramp fraction $a$, and $15/8$ for minimum jerk. Linear
and angular velocity limits must be specified together. If no timing
constraint is present, the duration defaults to 5 seconds.

The planner creates enough equal intervals to meet or exceed the
requested sample rate, adjusts the interval so the endpoint occurs at
the exact duration, and includes both endpoints. The first IK solve
uses `initial_joints` in canonical order; each later solve uses the
previous solution. The gripper stays at its initial value, and finger
B is emitted as the mimic of finger A.

Strict IK is the default. A non-converged sample aborts planning before
the output file is opened. With `strict = false`, a finite, in-limit
best result is written with a warning containing its time and
residuals; a non-finite or limit-violating result remains fatal. The
app also reports the worst IK residuals, peak sampled joint speed and
acceleration, and minimum joint-limit margin.

#### Trajectory diagnostics and plots

The diagnostics CSV has one schema-versioned row per `.zvs` sample. It
records:

- analytic target TCP position, quaternion attitude, world-frame linear
  and angular velocity, and acceleration;
- FK position, quaternion attitude, velocity, and acceleration evaluated
  from the IK joint solution;
- world-frame position and rotation-vector errors plus the complete IK
  result;
- canonical eight-joint position, sampled velocity and acceleration, and
  joint-limit margin.

Target Cartesian derivatives come directly from the selected scalar
profile. Joint velocity and acceleration are second-order finite-difference
estimates of the sampled IK path; the FK rates use those estimates. They do
not yet define a continuous joint interpolant for a hardware tracker.
`profile_derivative_discontinuity` marks samples where an ideal linear or
trapezoidal profile has no unique two-sided derivative.

Quaternion attitude is authoritative. Angular velocity and acceleration
are world-frame vectors, not derivatives of RPY angles. The plotter derives
and unwraps RPY only for display:

```sh
uv run --project tools tools/plot/ptp_trajectory.py ptp.csv \
  --output /tmp/ptp-review.png
```

The plot covers target versus FK TCP position and attitude, Cartesian
speed and acceleration, joint position, joint velocity and acceleration,
IK/FK errors, and minimum joint-limit margin. Use `--show` for an
interactive window. Without `--show`, `--output` is required so plotting a
completed bundle cannot modify it accidentally.

Use `--diagnostics FILE` to select another CSV path or `--no-diagnostics`
for ordinary non-bundle planning. A bundle always contains diagnostics.

Common settings can be overridden without editing the TOML file:

```sh
./build/apps/x7_plan_ptp --config plan.toml \
  --output trial.zvs --diagnostics trial.csv --motion-time 4 \
  --max-linear-velocity 0.04 --max-angular-velocity 0.4 \
  --sample-rate 200 --profile trapezoidal --no-strict-ik
```

#### Portable planning bundles

Create an immutable, self-contained archive by giving a directory that
does not yet exist:

```sh
./build/apps/x7_plan_ptp --config plan.toml \
  --bundle backups/pick-20260826 --motion-time 4
```

`--bundle` owns the trajectory and diagnostics locations and is therefore
exclusive with `--output`, `--diagnostics`, and `--no-diagnostics`. The
target is checked before the source configuration is loaded. An existing
directory, regular file, or symbolic link is refused without inspection
or modification, even if the source configuration is missing or malformed.
Failed creation removes its private staging directory and does not publish
a partial bundle.

A successful bundle contains:

```text
pick-20260826/
  source.toml
  plan.toml
  trajectory.zvs
  trajectory.csv
  manifest.toml
  model/
    crane_x7.ztk
    meshes/visual/...
```

`source.toml` is a byte-for-byte copy of the input. `plan.toml` records
the effective configuration after CLI overrides, with portable paths
`model/crane_x7.ztk`, `trajectory.zvs`, and `trajectory.csv`. The planner
reloads this copied configuration and generates the initial trajectory and
diagnostics from the copied model. Every relative `import:` used by the
model is copied with its directory layout; absolute imports and imports
that escape the model directory are refused.

`manifest.toml` records the bundle format version, rtctrl version, build
Git commit and dirty state, and the size and SHA-256 of every archived
file. The bundle is staged beside its destination and published with a
no-replace rename only after planning and hashing succeed.

Reproduce into a new output file without modifying the archive:

```sh
./build/apps/x7_plan_ptp \
  --config backups/pick-20260826/plan.toml \
  --output /tmp/pick-reproduced.zvs \
  --diagnostics /tmp/pick-reproduced.csv
cmp backups/pick-20260826/trajectory.zvs /tmp/pick-reproduced.zvs
cmp backups/pick-20260826/trajectory.csv /tmp/pick-reproduced.csv
```

For strict reproduction, build the Git commit named in `manifest.toml`.
Loading `plan.toml` resolves the model relative to the archive, so the
repository's current model is not used. `--bundle` is creation-only and
is not used for replay.

The planner checks kinematics and model joint limits, but it does not
perform collision checking or certify a trajectory for hardware. A
hardware tracking app must independently validate the file, starting
posture, joint rates, operating modes, and collision constraints
before enabling torque.

### Host-side computed-torque tracking

`x7_track_sim` and `x7_track` replay a ZVS reference with the same host-side
current controller:

```math
tau = ID(qref, dqref, ddqref) + Kp (qref - q) + Kd (dqref - dq)
```

The controller uses measured velocity directly. It has no host velocity
estimator, low-pass filter, integral term, per-joint gain scaling, friction
term, or current-mode settling controller. Those historical countermeasures
remain available in `arm::PracticalComputedTorque`, but the renewed app does
not select them. For the complete timestamped bundle workflow, hardware
procedure, and analysis commands, see
[Host-side controller comparison](host-side-controller-comparison.md).

Generate a synthetic reference, check the complete configuration, and run the
dynamics simulation first:

```sh
./build/apps/x7_plan_ptp --config config/ptp_example.toml
./build/apps/x7_track_sim --config config/track_example.toml --check
./build/apps/x7_track_sim --config config/track_example.toml \
  --motion /tmp/track-sim.zvs --log /tmp/track-sim.csv
```

A manually taught ZVS can be selected with `--reference`. Use the same
filtering decision made during the teaching review, commonly `--filter
low-pass` for raw taught motion. Synthetic planner output normally uses
`--filter none`.

Deliberately slow the reference without changing its path:

```sh
./build/apps/x7_track_sim --config config/track_example.toml \
  --playback-rate 0.5 --bundle /tmp/track-half-speed
```

A playback rate in `(0, 1]` multiplies reference velocity by the rate and
acceleration by its square. The total tracking duration is divided by the
rate. `--kp`, `--kd`, `--effort-limit-nm`, `--filter`, and `--interpolation`
are also shared by both frontends.

Both frontends first move to reference frame zero in servo position mode. The
hardware frontend settles there, stops the command thread, calculates gravity
current at that stationary posture, and performs the reviewed position to
current transition with the preload already staged. Tracking begins on fresh
current-mode feedback. No mode change occurs during motion.

Tracking error is assessed separately from execution status. The result stores
aggregate, per-joint RMS, and peak errors plus `tracking_pass`. Missing the
assessment thresholds does not abort or make an otherwise clean invocation
fail. The larger hard-error envelope, position gates, command rejection,
watchdogs, I/O checks, and verified shutdown remain active.

The hardware app is intentionally experimental and has not been validated on
the renewed path. The plain law was unstable in the historical campaign. Keep
the actuator cutoff in reach, use a short slow reference, inspect the complete
simulation first, and support the arm before ending the final hold.

```sh
./build/apps/x7_track --config config/track_example.toml \
  --playback-rate 0.5 --check
./build/apps/x7_track --config config/track_example.toml \
  --playback-rate 0.5 --bundle /tmp/track-campaign/hardware
```

Create the matching simulation at `/tmp/track-campaign/simulation` with the
same configuration and overrides. Do not run these commands back-to-back
without inspecting the simulation and preparing the hardware workspace.

Archive simulation and hardware runs beneath a common campaign directory, then
compare them:

```sh
uv run --project tools tools/plot/track_comparison.py /tmp/track-campaign \
  --output /tmp/track-campaign/comparison.png \
  --summary-csv /tmp/track-campaign/comparison.csv
```

The directory form expects `simulation/simulation.csv` and
`hardware/hardware.csv`. Two explicit CSV paths can be supplied instead.

`x7_track_sim` also accepts an optional `[simulation] link_force` spec, a
prescribed external force started at the first tracking cycle, after the
current-mode switch. See
[link-force disturbances](#link-force-disturbances-and-the-force-budget-screen).

### Manual motion teaching

`x7_teach` records a trajectory while an operator guides the arm. It supports
two acquisition modes:

- `torque-off` leaves every servo disabled and reads position, velocity, and
  current directly. This is the default and should be tried first.
- `gravity-compensation` uses the reviewed `x7_float` activation, calibrated
  gravity preload, soft-limit start gate, current-mode control cycle, servo
  watchdog, and host deadman. It requires the approved vendor-scale hardware
  configuration.

Both modes completed successfully on the physical arm 2026-08-28. The
recorded workflow was then exercised through dynamics simulation and
position/CBP hardware playback. This establishes the app workflow, not the
safety of an arbitrary taught path: every new recording still requires visual
inspection, simulation, preflight, and the normal hardware precautions.

Validate the configuration without opening the bus:

```sh
./build/apps/x7_teach --config config/teach_example.toml --check
```

For a torque-off recording, support the arm throughout the run. The first
Enter starts recording and the second Enter stops it:

```sh
run_stamp=$(date +%Y%m%d-%H%M%S)
./build/apps/x7_teach --config config/teach_example.toml \
  --mode torque-off --bundle "/tmp/teach-torque-off-${run_stamp}"
```

Gravity compensation adds a separate support confirmation. Keep supporting
the arm during activation, press Enter to start, guide the arm and press Enter
to stop, then support it from below and press Enter once more to disable
torque:

```sh
run_stamp=$(date +%Y%m%d-%H%M%S)
./build/apps/x7_teach --config config/teach_example.toml \
  --mode gravity-compensation \
  --bundle "/tmp/teach-gravity-${run_stamp}"
```

The recording stops automatically at `recording.max_duration_s` if the second
Enter is not received. In gravity-compensation mode, torque remains active
after that stop until the separate support Enter or
`finalization.operator_timeout_s`. Activation, start wait, recording, and
support wait share a hard 60 second torqued-session ceiling. A timeout or
unclean shutdown makes the command fail.

The hardware acquisition loop always reads at 100 Hz. The CSV retains those
raw samples across the complete session, including the start wait and the
gravity-mode support wait. It records phase transitions, measured state, and,
when gravity compensation is active, submitted and applied torque command
metadata. `recording.sample_rate_hz`, or `--sample-rate`, selects the uniform
1 to 100 Hz ZVS output rate. The app linearly resamples only the interval
between the start and stop events and does not smooth it. Use the filtering and
interpolation settings in `x7_follow` when preparing a manually taught
reference for replay.

Standalone output files are created exclusively and never overwritten:

```sh
./build/apps/x7_teach --config config/teach_example.toml \
  --output /tmp/pick-taught.zvs --log /tmp/pick-taught.csv \
  --sample-rate 50 --max-duration 20
rk_anim models/crane_x7/crane_x7.ztk /tmp/pick-taught.zvs
```

`--bundle` is mutually exclusive with `--output`, `--log`, and `--check`.
Its target must not exist and is refused before the source configuration is
loaded. A successful bundle contains the source and effective TOML files, the
hardware configuration, model and meshes, `trajectory.zvs`, `recording.csv`,
`result.toml`, and a SHA-256 manifest. The effective `teach.toml` uses paths
inside the bundle, so its configuration and model can be checked later with:

```sh
./build/apps/x7_teach --config /tmp/teach-torque-off-STAMP/teach.toml --check
rk_anim /tmp/teach-torque-off-STAMP/model/crane_x7.ztk \
  /tmp/teach-torque-off-STAMP/trajectory.zvs
```

To replay a taught motion, point `reference` in a copy of
`config/follow_example.toml` at the new ZVS. Run `x7_follow_sim` and inspect its
full-session log before considering hardware. A taught path records what the
operator did; it does not provide collision, speed, acceleration, or endpoint
safety certification.

The complete two-mode procedure, including immutable campaign storage, is in
[teaching playback and servo-mode comparison](teaching-playback.md).

### Servo-side trajectory following

`x7_follow_sim` and `x7_follow` run the same phase controller against the
dynamics simulator and the real arm. They delegate the feedback loop to each
Dynamixel servo. The host sends position or current-based-position commands
without a host-side tracking correction during the reference phase. This is
separate from the parked computed-torque `x7_track` app. Velocity mode is not
offered because replaying a position reference through Goal Velocity requires
a host-side position loop.

For a command-by-command position-versus-CBP campaign using a planned or
manually taught reference, see
[teaching playback and servo-mode comparison](teaching-playback.md).

Generate the example reference, validate the follow configuration, and run the
simulation first:

```sh
./build/apps/x7_plan_ptp --config config/ptp_example.toml
./build/apps/x7_follow_sim --config config/follow_example.toml --check
./build/apps/x7_follow_sim --config config/follow_example.toml \
  --motion /tmp/follow-sim.zvs --log /tmp/follow-sim.csv
rk_anim models/crane_x7/crane_x7.ztk /tmp/follow-sim.zvs
uv run --project tools tools/plot/follow_tracking.py /tmp/follow-sim.csv \
  --output /tmp/follow-review.png
```

Both output files cover the complete session: home positioning, home
correction and settling, reference tracking, and the final hold. The CSV also
records the reference and measured joint states, mode-native command,
submission receipt, applied target sequence, effort ceiling, and clamp/gate
flags. The plotter validates this schema and places its legends above the
traces so they do not obscure the data.

To compare archived position and current-based-position hardware runs, place
the bundles under `position/` and `cbp/` in one directory, then run:

```sh
run_dir=/tmp/follow-mode-hw-20260827-155637
uv run --project tools tools/plot/follow_mode_comparison.py "$run_dir" \
  --output "$run_dir/comparison.png" \
  --summary-csv "$run_dir/comparison.csv"
```

The comparison uses only tracking-phase samples, excluding home positioning
and the final operator hold. It prints aggregate and per-joint RMS and peak
errors, cycle-period statistics, rejected command receipts, clamp/gate events,
and command-application lag. The figure shows the shared reference with both
measured responses, together with per-joint error traces and RMS and peak bars.
Two CSV paths can be supplied instead of the common bundle directory. A
confirmed CBP `abort_hold` can be examined with the explicit
`--failure-analysis` shared-prefix mode documented in
[Teaching playback and servo-mode comparison](teaching-playback.md#simulate-both-playback-modes).

The checked-in `config/follow_example.toml` documents every option. Input paths
are relative to that TOML file. Output
paths are invocation-relative and are created exclusively; an existing file
is refused. The main processing controls are:

- `control.rate_hz`: one 20 to 200 Hz cycle rate for every phase. Hardware
  timing has been validated at 100 Hz; other rates print an experimental-use
  warning.
- `control.mode`: `position` or `current-based-position`. Current-based
  position requires one or eight positive
  `current_based_position.effort_limit_nm` values, each no greater than the
  deployment limit.
- `home`: linear, trapezoidal, or minimum-jerk PTP motion to the first
  reference frame. Duration is the greater of `motion_time`, when present,
  and the duration required by `velocity_limit`. Strict mode refuses tracking
  if the measured home error remains above `tolerance_rad` after bounded
  correction retries. Non-strict mode records and warns about that error.
- `reference_processing`: no filter, first-order low-pass, moving average, or
  Savitzky-Golay filtering, followed by linear or shape-preserving cubic
  interpolation at the control-cycle times. Filtering preserves the authored
  first and final frames. The interpolator provides joint position, velocity,
  and acceleration at arbitrary times even when the `.zvs` and control rates
  differ.
- `safety`: a one-time tracking warning, a sustained-error abort threshold and
  duration, and a larger immediate-error abort threshold. There is no strict
  endpoint convergence gate during tracking. These thresholds detect gross
  disagreement without turning ordinary servo following error into a phase
  transition.
- `finalization`: a positive `wait_time_s` holds for that duration. Zero keeps
  the final posture commanded until the operator supports the arm from below
  and presses Enter, bounded by `operator_timeout_s`. The nonblocking Enter
  check cannot starve the hardware command cycle.
- `simulation.link_force`: an optional prescribed link-force disturbance for
  `x7_follow_sim`; the hardware frontend ignores it. See
  [link-force disturbances](#link-force-disturbances-and-the-force-budget-screen).

This first version deliberately uses one homogeneous motor mode for home,
tracking, and finalization. Changing a Dynamixel operating mode requires
torque to be disabled. A mode change at the home-to-tracking boundary would
therefore introduce an unsupported gravity-drop interval. Supporting different
phase modes requires a separately reviewed in-place transition protocol.

The simulation converts position commands to bounded PD torque, then integrates
the robot dynamics. Current-based position uses the same position adapter with
the requested effort ceiling. These adapters verify phase logic,
interpolation, safety gates, and command saturation. They are not a
high-fidelity model of the Dynamixel firmware, current loop, friction,
backlash, or gear compliance.

#### Motor parameters and hardware run

An optional `motor_parameters` input accepts the versioned TOML produced by
`dxl_inspect dump-params`. Keep only the parameters reviewed for this run and
remove `operating_mode`: `control.mode` owns that register. Unknown motor IDs
are refused before bus contact. During activation the batch is applied and
read back transactionally while every servo is torque-off; incomplete rollback
aborts activation. Activation then checks Drive Mode again and refuses a
`drive_mode` with bit 3 (Torque On by Goal Update) set, since its goal snap
would switch torque on early. The bundle copies this exact parameter input.

After completing the hardware bring-up checklist and reviewing the simulation
log, use position mode for the first hardware trial:

```sh
./build/apps/x7_follow --config config/follow_example.toml --check
run_stamp=$(date +%Y%m%d-%H%M%S)
./build/apps/x7_follow --config config/follow_example.toml \
  --log "follow-hw-${run_stamp}.csv"
```

`--check` performs configuration, model, reference, joint-limit, velocity,
effort, and motor-parameter-file validation without opening the bus. A real run
uses the feedback-synchronized hardware cycle, servo and host watchdogs, stale
command rejection, and verified shutdown. Keep the actuator power cutoff in
reach. At completion, support the arm from below before Enter; torque-off makes
the arm fall limp. Any home refusal, tracking abort, I/O failure, operator
timeout, stale submission, or unclean shutdown is a failed run.

The run ends with the background thread's cycle statistics: the cycle,
overrun, stale and deadline-miss counts, a `hardware faults:` line (read and
write failures, maximum lateness, maximum feedback age at submission), and
`host-measured phases:` quantiles of each phase of the cycle. `--timing-log
FILE` (hardware only, not with `--bundle`; `x7_track` accepts it too) also
writes one CSV row of host stamps per background cycle, drained off the control
threads; an incomplete timing log fails the run. The `cycle` column numbers the
rows 1, 2, ... over the whole run, and `segment` counts background-thread runs:
`x7_track` restarts its thread at the mode switch, so its log has two.
`deadline_miss` marks a window that closed with no submission while a
controller was armed. After the arm is released the app also writes
`FILE.summary.toml`, which holds the run status, whether the log is complete,
and the cycle counters both when the controller finished and after the thread
stopped (an existing file is refused before the bus is touched). The
stamps are host
observations: `read_start_ns` is when the host began the feedback transaction,
not when the servos sampled, and `write_return_ns` is when the host's write
returned, not when the bytes left the adapter.

`--hold-current SECONDS` and `--sweep-current JOINT:AMPLITUDE:DURATION`
(hardware only; not with `--reference`, `--check`, or `--bundle`) replace the
configured reference with one built from the posture the arm is resting in.
The posture is read torque-off before activation. The hold keeps it; the sweep
moves one canonical arm joint (0 to 6) out by AMPLITUDE radians and back along
two minimum-jerk halves of DURATION/2 seconds each. Both references start
exactly at the measured posture, so the run never homes or corrects: there is
no homing or home-correction cycle, and every command is the reference itself.
It refuses before any motion command if the arm has moved more than 0.005 rad
from that posture by the time tracking would begin (status `home_refused`),
and it aborts tracking once any joint is 0.05 rad from the reference (status
`posture_departure`; a provisional bound, tighter than the general `[safety]`
gates). That check runs on each feedback sample before the reference is
commanded from it: the cycle whose feedback departed is answered with a hold at
that sample's posture, never with the reference. The generated
reference is written to `<log>.reference.zvs` (an existing file is refused) and
validated like any reference before torque-on. It requires `filter = none`,
since a filtered reference would no longer start at the posture. These modes
let a new control rate be exercised without a multi-joint homing motion: hold
first, then a wrist-only sweep (`--sweep-current 6:0.3:6`).

#### Portable follow bundles

Create a new immutable simulation archive:

```sh
./build/apps/x7_follow_sim --config config/follow_example.toml \
  --bundle backups/follow-sim-20260827
```

For hardware, replace `x7_follow_sim` with `x7_follow`. The requested bundle
path must not exist. It is refused before the source configuration is loaded,
and publishing uses a no-replace rename. `--check` and `--bundle` are mutually
exclusive. A completed archive contains `source.toml`, portable `follow.toml`,
the reference, deployment and optional motor parameter files, model and meshes,
the frontend outputs, `result.toml`, and a SHA-256 `manifest.toml`. Normal
controller refusals are archived with their result and full log; setup failures
remove the private staging directory.

Replay a simulation bundle into new files, leaving the archive unchanged:

```sh
./build/apps/x7_follow_sim \
  --config backups/follow-sim-20260827/follow.toml \
  --motion /tmp/follow-reproduced.zvs \
  --log /tmp/follow-reproduced.csv
cmp backups/follow-sim-20260827/simulation.zvs /tmp/follow-reproduced.zvs
cmp backups/follow-sim-20260827/simulation.csv /tmp/follow-reproduced.csv
```

For strict reproduction, build the Git commit recorded by the manifest. A
hardware replay is intentionally not expected to be byte-identical because
measured state and bus timing are physical inputs.

### Link-force disturbances and the force-budget screen

These tools support disturbance experiments in which a force acts on the arm
during motion and is then removed, so that the baselines here and controllers
in dependent projects can be compared under one loading rule. They provide a
reusable simulated disturbance and an offline load screen. Physical apparatus
operation and fuse qualification are outside this repository.

#### Link-force specification

One `rtctrl-x7-link-force` TOML file describes the disturbance for the
simulators, the force-budget screen, and external code
(`model::loadLinkForce`). `config/link_force_example.toml`:

```toml
format = "rtctrl-x7-link-force"
version = 1
link = "crane_x7_tcp_link"
point_link_m = [0.0, 0.0, 0.0] # in the link's own frame
magnitude_n = 3.0
direction_world = [0.0, 1.0, 0.0] # or anchor_world_m = [x, y, z]

[profile]
onset_s = 0.4
rise_s = 0.2
hold_s = 0.6
fall_s = 0.2
```

- `direction_world` is a fixed world direction, normalized on use.
  `anchor_world_m` instead pulls the application point toward a fixed world
  point, which models a cable over a pulley. Exactly one is required.
- The amplitude is `magnitude_n` times a profile that is zero before onset,
  rises over `rise_s` with a raised cosine, holds, and falls over `fall_s` with
  a raised cosine. Both ramps have zero slope at their ends, so the force has
  no steps. `rise_s` and `fall_s` must be positive and all four profile keys
  are required.
- The profile clock starts at the first tracking cycle (the feedback time of
  that cycle's state) and runs in elapsed tracking time. It is not scaled by
  `playback_rate`, so compare runs only at the same playback rate and
  reference processing.

Every controller receives the same scalar force profile under the same loading
rule. In anchor mode the realized world vector and joint torques depend on
where each controller holds the attachment point, so they are logged rather
than assumed equal. A fixed world direction is the simpler first comparison.

#### Simulating a disturbance

Point the simulation table of a follow or track configuration at a spec:

```toml
[simulation]
link_force = "link_force_example.toml" # relative to this config
```

`x7_follow_sim` and `x7_track_sim` load the spec during `--check`, reject an
unknown link and an onset at or after the end of the run (tracking plus final
hold), and warn when the profile outlasts the run. The force is added to the
forward dynamics as `J^T f` after the actuator effort clamp, so it is never
truncated by the effort limits and the controller sees it only through motion.
`SimArm::setDisturbance`, the older constant joint torque, is applied before
that clamp instead.

Besides the main log, a run writes `<log stem>_disturbance.csv` (in a bundle,
`simulation_disturbance.csv`) with one row per simulator step attempt. Each row
records the attempt index, the step's `start_seq`/`end_seq` in the main log's
`feedback_seq` numbering, its sim-time bounds, the last completed substep's
force, application point and joint torques, and the force and joint impulses
of the completed substeps. Within a substep the force is constant at its value
at the substep start, so the impulses are exactly what the integrator applied.
A substep that contains the end of the rise, the end of the hold, or the
release ends there, so every phase of the profile is sampled even when it is
shorter than the integration step (`integration_step_s`). A pulse shorter than
one control period, or than one integration step, therefore still appears in
its row's impulse. A phase shorter than the integration step is applied as one
constant sample, though: the shape, and with unequal ramps the impulse, is
resolved only to the integration step.

Join the two logs by seq, never by timestamp. The main row with feedback seq
`s` joins the complete row with `end_seq = s` (the step that produced it) and
the row with `start_seq = s` (the step that followed it). Some rows are
unmatched by design:

- the initial main row has no preceding step;
- the final successful step has no later main row;
- a rejected step, and every `fault_latched` row after it, has no later main
  row;
- a track main row recorded without a step (an assessment abort) has no
  following step.

Zero-substep rows repeat their start time and seq. Keep the unmatched rows in
any analysis.

Once a spec is set, every substep is accounted strictly. When a nonzero force
is requested, an undefined direction (an anchor within 1 mm of the point) is
`anchor_fault` and a non-finite force is `non_finite_force`; for every
substep, a failed dynamics solve is `solve_failed` and a non-finite
acceleration or state update is `non_finite_state`. The update is checked
before the joint stops, which could otherwise clip an infinite position to a
finite limit. A zero requested force (before onset, after
release, or a zero magnitude) never evaluates the direction. A rejected
substep commits nothing: the state and the clock stay at the last completed
substep, and the simulator latches. It then refuses feedback and commands,
records `fault_latched` for further steps, and still deactivates. The run
fails with the status printed. Failing to write a disturbance row is
different: the physics stays complete and feedback stays valid, but the step
and the run fail because the log is incomplete.

`JointState::tau` in the main log keeps its meaning: the servo-equivalent
torque before the model-coordinate effort clamp. Under saturation it can
differ from the effort the dynamics used, so only the disturbance log is exact
about what was applied. The tracking-error columns measure error against the
time-indexed reference. Analysis of rejoining the path after a delay belongs
to the controller under study and must separate path deviation from delayed
progress.

Bundles archive the spec as `link_force.toml`, write
`link_force = "link_force.toml"` into the portable configuration, and add
provenance to `result.toml`: `link_force_enabled`, `link_force_started` (the
tracking start was reached), and `link_force_applied` (a completed substep
applied a nonzero force) with the first and last application times. A replay
reproduces all three outputs byte for byte. Hardware frontends ignore the key,
print a notice that it is simulation-only, and record
`link_force_enabled = false` with a note: an archived simulation spec is not
evidence that any apparatus applied a force.

#### Force-budget screen

`x7_force_budget` is a model-based screen with this contract: compute the
largest force amplitude satisfying user-supplied joint holding-torque
allowances at sampled reference poses under a quasi-static model. It is not a
hardware safety or fuse rating. It never opens the bus.

```sh
./build/apps/x7_plan_ptp --config config/ptp_example.toml
./build/apps/x7_force_budget --config config/force_budget_example.toml
```

At every sample (`N = ceil(duration * sample_rate_hz)` intervals, endpoints
included, one sample for a zero duration) it evaluates the gravity load `g`
at the reference pose and the joint torque per newton `a = J^T u` of the
spec's application point and direction. The bound requires feasibility for
every amplitude from zero up to it, `|g_i - a_i F| <= allow_i` for all
`0 <= F <= F_max`:

- a joint whose gravity load already exceeds its allowance is infeasible,
  even if some positive force would compensate it;
- otherwise the joint bound is `(allow_i + sgn(a_i) g_i) / |a_i|`, computed
  without avoidable overflow;
- `a_i = 0` imposes no bound from that modeled constraint (`inf`), which never
  means unlimited physical loading;
- a bound that cannot be represented, a non-finite pose, gravity, point, or
  torque coefficient, and a degenerate anchor are failed evaluations.

The amplitude bound is the minimum over joints and samples, reported with the
binding joint and the earliest binding time, plus a disturbance-only bound
that ignores gravity. The whole reference path is screened, and denser
sampling is not a continuous-path guarantee. The tool prints the bound, the
planned `magnitude_n`, and a headroom ratio. The ratio reads `n/a` when the
planned magnitude is zero, the bound is unbounded, or the evaluation failed.
Only a successful evaluation whose planned magnitude is within the bound
prints `within the supplied sampled model allowances` and exits 0. Exceeding,
infeasible, and failed evaluations exit 1 and still write the CSV. Invalid
input exits 1 without one. The CSV begins with `#` lines that carry the
contract and qualification, then one schema-versioned row per sample.

`budget.joint_allowance_nm` (one or eight values) is an engineering input
that this screen does not establish. Actuator effort limits, such as the
torque constant times the current limit or the ceilings derived for the EFL
study, describe actuator and model effort, not allowable external mechanical
loads. The screen excludes motion transients, off-path yielding of compliant
controllers, fuse release, friction, bearing and bracket loads, and the
individual finger-linkage loads behind the gripper's reduced torque. Selecting
a physical fuse, including its release tolerance and transient loading, is a
separate engineering decision.

#### Using a link force from your own controller

Dependent projects drive the same disturbance through the library. Set the
spec before the run, start its clock when tracking starts, and attach the
interval log:

```cpp
#include "rtctrl/arm/link_force_log.hpp"
#include "rtctrl/arm/sim_arm.hpp"
#include "rtctrl/model/link_force.hpp"

const auto spec = model::loadLinkForce("config/link_force_example.toml");
arm::LinkForceCsvLog log("run_disturbance.csv");  // exclusive; outlives sim
arm::SimArm sim(options);
sim.setLinkForce(spec);    // strict accounting from here on, force still zero
sim.linkForceLogTo(&log);  // one row per step() attempt
sim.setMode(arm::ControlMode::Position);
sim.activate();
// ... at the first tracking cycle, with that cycle's feedback state:
sim.startLinkForce(state.t);
// ... after the run:
const bool clean = !sim.linkForceFaulted() && !sim.linkForceLogFailed() &&
                   log.close();
```

`model::evaluateForceBudget` and `model::writeForceBudgetCsv` expose the
screen in the same way.

## Writing a controller (the bridge)

A controller is one function, written once, run anywhere:

```cpp
#include "rtctrl/arm/runner.hpp"

struct MyController : arm::Controller {
  explicit MyController(const arm::JointState& start) {
    zVecCopyNC(start.q.get(), home.q.get());  // capture home ONCE
  }
  void update(const arm::JointState& state, arm::JointCommand& cmd,
              double t) override {
    (void)state;
    cmd.mode = arm::ControlMode::Position;      // or Velocity / Current
    zVecCopyNC(home.q.get(), cmd.q.get());      // hold home + offset
    const double ramp = std::min(1.0, t / 3.0); // no step at t = 0
    zVecElemNC(cmd.q.get(), 6) += 0.3 * ramp * std::sin(t);
  }
  arm::JointState home;
};
```

Two safety habits are baked into that shape (they are what
`examples/x7_wave.cpp` does): the reference is anchored to a
*captured* posture, never an absolute value that would command a jump
from wherever the arm actually is, and the offset ramps in from zero
so the first command equals the measured posture.

**In simulation** (roki forward dynamics, deterministic, no hardware):

```cpp
#include "rtctrl/arm/sim_arm.hpp"

arm::SimArm::Options opt;
opt.initial_q8 = {0, 0.6, 0, -1.2, 0, -0.5, 0, 0.2};
arm::SimArm sim(opt);
sim.setMode(arm::ControlMode::Position);
sim.activate();                       // no motion commanded
arm::JointState start;
sim.readState(start);
MyController c(start);
arm::run(sim, c, /*seconds=*/10.0);   // read → update → write → step
```

**On the robot** (identical controller code; this listing is written
as an in-repo program: the verified-shutdown guard it uses is the
apps' shared plumbing, not part of the installed library API):

```cpp
#include "rtctrl/arm/real_arm.hpp"
#include "rtctrl/dxl/port.hpp"
#include "rtctrl/hw/crane_x7.hpp"
// Repository-internal: the x7_* apps' shared plumbing lives under
// apps/, NOT in the installed rtctrl:: API — in-repo programs include
// it relatively (examples/ does exactly this):
#include "../apps/common/x7_common.hpp"

auto config = hw::Config::load("config/crane_x7.toml");
dxl::Port port(config.port, config.baudrate);
hw::CraneX7 hardware(port, config);
hardware.onEscalate([&port] { port.close(); });  // deadman → bus silence

arm::RealArm robot(hardware);
if (!robot.setMode(arm::ControlMode::Position)) return 1;  // must match config
if (!robot.activate()) return 1;  // verifies servos, arms watchdogs, snaps goals
// Verified shutdown from here on: CraneX7's DESTRUCTOR deliberately
// does not torque off, so every exit after activation must deactivate
// and CHECK the result — the x7_* apps share x7::ShutdownGuard
// (apps/common/x7_common.hpp), which also silences the bus on an unclean
// deactivation so the servo watchdogs halt the arm.
x7::ShutdownGuard shutdown{hardware};
arm::JointState start;
if (!robot.readState(start)) { shutdown.run(); return 1; }
MyController c(start);
const bool ok = arm::run(robot, c, 10.0);
const bool clean = shutdown.run();  // deactivate + verify; quiesce on failure
return ok && clean ? 0 : 1;
```

(`examples/x7_wave.cpp` is a complete example using this pattern,
including the `apps/` header the same relative way, runnable against
`dxl_emu` or the robot.)

`arm::run` returns false for several distinct reasons. Pass an
`arm::RunReport` as its last argument to learn which: it names the end
(`arm::describe(report.end)`: a failed read, a feedback gap or over-long
interval, a rejected command, an observer veto, a failed step, and so on),
the cycle, and the sequence numbers and timestamps of the last accepted and
the final sample. The report is filled during the run and read at its end,
so nothing is printed per cycle; `x7_wave` prints it on an abort.

`readState` gives positions, velocities, and torque estimates
($\hat\tau = k_t\,i$). On hardware it returns a fresh sample while that
sample's bounded command window is open; `step()` blocks until the next
successful feedback read and returns `false` after a safety escalation. The
shipped controllers `arm::GravityComp`, `arm::ComputedTorque`, and the retained
historical `arm::PracticalComputedTorque` follow
exactly this pattern; see the
[theory documents](../theory/gravity-compensation.md) and their
sources for worked examples.

### The reply-paced 1 kHz loop

`arm::ReplyPacedArm` is a second real-robot `arm::Arm`, for current-mode
control near 1 kHz. It has no background thread and no host timer: the
calling thread sends the feedback read, waits for the reply and writes the
command straight after it, so the USB adapter's 1 ms receive tick paces the
loop. Drive it with `arm::run(..., &report, arm::replyPaced1kHzPolicy())`,
the limits agreed for that regime. The design, the limits and how to run it
are on [near-1 kHz control](../hardware/near-1khz.md); the dated
measurements are in [the study's record](../records/near-1khz.md). The
components of this loop are described in
[architecture](architecture.md#the-near-1-khz-loop).

A program of your own on this loop starts from `arm::replyPaced1kHz()`
(the loop's numbers), `arm::CurrentSession` (the start in current mode and
the verified shutdown) and `arm::runReplyPaced()`; the motion stop, the
stop on Ctrl-C and the per-cycle log are library classes as well.
[Writing your own 1 kHz controller](own-1khz-controller.md) walks through
`examples/x7_float_1khz.cpp`, the smallest such program.

`x7_float --loop reply` runs the gravity float on this loop. Every gate of
the default loop stays as it is (vendor calibration, exclusive `--log`,
soft-limit start check, gravity preload, release marker, verified shutdown).
The float has run on the arm on this loop since 2026-11-30
([record](../records/near-1khz.md#measurements-2026-11-30-torque-on)). Its
logs are not acceptance evidence for the float, whose acceptance was defined
at 100 Hz; the default, `--loop grid`, is the session accepted at 100 Hz.

```sh
./build/apps/x7_float --config config/crane_x7_vendor_scale.toml \
  --loop reply --rt-priority 80 --rt-cpu 3 --log float-reply-01.csv \
  --evaluation-time 5 15
```

`--rt-priority N --rt-cpu C` run the control thread under SCHED_FIFO on a
dedicated CPU, since the bounded read busy-polls; a refused policy stops the
app before any bus contact, and a run without a priority warns that its
timing is not representative. The log keeps the default loop's columns and
adds `# loop: reply` with the loop's parameters to the header and
`# reply_paced:` lines with its counters, why the arm stopped (`stop=`), the
end reason (`operator_end=1` for the operator's second ENTER), the number of
ignored presses and the number of console lines dropped as a footer.
`tests/integration/check_float_log.py --reply` validates such a log, and
every other mode refuses it (the M-GC3 acceptance was defined at 100 Hz);
`tools/rate_limits.py` checks it against the 1 kHz limits.

`x7_float` never tells the operator when to let go, on either loop, and
both transitions of a normal run happen at the operator's command. The
operating system only reports that a line was accepted, not that anyone has
seen it: on a pseudo-terminal (any terminal emulator, ssh, tmux) whose
reader has stopped, a line can be displayed long after it was written, even
after the run has ended and the arm is limp. So no output may be what
authorizes a physical release:

1. Before the switch to current mode the instructions say to keep
   supporting the arm, that the program never says when to let go, that
   the first ENTER marks the operator's own release and that a second
   ENTER ends the run. They also give the timers: the run ends the
   evaluation time after the first ENTER when no second one comes, or 8 s
   after the start without any, and the arm then goes limp. In a
   feel-check, torque stays enabled until the outer deadline after ENTER.
2. Whatever is waiting on standard input when the run starts was typed
   before it was live and is discarded. No key is accepted until a read
   has found standard input empty: the app reads and discards at most 16
   times per cycle, normally all in the first cycle, and goes on in the
   next cycles while input is still waiting (a terminal hands over one
   line per read, so a longer queue of lines would otherwise outlast one
   cycle's reads). On a terminal, a typed Ctrl-D (a read of zero bytes)
   is not an empty input, since a line can be queued behind it: only a
   read that reports nothing waiting is. Only then a `READY` line says
   that the float has started and to keep supporting the arm. Input that
   never goes quiet
   gets no `READY`: the run ends 8 s after the start as a void attempt
   and says so.
3. When the arm is steady, the operator presses ENTER while releasing it.
   ENTER is a newline; other bytes are never a press. ENTER only marks
   the time: the first press after `READY` sets
   the marker and the log's `released` column in that cycle, and a
   `release marker recorded` line says how the run ends. Without ENTER
   within 8 s of the run's start (not of `READY`: a delayed `READY` leaves
   less time) the run ends as a void attempt.
4. To end the run, the operator takes hold of the arm again and then
   presses ENTER a second time: the run ends in that cycle and the arm
   goes limp in their hands. The press is the last row's `operator_event`.
   An ENTER within 1 s of the previous ENTER (the marker or another
   ignored press) is ignored (`ENTER ignored`), so a double press, or the
   repeats of a held key less than 1 s apart, do not end the run at the
   moment of release. The app sees only newline arrivals: any ENTER that
   arrives 1 s or more after the previous one ends the run. So: tap ENTER
   once; to finish, take hold of the arm, pause at least one second after
   the last ENTER, then tap ENTER once more. Without a
   second ENTER the evaluation time is the backstop, so keep a hand under
   the arm. A run the operator ended is never acceptance evidence:
   `check_float_log.py` validates it only with `--operator-end` (a
   reply-paced log says `operator_end=1` in its footer).
5. In a feel-check there is no second-ENTER end: presses after the marker
   are `EVENT MARK`s and torque remains enabled until the outer deadline.

In reply mode the thread that writes these lines is the one doing the bus
IO, so it never waits for the terminal. Each line is written once, without blocking,
through a file description of its own (standard output's flags are left
alone). A line the console refuses (a flow-stopped terminal, one whose
emulator has left about 16 kB unread, a full pipe) is dropped and counted
in the footer's `console_lines_dropped`; it is never retried and never ends
or changes the run, since the operator may already have let go. A line
that reaches the operator late, after the run, still tells nobody to let
go. Standard output may be a terminal, a pipe, a socket or `/dev/null`. A
regular file is refused before any bus contact, because a write to it can
wait on its storage inside the control loop; pipe the output instead
(`| tee float-reply-01.txt`). Any other kind of standard output is refused
too. Nothing else is printed during the run.

#### The joint PD on this loop (`x7_pd`)

`x7_pd` is the same program as `x7_float` with one addition: one arm
joint runs `arm::JointPd`, a PD with gravity feedforward, while every other
joint floats; with `--joint all` all seven arm joints run it at once. The
control law is on [the joint PD](../theory/joint-pd.md). The wrist's and the
elbow's gain ladders and candidate A (below) on every arm joint have run on
the arm, candidate A also on all seven joints together (the sittings are in
[the study's record](../records/near-1khz.md)). It takes the float's options
except `--feel`, plus:

- `--joint NAME` (default `wrist`): the joint under the PD, one of the
  seven arm joints (the gripper is not offered; `--joint all` is described
  further down). `pan` is the shoulder pan
  (canonical joint 0, servo ID 2), `tilt` the shoulder tilt (1, ID 3),
  `twist` the upper-arm twist (2, ID 4), `elbow` the elbow (3, ID 5),
  `forearm` the forearm twist (4, ID 6), `flex` the wrist flex (5, ID 7)
  and `wrist` the wrist rotation (6, ID 8). The wrist and the elbow each
  have their own gain ladder and reference motion; the other five have
  neither and run candidate A only (`--level A`, below). Every joint but
  the wrist runs on the reply-paced loop only. `--velocity-hysteresis` is
  offered at the wrist's gain levels and, on every joint, with
  `--level A`.
- `--loop grid|reply` (required here; there is no default): on the 100 Hz
  loop only the wrist's level 1 runs, without `--velocity-hysteresis`.
- `--level N` (the wrist and the elbow only; required, 1 to 3): the gain
  level, softest first. On the other joints `--level A` is required.
- `--level A` (every joint, the capital letter, `--loop reply` only):
  candidate A, one stiffer setting outside any ladder with its own cap on
  the feedback torque, from the per-joint table `arm_pd::kJoints` in
  `crane_x7_tuning.hpp`: 8 Nm/rad, 0.25 Nm s/rad and a cap of 1.0 Nm on
  the pan, the tilt, the twist and the elbow, 5 Nm/rad, 0.25 Nm s/rad and
  0.5 Nm on the forearm, the flex and the wrist. Only the elbow's are its
  own; the others are first figures borrowed from the elbow or the wrist,
  and the table still holds them. The last runs on the arm set other
  values for some of them with `--gains` (below); those per-joint settings
  are kept apart, in `arm_pd::kAllJointTrack`. It runs as a hold, as a hold
  with one reference step (`--step`, below) or following a recorded motion
  (`--track`, below), each with or without `--velocity-hysteresis`;
  `--move` is refused.
  Once the elbow's friction lets go it returns the forearm
  fast, up to about 2 rad/s in simulation, which is where the motion
  stop acts; where friction plus an opposing load reach the cap it does
  not return at all. For the other joints the program gives no figure: its
  instructions printed before the switch say that how fast the joint
  returns is not yet known.
- `--step positive|negative` (with `--level A` only):
  candidate A's reference step. 8 s after the release marker the joint's
  reference moves in that direction of the joint, all at once, and stays
  there (its speed is 0 throughout): by 10 degrees on the pan, the tilt,
  the twist and the elbow, by 5 degrees on the forearm twist, the wrist
  flex and the wrist rotation (in simulation a 10 degree step on these
  three, with little friction, reaches the motion stop's 2 rad/s). On the elbow positive
  straightens it and negative bends it further; on the pan positive swings
  the whole arm counterclockwise seen from above and negative clockwise;
  on the other joints the instructions name the joint's own direction.
  The joint's moving part (the forearm on the elbow) then swings
  about that far by itself, fast (about 2 rad/s in simulation on the
  elbow; the program gives no figure for the other joints), or does
  not move at all if friction holds it; either way the PD keeps pushing
  with up to candidate A's cap until the run ends, and the moving part may
  swing when it is touched. A step run is therefore ended with the arm
  untouched: hands
  stay off from the marker on, the second ENTER is pressed without taking
  hold, and it only requests shutdown, as a timeout does: the arm is
  treated as powered until `RUN OVER` confirms torque-off (the console's
  instructions and the marker's line say so, in place of the hold's
  "take hold, then ENTER"; a reported shutdown fault in its place means
  the arm must still be treated as powered). The same holds after a step that was not taken with
  the joint off its place: the hold still pushes it back. The direction is
  the operator's choice, never
  swapped: with less than the step plus 10 degrees of clearance (20
  degrees, 15 on the three small joints) between the joint and its soft limit on that side at the
  marker, or with the joint outside its limits, the step is refused (one
  console line) and the joint holds for the whole run. The step is taken
  only from rest: when its time comes, every reading of the joint in the
  last 0.5 s must lie within 1 encoder count of where it was at the
  marker; otherwise it is dropped for good (one console line with the
  joint's distance in counts, `move_refused=2` in the log's summary) and
  the run goes on as a hold. One console line
  marks the cycle in which the step takes effect. `--step` is refused
  before any bus contact without `--level A` (with a gain level, or
  without a level), with `--move` or `--breakaway`, with any other word, or
  given twice; `--level A` without `--step` is the hold, unchanged. The
  log's `# pd:` line says `motion=step amplitude_rad=0.174532925` and
  `move_delay_s=8`, and its summary records the step in the motion's
  keys (`move_started`, `move_amplitude` with the step's sign,
  `move_refused`); `check_float_log.py --pd` recomputes the reference row
  by row from them.
- `--track FILE.zvs [--speed-stop RAD_S]` (with `--level A --loop reply`
  only): candidate A follows the joint's own column of a recorded motion.
  The file is loaded and checked before any bus contact (evenly spaced
  frames, the joint at least 10 degrees inside its limits throughout, a
  peak speed of at most half the speed stop, a window long enough for the
  whole track); a failed check refuses the run with its reason. 3 s after
  the release marker the reference moves the joint to the motion's first
  posture (at most 0.25 rad/s), rests there for 1 s, follows the motion
  and then holds its last posture. If the joint is not within 5 degrees of
  that posture and slower than 0.5 rad/s over the last 0.5 s of the rest,
  the motion never starts (`NOT ARRIVED`); if it stays more than 20 degrees
  off its moving reference for 0.5 s, the track ends (`TRACK LOST`). In
  both cases the joint stays powered and holds where it is. These
  settings are the same on every joint. A feedforward is added outside the
  cap and the total is bounded, from the joint's row of the table: at
  most 1.0 Nm and 1.5 Nm in all on the pan, the tilt, the twist and the
  elbow, 0.5 Nm and 1.0 Nm on the forearm, the flex and the wrist. A track
  run's motion stop has no displacement limit, only the
  speed limit set by `--speed-stop` (0.5 to 6 rad/s, default 4); it ends
  like a step run, with the arm untouched. The log adds a `# track:` line
  (with the file's SHA-256, never its name), nine columns and a
  `# track_summary:` line.
- `--move` (with a gain level, so on the wrist and the elbow only): one
  reference motion out and back, slowly (wrist 0.3 rad,
  elbow 0.2 rad), starting 2 s after the release marker. The direction is
  chosen at the marker from the room to the joint's limits; with too
  little room, or with the joint outside its limits at the marker, the
  motion is refused and the joint holds. Without `--move`
  the joint holds its position.
- `--velocity-hysteresis` (the wrist's gain levels, and `--level A` on
  every joint): the velocity estimate that keeps
  encoder flicker out of the damping torque. It costs stability margin in
  simulation and is not the default (see
  [the record](../records/near-1khz.md#the-velocity-estimate-and-the-ripple)).
  With it the
  console's controller line and headline say `velocity hysteresis on`, and
  the log's `# pd:` line carries its two values.
- `--rest-on-grid` (`--level A` on every joint, in a hold or with
  `--step`; refused with `--track`, `--breakaway` and at a gain level):
  a reference at rest is placed on the encoder's grid, a whole number of
  counts (0.088 degrees) from the reading at the release marker. A hold
  is not changed (its reference is that reading). A step lands on the
  nearest count: 57 counts (5.01 degrees) where the table says 5 degrees,
  114 counts (10.02 degrees) where it says 10. Without it a 5 degree step
  ends 0.11 count from a reading, where the proportional term cannot
  reach zero. The option was added to test whether that made the shoulder
  pan swing after its steps. It did not: a hold with its reference on a
  reading swung as well, so the option is no remedy for the swing (see
  [the record](../records/near-1khz.md#the-pans-step-with-the-grid-is-not-taken-a-hold-on-a-reading-swings-too-2026-12-08)).
  Not the default. With it the console's controller line and headline say
  `references at rest on the encoder grid`, and the log's `# pd:` line
  ends with `ref_grid_rad=0.00153398079`.
- `--gains KEY=VALUE[,KEY=VALUE...]` (`--level A` on every joint, in a
  hold, with `--step` and with `--track`; refused with `--breakaway` and
  at a gain level): sets candidate A's figures for this run only. The keys
  are `kp` [Nm/rad], `kd` [Nm s/rad] and `cap` [Nm] (the bound on the
  feedback torque), and with `--track` also `ff_friction` [Nm] (the
  feedforward's friction level), `effort` [Nm] (the bound on feedback
  and feedforward together), and `ff_lift` and `ff_lower` (no unit: the
  friction level's share of the joint's gravity term while the reference
  lifts the joint against gravity, and while it lowers it; the level is
  then `ff_friction` plus that share of the gravity term's size, on the
  pan, the tilt, the twist and the elbow only); give any of them, and a
  key not given keeps the joint's table value (the table has no share:
  0). Each value must lie within the option's bounds, a safety gate and
  not a recommendation: on the pan, the tilt, the twist and the elbow
  `kp` 1 to 40, `kd` 0.05 to 1, `cap` 0.1 to 3, `ff_friction` 0 to 1,
  `effort` at most 4 and `ff_lift` and `ff_lower` 0 to 0.6; on the
  forearm, the flex and the wrist 1 to 20, 0.05 to 0.5, 0.1 to 1, 0 to
  0.2 and at most 1.5, and `ff_lift` and `ff_lower` are not offered.
  In a track run `effort` (given or the table's) must be at least `cap`
  (given or the table's), and a list must change at least one value.
  Anything else is refused before any bus contact, with its reason. The
  console then says that the joint runs with its own gains and names the
  candidate A figures they replace; the log's `# pd:` line keeps
  `level=A`, carries the values in force and ends with `gains=own`, and a
  track's `# track:` line carries its friction level and effort limit.
  Every track log's `# track:` line ends with `ff_load_lift` and
  `ff_load_lower`, the two shares in force (0 without the keys; a log
  written before they existed lacks them and means 0).
  `check_float_log.py --pd` checks such a log against the bounds instead
  of the table, and `pd_step.py` measures its step with no verdict (exit
  status 4).
- `--lift-only` (`--joint tilt` with `--step` only; refused before any
  bus contact without `--step`, on any other joint, with `--track`, with
  `--breakaway`, at a gain level, or given twice): the step is taken only
  when it lifts the arm against gravity. At the release marker the
  program reads the tilt and its gravity term; a positive step needs a
  negative reading (the tilt leaning forward) and a positive gravity term,
  a negative step a positive reading and a negative gravity term, both
  strictly. Otherwise the step is refused as it is without room: the tilt
  holds, one console line gives the reading and the gravity term, and the
  summary says `reference step REFUSED (with --lift-only: ...)`. The room
  check still comes first. The same test runs again when the step's time
  comes, in the controller's update that would take the step, on that
  update's reading and gravity term and only once the rest check has
  passed: the floating joints can change the gravity term in the 8 s
  between, and the reading can move by one count inside the rest band. A
  step that no longer lifts the arm then is not taken: the tilt keeps
  holding at its anchor, one console line (`tilt reference step NOT taken
  (t=...): with --lift-only ...`) gives both values, and the summary says
  `NOT taken` with them. It was added after a positive step taken with the
  tilt leaning back (+43.7 degrees, gravity term -0.51 Nm) went with
  gravity and the arm dropped. Not the default. With it the instructions
  say so, the log's `# pd:` line carries `lift_only=1` (after
  `ref_grid_rad`, before `gains=own`), `# pd_summary:` may say
  `move_refused=3` (the step dropped at its time as not a lift), and a
  `# pd_lift:` line follows the summary: for the engagement and for the
  step's time, whether the test ran, the reading and the gravity term it
  ran on at full precision, and its result, then the step's sign.
  `check_float_log.py --pd` accepts the key on the tilt's step logs only,
  requires that line with it (and refuses it without), recomputes each
  result from the logged values, and ties those values to the engaging
  row and to the deciding row (`q1`, and `tau_request1` less `pd_tau` as
  the gravity term) within the rows' print.
- `--joint all` (with `--level A --loop reply` only): candidate A on all
  seven arm joints at once, each with its own figures. The gripper is never
  put under the PD: it floats throughout (its gravity term only). Without a
  motion option the run is a hold: from the first ENTER on every arm joint
  is held where it was at that moment. With `--track` the seven joints
  follow one recorded motion together (next item). No other motion is
  offered. Refused before the log is created and before any bus contact,
  each with one line that names the option: `--breakaway`,
  `--breakaway-ceiling`, `--step`, `--lift-only`, `--move`,
  `--rest-on-grid`, `--feel`, a level other than `A` (or none) and a loop
  other than `reply` (or none). `--velocity-hysteresis` is accepted and
  applies to every joint: the velocity filter, the hysteresis and the gain
  ramp are the same on all seven. `--gains` then takes the form
  `--gains NAME:KEY=VALUE[,KEY=VALUE...]` and may be given once per joint,
  `NAME` one of the seven joint names. The keys and their bounds are the
  single joint's (above): `kp`, `kd` and `cap`, and with `--track` also
  `ff_friction` and `effort`; `ff_lift` and `ff_lower` are refused on every
  joint. A joint that no `--gains` names keeps its row of the table. A
  value without a `NAME:` prefix, an unknown name, a joint named by two
  values, nothing after the colon, and a list that changes none of its
  joint's values are refused with their reason, as is everything the
  single joint's list is refused for. In a hold the motion stop keeps its
  usual limits (30 degrees, 2 rad/s). The run ends as a step run does, with
  the arm untouched, the hold too: every joint may still push, so the
  second ENTER is pressed without taking hold and only `RUN OVER` confirms
  torque-off.
  The instructions printed before the switch list each joint's figures
  (and, where `--gains` set them, the candidate A figures they replace).
  The log says `# run_mode: arm-pd`. Its `# pd:` line carries the shared
  settings (`joints=0-6 level=A`, the velocity filter, the hysteresis, the
  ramp, `motion=hold` or `motion=track`) and ends with `gains=own` when
  any joint ran with its own figures. One `# pd_joint:` line per joint
  follows, with the joint's `kp`, `kd` and `cap_nm` in force and
  `gains=table` or `gains=own`. Each row appends one group of columns per
  arm joint N (0 to 6), in the joints' order: `pd_q_refN`, `pd_dq_refN`,
  `pd_vN`, `pd_tauN` and `pd_flagsN` (bit 0 set when the cap acted, bit 1
  when the feedforward's bound acted, bit 2 when the effort limit acted).
  After the loop's footer come `# pd_summary:` (the engagement only), one
  `# pd_joint_summary:` line per joint (the updates in which its cap, its
  feedforward's bound and its effort limit acted, and the rows on which
  the limiter clamped or gated its command) and `# motion_stop_summary:`.
  The console's closing block starts `all-joint PD, candidate A on all
  seven arm joints` and gives the outcome and one line per joint with the
  same counts.
- `--joint all --track FILE.zvs [--speed-stop RAD_S]`: every arm joint
  follows its own column of the one recorded motion. The file is loaded
  and checked before any bus contact as for one joint, for each of the
  seven columns (at least 10 degrees inside the model's limits, a peak
  speed of at most half the speed stop, each refusal naming the joint),
  and the window against the shortest home move. The clearance is checked
  again against each servo's own soft limits right after the activation.
  The track's timing and watches are the single joint's (above), taken
  over all seven joints. At the release marker one home move is decided
  for all of them: it starts 3 s after the marker and lasts as long as the
  joint farthest from its first posture needs at no more than 0.25 rad/s
  and 1.0 rad/s^2, and the `arm track set` line gives its length, that
  joint and when the motion would start. With a joint outside its limits
  at the marker, or a home move too long for the window, the track is
  refused (`arm track refused`) and every joint holds for the whole run.
  After the home move the references rest 1 s on the first posture, follow
  the motion and then hold its last posture; one console line marks each
  change (`arm home move started`, `arm references on the motion's first
  posture`, `arm motion started`, `arm motion over`). Three watches can
  end the track, each line naming the joint that broke it: `arm NOT
  ARRIVED` (in the last 0.5 s of the rest a joint more than 5 degrees from
  its first posture or faster than 0.5 rad/s, so the motion never starts),
  `arm TRACK LOST` (during the home move or the motion a joint more than
  20 degrees off its moving reference for 0.5 s) and `arm TRACK STALLED`.
  The stall watch exists only here; one joint's track has none. It acts
  during the home move and the motion: a joint whose feedback stays at
  its cap, on one side, for 1.0 s without its reading travelling 0.5
  degree the way it is pushed ends the track. The watch starts again
  whenever the joint has travelled that far, stops when the cap does not
  act, and is not kept over the rest before the motion; the loss watch is
  decided first. It is for a joint that stands still while its reference
  stays within 20 degrees of it, which the loss watch cannot see. In all
  three cases the run goes on: every arm joint stays powered and holds
  where it is. The motion stop is the track's: no displacement limit, only
  the speed limit of `--speed-stop` on any arm joint. The run ends with
  the arm untouched, as above. The closing block says how the track ended
  (`recorded motion followed from t=... to its end, then its last posture
  held`, `NOT ARRIVED`, `TRACK LOST`, `TRACK STALLED`, `track REFUSED`, or
  that the run ended before or during the motion) and gives the home
  move's length and the joint that set it. In the log each `# pd_joint:`
  line adds the joint's column (first and last value, range, peak speed
  and acceleration) and its feedforward figures and effort limit in
  force. The `# track:` line keeps the keys every joint shares (the
  file's SHA-256, never its name, and the shared track settings) and
  carries `stall_time_s` and `stall_progress_rad`. Each joint's column group
  becomes `pd_q_refN`, `pd_dq_refN`, `pd_vN`, `pd_tauN`, `pd_ddq_refN`,
  `pd_ff_modelN`, `pd_tau_ffN`, `pd_tau_appliedN` and `pd_flagsN` (the
  reference, its rate, the velocity estimate, the feedback torque, the
  reference's acceleration, the chain model's feedforward term, the
  bounded feedforward and the torque added to the gravity term), and one
  `pd_track_state` column ends the row (0 none, 1 pending, 2 home move, 3
  rest on the first posture, 4 following the motion, 5 done, 6 not
  arrived, 7 held after a loss or a stall). A `# track_summary:` line
  comes before `# motion_stop_summary:` with the track's times and the
  arrival, loss and stall watches' records (`stall_joint`,
  `stall_progress`, `stall_error`, `stall_since`, `stall_t`).
  `check_float_log.py --pd` accepts a track log only with
  `--track-motion FILE.zvs`: the file's SHA-256 must be the log's, and
  every joint's reference is compared with the motion row by row.
  `tools/pd_track.py`, `tools/pd_phases.py` and `tools/pd_osc.py` report
  every joint of such a log.

```sh
./build/apps/x7_pd --config config/crane_x7_vendor_scale.toml \
  --loop reply --rt-priority 80 --rt-cpu 3 --level 1 --move \
  --log <unique name>.csv
```

The settings of the last qualified runs on the arm with all seven joints
(2026-12-10, from the closing section of
[the study's record](../records/near-1khz.md#where-the-study-stands-at-its-close-2026-12-10)),
from the repository root with the motion file's path for `MOTION` and a new
name for `LOG`:

```sh
./build/apps/x7_pd --config config/crane_x7_vendor_scale.toml \
  --loop reply --rt-priority 80 --rt-cpu 3 --joint all --level A \
  --gains pan:kd=0.375,ff_friction=0.03 \
  --gains tilt:kp=12,kd=0.5,cap=2,effort=2.5,ff_friction=0.45 \
  --gains twist:kd=0.3125,ff_friction=0.03 \
  --gains forearm:ff_friction=0.02 --gains flex:ff_friction=0.08 \
  --gains wrist:ff_friction=0.02 --gains elbow:ff_friction=0.3 \
  --velocity-hysteresis --track MOTION --speed-stop 2 \
  --evaluation-time 40 --log LOG 50
```

The same per-joint settings are in the library as
`rtctrl::arm::tuning::arm_pd::kAllJointTrack` (`crane_x7_tuning.hpp`). The
run itself, step by step, is on
[near-1 kHz control](../hardware/near-1khz.md#running-the-joint-pd-on-all-joints).

The release procedure is the float's: support the arm, wait for `READY`,
press ENTER as you let go, and press ENTER again, holding the arm, to end
the run (a step run, a track run and every `--joint all` run end with the
arm untouched instead, as described above). The joint floats with the rest
of the arm until that first ENTER; from then on the PD holds it where it
was at that moment. Its feedback torque is capped at 0.5 Nm at a gain
level and at candidate A's own cap with `--level A` (1.0 Nm on the elbow,
or the run's own with `--gains`). After the first ENTER the run ends by
itself, with the arm limp (`MOTION STOP`), if any arm joint moves faster
than the speed limit, averaged over 50 ms, or farther than the
displacement limit from where it was at that ENTER. The limits are 2 rad/s
and 30 degrees, except in a track run, which has no displacement limit and
takes its speed limit from `--speed-stop` (default 4 rad/s). Nothing ends
a run on tracking error: a track's `NOT ARRIVED`, `TRACK LOST` and
`TRACK STALLED` end the track only and leave the joints powered, so the
power cutoff stays within reach. Runs are demonstrations (default window
30 s; the float's 10 s acceptance window is refused), and their logs
validate only with `check_float_log.py --pd`. The control law is on
[the joint PD](../theory/joint-pd.md), and the loop and its use on
[near-1 kHz control](../hardware/near-1khz.md). The gain levels, the
simulation results and each sitting on the arm are in
[the study's record](../records/near-1khz.md).

`tools/pd_hold.py LOG.csv [--rule 2026-12-03|2026-12-04]` scores a hold
log of the wrist or the elbow (any level) against the owner's criteria
for a hands-off hold, over the 6 s that start 0.5 s after the gain ramp has
completed: every encoder reading within one count of the reference's
(H1), the PD's feedback torque within 0.12 Nm (H2), and its RMS over the
last 2 s against that over the first 2 s (H3). Two rules say which of
them decide. Under the default, `2026-12-04` (the owner's decision of
that day), H1 and H2 decide and H3 is recorded with no figure: its two
RMS values and their ratio are printed, with what the original figure
(last at most 1.5 times first) would have said, and it never makes a
`MISS`. `--rule 2026-12-03` applies the original rule, under which H3
decides too, so that a log scored before the change replays to its
recorded verdict. The output names the rule it applied. It prints
`PASS`, `MISS` (naming each deciding criterion missed) or
`INDETERMINATE` (no release marker, the run or the motion stop ending
before the window's end, or more than 2 ms between rows in the window,
measured on the log's `feedback_time` stamps where it has them, since the
`t` column is rounded to 0.1 ms),
with the share of readings off the reference's count over the first and
last 2 s, the measured torque and the velocity estimate beside, and
exits 0, 1 or 2 accordingly (3 for a log it refuses, a move or a
breakaway probe, and for an unknown rule).
The criteria's figures were chosen for the elbow's candidate A, and no
pass figures are set for the other five joints: on their logs it prints
the same measures with no verdict, says that no pass figures are set for
the joint (`NONE`, naming it by its `--joint` name), and exits 4.
A step run is scored too: its window ends before the step.
It scores the rows only: whether the hands were off is not recorded.

`tools/pd_step.py LOG.csv` scores candidate A's reference-step response
on the elbow against the owner's criteria (chosen for the elbow's
candidate A and its 10 degree step), over the 4 s after the step: started (more
than 2 counts toward the new reference within 0.5 s), at rest within 2 s,
peak 10 ms encoder speed at most 2.0 rad/s with the motion stop not
firing, overshoot at most 5 degrees, and the residual recorded. The peak
10 ms encoder speed is the encoder's displacement over 10 ms, both
readings inside the 4 s; the same over 20 and 50 ms, the servo's own
velocity reading and the host's estimate are printed beside it. A joint
that never starts is a `MISS` and is reported as "did not start". A
motion stop recorded within the 4 s is always a `MISS` on the speed
criterion, whatever else the rows lack. Otherwise the run is
`INDETERMINATE` when it ends less than 4 s after the step, when the step
was refused or not taken, when rows are missing from 0.5 s before the
step on, or when a reading of the 0.5 s before the step lies more than
1 count from the anchor's. It scores the response to a step of the
reference; recovery from an external push is a separate capability. Exit
statuses as `pd_hold.py`: on the other six joints, where no pass figures
are set, it prints the measures with no verdict (`NONE`, exit 4).

`--breakaway positive|negative` (with `--joint elbow --loop reply` only)
probes the elbow's response to a growing bias torque instead of running a
PD. The elbow floats like every other joint (no feedback at all). Once the
whole arm has stayed within 2 encoder counts for 2 s after the first ENTER,
a bias torque is added to the elbow in the chosen direction of joint 3,
0.025 Nm every 0.5 s up to the run's ceiling, and removed when a sustained
displacement of the elbow is detected (3 counts in the bias direction for
5 ms). The ceiling is 0.6 Nm unless `--breakaway-ceiling <Nm>` gives
another, a multiple of 0.025 Nm (anything else is refused before any bus
contact). The maximum is 2.0 Nm: a higher request is capped at it, with a
warning before the run, a note in the instructions and a sentence after
the run.

What a run reports, in the reviewer's terms: the first commanded bias at
which a sustained displacement was detected, and the highest level held
for its full 0.5 s with none detected. That is an observation under this
dwell and this threshold, not a bracket of the elbow's static friction: a
joint whose friction is only just exceeded slides too slowly to reach the
threshold within a level, so the detection can come a level late. A run
that reaches its ceiling reports "none detected through" the ceiling,
which is not a lower bound on the friction; a higher ceiling is chosen for
a later run only after such a result in a run matched to the reference
posture, on the owner's decision. A run whose staircase ends with a
displacement seen but not yet confirmed is INCONCLUSIVE: neither a
detection nor a "none detected" result, and never a reason to raise the
ceiling. There is no result when the arm is not still within 8 s of the
release marker, when the elbow moves against the bias, when another arm
joint moves more than 6 counts, when the current limiter clamps or gates
the elbow's command, or when the motion stop ends the run first.

The option refuses `--level`, `--move`, `--velocity-hysteresis` and
`--feel`. Its defaults grow with the ceiling: the window covers the 8 s
for the arm to settle, the whole staircase and 2 s more, at least 40 s,
and the outer duration is the window plus 10 s (40 s and 50 s at 0.6 Nm,
50 s and 60 s at 2.0 Nm). A shorter `--evaluation-time` is kept, with a
warning that the run can end before the staircase reaches its ceiling. During
the probe the motion stop allows the elbow 5 degrees from where it was at
the first ENTER (the other joints keep 30 degrees and every joint 2 rad/s).
The console states each step of the probe (never an instruction). The log
says `# run_mode: elbow-breakaway`, adds a `# probe:` line (with the
run's `ceiling_nm`), four columns and a `# probe_summary:` line (with the
release posture), and validates with `check_float_log.py --pd`, which
recomputes the probe from the rows.

`--breakaway positive-negative` or `negative-positive` runs both
directions in one launch, the first word's first, so that the two
staircases share one posture without the arm being placed twice by hand.
The first staircase is exactly the one-direction probe. When it ends with a
detection or at its ceiling, the arm keeps floating and the second
direction follows with a still window of its own: the whole arm within 2
counts for 2 s again, within 8 s of the first staircase's end. Its
staircase starts only at the first one's posture: shoulder tilt, upper-arm
twist, elbow, forearm twist and wrist bend each within 3 degrees of where
they stood still for the first staircase, and the elbow's gravity term
within 0.05 Nm. Otherwise the second direction ends as `posture_changed`
with no bias (the console and the log name the joint and the amount). Any
other end of the first staircase ends the probe, and the motion stop, the
limiter and every refusal above act as in a one-direction run. The ceiling
applies to each staircase. The default window covers both (two settling
deadlines, two staircases and 2 s, at least 40 s: 42 s at 0.6 Nm, 50 s at
0.8 Nm); above 0.8 Nm that default would exceed the reviewed 50 s maximum
and is refused, and an explicit `--evaluation-time` of at most 50 s is
kept with a warning that the second staircase may not reach its ceiling.
The console lines carry the leg (`breakaway probe 1/2`, `2/2`). The log's
`# probe:` line says `legs=2` with the posture tolerances (a one-direction
log says `legs=1`), the rows add `probe_leg` (0 before the probe starts,
then 1, and 2 from the row after the one that ended the first staircase),
and a `# probe_summary2:` line follows the `# probe_summary:` line with
the second leg's result, how far the elbow's still position was from the
first leg's (`excursion_rad`) and what the posture check found. Two levels
at one posture are still two detections, not a friction and a gravity
error: the second leg starts from a joint the first may have moved, and
which direction goes first is to be alternated across launches.

`tools/breakaway.py` reports one or more such logs. A run the motion stop
ended starts with a `*** MOTION STOP ... ***` banner, and its observed
travel is computed from the rows through the tripping sample, from the
still position and from the release posture. A run the control loop
itself ended (the arm refused a read or a command, for example after a
stall of the host) starts with a `*** LOOP STOP ... ***` banner that names
the end and says how long after the probe's end it came; what the probe
recorded before it is kept and shown. The first log is the
reference: every other run's still posture (shoulder tilt, upper-arm
twist, elbow, forearm twist, wrist bend) and gravity term are compared with
its, against a tolerance predeclared for the first sitting (3 degrees per
joint, 0.05 Nm), so a changed load shows before results are combined. The
combined detections per direction take only runs that detected a
displacement, were not ended by the motion stop (`--include-stopped` puts
those back, marked) or by a loop stop (never put back) and match the
reference; stopped, inconclusive and unmatched runs are listed as excluded
pending review, with the reason.
With both directions present it also prints the mean and half-difference
of the two directions' median detected biases, which by themselves measure
neither the friction nor a gravity error.
A two-direction log gives one entry per leg (`LOG [leg 1]`, `LOG [leg 2]`),
the first leg's travel counted up to the row where the second staircase
began, and one line under "within-launch pairs": the two detected biases
with their mean and half-difference when both legs detected and no stop
ended the run, otherwise why there is no pair. The second leg's entry
gives the observed inter-leg displacement (the signed difference of the
two settled elbow positions). Its approach side is taken only from the
first leg's motion and the settling after it, and is "unresolved" when
the elbow never was 10 counts away in that time: the operator's placement
before the first leg is not the approach to the second.

The current limiter's flag on a command reaches the app one sample later.
The app ends a leg on such a flag, but the flag of a leg's last biased
command arrives after the leg's end, when its result already stands. The
tool therefore reads the applied records itself: a leg with a clamped or
gated biased command starts with a `*** LIMITER ... ***` line, keeps and
shows what it recorded, and is excluded from every combination pending
review (never put back by `--include-stopped`); its launch gives no pair.

```sh
./build/apps/x7_pd --config config/crane_x7_vendor_scale.toml \
  --loop reply --rt-priority 80 --rt-cpu 3 --joint elbow \
  --breakaway positive --breakaway-ceiling 0.8 --log <unique name>.csv
uv run --project tools python tools/breakaway.py <unique name>.csv
```

```sh
./build/apps/x7_pd --config config/crane_x7_vendor_scale.toml \
  --loop reply --rt-priority 80 --rt-cpu 3 --joint elbow \
  --breakaway positive-negative --log <unique name>.csv
```

A start that fails before the control loop (in activation or in the switch
to current mode) names the step, the servo and what the servo did:

```text
position activation failed: P-gain write failed on id 3 (no reply (timeout), comm -3001)
mode switch failed: mode switch failed mid-sequence; release confirmed (every servo acknowledged zero current and torque off); first failure: operating-mode write on id 5: the servo answered with status error 0x07 (access error)
```

`no reply (timeout)` is a servo that stayed silent, `corrupt reply` a
garbled answer, and a status error an answer that refused the write (with
`hardware alert set` when the servo's Hardware Error Status is not zero).
The arm is limp after either failure: start again under a new log name, and
keep the message if it repeats.

```cpp
#include "rtctrl/arm/crane_x7_tuning.hpp"
#include "rtctrl/arm/joint_pd.hpp"

namespace wrist = rtctrl::arm::tuning::wrist_pd;
rtctrl::arm::JointPd pd(chain, map);            // gravity on every joint
const auto& level = wrist::kLevels[0];
pd.setJoint(wrist::kJoint, level.kp, level.kd,  // plus a capped PD here
            wrist::kTorqueCapNm);
pd.setVelocityFilterTau(wrist::kVelocityFilterTau);
rtctrl::arm::run(arm, pd, 10.0, nullptr, &report,
                 rtctrl::arm::replyPaced1kHzPolicy());
```

### Logging from a control loop

Do not write files from `update()`, a `CycleObserver`, or anything else on the
control thread. A buffered write to a regular file can block in the kernel for
tens to hundreds of milliseconds (journal commits, device power states, other
processes' `fsync` calls; a 162 ms append was measured on the development
workstation). On hardware a 25 ms stall makes `arm::run` abort on the feedback
gap (a 10 ms stall under `arm::replyPaced1kHzPolicy()`), and a 250 ms stall
trips the submission deadman. Queue the rows through
`util::AsyncWriter` instead; every app run log uses it:

```cpp
#include "rtctrl/util/async_writer.hpp"

util::AsyncWriter log("run.csv");  // exclusive creation; starts its writer thread
log.appendf("t,q0\n");
log.commitRow();
// per cycle: format in memory and queue; the file is never touched here
log.appendf("%.4f,%.6f\n", t, zVecElemNC(state.q.get(), 0));
if (!log.commitRow()) { /* a row was dropped or a write failed */ }
// after the shutdown:
const bool log_ok = log.close();  // drains, flushes, closes
```

The queue is bounded (4 MiB by default, about 30 s of a 100 Hz log with
1.2 kB rows), so a commit never allocates or waits for the file. The writer
thread hands the queue to the file every 20 ms; that interval is nominal,
since a blocked write delays the next one. A row that does not fit, and any
failed write or flush, latches the writer: later rows are refused and
`close()` returns false, so a log is either complete or reported incomplete,
never silently gapped.

Failure detection is asynchronous and has no time bound. A write's failure is
known only when the write returns: while a write is blocked in the kernel,
commits keep succeeding and `ok()` stays true. The failure then surfaces at the
next `commitRow`, and `close()` always reports it. A queue overflow is reported
by the commit that hits it. A killed process loses the unwritten part of the
batch being written (up to the queue capacity) and every row queued behind it
(up to the capacity again), so up to about 8 MiB with the default; without a
blocked write that is about the last 20 ms of rows.

Whether a failed log aborts the run is the application's decision. `x7_follow`
and `x7_track` abort once a failure is known, as they always did on a failed
write. `x7_float`, `x7_gravity_demo`, and `x7_teach` finish the session,
because an abort would de-torque an arm the operator may already have
released, and then void it.

A per-cycle `.zvs` export (the joint sequence `rk_anim` replays) follows the
same rule: `model::AsyncZvsWriter` writes `model::ZvsWriter`'s format byte for
byte, with the file I/O on a writer thread, and `x7_wave --zvs` uses it.
`ZvsWriter` itself writes on the calling thread, so it is for offline tools
only.

## Talking to servos directly

For tools and experiments below the bridge:

```cpp
#include "rtctrl/dxl/port.hpp"
#include "rtctrl/dxl/sync_group.hpp"

dxl::Port port("/dev/ttyUSB0", 4000000);
dxl::SyncGroup group(port, {2, 3, 4, 5, 6, 7, 8, 9});
group.setupIndirect();                 // once, torque OFF (EEPROM-gated)

std::vector<dxl::Feedback> fb;
group.readAll(fb);                     // ONE bus transaction, SI units
port.write8(8, dxl::reg::kLed.addr, 1);
```

The `dxl_inspect` app is this API as a CLI. In tests, substitute
`emu::FakePacketIO` for `Port` behind the same `PacketIO` interface,
or run against `dxl_emu`'s pseudo-terminal with `Port` itself.

### Measuring bus and cycle timing

`x7_bus_timing` measures the bus with every servo torque-off and never writes
Torque Enable or Drive Mode. A timing run refuses, before any write, a servo
with torque on or with Drive Mode bit 3 (Torque On by Goal Update, firmware
v45 and later) set, since on such a servo a goal write switches torque on.
`--inventory` reports each servo's bus-timing registers (Return Delay Time,
Status Return Level, baud register, firmware), its Drive Mode and the USB
adapter.
A timing run replays one mode's exact per-cycle traffic at a fixed rate and
writes one CSV row of host stamps per cycle plus a summary:

```sh
./build/apps/x7_bus_timing --inventory --out inventory.toml
./build/apps/x7_bus_timing --rate-hz 500 --profile current --duration 60 \
  --log bus-current-500hz.csv
```

`--confirm-writes` (each unchanged production write followed by a read of the
last servo's Model Number) and `--drain` turn it into a calibration run that
observes transport timing. `--read-path bounded` receives the grouped
read through the bounded path of control-rate Phase R (35 ms budget and an
equal guard by default, `--budget-ms` and `--guard-ms`), after a read-only
check of the bus profile. `dxl/wire_budget.hpp` gives the analytic wire bytes of each
cycle, and `x7_controller_bench` measures controller computation without a bus.
`tools/timing_summary.py` reduces probe logs and app `--timing-log` files to
measured, estimated and envelope quantities. The procedure that uses them is
[control-rate qualification](../hardware/control-rate.md);
`tools/e1_prod.sh` and `tools/e1_cal.sh` run its torque-off E1 step.

On the library side, `hw::CraneX7::Options::timing_ring_capacity` enables the
per-cycle `hw::CycleRecord` ring that `popCycleRecord()` drains, and
`CycleStats::timing` always holds host-measured histograms of every phase of
the background cycle. `util::RealtimePolicy` applies a SCHED_FIFO priority,
CPU affinity, memory lock or fine timer slack to the calling thread, all or
nothing.

### Backing up and restoring motor parameters

`dxl_inspect dump-params` captures the configuration and tuning
XM430-W350/XM540-W270 registers in a versioned TOML document. With no ids it
scans the complete Protocol 2.0 id range; trailing ids select only those
motors. Use `-` instead of a filename for machine-readable standard output.

```sh
# All motors found on the bus
./build/apps/dxl_inspect --port /dev/ttyUSB0 dump-params x7-params.toml

# Only ids 2, 3, and 8
./build/apps/dxl_inspect --port /dev/ttyUSB0 \
  dump-params selected-params.toml 2 3 8
```

Each `[[motor]]` records its id, model number, firmware version, and a
`[motor.parameters]` table. Values are raw control-table integers. The dump
includes communication settings for audit completeness, but the loader treats
`baud_rate`, `secondary_id`, `protocol_type`, `status_return_level`, and
`startup_configuration` as dump-only. The communication fields can remove the
response path needed to verify and roll back the transaction. Startup
configuration can enable torque automatically after power-on, which is outside
this loader's torque-off contract.

To apply a file, leave only the parameter keys that should be enforced, edit
their values, and run:

```sh
# Apply entries for every motor in the file
./build/apps/dxl_load_params --port /dev/ttyUSB0 x7-params.toml

# Apply only the id 2 entry
./build/apps/dxl_load_params --port /dev/ttyUSB0 x7-params.toml 2
```

The loader parses and validates the whole file before opening the bus. It then
requires every selected motor to match the recorded model and report torque
off, and completes all preflight reads before its first write. Unchanged values
are skipped to avoid EEPROM wear. Changed values are read back exactly. A
failure triggers best-effort rollback and reports whether rollback was fully
verified. Operating-mode changes reset gains and profiles in XM firmware, so
the loader snapshots and restores any such fields omitted from the file.

The document is intentionally strict: unknown keys, duplicate ids, invalid
register widths, and unsupported operating-mode values are errors. Runtime
state such as torque enable, Bus Watchdog, goals, telemetry, LEDs, and indirect
address mappings is not part of a parameter dump.

## Testing your additions

- Pure logic → Catch2 unit test (`tests/unit/`), label `unit`.
- Anything touching the bus → drive it against `emu::FakePacketIO`
  (fast) and, if it exercises new wire behavior, the pty fixture
  (`tests/integration/`).
- Anything producing motion → acceptance test on `SimArm` first;
  hardware only after (that ordering is the project's core rule,
  though sim passage is necessary, not sufficient: the rigid-joint sim
  cannot certify gains against gear elasticity; see the
  [computed-torque theory notes](../theory/computed-torque.md#what-the-hardware-taught-us)).
- Line-speed/serial-timing behavior is invisible to pty tests
  (a lesson learned the hard way; see the hardware findings in
  [history.md](../records/history.md)): budget a hardware check for it.

## Conventions

- Conventional Commits; a commit is a module plus its tests.
- Canonical joint order everywhere above the `dxl` layer.
- SI units (rad, rad/s, Nm, A, V) outside `dxl/conversions.hpp`;
  raw servo units never leak upward; the deliberate exceptions are
  the servo-parameter passthroughs (operating-mode codes and the raw
  profile registers on `CraneX7`), which stay in register units by
  design.
- New mi-lib quirks belong in the repo guidance (CLAUDE.md gotchas)
  and the project memory: several cost hours to discover.
