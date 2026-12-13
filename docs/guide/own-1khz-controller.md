# Writing your own 1 kHz controller

This page is for someone who wants a program of their own on the
reply-paced 1 kHz loop: a current-mode controller that is not `x7_float`
or `x7_pd`. Everything it needs is in the library; the smallest complete
program is `examples/x7_float_1khz.cpp`, and this page walks through it.

How the loop works and what it measured on the arm is on the
[near-1 kHz page](../hardware/near-1khz.md). The rules for code on the
control thread are in the
[architecture page](architecture.md#rules-for-code-on-the-control-thread).

!!! warning "Hardware"
    `x7_float_1khz` has run on the emulator only. A program of your own
    climbs the same ladder as every controller here: simulation, the
    emulator, then the arm, with the actuator-power cutoff within reach
    ([bring-up checklist](../hardware/bringup.md)). The owner's reviewer is
    consulted before the first torque-on with a new control loop.

## What the library gives you

| Piece | Header | What it does |
|---|---|---|
| `arm::replyPaced1kHz()` | `arm/reply_paced_1khz.hpp` | Every number of the loop: the read path, the stop rules, the runner's limits, the log queue size |
| `arm::CurrentSession` | `arm/current_session.hpp` | The start in current mode and the verified shutdown, in a fixed order |
| `arm::TorqueScale` | `arm/current_start.hpp` | The command torque scale your program expects its config to carry |
| `arm::runReplyPaced()` | `arm/current_session.hpp` | One run: switch to current mode, cycles, shutdown, with nothing that can wait in between |
| `arm::Controller` | `arm/runner.hpp` | The interface your controller implements |
| `arm::GravityComp`, `arm::JointPd` | `arm/gravity_comp.hpp`, `arm/joint_pd.hpp` | The two shipped controllers |
| `arm::configureJointPd()` | `arm/joint_pd_setup.hpp` | A `JointPd` from rows of the tuning table |
| `arm::MotionEnvelope`, `arm::MotionStopObserver` | `arm/motion_envelope.hpp` | The motion stop: displacement and mean speed per joint |
| `util::StopSignal`, `arm::SignalStopObserver` | `util/stop_signal.hpp`, `arm/stop_observer.hpp` | Ctrl-C ends the run through the verified shutdown |
| `arm::CycleLog` | `arm/cycle_log.hpp` | One CSV row per cycle, written off the control thread |
| `util::OperatorConsole`, key reader | `util/operator_console.hpp`, `util/key_reader.hpp` | Console lines and the ENTER key without ever waiting |
| Track pre-checks | `arm/track_start.hpp` | A recorded motion against limits, speed and window before it is followed |
| `arm::LaggedArm`, `arm::GapArm` | `arm/lagged_arm.hpp`, `arm/gap_arm.hpp` | Simulation with command latency, encoder counts and missed cycles |

## The minimal program

`examples/x7_float_1khz.cpp` floats the arm under gravity compensation.
Its `main` is these steps, in this order.

**1. The loop's numbers.** Take the preset and change a field only with
a reason you can state.

```cpp
const arm::ReplyPaced1kHz loop = arm::replyPaced1kHz();
```

**2. The log and every other thread, before the real-time policy.** A
thread created after the policy is applied inherits it and starves behind
the control loop.

```cpp
util::AsyncWriter::Options log_options;
log_options.capacity_bytes = loop.log_capacity_bytes;
util::AsyncWriter log(log_file, util::AsyncWriter::AdoptStream{}, log_options);
const util::StopSignal stop_signal;   // Ctrl-C becomes a request
```

**3. The session, opened.** The torque scale is stated; there is no
default.

```cpp
arm::CurrentSession::Options options(arm::TorqueScale::vendor());
options.session = loop.session;   // the 1 kHz read path
options.port = port;              // the device the operator named
options.realtime = realtime;      // SCHED_FIFO and a CPU, or nothing
arm::CurrentSession session(options);
if (!session.open(config_path)) { /* refused before any bus contact */ }
```

**4. Everything slow, before the hold.** The model, the controller, the
observers, and what the operator must read (printed and flushed).

```cpp
model::ChainModel chain(model_path);
model::JointMap map(chain);
arm::GravityComp controller(chain, map);
arm::CycleLog cycle_log(log);
EndKeyObserver end_key(&cycle_log);              // ENTER ends the run
arm::MotionStopObserver motion_stop(arm::MotionEnvelope(limits), &end_key);
arm::SignalStopObserver observer(&motion_stop);  // Ctrl-C ends the run
```

**5. The hold, the preload, the run.**

```cpp
if (!session.hold()) { /* refused; see session.error() */ }
const std::vector<double> preload = arm::gravityPreload(
    session.config(), chain, map, session.heldFeedback());
const arm::ReplyPacedResult result = arm::runReplyPaced(
    session, preload, controller, seconds, &observer, loop);
```

After `hold()` the servos hold the arm in position mode. `runReplyPaced`
switches to current mode with the preload, starts the cycles at once, runs
until the time is up or something ends the run, and performs the verified
shutdown. When it returns the arm is limp, and `result` says how the run
ended and whether the shutdown was confirmed.

!!! warning "No waiting between the hold and the run"
    Nothing talks to the bus between `hold()` and the switch, and the
    servos' Bus Watchdog halts them after 100 ms of silence. A halted
    servo refuses goal writes: a switch after a longer silence would carry
    a preload the servos drop, and the arm would fall under a loop that
    looks healthy. Compute only the preload there. No model load, no
    prompt, no output. `enterCurrentMode()` refuses the switch and
    releases the arm when more than half the watchdog time (50 ms) has
    passed since the activation. The time is the interval the servos were
    programmed with (units of 20 ms, at most 2.54 s), and the check is the
    host's clock: it catches a program that waits there, and certifies
    nothing about a servo's state.

!!! warning "`refused (activation)`: torque state unknown"
    When `hold()` fails with `Refusal::kActivation`, the activation's
    rollback was best effort and is not verified. Treat the torque state
    as unknown: stay clear and cut the servo power
    ([bring-up checklist](../hardware/bringup.md)). Every other refusal
    after the activation ends with the verified shutdown, and only that
    may be reported as a limp arm.

**6. After the run.** Close the log (file I/O is allowed again), print the
result, and never print a success line over an unconfirmed shutdown.

To make it your own controller, replace `GravityComp` in step 4.

If the controller or an observer throws during the run, `runReplyPaced`
runs the verified shutdown and throws the exception on.

## Your controller

```cpp
class MyController : public arm::Controller {
 public:
  void update(const arm::JointState& state, arm::JointCommand& cmd,
              double t) override {
    cmd.mode = arm::ControlMode::Current;
    // cmd.tau[i] = ... for the 8 joints, in Nm
  }
};
```

`update` is called once per feedback sample with the sample's measured
time. The rules that matter at 1 kHz:

- The first two calls both carry `t = 0`.
- A missed adapter tick makes a 2 ms interval. Filters and differences
  use the measured interval, never a constant 1 ms.
- No allocation, no file I/O and no blocking output in `update`.
- About 200 microseconds of host work per cycle, the controller and the
  observers together.
- Start from `arm::GravityComp`'s torque and add yours: without the
  gravity term the arm falls.

The current limiter and the position gate of `hw::CraneX7` act on every
command; they bound the current, not the motion. The motion stop below
bounds the motion.

## The start, and what you can change

The order of the start is fixed. Its values are options of
`arm::CurrentSession::Options`:

| Option | Default | What it changes |
|---|---|---|
| `torque_scale` | none: it must be stated | The scale the config has to carry |
| `session` | the 100 Hz session | `replyPaced1kHz().session` for the 1 kHz loop |
| `port` | the config's | The serial device |
| `start_limit_buffer_rad` | 0.05 rad | How close to a soft limit a start is refused |
| `realtime` | nothing | `SCHED_FIFO` priority and CPU of the control thread |
| `customize` | none | A change to the loaded config, validated again; it may not change an operating mode |
| `on_escalate` | none | A callback after the port was closed on a deadman escalation |

The preload is an argument of `enterCurrentMode()` or `runReplyPaced()`:
the gravity current of the loaded model (`arm::gravityPreload`), or your
own currents, for example from a model with a payload. A preload the
current limiter would clip is refused, because a clipped preload cannot
hold the arm.

### The torque scale

The config's `command_torque_scale` scales every torque on its way to a
current. The repository's default config carries 1.0 on every joint, and
that is the configuration of the 2026-07-29 float incident. So a program
says which scale it expects, and the start is refused when the config
carries another:

```cpp
arm::TorqueScale::vendor()          // the vendor vector, as x7_float requires
arm::TorqueScale::given({0.80, 0.66, 0.80, 0.80, 0.80, 0.80, 0.80, 0.80})
arm::TorqueScale::fromConfig()      // whatever the file carries
```

`vendor()` is the only scale a float has been accepted with on the arm.
`given()` is for a calibration of your own; it protects against loading
the wrong file. With `fromConfig()` the program takes the responsibility
for the file. `hw::Config::load` restricts every scale to 0.5 to 1.0 in
each case.

## The motion stop

A healthy bus and a capped feedback torque do not bound the motion: the
gravity term is not capped. `arm::MotionEnvelope` watches the measured
posture from the sample it is armed on:

- **Displacement:** a joint further than its limit from the posture at
  the arming ends the run.
- **Speed:** a joint whose mean speed over the window exceeds its limit
  ends the run. The mean is a displacement over at least one window (50
  ms by default), so a one-count encoder flicker never trips it.

The defaults are `x7_pd`'s: 30 degrees and 2 rad/s on the seven arm
joints. All of it can be set before the arming:

```cpp
arm::MotionEnvelope::Limits limits;      // common limits and the window
limits.displacement_rad = 0.35;
limits.speed_rad_s = 2.0;
arm::MotionEnvelope envelope(limits);
envelope.setJointSpeedLimit(6, 3.0);     // the wrist may move faster
envelope.clearJointDisplacementLimit(3); // the elbow follows a reference
envelope.watchJoint(7, true);            // the gripper too
arm::MotionStopObserver motion_stop(envelope, &next_observer);
```

| Program | Displacement | Speed |
|---|---|---|
| A hold | on | on |
| A track (the reference moves the joints) | off | on, at least twice the reference's peak speed (`trackSpeedRefusal`) |
| A float (a hand moves the joints) | off | on |

The observer arms the envelope on the first cycle, or when the program
calls `armNow()` (after a key, or once the controller has engaged).
`rearm()` takes a new posture between two phases of a motion. A stop
latches, the run ends, and the verified shutdown leaves the arm limp:
decide where the arm falls before you run.

## Ending a run

A controller ends no run. A run ends when its time is up, when an
observer returns false, or when the loop's own limits stop it (three
failed reads in a row, 10 ms without feedback). Observers chain: each
takes the next one and calls it in every cycle.

| End | How |
|---|---|
| Time | the `duration_s` of `runReplyPaced` |
| Ctrl-C or `SIGTERM` | `util::StopSignal` and `arm::SignalStopObserver` |
| ENTER | `util::pollEnterKey()` in an observer of your own (the example's `EndKeyObserver`) |
| Motion | `arm::MotionStopObserver` |
| A condition of your own | an observer of your own |

Without `util::StopSignal`, Ctrl-C kills the process: nothing deactivates
the arm, and the servos' Bus Watchdog halts them within 100 ms of the
bus going silent. With it, the first Ctrl-C ends the run through the
verified shutdown; a second one kills the process as before.

In every one of these ends the arm goes limp. The operator supports the
arm before the end, and the program says so before the switch.

## Console and keys during the run

A plain `printf` on the control thread can wait on the terminal (a
stopped terminal, a slow ssh session, a full pipe), and a wait is a
stopped loop. During the run:

- print with `util::OperatorConsole`, which writes a whole line without
  waiting and drops it when the system refuses it;
- read ENTER with `util::pollEnterKey()`, after `util::drainStaleKeys()`
  has seen standard input empty, so that a key typed before the run never
  counts.

Nothing the operator must do may depend on a console line having been
seen: a line can arrive late or never. Before the switch and after the
shutdown ordinary output is fine.

## The log

`arm::CycleLog` queues one row per cycle; the writer's thread does the
file I/O. Its columns are SI and in canonical joint order:

```
t,feedback_time,feedback_seq,submitted_seq,submission_time,accepted,
applied_valid,applied_seq,applied_time,
q0..q7,dq0..dq7,tau0..tau7,cmd0..cmd7,applied0..applied7,flags0..flags7
```

`q`, `dq` and `tau` are measured, `cmd` is your controller's torque,
`applied` is the command after the limiter, and `flags` says where the
limiter clamped (1) or the position gate acted (2). A program adds its own
columns with a header fragment and a callback:

```cpp
arm::CycleLog cycle_log(
    log, ",q3_ref",
    [&](util::AsyncWriter& w, double, const arm::JointState&,
        const arm::JointCommand&) { w.appendf(",%.6f", q3_ref); });
```

This is the library's format. `x7_float` and `x7_pd` write their own,
with header lines that `tests/integration/check_float_log.py` and the
`pd_*.py` tools read; those tools do not read a `CycleLog` file.

## A tracking controller

The joint PD that followed the taught motion on the arm is in the
library, with the settings of its last runs as a table:

```cpp
namespace arm_pd = rtctrl::arm::tuning::arm_pd;

arm::JointPd pd(chain, map);
arm::JointPdSetup setup;            // hysteresis estimate, 0.5 s gain ramp
arm::configureJointPd(pd, arm_pd::kAllJointTrack, arm_pd::kJointCount, setup);
```

`kAllJointTrack` holds the figures of the final all-joint runs;
`kJoints` holds candidate A as first qualified. The law is on the
[joint PD page](../theory/joint-pd.md). Following a recorded motion then
needs, before any bus contact, the checks of `arm/track_start.hpp` for
every joint:

```cpp
const arm::TrackColumn column = arm::trackColumn(motion, joint);
arm::trackClearanceRefusal(column, lo, hi, clearance, "the model's", name);
arm::trackSpeedRefusal(column, speed_stop_rad_s, name);
```

and, once the PD has engaged on the arm, the start itself:

```cpp
pd.startTrack(motion, t_start, arm::jointPdTrackOptions());
```

`x7_pd --joint all --track` is the worked example of the whole sequence
(`apps/gravity/float_app.cpp`), with the operator's release marker and
the per-joint console lines that a first program does not need.

## Testing before the arm

**Simulation.** `arm::SimArm` runs the controller on the dynamics model.
At 1 ms the loop's imperfections decide the result, so wrap it:

```cpp
arm::SimArm sim(options);                       // control_dt = 0.001
arm::LaggedArm lagged(sim, vel_tau, lag);       // latency, encoder counts
arm::GapArm robot(lagged, arm::RandomGaps{});   // missed cycles
arm::run(robot, controller, 10.0, &observer, &report,
         arm::replyPaced1kHzPolicy());
```

`tests/integration/gravity_1khz_sim_test.cpp` and
`joint_pd_1khz_sim_test.cpp` are complete examples. A simulation pass is
necessary and never sufficient: the simulated arm has no gear play and no
load-dependent friction.

**The emulator.** `dxl_emu` serves the eight servos on a pseudo-terminal,
and the real bus stack runs against it:

```sh
./build/apps/dxl_emu --link /tmp/ttyDXL --firmware 45 &
for id in 2 3 4 5 6 7 8 9; do
  ./build/apps/dxl_inspect --port /tmp/ttyDXL write $id return_delay_time 0
done
./build/examples/x7_float_1khz --port /tmp/ttyDXL --log /tmp/float.csv 5
```

The emulated arm does not move and the emulator paces the loop at about
950 Hz, so this checks the sequence, the stops and the log, not the
motion or the timing. `tests/integration/float_1khz_example_smoke.sh`
does exactly this, with a run ended by the time, by ENTER, by Ctrl-C and
by the motion stop.

**The arm.** Follow the [bring-up checklist](../hardware/bringup.md) and
the [near-1 kHz page](../hardware/near-1khz.md#prerequisites): the bus
profile, the real-time options (`--rt-priority`, `--rt-cpu`), a unique
log per attempt, and the first motion small.

## Building your program outside the repository

The quickest place for a first program is `examples/` in this
repository: copy `x7_float_1khz.cpp`, add two lines to
`examples/CMakeLists.txt`, and it builds with everything else.

A project of its own uses the installed package:

```sh
cmake --build build -j
cmake --install build --prefix "$HOME/rtctrl-install"
```

```cmake
find_package(rtctrl 0.2 CONFIG REQUIRED)
add_executable(my_controller main.cpp)
target_link_libraries(my_controller PRIVATE rtctrl::rtctrl)
target_compile_definitions(my_controller PRIVATE
  RTCTRL_DATA_DIR="${rtctrl_DATA_DIR}")
```

Configure the project with `-DCMAKE_PREFIX_PATH="$HOME/rtctrl-install"`.
`rtctrl_DATA_DIR` is the installed `share/rtctrl` directory, with
`models/` and `config/` in it: the library takes these files by the path
the program gives it.

What the install holds: the static library, the headers, the DynamixelSDK
shared library it links, the models and configs, and the CMake package.
No program is installed: the apps address the real arm by default.

Limits to know:

- mi-lib is not part of the package. Its `bin/` must be on `PATH` when
  your project configures (the package finds mi-lib through its
  `<lib>-config` scripts, as this repository does), and it must be the
  mi-lib the library was built with; nothing checks that.
- A program run from its build directory finds the shared libraries by
  CMake's build RPATH. A program you install needs its own RPATH or
  `LD_LIBRARY_PATH` for mi-lib and for the prefix's `lib/`.
- Only the default static build of the library is tested
  (`packaging_consumer_check` installs the tree into a scratch prefix,
  moves it, and builds and runs a small program against it).
- The version is 0.x: `find_package(rtctrl 0.2)` accepts 0.2.x only, and
  a minor release may change the interface.

## What this page does not cover

- `x7_float` and `x7_pd` keep their own start sequence in
  `apps/gravity/float_app.cpp`. It performs the same steps with the same
  library checks, interleaved with their operator protocol; it was not
  rewritten onto `arm::CurrentSession`.
- The `--gains` option parser of `x7_pd` stays an app header
  (`apps/gravity/pd_gains_option.hpp`).
- Only the current-mode loop runs at 1 kHz. Position mode and
  current-based position mode run on the 100 Hz session
  ([usage](usage.md)).
