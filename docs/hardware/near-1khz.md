# Near-1 kHz current-mode control

This page describes the 1 kHz torque loop as it stands: what it needs, how
it is paced, how to run it, and what it has done on the arm. The loop is
`arm::ReplyPacedArm`; the programs on it are `x7_float --loop reply`
(gravity compensation) and `x7_pd` (a joint PD with gravity and model
feedforward). The 100 Hz loops and their limits are unchanged.

Related pages:

- [The joint PD](../theory/joint-pd.md): the control law with its formulae.
- [Architecture](../guide/architecture.md#the-near-1-khz-loop): the library
  components and what a program must do around them.
- [Writing your own 1 kHz controller](../guide/own-1khz-controller.md): a
  program of your own on this loop, from the library and the example
  `x7_float_1khz`.
- [Usage](../guide/usage.md): every option of `x7_float` and `x7_pd`.
- [The study's record](../records/near-1khz.md): the dated account of
  every sitting on the arm, with its figures. This page states results;
  the record shows how each was reached.

**Status (2026-12-10).** All seven arm joints follow a taught motion under
1 kHz current-mode control, at 1000.04 Hz with a largest cycle interval of
1.21 ms in the last two completed runs. The study is closed. The powered
start of every run stays the owner's decision, under the
[bring-up checklist](bringup.md).

## Prerequisites

The loop needs all of the following. The program checks most of them
before it enables torque and refuses to start otherwise.

| Item | Requirement | How to set or check |
|---|---|---|
| USB serial adapter | FTDI, latency timer 1 ms | the udev rule in [bring-up](bringup.md#one-time-host-setup); `cat /sys/bus/usb-serial/devices/ttyUSB0/latency_timer` |
| Line speed | 4 Mbps on every servo and in the config (`baudrate = 4000000`) | `dxl_set_baud --from <old> --to 4000000` with torque off (it asks before writing and verifies after) |
| Return Delay Time | 0 on every servo | `dxl_inspect dump-params` shows it; `dxl_load_params` writes it ([usage](../guide/usage.md)) |
| Servo firmware | v45 or later (Fast Sync Read) | checked at activation |
| Real-time priority | the shell may use `SCHED_FIFO` priority 80 | `ulimit -r`; `sudo prlimit --pid $$ --rtprio=90:90` raises it for the current shell |
| CPU | one CPU for the control thread (`--rt-cpu`) | the thread polls the port without sleeping, so it occupies that CPU fully |
| Torque calibration | the vendor scale config | `--config config/crane_x7_vendor_scale.toml`; any other scale is refused |
| Log | a new file name for every run | `--log NAME.csv`; an existing file is refused |

The runs on the arm used a generic Linux kernel without CPU isolation
and without a real-time kernel. Other load on the host matters: two of
the six failed reads of the whole study happened while other programs
were busy on the host.

The latency timer must be 1 ms, not 0: with 0 this adapter withholds
received data.

## How the loop works

**The constraint.** The adapter hands received bytes to the host only on
its own 1 ms tick. A loop driven by a host timer has no fixed phase to
that tick and drifts into the phase where every reply waits almost one
more millisecond: a 1000 Hz host-timer loop averaged 658 Hz on this bus.

**The design.** One thread, no host timer:

1. wait for the feedback reply;
2. compute the command from that feedback and its measured time;
3. send the goal-current write and the next read request back to back;
4. repeat.

The adapter's tick becomes the loop's clock. A missed tick costs one 2 ms
cycle and the loop recovers by itself. The controller is called with the
measured time of each sample, so every filter and the reference clock
advance by the real interval.

**One cycle on the bus** (eight servos, 4 Mbps, 2.5 µs per byte):

| Packet | Content | Bytes |
|---|---|---|
| Fast Sync Read request | one request for all servos | 22 |
| Reply | one status packet: present current, velocity and position of every servo (10 bytes each) | 120 |
| Sync Write | goal current of every servo (2 bytes each), no reply | 38 |
| Total | about 450 µs on the wire | 180 |

Voltage and temperature (3 more bytes per servo) are read on the first
cycle and then every 100 ms. At 3 Mbps the loop also averages 1 kHz, but
those longer reads then miss the tick (intervals up to 1.99 ms); at 4 Mbps
they do not.

**The host side.**

- The control thread runs under `SCHED_FIFO` (`--rt-priority 80`) pinned
  to one CPU (`--rt-cpu 3`), with a timer slack of 1 ns.
- The host has about 200 µs per cycle for its own work. The time from
  the reply to the write was 4.9 µs on average and 32 µs at most with all
  seven joints under the PD.
- Nothing on the control thread allocates memory or writes to a file.
  Log rows go to a queue; a writer thread (`util::AsyncWriter`) writes
  the file. Console lines are written without blocking; a line the
  console refuses is dropped and counted.

## Limits and measured timing

The limits were agreed for this loop before its first run and are its
own; they change nothing at 100 Hz.

| Quantity | Limit | Torque off, 60 s | Torque on, seven joints, 35 s |
|---|---|---|---|
| Mean rate over any 10 s | at least 990 Hz | 1000.03 Hz | 1000.04 Hz |
| Interval, 99th percentile | at most 1.1 ms | 1.018 ms | 1.021 ms |
| Interval, 99.9th percentile | at most 2.1 ms | 1.031 ms | 1.035 ms |
| Interval, largest in 60 s | at most 5 ms | 1.126 ms | 1.156 ms |
| Failed reads and writes, torque off, 60 s | zero | zero | (not a torque-off run) |

`tools/rate_limits.py` evaluates a log against these limits.

Failed reads did occur with torque on: six over the whole study, each
survived. Two came while other programs loaded the host; the cause of the
other four is not known. One run was ended by the loop itself after the
host stalled for 19.6 ms.

## When a cycle fails

| Event | What the loop does |
|---|---|
| A missed adapter tick | one cycle of 2 ms; the run carries on |
| A reply later than 3 ms, lost or corrupted | the read counts as failed; the bus stays quiet for 2 ms, then the read is repeated with no write in between (the servos keep their last goal current). The interval is about 6 ms and the run carries on |
| Three failed reads in a row | the run stops and the arm is released |
| No fresh feedback within 10 ms | the run stops and the arm is released |
| A command computed from feedback older than 10 ms | refused; the run stops and the arm is released |
| A failed write | the run stops and the arm is released |

"Released" is the verified shutdown: zero goal current, torque off, each
write checked, and bus silence if that does not complete. Behind the loop
a host deadline of 250 ms on command writes and the servos' own Bus
Watchdog of 100 ms stay armed; if the host process stalls completely,
only the servo watchdog acts.

**A released arm falls limp.** Current mode has no brake: every stop on
this page ends with the arm unpowered. Be ready for it whenever a run
can end, and follow each program's own instructions for its end (the
float and the joint PD differ, below).

The goal-current write is a broadcast with no acknowledgement. The
"applied" values in a log are the host's record of what it sent; the
measured current and the posture show what the servos did.

## Running the float

```sh
./build/apps/x7_float --config config/crane_x7_vendor_scale.toml \
  --loop reply --rt-priority 80 --rt-cpu 3 --log NAME.csv \
  --evaluation-time 5 15
```

The program starts in position mode at the arm's present posture, checks
that no joint is within 0.05 rad of a soft limit, switches every joint to
current mode with the gravity current already loaded, and then runs
gravity compensation. Support the arm from the start.

1. `READY` says the float has started. Keys typed before it are discarded.
2. Press ENTER as you let go. ENTER only marks the time.
3. To end, take hold of the arm, then press ENTER again: the run ends and
   the arm goes limp in your hands. An ENTER within 1 s of the previous
   one is ignored.
4. The timers are backstops. Without a second ENTER the run ends the
   evaluation time after the first; without any ENTER it ends 8 s after
   the start. The arm goes limp either way.

After the run the program prints a loop summary: rate, intervals,
failures, reply-to-write times, and why the loop stopped if it did.
Standard output must not be a regular file (a write to it can block);
pipe it instead.

## Running the joint PD on all joints

`x7_pd --joint all --level A` puts a PD on all seven arm joints, the
gripper floating, as a hold or, with `--track`, following a recorded
motion. The law is on [the theory page](../theory/joint-pd.md).

**The motion file.** A motion recorded by `x7_teach`
([teaching playback](../guide/teaching-playback.md)). It is checked before
any bus contact: evenly spaced frames, every joint at least 10 degrees
inside its limits, and a peak reference speed of at most half the speed
stop.

**The settings of the last runs on the arm** (sitting 20, run B4, and the
four repeats that this page's results come from):

```sh
./build/apps/x7_pd --config config/crane_x7_vendor_scale.toml \
  --loop reply --rt-priority 80 --rt-cpu 3 --joint all --level A \
  --gains pan:kd=0.375,ff_friction=0.03 \
  --gains tilt:kp=12,kd=0.5,cap=2,effort=2.5,ff_friction=0.45 \
  --gains twist:kd=0.3125,ff_friction=0.03 \
  --gains forearm:ff_friction=0.02 --gains flex:ff_friction=0.08 \
  --gains wrist:ff_friction=0.02 --gains elbow:ff_friction=0.3 \
  --velocity-hysteresis --track MOTION.zvs --speed-stop 2 \
  --evaluation-time 40 --log NAME.csv 50
```

| Joint | Kp [Nm/rad] | Kd [Nm s/rad] | feedback cap [Nm] | effort limit [Nm] | friction level [Nm] |
|---|---|---|---|---|---|
| Shoulder pan | 8 | 0.375 | 1 | 1.5 | 0.03 |
| Shoulder tilt | 12 | 0.5 | 2 | 2.5 | 0.45 |
| Upper-arm twist | 8 | 0.3125 | 1 | 1.5 | 0.03 |
| Elbow | 8 | 0.25 | 1 | 1.5 | 0.30 |
| Forearm twist | 5 | 0.25 | 0.5 | 1.0 | 0.02 |
| Wrist flex | 5 | 0.25 | 0.5 | 1.0 | 0.08 |
| Wrist rotation | 5 | 0.25 | 0.5 | 1.0 | 0.02 |

The library holds the same figures as `arm::tuning::arm_pd::kAllJointTrack`
(`include/rtctrl/arm/crane_x7_tuning.hpp`). `--level A` alone uses the
table `kJoints`, the first figures of each joint; the `--gains` options
above turn them into these. The friction levels belong to this arm and
this motion: they were set joint by joint from runs on the arm.

**What the arm does.** The start is the float's: support the arm, wait
for `READY`, press ENTER as you let go. Then:

1. Every joint holds where it was released. The gains ramp in over 0.5 s.
2. 3 s after the release, one home move takes all joints to the motion's
   first posture (at most 0.25 rad/s; the farthest joint sets its
   length, and the console names that joint).
3. The reference rests for 1 s. The motion starts only if every joint is
   within 5 degrees of the first posture and slower than 0.5 rad/s over
   the last 0.5 s.
4. The arm follows the motion, then holds its last posture until the
   evaluation time ends or you press ENTER again.

**Ending an all-joint run is not the float's procedure.** Do not take
hold of the arm first: every joint may still be pushing, with up to its
effort limit in a track (its cap in a hold), and a touch can set the arm
moving. Press ENTER a second time with the arm untouched. The whole arm
then goes limp, normally within a moment, so stay ready for it. Only the
line `RUN OVER` confirms that the torque is off; treat the arm as powered
until it is printed, and also if the program reports a shutdown fault. A
timeout ends the run the same way.

**Stops and watches.**

| Name | Condition | Result |
|---|---|---|
| Motion stop | any arm joint's mean speed over 50 ms above `--speed-stop` (0.5 to 6 rad/s, default 4). In a hold without `--track`: also 30 degrees from the release posture, and the speed limit is 2 rad/s | the run ends, the arm goes limp |
| `NOT ARRIVED` | a joint outside the arrival check after the home move | the motion never starts; every joint holds where it is, powered |
| `TRACK LOST` | a joint more than 20 degrees from its moving reference for 0.5 s | the track ends; every joint holds where it is, powered |
| `TRACK STALLED` | a joint's feedback at its cap on one side for 1 s while its reading travels less than 0.5 degree in the direction the feedback pushes | the track ends in the same powered hold |
| Loop stops | the table in [When a cycle fails](#when-a-cycle-fails) | the run ends, the arm goes limp |

There is no stop on tracking error other than the loss and stall
watches. A push by hand saturates the feedback by design: beyond about
7 degrees of error a joint resists with its cap and no more. A joint
released from its cap returns at about 2 rad/s, so a speed stop of 2
rad/s can end a pushed run on the return.

**Exit status.** 0 when the evaluation window completed or the operator
ended the run, the shutdown was clean and the log was written; 1 for
anything else (a refusal before the run, a motion stop, a loop stop, no
release marker, an unclean shutdown).

**The log.** Header lines begin with `#`: the run mode (`arm-pd`), the
loop's parameters, one `# pd_joint:` line per joint with its figures in
force, the track's settings (with the motion file's SHA-256, never its
name), and summary lines after the run. Columns per row (`N` is the
joint: 0 to 7 for the arm's columns, the gripper included, and 0 to 6
for the `pd_` columns):

| Columns | Content |
|---|---|
| `t`, `feedback_time`, `feedback_seq` | run time, the sample's measured time (the controller's clock) and its sequence number |
| `submitted_seq`, `submission_time`, `accepted`, `applied_valid`, `applied_seq`, `latest_apply_time`, `feedback_minus_latest_apply` | the command's bookkeeping |
| `released`, `operator_event` | the release marker and key presses |
| `qN`, `dqservoN`, `tau_measN` | position [rad], the servo's own velocity reading [rad/s] (not used by the controller), torque from the present current [Nm] |
| `tau_requestN`, `tau_appliedN`, `clampedN`, `gatedN` | the commanded torque, the torque after the current limiter, and the limiter's two flags |
| `goal_cntN`, `present_cntN` | goal and present current in servo counts |
| `pd_q_refN`, `pd_dq_refN`, `pd_ddq_refN` | the reference and its derivatives |
| `pd_vN` | the velocity estimate |
| `pd_tauN` | the capped PD feedback |
| `pd_ff_modelN`, `pd_tau_ffN` | the model's dynamic term and the bounded feedforward |
| `pd_tau_appliedN` | feedback plus feedforward after the effort limit (without gravity) |
| `pd_flagsN` | which of the three bounds acted |
| `pd_track_state` | 0 none, 1 pending, 2 home, 3 rest, 4 tracking, 5 done, 6 not arrived, 7 held |

## Results on the arm

One taught motion of 14.04 s (the pan moves 120 degrees, the elbow 67,
the hand 1.1 m), four runs with the settings above on two sittings.

| Joint | Largest error [deg] | RMS error [deg] |
|---|---|---|
| Shoulder pan | 0.43 to 0.50 | 0.15 to 0.17 |
| Shoulder tilt | 2.91 to 4.26 | 1.04 to 1.13 |
| Upper-arm twist | 0.61 to 0.70 | 0.19 to 0.21 |
| Elbow | 3.49 to 3.97 | 1.37 to 1.53 |
| Forearm twist | 0.66 to 0.73 | 0.17 to 0.18 |
| Wrist flex | 1.06 to 1.18 | 0.37 to 0.46 |
| Wrist rotation | 0.20 to 0.23 | 0.05 to 0.06 |

Against the servos' own 100 Hz modes on the same motion, the same day
(`x7_follow`; one run of each mode shown, each against its own
reference):

| Quantity | 100 Hz position mode | 100 Hz current-based position mode | 1 kHz joint PD |
|---|---|---|---|
| Hand error, RMS [mm] | 23.5 | 32.7 | 10.1 |
| Hand error, largest [mm] | 38.2 | 55.6 | 24.9 |
| Tilt error, RMS [deg] | 1.16 | 2.69 | 1.04 |
| Elbow error, RMS [deg] | 2.78 | 2.34 | 1.42 |
| Common delay behind the reference | about 60 ms | about 15 ms | none found |

The 1 kHz PD has a smaller RMS error than position mode on every joint.
Against current-based position mode it is ahead on the tilt and the
elbow, behind on the forearm twist and the wrist flex, and level on the
other three. Both 100 Hz modes keep the hand below its reference through
the whole motion (10 to 52 mm); the 1 kHz PD has no such one-sided
offset. The comparison does not isolate the loop rate: the controllers
differ in structure, in where the loop closes and in how each processes
its reference. It is a comparison joint by joint on this one motion.

Pushed by hand during the motion, tracking resumed after some observed
deviations, with no ringing in the logs. The force of a push and the
moment of its release were not measured, so the logs give neither how
hard a push was nor a recovery time from the release. A displacement of
more than 20 degrees for 0.5 s ends the track by the loss watch.

## Testing without the arm

Follow the project's ladder: simulation first, then the emulator, then
the arm.

- **Simulation.** `arm::SimArm` steps the rigid-body model with joint
  friction at a 1 ms period; the tests wrap it with one cycle of dead
  time and random feedback gaps (`arm::LaggedArm`, `arm::GapArm`). `joint_pd_1khz_sim_test`, `joint_track_sim_test` and
  `arm_track_sim_test` under `tests/integration/` are the working
  examples.
- **Emulator.** `dxl_emu` answers on a pseudo-terminal, and the smoke
  tests (`x7_float_reply_smoke`, `x7_pd_all_smoke`) run the programs
  against it. The emulator answers on its own tick of about 1.05 ms, so
  it shows about 950 Hz and cannot meet the rate limit; that is a
  property of the emulator, not of the loop.
- **Every bus tool defaults to the real arm's port.** A test must pass
  the emulator's `--port` explicitly.

A simulation pass is necessary, never sufficient: the simulation
reproduces neither the forearm twist's ring nor the pan's swing seen on
the arm.

## Tools

All run as `uv run --project tools tools/NAME.py LOG...`; the docstring at
the top of each file is its manual.

| Tool | Input | Output |
|---|---|---|
| `rate_limits.py` | reply-loop logs | the loop's intervals checked against the limits above |
| `pd_track.py` | an `x7_pd --track` log | a plain report of what the joints did through the home move, the rest and the motion; no verdict |
| `pd_hold.py`, `pd_step.py` | a hold or `--step` log | the hands-off hold or the step response, scored PASS, MISS or INDETERMINATE |
| `pd_osc.py` | any `x7_pd` log | a second-by-second trace: does a joint keep swinging, does its feedback keep reaching its cap |
| `pd_phases.py` | any `x7_pd` log | each joint's excursion by phase of the run |
| `pd_between.py` | an all-joint log | the check used between two powered runs of the study, with one decision |
| `breakaway.py` | `x7_pd --breakaway` logs | the torque at which the joint starts to move |
| `near1k_report.py` | `x7_pd` and `x7_follow` logs | the comparison figures and numbers of this page (joint and hand error, loop timing) |

`tests/integration/check_float_log.py --reply` and `--pd` validate a
log's internal consistency (`--pd` recomputes the law row by row).

## Known limits

- **Stiction on the loaded joints.** The elbow sticks and is up to 4.0
  degrees off; the tilt keeps a one-sided error while it lifts (up to
  4.3 degrees). A constant friction level does not remove this.
- **Small oscillations.** The forearm twist rings briefly in the motion,
  and the shoulder pan swung over 4 to 8 encoder counts at rest after
  two of nine releases. Both stopped by themselves; what starts them is
  not established.
- **Failed reads** of unknown cause, rare and survived (above).
- **Not measured:** the dead time from a sample to the applied current,
  and the servo's current-loop response.
- **One motion.** Every result is for one taught motion with reference
  speeds up to 0.86 rad/s.
- **The loss and stall watches are fixed in the program.** A run meant
  to be pushed firmly through a whole motion ends by them.
